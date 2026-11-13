using System;
using System.Collections.Generic;

namespace PuppyPi
{
    public enum ArmPiChannel { Base, Arm }
    public enum ArmPiArmMode { Cartesian, Joint }

    public struct ArmPiJointTarget
    {
        public double Q1, Q2, Q3, Q4, Gripper;
        public ArmPiJointTarget(double q1, double q2, double q3, double q4, double gripper)
        { Q1 = q1; Q2 = q2; Q3 = q3; Q4 = q4; Gripper = gripper; }
        public double[] Positions => new[] { Q1, Q2, Q3, Q4 };
    }

    public struct ArmPiCartesianTarget
    {
        public double X, Y, Z, Pitch, Gripper;

        public ArmPiCartesianTarget(double x, double y, double z, double pitch, double gripper)
        {
            X = x; Y = y; Z = z; Pitch = pitch; Gripper = gripper;
        }

        // Ignored by the receiver when inactive; this is not measured robot feedback.
        public static ArmPiCartesianTarget NeutralPlaceholder =>
            new ArmPiCartesianTarget(0.104745, 0, 0.0753097, -1.02625, 0);
    }

    public sealed class ArmPiChannelState
    {
        public bool Connected { get; internal set; }
        public bool NeutralConfirmed { get; internal set; }
        public bool Armed { get; internal set; }
        public bool Grabbed { get; internal set; }
        public bool InputValid { get; internal set; }
        public long LastAckSequence { get; internal set; } = -1;
        public double LastAckTime { get; internal set; } = double.NegativeInfinity;
        public string ServerState { get; internal set; } = "no_ack";
        public string ServerReason { get; internal set; } = "no_ack";
        public bool LastAccepted { get; internal set; }
        internal long NeutralAfter;
        internal bool Released = true;
        internal double FirstSendTime = double.NaN;
        internal bool TimeoutReported;
    }

    public sealed class ArmPiV3Packet
    {
        public long Sequence { get; internal set; }
        public ArmPiChannel? Channel { get; internal set; }
        public string Kind { get; internal set; }
        public bool IsNeutral { get; internal set; }
        public string Json { get; internal set; }
        public double Forward { get; internal set; }
        public double Strafe { get; internal set; }
        public double Turn { get; internal set; }
        internal double SentAt;
        internal ArmPiCartesianTarget ArmTarget;
        internal ArmPiJointTarget JointTarget;
        internal ArmPiArmMode ArmMode;
    }

    // Pure state machine. Callers supply a monotonic clock and reject foreign UDP endpoints.
    public sealed class ArmPiV3Session
    {
        private const long MaxSequence = 9007199254740991L;
        private readonly Dictionary<long, ArmPiV3Packet> _sent = new Dictionary<long, ArmPiV3Packet>();
        private readonly Queue<long> _order = new Queue<long>();
        private long _lastEventAckSequence = -1;
        private long _lastStopIntentSequence = -1;
        private long _clearAfterSequence = -1;

        public string ClientId { get; } = Guid.NewGuid().ToString("D");
        public long LastSequence { get; private set; }
        public ArmPiChannelState Base { get; } = new ArmPiChannelState();
        public ArmPiChannelState Arm { get; } = new ArmPiChannelState();
        public bool Emergency { get; private set; }
        public bool Faulted { get; private set; }
        public bool Retired { get; private set; }
        public bool EmergencyStopPending { get; private set; }
        public bool ClearEmergencyPending { get; private set; }
        public string LastAckKind { get; private set; }
        public ArmPiChannel? LastAckChannel { get; private set; }
        public double LastRoundTripSeconds { get; private set; } = double.NaN;
        public ArmPiCartesianTarget? LastAcceptedArmTarget { get; private set; }
        public ArmPiJointTarget? LastAcceptedJointTarget { get; private set; }
        public ArmPiArmMode ArmMode { get; private set; } = ArmPiArmMode.Cartesian;

        public ArmPiV3Session(bool emergency = false)
        {
            if (emergency) LatchEmergency();
        }

        public ArmPiChannelState GetChannel(ArmPiChannel channel)
        {
            if (channel == ArmPiChannel.Base) return Base;
            if (channel == ArmPiChannel.Arm) return Arm;
            throw new ArgumentOutOfRangeException(nameof(channel));
        }

        public void Block(ArmPiChannel channel)
        {
            ArmPiChannelState state = GetChannel(channel);
            state.Armed = false;
            state.NeutralConfirmed = false;
            state.NeutralAfter = LastSequence;
            state.Released = !state.Grabbed;
        }

        public void BlockAll()
        {
            Block(ArmPiChannel.Base);
            Block(ArmPiChannel.Arm);
        }

        // A grab that began before neutral confirmation cannot become armed by receiving an ACK.
        public void ObserveInput(ArmPiChannel channel, bool grabbed, bool valid)
        {
            ArmPiChannelState state = GetChannel(channel);
            bool rising = grabbed && !state.Grabbed;
            bool lost = (state.InputValid && !valid) || (state.Grabbed && !grabbed);
            if (lost) Block(channel);
            if (!grabbed)
            {
                state.Released = true;
                state.Armed = false;
            }
            if (rising)
            {
                state.Armed = valid && state.Connected && state.NeutralConfirmed && state.Released &&
                    !Emergency && !Faulted && !Retired;
                state.Released = false;
            }
            state.Grabbed = grabbed;
            state.InputValid = valid;
        }

        public void LatchEmergency()
        {
            Emergency = true;
            EmergencyStopPending = true;
            ClearEmergencyPending = false;
            _clearAfterSequence = -1;
            _lastStopIntentSequence = LastSequence;
            BlockAll();
        }

        // Socket recovery preserves this object's identity and sequence, but requires fresh neutrals/grabs.
        public void TransportLost()
        {
            Base.Connected = Arm.Connected = false;
            Base.FirstSendTime = Arm.FirstSendTime = double.NaN;
            Base.TimeoutReported = Arm.TimeoutReported = false;
            BlockAll();
        }

        public bool CheckTimeout(double now, double timeoutSeconds)
        {
            ValidateTime(now);
            if (!Finite(timeoutSeconds) || timeoutSeconds <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutSeconds));
            bool baseExpired = Expired(Base, now, timeoutSeconds);
            bool armExpired = Expired(Arm, now, timeoutSeconds);
            if (!baseExpired && !armExpired) return false;
            // One channel's traffic must not conceal a broken second channel.
            BlockAll();
            MarkExpired(Base, baseExpired);
            MarkExpired(Arm, armExpired);
            return true;
        }

        public ArmPiV3Packet BaseCommand(double now, bool active, double forward, double strafe, double turn)
        {
            EnsureLive(now);
            if (active && (!Finite(forward) || !Finite(strafe) || !Finite(turn))) Block(ArmPiChannel.Base);
            bool enabled = active && CanSendActive(Base);
            double f = enabled ? ClampAxis(forward) : 0;
            double s = enabled ? ClampAxis(strafe) : 0;
            double t = enabled ? ClampAxis(turn) : 0;
            long sequence = NextSequence();
            string json = ArmPiV3Json.Command(ClientId, sequence, enabled, f, s, t);
            ArmPiV3Packet packet = Register(now, sequence, ArmPiChannel.Base, "command", !enabled || (f == 0 && s == 0 && t == 0), json);
            packet.Forward = f; packet.Strafe = s; packet.Turn = t;
            return packet;
        }

        public ArmPiV3Packet ArmCommand(double now, bool active, ArmPiCartesianTarget target)
        {
            EnsureLive(now);
            if (ArmMode != ArmPiArmMode.Cartesian) throw new InvalidOperationException("Select Cartesian mode before preparing its command.");
            bool enabled = active && CanSendActive(Arm);
            if (!enabled) target = LastAcceptedArmTarget ?? ArmPiCartesianTarget.NeutralPlaceholder;
            long sequence = NextSequence();
            string json = ArmPiV3Json.ArmCommand(ClientId, sequence, enabled,
                target.X, target.Y, target.Z, target.Pitch, target.Gripper);
            ArmPiV3Packet packet = Register(now, sequence, ArmPiChannel.Arm, "arm_command", !enabled, json);
            packet.ArmTarget = target;
            packet.ArmMode = ArmPiArmMode.Cartesian;
            return packet;
        }

        public void SelectArmMode(ArmPiArmMode mode)
        {
            if (mode != ArmPiArmMode.Cartesian && mode != ArmPiArmMode.Joint) throw new ArgumentOutOfRangeException(nameof(mode));
            if (Arm.Grabbed) throw new InvalidOperationException("Release the arm input before changing mode.");
            Block(ArmPiChannel.Arm);
            ArmMode = mode;
        }

        public ArmPiV3Packet JointCommand(double now, bool active, ArmPiJointTarget target)
        {
            EnsureLive(now);
            if (ArmMode != ArmPiArmMode.Joint) throw new InvalidOperationException("Select joint mode before preparing its command.");
            bool enabled = active && CanSendActive(Arm);
            if (!enabled) target = LastAcceptedJointTarget ?? new ArmPiJointTarget();
            long sequence = NextSequence();
            string json = ArmPiV3Json.ArmJointCommand(ClientId, sequence, enabled, target.Positions, target.Gripper);
            ArmPiV3Packet packet = Register(now, sequence, ArmPiChannel.Arm, "arm_joint_command", !enabled, json);
            packet.JointTarget = target;
            packet.ArmMode = ArmPiArmMode.Joint;
            return packet;
        }

        public ArmPiV3Packet Event(double now, string kind)
        {
            EnsureLive(now);
            if (kind != "emergency_stop" && kind != "clear_emergency" && kind != "disconnect")
                throw new ArgumentException("Unknown ArmPi v3 event", nameof(kind));
            if (kind == "clear_emergency" && (Base.Grabbed || Arm.Grabbed || EmergencyStopPending))
                throw new InvalidOperationException("Release both inputs and confirm the stop before clearing it.");
            if (kind == "emergency_stop")
            {
                if (!EmergencyStopPending) LatchEmergency();
            }
            else BlockAll();
            long sequence = NextSequence();
            string json = ArmPiV3Json.Event(kind, ClientId, sequence);
            ArmPiV3Packet packet = Register(now, sequence, null, kind, false, json);
            if (kind == "clear_emergency")
            {
                if (!ClearEmergencyPending) _clearAfterSequence = sequence;
                ClearEmergencyPending = true;
            }
            if (kind == "disconnect") Retired = true;
            return packet;
        }

        public void ForgetUnsent(long sequence) => _sent.Remove(sequence);

        public bool AcceptAck(ArmPiV3Ack ack, double now, double maxAgeSeconds)
        {
            if (!Finite(now) || now < 0 || !Finite(maxAgeSeconds) || maxAgeSeconds <= 0 || ack == null ||
                ack.protocol != 3 || ack.type != "ack" ||
                !string.Equals(ack.client_id, ClientId, StringComparison.OrdinalIgnoreCase) ||
                !_sent.TryGetValue(ack.sequence, out ArmPiV3Packet sent) || now < sent.SentAt ||
                now - sent.SentAt > maxAgeSeconds || !KnownState(ack.state) || !KnownReason(ack.reason) ||
                ack.accepted != (ack.reason == "ok")) return false;

            ArmPiChannelState state = sent.Channel.HasValue ? GetChannel(sent.Channel.Value) : null;
            if (state != null)
            {
                if (ack.sequence <= state.LastAckSequence) return false;
                state.LastAckSequence = ack.sequence;
                state.LastAckTime = now;
                state.Connected = true;
                state.TimeoutReported = false;
                state.ServerState = ack.state;
                state.ServerReason = ack.reason;
                state.LastAccepted = ack.accepted;
            }
            else
            {
                if (ack.sequence <= _lastEventAckSequence) return false;
                _lastEventAckSequence = ack.sequence;
            }
            _sent.Remove(ack.sequence);
            LastAckKind = sent.Kind;
            LastAckChannel = sent.Channel;
            LastRoundTripSeconds = now - sent.SentAt;

            if (ack.state == "fault" || ack.reason == "fault") Faulted = true;
            if (ack.emergency_stop || ack.state == "emergency_stop") Emergency = true;
            if (sent.Kind == "emergency_stop" && ack.accepted && ack.emergency_stop && ack.state == "emergency_stop")
                EmergencyStopPending = false;
            if (sent.Kind == "clear_emergency" && ClearEmergencyPending &&
                ack.sequence >= _clearAfterSequence && ack.sequence > _lastStopIntentSequence &&
                ack.accepted && !ack.emergency_stop && ack.state == "awaiting_neutral")
            {
                Emergency = false;
                ClearEmergencyPending = false;
            }

            if (Emergency || Faulted || ack.reason == "not_owner" || ack.reason == "unsupported_protocol" || state == null)
            {
                BlockAll();
            }
            else if (!ack.accepted || ack.state == "timeout" || ack.state == "awaiting_neutral")
            {
                Block(sent.Channel.Value);
            }
            else if (sent.IsNeutral && ack.state == "idle" && ack.sequence > state.NeutralAfter &&
                (sent.Channel != ArmPiChannel.Arm || sent.ArmMode == ArmMode))
            {
                state.NeutralConfirmed = true;
            }
            if (state == Arm && ack.accepted && !sent.IsNeutral && ack.state == "active" &&
                !Emergency && !Faulted && ack.sequence > state.NeutralAfter && sent.ArmMode == ArmMode)
            {
                if (sent.ArmMode == ArmPiArmMode.Cartesian) LastAcceptedArmTarget = sent.ArmTarget;
                else LastAcceptedJointTarget = sent.JointTarget;
            }
            return true;
        }

        private bool CanSendActive(ArmPiChannelState state) => state.Armed && state.Connected &&
            state.NeutralConfirmed && state.InputValid && state.Grabbed && !Emergency && !Faulted && !Retired;

        private long NextSequence()
        {
            if (LastSequence >= MaxSequence) throw new InvalidOperationException("ArmPi v3 sequence exhausted; explicitly reconnect.");
            return LastSequence + 1;
        }

        private ArmPiV3Packet Register(double now, long sequence, ArmPiChannel? channel, string kind, bool neutral, string json)
        {
            var packet = new ArmPiV3Packet { Sequence = sequence, Channel = channel, Kind = kind,
                IsNeutral = neutral, Json = json, SentAt = now };
            LastSequence = sequence;
            _sent.Add(sequence, packet);
            _order.Enqueue(sequence);
            while (_order.Count > 256) _sent.Remove(_order.Dequeue());
            if (channel.HasValue)
            {
                ArmPiChannelState state = GetChannel(channel.Value);
                if (double.IsNaN(state.FirstSendTime)) state.FirstSendTime = now;
            }
            return packet;
        }

        private void EnsureLive(double now)
        {
            ValidateTime(now);
            if (Retired) throw new InvalidOperationException("A disconnected UUID cannot be reused; explicitly reconnect.");
        }

        private static bool Expired(ArmPiChannelState state, double now, double timeout)
        {
            double since = state.Connected ? state.LastAckTime : state.FirstSendTime;
            return !state.TimeoutReported && !double.IsNaN(since) && now - since > timeout;
        }

        private static void MarkExpired(ArmPiChannelState state, bool expired)
        {
            if (!expired) return;
            state.Connected = false;
            state.TimeoutReported = true;
            state.ServerState = "timeout";
        }

        private static void ValidateTime(double now)
        {
            if (!Finite(now) || now < 0) throw new ArgumentOutOfRangeException(nameof(now));
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static double ClampAxis(double value) => Math.Max(-1, Math.Min(1, value));
        private static bool KnownState(string state) => state == "awaiting_neutral" || state == "idle" ||
            state == "active" || state == "timeout" || state == "emergency_stop" || state == "fault";
        private static bool KnownReason(string reason) => reason == "ok" || reason == "invalid_packet" ||
            reason == "unsupported_protocol" || reason == "out_of_order" || reason == "not_owner" ||
            reason == "emergency_stop" || reason == "neutral_required" || reason == "fault" ||
            reason == "workspace_limit" || reason == "ik_unreachable";
    }
}
