using System;
using System.Net;
using System.Net.Sockets;
using System.Text;

namespace PuppyPi
{
    // Explicit connection only. No discovery broadcasts or connection to a default robot.
    public sealed class ArmPiV3Transport : IDisposable
    {
        public const double SendPeriodSeconds = 0.05;
        public double AckTimeoutSeconds { get; set; } = 0.30;
        public double MaximumAckAgeSeconds { get; set; } = 0.20;
        public double InputTimeoutSeconds { get; set; } = 0.30;
        public ArmPiV3Session Session { get; private set; } = new ArmPiV3Session();
        public string Status { get; private set; } = "disconnected";
        public string RemoteEndpoint => _remote?.ToString() ?? "";
        public bool Enabled { get; private set; }
        public bool HasSocket => _socket != null;
        public int LocalPort => _socket == null ? 0 : ((IPEndPoint)_socket.Client.LocalEndPoint).Port;
        public event Action<ArmPiV3Packet> PacketSent;
        public event Action<ArmPiV3Ack> AckReceived;
        private UdpClient _socket;
        private IPEndPoint _remote;
        private double _nextBase, _nextArm, _nextEvent, _retryOpen, _now;
        private double _lastBaseInputTime = double.NegativeInfinity, _lastArmInputTime = double.NegativeInfinity;
        private bool _baseActive, _armActive, _suspended;
        private double _forward, _strafe, _turn;
        private ArmPiCartesianTarget _armTarget = ArmPiCartesianTarget.NeutralPlaceholder;
        private ArmPiJointTarget _jointTarget;

        public bool ConnectTo(string addressText, int port, double now, out string error)
        {
            error = null;
            if (!TryEndpoint(addressText, port, out IPEndPoint endpoint))
            {
                error = "Enter a unicast IPv4 address and port 1–65535.";
                return false;
            }
            bool emergency = Session.Emergency || Session.EmergencyStopPending;
            Disconnect(now);
            Session = new ArmPiV3Session(emergency);
            _remote = endpoint;
            Enabled = true;
            _suspended = false;
            _baseActive = _armActive = false;
            _retryOpen = now;
            _nextBase = _nextArm = _nextEvent = now;
            _now = now;
            Status = "waiting for channel neutral ACKs";
            return true;
        }

        public void SetBaseInput(bool grabbed, bool valid, double forward, double strafe, double turn, double now)
        {
            CheckTimeout(now);
            bool wasActive = Session.Base.Armed;
            Session.ObserveInput(ArmPiChannel.Base, grabbed, valid && !_suspended);
            _baseActive = grabbed && valid && !_suspended;
            _lastBaseInputTime = now;
            _forward = forward; _strafe = strafe; _turn = turn;
            if (wasActive && !Session.Base.Armed) RequestNeutral(ArmPiChannel.Base, now);
        }

        public void SetArmInput(bool grabbed, bool valid, ArmPiCartesianTarget target, double now)
        {
            if (Session.ArmMode != ArmPiArmMode.Cartesian) return;
            CheckTimeout(now);
            bool wasActive = Session.Arm.Armed;
            Session.ObserveInput(ArmPiChannel.Arm, grabbed, valid && !_suspended);
            _armActive = grabbed && valid && !_suspended;
            _lastArmInputTime = now;
            _armTarget = target;
            if (wasActive && !Session.Arm.Armed) RequestNeutral(ArmPiChannel.Arm, now);
        }

        public void SetJointInput(bool grabbed, bool valid, ArmPiJointTarget target, double now)
        {
            if (Session.ArmMode != ArmPiArmMode.Joint) return;
            CheckTimeout(now);
            bool wasActive = Session.Arm.Armed;
            Session.ObserveInput(ArmPiChannel.Arm, grabbed, valid && !_suspended);
            _armActive = grabbed && valid && !_suspended;
            _lastArmInputTime = now;
            _jointTarget = target;
            if (wasActive && !Session.Arm.Armed) RequestNeutral(ArmPiChannel.Arm, now);
        }

        public void SelectArmMode(ArmPiArmMode mode, double now)
        {
            if (Session.Arm.Grabbed) throw new InvalidOperationException("Release arm input before switching mode.");
            RequestNeutral(ArmPiChannel.Arm, now);
            Session.SelectArmMode(mode);
            _armActive = false;
            RequestNeutral(ArmPiChannel.Arm, now);
        }

        public void Tick(double now)
        {
            _now = now;
            if (!Enabled || _suspended || Session.Retired) return;
            ExpireInputs(now);
            CheckTimeout(now);
            if (_socket == null && now >= _retryOpen) Open(now);
            if (_socket == null) return;
            Receive(now);
            if (_socket == null) return;
            if (now >= _nextEvent && (Session.EmergencyStopPending || Session.ClearEmergencyPending))
            {
                _nextEvent = NextDue(_nextEvent, now);
                SendEvent(Session.EmergencyStopPending ? "emergency_stop" : "clear_emergency", now);
            }
            if (now >= _nextBase)
            {
                _nextBase = NextDue(_nextBase, now);
                SendChannel(ArmPiChannel.Base, now);
            }
            if (now >= _nextArm)
            {
                _nextArm = NextDue(_nextArm, now);
                SendChannel(ArmPiChannel.Arm, now);
            }
        }

        public void RequestNeutral(ArmPiChannel channel, double now)
        {
            Session.Block(channel);
            if (channel == ArmPiChannel.Base) _baseActive = false;
            else _armActive = false;
            if (_socket != null && !Session.Retired) SendChannel(channel, now);
        }

        public void RequestNeutralAll(double now)
        {
            RequestNeutral(ArmPiChannel.Base, now);
            RequestNeutral(ArmPiChannel.Arm, now);
        }

        public void EmergencyStop(double now)
        {
            Session.LatchEmergency();
            _baseActive = _armActive = false;
            _nextEvent = now + SendPeriodSeconds;
            if (_socket != null && !Session.Retired) SendEvent("emergency_stop", now);
        }

        public bool ClearEmergency(double now)
        {
            if (!Enabled || Session.Retired || Session.Base.Grabbed || Session.Arm.Grabbed ||
                Session.EmergencyStopPending) return false;
            // Register the intent even during a temporary socket failure.
            ArmPiV3Packet packet = Session.Event(now, "clear_emergency");
            Send(packet, now);
            _nextEvent = now + SendPeriodSeconds;
            return true;
        }

        public void Suspend(double now)
        {
            RequestNeutralAll(now);
            _suspended = true;
            CloseSocket();
            _retryOpen = now + 1.1;
            Session.TransportLost();
        }

        public void Resume(double now)
        {
            _suspended = false;
            _retryOpen = Math.Max(_retryOpen, now);
        }

        public void Disconnect(double now)
        {
            if (!Session.Retired)
            {
                RequestNeutralAll(now);
                Send(Session.Event(now, "disconnect"), now);
            }
            Enabled = false;
            CloseSocket();
            Session.TransportLost();
            Status = "disconnected";
        }

        public void Dispose() => Disconnect(_now);

        private void Open(double now)
        {
            _retryOpen = now + 1.1;
            if (_remote == null) return;
            try
            {
                _socket = new UdpClient(new IPEndPoint(IPAddress.Any, 0));
                _socket.Client.Blocking = false;
                _socket.Connect(_remote);
                Session.TransportLost();
                _nextBase = _nextArm = _nextEvent = now;
                Status = "waiting for channel neutral ACKs";
            }
            catch (SocketException ex) { Fail(ex.Message, now); }
        }

        private void Receive(double now)
        {
            try
            {
                for (int count = 0; count < 64 && _socket != null && _socket.Available > 0; count++)
                {
                    var source = new IPEndPoint(IPAddress.Any, 0);
                    byte[] bytes = _socket.Receive(ref source);
                    if (!source.Equals(_remote) || !ArmPiV3Ack.TryParse(bytes, bytes.Length, out ArmPiV3Ack ack) ||
                        !Session.AcceptAck(ack, now, MaximumAckAgeSeconds)) continue;
                    Status = ack.accepted ? "ACK accepted (not measured arrival)" : "ACK rejected: " + ack.reason;
                    AckReceived?.Invoke(ack);
                }
            }
            catch (SocketException ex)
            {
                if (ex.SocketErrorCode != SocketError.WouldBlock) Fail(ex.Message, now);
            }
            catch (ObjectDisposedException) { Fail("socket closed", now); }
        }

        private void SendChannel(ArmPiChannel channel, double now)
        {
            if (_socket == null || Session.Retired) return;
            try
            {
                ArmPiV3Packet packet = channel == ArmPiChannel.Base
                    ? Session.BaseCommand(now, _baseActive, _forward, _strafe, _turn)
                    : ArmPacket(now, _armActive);
                Send(packet, now);
            }
            catch (ArgumentException)
            {
                // An invalid target must not leave an older active target alive indefinitely.
                Session.Block(channel);
                if (channel == ArmPiChannel.Base) _baseActive = false;
                else _armActive = false;
                ArmPiV3Packet neutral = channel == ArmPiChannel.Base
                    ? Session.BaseCommand(now, false, 0, 0, 0)
                    : ArmPacket(now, false);
                Send(neutral, now);
                Status = "invalid input; channel neutral requested";
            }
        }

        private ArmPiV3Packet ArmPacket(double now, bool active) => Session.ArmMode == ArmPiArmMode.Joint
            ? Session.JointCommand(now, active, _jointTarget) : Session.ArmCommand(now, active, _armTarget);

        private void SendEvent(string kind, double now)
        {
            if (_socket != null && !Session.Retired) Send(Session.Event(now, kind), now);
        }

        private void Send(ArmPiV3Packet packet, double now)
        {
            if (_socket == null)
            {
                Session.ForgetUnsent(packet.Sequence);
                return;
            }
            try
            {
                byte[] bytes = Encoding.UTF8.GetBytes(packet.Json);
                _socket.Send(bytes, bytes.Length);
                PacketSent?.Invoke(packet);
            }
            catch (SocketException ex)
            {
                Session.ForgetUnsent(packet.Sequence);
                Fail(ex.Message, now);
            }
            catch (ObjectDisposedException)
            {
                Session.ForgetUnsent(packet.Sequence);
                Fail("socket closed", now);
            }
        }

        private void CheckTimeout(double now)
        {
            _now = now;
            if (!Enabled || _suspended || Session.Retired) return;
            if (Session.CheckTimeout(now, AckTimeoutSeconds))
            {
                Status = "channel ACK timeout; release and grab again after neutral ACK";
                RequestNeutralAll(now);
            }
        }

        private void ExpireInputs(double now)
        {
            double timeout = InputTimeoutSeconds;
            bool validTimeout = !double.IsNaN(timeout) && !double.IsInfinity(timeout) && timeout > 0;
            if (_baseActive && (!validTimeout || now - _lastBaseInputTime > timeout))
                RequestNeutral(ArmPiChannel.Base, now);
            if (_armActive && (!validTimeout || now - _lastArmInputTime > timeout))
                RequestNeutral(ArmPiChannel.Arm, now);
        }

        private void Fail(string message, double now)
        {
            CloseSocket();
            Session.TransportLost();
            _baseActive = _armActive = false;
            _retryOpen = now + 1.1; // Allow the old source-port owner's lease to expire.
            Status = "transport recovery: " + message;
        }

        private void CloseSocket()
        {
            _socket?.Close();
            _socket = null;
        }

        private static double NextDue(double previous, double now)
        {
            double next = previous + SendPeriodSeconds;
            return next > now ? next : now + SendPeriodSeconds;
        }

        public static bool TryEndpoint(string addressText, int port, out IPEndPoint endpoint)
        {
            endpoint = null;
            if (port < 1 || port > 65535 || !IPAddress.TryParse(addressText, out IPAddress address) ||
                address.AddressFamily != AddressFamily.InterNetwork) return false;
            byte[] bytes = address.GetAddressBytes();
            if (bytes[0] == 0 || bytes[0] >= 224 || address.Equals(IPAddress.Broadcast)) return false;
            endpoint = new IPEndPoint(address, port);
            return true;
        }
    }
}
