using System;

namespace PuppyPi
{
    public enum ArmPiIkRecoveryState
    {
        Idle, WaitingForReports, Ready, Active, ProbePending, Completed, Failed
    }

    // One explicit release/new-grab recovery attempt. The caller owns target
    // validation, source ownership, typed mode, connection epoch and all normal
    // safety gates. This class never sends a command or validates robot geometry.
    public sealed class ArmPiIkRecoveryGate
    {
        public const double ProbeTimeoutSeconds = 1.0;
        public ArmPiIkRecoveryState State { get; private set; }
        public bool Ready => State == ArmPiIkRecoveryState.Ready;
        public bool Active => State == ArmPiIkRecoveryState.Active || State == ArmPiIkRecoveryState.ProbePending;
        public bool ProbeFrozen => State == ArmPiIkRecoveryState.ProbePending;
        public bool Completed => State == ArmPiIkRecoveryState.Completed;
        public bool Failed => State == ArmPiIkRecoveryState.Failed;
        public string FailureReason { get; private set; } = "";

        private string _sessionId;
        private long _lastAckSequence, _neutralAckSequence, _probeSequenceFloor, _observedActiveAckSequence;
        private double _statusBarrier, _jointsBarrier, _lastStatusReceipt, _lastJointsReceipt;
        private double _probeStartedAt, _lastNow;
        private bool _neutralObserved, _probeAckObserved;

        public ArmPiIkRecoveryGate() => Reset();

        // Call at an actual release boundary, and whenever external eligibility,
        // typed mode or transport identity changes. Reset alone never grants Ready.
        public void Reset()
        {
            State = ArmPiIkRecoveryState.Idle;
            FailureReason = "";
            _sessionId = null;
            _lastAckSequence = _neutralAckSequence = _probeSequenceFloor = _observedActiveAckSequence = -1;
            _statusBarrier = _jointsBarrier = _lastStatusReceipt = _lastJointsReceipt = double.NegativeInfinity;
            _probeStartedAt = _lastNow = double.NaN;
            _neutralObserved = _probeAckObserved = false;
        }

        // eligible includes fresh same-epoch reports and a validated raw seed.
        // neutralConfirmed must describe the current mode's accepted idle neutral.
        // Receipt values are opaque monotonic cursors, never compared with now.
        public bool ObserveReleased(bool eligible, bool neutralConfirmed, string sessionId, long ackSequence,
            double statusReceipt, double jointsReceipt, bool ikBlocked, bool holdAndIdle)
        {
            if (State == ArmPiIkRecoveryState.Failed || State == ArmPiIkRecoveryState.Completed) return false;
            if (Active) { Fail("release_reset_required"); return false; }
            if (!eligible || !ikBlocked) { Reset(); return false; }
            if (string.IsNullOrEmpty(sessionId) || ackSequence < -1 || ackSequence > ArmPiV3Constants.MaxSequence ||
                !Receipt(statusReceipt) || !Receipt(jointsReceipt))
            { Fail("invalid_evidence"); return false; }
            if (_sessionId != null && !string.Equals(_sessionId, sessionId, StringComparison.Ordinal))
            { Fail("session_changed"); return false; }
            if (ackSequence < _lastAckSequence) { Fail("sequence_regressed"); return false; }
            if (statusReceipt < _lastStatusReceipt || jointsReceipt < _lastJointsReceipt)
            { Fail("receipt_regressed"); return false; }
            _sessionId = sessionId;
            _lastStatusReceipt = statusReceipt;
            _lastJointsReceipt = jointsReceipt;
            if (!neutralConfirmed)
            {
                _neutralObserved = false;
                _lastAckSequence = ackSequence;
                State = ArmPiIkRecoveryState.Idle;
                return false;
            }
            if (!_neutralObserved)
            {
                // An already-observed ACK cannot become a new neutral merely
                // because a boolean changed. The session may also present a new
                // confirmed neutral on the first released observation.
                if (ackSequence < 0 || ackSequence <= _lastAckSequence) return false;
                _neutralObserved = true;
                _neutralAckSequence = ackSequence;
                _statusBarrier = statusReceipt;
                _jointsBarrier = jointsReceipt;
                State = ArmPiIkRecoveryState.WaitingForReports;
            }
            _lastAckSequence = ackSequence;
            // Later neutral heartbeat ACKs must not continually move these
            // barriers forward and starve slower status/joint publications.
            bool ready = holdAndIdle && statusReceipt > _statusBarrier && jointsReceipt > _jointsBarrier;
            State = ready ? ArmPiIkRecoveryState.Ready : ArmPiIkRecoveryState.WaitingForReports;
            return ready;
        }

        // Only a new physical grab may consume the prepared released state.
        public bool Begin()
        {
            if (!Ready) return false;
            State = ArmPiIkRecoveryState.Active;
            return true;
        }

        // Call immediately before sending the first bounded, newly changed valid
        // target. The caller freezes that complete target until confirmation.
        // Repeated calls cannot replace the probe or extend its deadline.
        public bool FreezeProbe(double now, long lastSessionSequence, double statusReceipt, double jointsReceipt)
        {
            if (State != ArmPiIkRecoveryState.Active) return false;
            if (!Time(now) || lastSessionSequence < _neutralAckSequence || lastSessionSequence < _lastAckSequence ||
                lastSessionSequence > ArmPiV3Constants.MaxSequence || !Receipt(statusReceipt) || !Receipt(jointsReceipt))
            { Fail("invalid_probe"); return false; }
            if (statusReceipt < _lastStatusReceipt || jointsReceipt < _lastJointsReceipt)
            { Fail("receipt_regressed"); return false; }
            _probeStartedAt = _lastNow = now;
            _probeSequenceFloor = lastSessionSequence;
            _lastStatusReceipt = statusReceipt;
            _lastJointsReceipt = jointsReceipt;
            _probeAckObserved = false;
            State = ArmPiIkRecoveryState.ProbePending;
            return true;
        }

        // ackMatchesProbe means an accepted active ACK correlated to this exact
        // frozen target, channel and mode, never just a latest/global ACK.
        public ArmPiIkRecoveryState Tick(double now, bool ikBlocked, long activeAckSequence, bool ackMatchesProbe,
            double statusReceipt, double jointsReceipt)
        {
            if (Completed)
            {
                if (ikBlocked) Fail("ik_reblocked");
                return State;
            }
            if (State != ArmPiIkRecoveryState.ProbePending) return State;
            if (!Time(now) || now < _lastNow) { Fail("invalid_time"); return State; }
            _lastNow = now;
            if (now - _probeStartedAt >= ProbeTimeoutSeconds) { Fail("probe_timeout"); return State; }
            if (!Receipt(statusReceipt) || !Receipt(jointsReceipt) || activeAckSequence < -1 ||
                activeAckSequence > ArmPiV3Constants.MaxSequence)
            { Fail("invalid_evidence"); return State; }
            if (statusReceipt < _lastStatusReceipt || jointsReceipt < _lastJointsReceipt)
            { Fail("receipt_regressed"); return State; }
            _lastStatusReceipt = statusReceipt;
            _lastJointsReceipt = jointsReceipt;
            if (activeAckSequence < _observedActiveAckSequence) { Fail("sequence_regressed"); return State; }
            _observedActiveAckSequence = activeAckSequence;
            if (!_probeAckObserved)
            {
                if (!ackMatchesProbe || activeAckSequence <= _probeSequenceFloor) return State;
                _probeAckObserved = true;
                _statusBarrier = statusReceipt;
                _jointsBarrier = jointsReceipt;
                // Even a false report already present when ACK is first observed
                // cannot establish that the control node processed this probe.
                return State;
            }
            if (!ikBlocked && statusReceipt > _statusBarrier && jointsReceipt > _jointsBarrier)
                State = ArmPiIkRecoveryState.Completed;
            return State;
        }

        private void Fail(string reason)
        {
            State = ArmPiIkRecoveryState.Failed;
            FailureReason = reason;
        }

        private static bool Receipt(double value) => Time(value);
        private static bool Time(double value) => !double.IsNaN(value) && !double.IsInfinity(value) && value >= 0;
    }
}
