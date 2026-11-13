using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiIkRecoveryGateTests
    {
        private const string Session = "release-session";

        private static bool Observe(ArmPiIkRecoveryGate gate, long ack = 5, double status = 100, double joints = 200,
            bool eligible = true, bool neutral = true, bool blocked = true, bool hold = true, string session = Session) =>
            gate.ObserveReleased(eligible, neutral, session, ack, status, joints, blocked, hold);

        private static ArmPiIkRecoveryGate ReadyGate()
        {
            var gate = new ArmPiIkRecoveryGate();
            Assert.That(Observe(gate, ack: 4, neutral: false), Is.False);
            Assert.That(Observe(gate, ack: 5, status: 101, joints: 201), Is.False);
            Assert.That(Observe(gate, ack: 6, status: 102, joints: 202), Is.True);
            return gate;
        }

        private static ArmPiIkRecoveryGate ProbeGate()
        {
            var gate = ReadyGate();
            Assert.That(gate.Begin(), Is.True);
            Assert.That(gate.FreezeProbe(10, 20, 102, 202), Is.True);
            return gate;
        }

        private static void Complete(ArmPiIkRecoveryGate gate)
        {
            Assert.That(gate.Tick(10.1, true, 21, true, 103, 203), Is.EqualTo(ArmPiIkRecoveryState.ProbePending));
            Assert.That(gate.Tick(10.2, false, 22, true, 104, 204), Is.EqualTo(ArmPiIkRecoveryState.Completed));
        }

        [Test]
        public void NeutralAckNeedsBothLaterReportsAndHeartbeatAcksDoNotStarvePreparation()
        {
            var gate = new ArmPiIkRecoveryGate();
            Assert.That(Observe(gate), Is.False);
            Assert.That(gate.State, Is.EqualTo(ArmPiIkRecoveryState.WaitingForReports));
            Assert.That(Observe(gate, ack: 6, status: 101), Is.False, "New status alone is insufficient");
            Assert.That(Observe(gate, ack: 7, status: 101, joints: 201), Is.True,
                "New neutral heartbeat ACKs must not move the first ACK's receipt barriers");
            Assert.That(gate.Ready, Is.True);
            Assert.That(gate.Active || gate.Completed || gate.Failed, Is.False);
        }

        [Test]
        public void OldAckCannotBecomeANewNeutralByChangingOnlyTheConfirmedBoolean()
        {
            var gate = new ArmPiIkRecoveryGate();
            Assert.That(Observe(gate, neutral: false), Is.False);
            Assert.That(Observe(gate, status: 101, joints: 201), Is.False);
            Assert.That(gate.State, Is.EqualTo(ArmPiIkRecoveryState.Idle));
            Assert.That(Observe(gate, ack: 6, status: 102, joints: 202), Is.False);
            Assert.That(Observe(gate, ack: 6, status: 103, joints: 203), Is.True);
        }

        [TestCase("eligibility")]
        [TestCase("neutral")]
        [TestCase("blocked")]
        [TestCase("hold")]
        public void AllPreparationConditionsMustStillHoldAtTheNewGrab(string missing)
        {
            var gate = ReadyGate();
            Assert.That(Observe(gate, ack: 6, status: 103, joints: 203,
                eligible: missing != "eligibility", neutral: missing != "neutral",
                blocked: missing != "blocked", hold: missing != "hold"), Is.False);
            Assert.That(gate.Ready, Is.False);
            Assert.That(gate.Begin(), Is.False);
        }

        [Test]
        public void LostEligibilityDiscardsThePreparedReceiptBarriers()
        {
            var gate = ReadyGate();
            Assert.That(Observe(gate, ack: 6, status: double.NegativeInfinity, eligible: false), Is.False);
            Assert.That(gate.State, Is.EqualTo(ArmPiIkRecoveryState.Idle));
            Assert.That(Observe(gate, ack: 7, status: 104, joints: 204), Is.False,
                "Returning freshness must establish a new receipt barrier");
            Assert.That(Observe(gate, ack: 7, status: 105, joints: 205), Is.True);
        }

        [Test]
        public void SessionChangeCannotReuseAReleasedPreparation()
        {
            var gate = ReadyGate();
            Assert.That(Observe(gate, ack: 7, status: 103, joints: 203, session: "new-session"), Is.False);
            Assert.That(gate.FailureReason, Is.EqualTo("session_changed"));
            Assert.That(gate.Failed, Is.True);
            Assert.That(gate.Begin(), Is.False);
            gate.Reset();
            Assert.That(Observe(gate, session: "new-session"), Is.False);
            Assert.That(Observe(gate, status: 101, joints: 201, session: "new-session"), Is.True);
        }

        [TestCase("sequence")]
        [TestCase("status")]
        [TestCase("joints")]
        public void PreparationRejectsRegressedEvidence(string regressed)
        {
            var gate = ReadyGate();
            Assert.That(Observe(gate, ack: regressed == "sequence" ? 5 : 6,
                status: regressed == "status" ? 101 : 103,
                joints: regressed == "joints" ? 201 : 203), Is.False);
            Assert.That(gate.Failed, Is.True);
        }

        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        [TestCase(-1.0)]
        public void PreparationCannotUseAnInvalidFreshReceipt(double receipt)
        {
            var gate = new ArmPiIkRecoveryGate();
            Assert.That(Observe(gate, status: receipt), Is.False);
            Assert.That(gate.Failed, Is.True);
            Assert.That(gate.FailureReason, Is.EqualTo("invalid_evidence"));
        }

        [Test]
        public void NewGrabConsumesReadyButStationarySeedDoesNotStartAnAutomaticProbe()
        {
            var gate = ReadyGate();
            Assert.That(gate.Begin(), Is.True);
            Assert.That(gate.Begin(), Is.False);
            Assert.That(gate.Active, Is.True);
            Assert.That(gate.ProbeFrozen, Is.False);
            Assert.That(gate.Tick(100000, true, 6, false, 102, 202), Is.EqualTo(ArmPiIkRecoveryState.Active),
                "An unchanged Cartesian seed may leave the old flag set; only a changed user target starts the timeout");
            Assert.That(gate.FreezeProbe(100000, 20, 102, 202), Is.True);
        }

        [Test]
        public void AcceptedActiveAckNeedsBothReportsStrictlyAfterItsOwnObservationBarrier()
        {
            var gate = ProbeGate();
            Assert.That(gate.Tick(10.1, false, 21, true, 103, 203), Is.EqualTo(ArmPiIkRecoveryState.ProbePending),
                "A false report already visible with the first ACK cannot confirm control-node processing");
            Assert.That(gate.Tick(10.2, false, 22, true, 104, 203), Is.EqualTo(ArmPiIkRecoveryState.ProbePending));
            Assert.That(gate.Tick(10.3, false, 23, true, 104, 204), Is.EqualTo(ArmPiIkRecoveryState.Completed),
                "Later matching heartbeat ACKs must not move the first active ACK's barrier");
            Assert.That(gate.Completed, Is.True);
            Assert.That(gate.Active || gate.ProbeFrozen, Is.False);
        }

        [TestCase(false, 21)]
        [TestCase(true, 20)]
        [TestCase(true, 5)]
        public void FalseStatusAndUnmatchedOrPreProbeAckCannotConfirmRecovery(bool matches, long ack)
        {
            var gate = ProbeGate();
            Assert.That(gate.Tick(10.1, false, ack, matches, 103, 203), Is.EqualTo(ArmPiIkRecoveryState.ProbePending));
            Assert.That(gate.Tick(10.2, false, ack, matches, 104, 204), Is.EqualTo(ArmPiIkRecoveryState.ProbePending));
            Assert.That(gate.Tick(11, false, ack, matches, 105, 205), Is.EqualTo(ArmPiIkRecoveryState.Failed));
            Assert.That(gate.FailureReason, Is.EqualTo("probe_timeout"));
        }

        [Test]
        public void ReceiptProgressBeforeMatchingAckCannotBeReusedAsPostAckEvidence()
        {
            var gate = ProbeGate();
            gate.Tick(10.1, false, 21, false, 110, 210);
            gate.Tick(10.2, false, 22, true, 110, 210);
            Assert.That(gate.Tick(10.3, false, 22, true, 110, 210), Is.EqualTo(ArmPiIkRecoveryState.ProbePending));
            Assert.That(gate.Tick(10.4, false, 23, true, 111, 211), Is.EqualTo(ArmPiIkRecoveryState.Completed));
        }

        [Test]
        public void PersistentTrueCannotBecomeAnUnlimitedExemptionOrRefreshItsDeadline()
        {
            var gate = ProbeGate();
            gate.Tick(10.1, true, 21, true, 103, 203);
            Assert.That(gate.FreezeProbe(10.9, 25, 104, 204), Is.False, "The caller must keep the first complete target frozen");
            Assert.That(gate.Tick(10.999, true, 26, true, 105, 205), Is.EqualTo(ArmPiIkRecoveryState.ProbePending));
            Assert.That(gate.Tick(11, true, 27, true, 106, 206), Is.EqualTo(ArmPiIkRecoveryState.Failed));
            Assert.That(gate.Begin(), Is.False);
            Assert.That(gate.FreezeProbe(12, 30, 107, 207), Is.False);
            Assert.That(Observe(gate, ack: 31, status: 108, joints: 208), Is.False);
            Assert.That(gate.Tick(12, false, 32, true, 109, 209), Is.EqualTo(ArmPiIkRecoveryState.Failed));
            gate.Reset();
            Assert.That(gate.State, Is.EqualTo(ArmPiIkRecoveryState.Idle));
            Assert.That(gate.FailureReason, Is.Empty);
            Assert.That(Observe(gate, ack: 33, status: 110, joints: 210), Is.False);
            Assert.That(Observe(gate, ack: 33, status: 111, joints: 211), Is.True);
        }

        [Test]
        public void ANewBlockedReportAfterCompletionIsANewFailure()
        {
            var gate = ProbeGate(); Complete(gate);
            Assert.That(gate.Tick(10.3, true, 23, true, 105, 205), Is.EqualTo(ArmPiIkRecoveryState.Failed));
            Assert.That(gate.FailureReason, Is.EqualTo("ik_reblocked"));
            Assert.That(gate.Begin(), Is.False);
        }

        [Test]
        public void ResetDiscardsProbeAckSuccessAndRequiresANewReleasePreparation()
        {
            var gate = ProbeGate();
            gate.Tick(10.1, true, 21, true, 103, 203);
            gate.Reset();
            Assert.That(gate.Tick(10.2, false, 21, true, 104, 204), Is.EqualTo(ArmPiIkRecoveryState.Idle));
            Assert.That(gate.Begin(), Is.False);
            Assert.That(Observe(gate, ack: 22, status: 104, joints: 204), Is.False);
            Assert.That(Observe(gate, ack: 22, status: 105, joints: 205), Is.True);
            Assert.That(gate.Begin(), Is.True);
            Assert.That(gate.FreezeProbe(20, 30, 105, 205), Is.True);
            Assert.That(gate.Tick(20.1, false, 21, true, 106, 206), Is.EqualTo(ArmPiIkRecoveryState.ProbePending),
                "The previous attempt's ACK is below this probe's sequence floor");
        }

        [Test]
        public void ReceiptClocksAreOpaqueAndNeverComparedWithTheProbeClockOrEachOther()
        {
            var gate = new ArmPiIkRecoveryGate();
            Observe(gate, status: 1000000000, joints: 2000000000);
            Assert.That(Observe(gate, status: 1000000001, joints: 2000000001), Is.True);
            gate.Begin(); gate.FreezeProbe(.1, 20, 1000000001, 2000000001);
            gate.Tick(.2, true, 21, true, 1000000002, 2000000002);
            Assert.That(gate.Tick(.3, false, 22, true, 1000000003, 2000000003), Is.EqualTo(ArmPiIkRecoveryState.Completed));
        }

        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        [TestCase(-1.0)]
        [TestCase(9.9)]
        public void InvalidOrRegressedProbeTimeFailsClosed(double now)
        {
            var gate = ProbeGate();
            Assert.That(gate.Tick(now, false, 21, true, 103, 203), Is.EqualTo(ArmPiIkRecoveryState.Failed));
            Assert.That(gate.FailureReason, Is.EqualTo("invalid_time"));
        }

        [TestCase("status")]
        [TestCase("joints")]
        [TestCase("sequence")]
        public void ProbeCannotCompleteWithRegressedEvidence(string regressed)
        {
            var gate = ProbeGate(); gate.Tick(10.1, true, 21, true, 103, 203);
            Assert.That(gate.Tick(10.2, false, regressed == "sequence" ? 20 : 22, true,
                regressed == "status" ? 102 : 104, regressed == "joints" ? 202 : 204), Is.EqualTo(ArmPiIkRecoveryState.Failed));
        }

        [Test]
        public void ProbeSequenceFloorCannotPrecedeALaterObservedNeutralAck()
        {
            var gate = ReadyGate();
            Assert.That(Observe(gate, ack: 15, status: 103, joints: 203), Is.True);
            gate.Begin();
            Assert.That(gate.FreezeProbe(10, 14, 103, 203), Is.False);
            Assert.That(gate.Failed, Is.True);
        }

        [Test]
        public void AnActualReleaseAfterBeginMustResetBeforePreparingAnotherAttempt()
        {
            var gate = ReadyGate(); gate.Begin();
            Assert.That(Observe(gate, ack: 7, status: 103, joints: 203), Is.False);
            Assert.That(gate.Failed, Is.True);
            Assert.That(gate.FailureReason, Is.EqualTo("release_reset_required"));
        }
    }
}
