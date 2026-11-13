using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public class ArmPiV3SessionTests
    {
        private static readonly ArmPiCartesianTarget Target =
            new ArmPiCartesianTarget(0.11, 0.01, 0.08, -1.0, 0.5);

        private static ArmPiV3Packet Command(ArmPiV3Session session, ArmPiChannel channel,
            double now, bool active) => channel == ArmPiChannel.Base
                ? session.BaseCommand(now, active, 0.4, 0.2, -0.3)
                : session.ArmCommand(now, active, Target);

        private static ArmPiV3Ack Ack(ArmPiV3Session session, ArmPiV3Packet packet,
            string state = "idle", bool accepted = true, string reason = "ok", bool emergency = false) =>
            new ArmPiV3Ack { protocol = 3, type = "ack", client_id = session.ClientId,
                sequence = packet.Sequence, state = state, accepted = accepted, reason = reason,
                emergency_stop = emergency };

        private static void Ready(ArmPiV3Session session, ArmPiChannel channel, double now)
        {
            session.ObserveInput(channel, false, false);
            ArmPiV3Packet neutral = Command(session, channel, now, false);
            Assert.That(session.AcceptAck(Ack(session, neutral), now + 0.01, 0.3), Is.True);
            Assert.That(session.GetChannel(channel).NeutralConfirmed, Is.True);
        }

        private static void ReadyBoth(ArmPiV3Session session)
        {
            Ready(session, ArmPiChannel.Base, 0);
            Ready(session, ArmPiChannel.Arm, 0.02);
        }

        private static void GrabBoth(ArmPiV3Session session)
        {
            session.ObserveInput(ArmPiChannel.Base, true, true);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Base.Armed, Is.True);
            Assert.That(session.Arm.Armed, Is.True);
        }

        [Test]
        public void NeutralAckConfirmsOnlyTheChannelOfItsSentPacket()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet baseNeutral = Command(session, ArmPiChannel.Base, 0, false);
            ArmPiV3Packet armNeutral = Command(session, ArmPiChannel.Arm, 0.01, false);
            Assert.That(session.AcceptAck(Ack(session, baseNeutral), 0.02, 0.3), Is.True);
            Assert.That(session.Base.NeutralConfirmed, Is.True);
            Assert.That(session.Arm.NeutralConfirmed, Is.False);
            Assert.That(session.Arm.Connected, Is.False);
            session.ObserveInput(ArmPiChannel.Base, true, true);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Base.Armed, Is.True);
            Assert.That(session.Arm.Armed, Is.False);
            Assert.That(session.AcceptAck(Ack(session, armNeutral), 0.03, 0.3), Is.True);
            Assert.That(session.Arm.NeutralConfirmed, Is.True);
            Assert.That(session.Arm.Armed, Is.False, "An ACK must not arm an already-held input.");
        }

        [TestCase(ArmPiChannel.Base)]
        [TestCase(ArmPiChannel.Arm)]
        public void GrabBeforeNeutralAckRequiresReleaseAndNewGrab(ArmPiChannel channel)
        {
            var session = new ArmPiV3Session();
            session.ObserveInput(channel, true, true);
            ArmPiV3Packet neutral = Command(session, channel, 0, true);
            Assert.That(neutral.IsNeutral, Is.True);
            Assert.That(session.AcceptAck(Ack(session, neutral), 0.01, 0.3), Is.True);
            session.ObserveInput(channel, true, true);
            Assert.That(Command(session, channel, 0.02, true).IsNeutral, Is.True);
            session.ObserveInput(channel, false, false);
            Ready(session, channel, 0.03);
            session.ObserveInput(channel, true, true);
            Assert.That(Command(session, channel, 0.05, true).IsNeutral, Is.False);
        }

        [Test]
        public void SharedSequenceRoutesReorderedAcksToTheirOriginalChannels()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet first = Command(session, ArmPiChannel.Base, 0, false);
            ArmPiV3Packet second = Command(session, ArmPiChannel.Arm, 0.01, false);
            Assert.That(second.Sequence, Is.EqualTo(first.Sequence + 1));
            Assert.That(session.AcceptAck(Ack(session, second), 0.02, 0.3), Is.True);
            Assert.That(session.LastAckChannel, Is.EqualTo(ArmPiChannel.Arm));
            Assert.That(session.AcceptAck(Ack(session, first), 0.03, 0.3), Is.True);
            Assert.That(session.LastAckChannel, Is.EqualTo(ArmPiChannel.Base));
            Assert.That(session.Base.LastAckSequence, Is.EqualTo(first.Sequence));
            Assert.That(session.Arm.LastAckSequence, Is.EqualTo(second.Sequence));
            Assert.That(session.Base.NeutralConfirmed && session.Arm.NeutralConfirmed, Is.True);
        }

        [TestCase(ArmPiChannel.Base)]
        [TestCase(ArmPiChannel.Arm)]
        public void OldNeutralCannotReplaceNewerActiveAckInSameChannel(ArmPiChannel channel)
        {
            var session = new ArmPiV3Session();
            Ready(session, channel, 0);
            session.ObserveInput(channel, true, true);
            ArmPiV3Packet oldNeutral = Command(session, channel, 0.02, false);
            ArmPiV3Packet active = Command(session, channel, 0.03, true);
            Assert.That(session.AcceptAck(Ack(session, active, "active"), 0.04, 0.3), Is.True);
            Assert.That(session.AcceptAck(Ack(session, oldNeutral), 0.05, 0.3), Is.False);
            Assert.That(session.GetChannel(channel).ServerState, Is.EqualTo("active"));
            Assert.That(session.GetChannel(channel).LastAckTime, Is.EqualTo(0.04));
        }

        [Test]
        public void DuplicateAndOutOfOrderAcksDoNotRefreshLiveness()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet first = Command(session, ArmPiChannel.Base, 0, false);
            ArmPiV3Packet second = Command(session, ArmPiChannel.Base, 0.01, false);
            Assert.That(session.AcceptAck(Ack(session, second), 0.02, 0.3), Is.True);
            Assert.That(session.AcceptAck(Ack(session, first), 0.03, 0.3), Is.False);
            Assert.That(session.AcceptAck(Ack(session, second), 0.04, 0.3), Is.False);
            Assert.That(session.Base.LastAckTime, Is.EqualTo(0.02));
        }

        [Test]
        public void UnknownForeignStaleAndInvalidAcksCannotConnect()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet sent = Command(session, ArmPiChannel.Base, 0.1, false);
            var foreign = Ack(session, sent);
            foreign.client_id = Guid.NewGuid().ToString("D");
            Assert.That(session.AcceptAck(foreign, 0.11, 0.3), Is.False);
            var unknown = Ack(session, sent);
            unknown.sequence += 100;
            Assert.That(session.AcceptAck(unknown, 0.12, 0.3), Is.False);
            var wrongProtocol = Ack(session, sent);
            wrongProtocol.protocol = 2;
            Assert.That(session.AcceptAck(wrongProtocol, 0.13, 0.3), Is.False);
            var contradictory = Ack(session, sent);
            contradictory.reason = "not_owner";
            Assert.That(session.AcceptAck(contradictory, 0.14, 0.3), Is.False);
            var unknownState = Ack(session, sent, "finished");
            Assert.That(session.AcceptAck(unknownState, 0.15, 0.3), Is.False);
            Assert.That(session.AcceptAck(Ack(session, sent), 0.09, 0.3), Is.False);
            Assert.That(session.AcceptAck(Ack(session, sent), 0.5, 0.3), Is.False);
            Assert.That(session.AcceptAck(null, 0.2, 0.3), Is.False);
            Assert.That(session.Base.Connected, Is.False);
            Assert.That(session.Base.NeutralConfirmed, Is.False);
            Assert.That(session.Base.LastAckSequence, Is.EqualTo(-1));
        }

        [Test]
        public void ForgottenUnsentAndEvictedPacketsCannotBeAcknowledged()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet unsent = Command(session, ArmPiChannel.Base, 0, false);
            session.ForgetUnsent(unsent.Sequence);
            Assert.That(session.AcceptAck(Ack(session, unsent), 0.01, 1), Is.False);
            ArmPiV3Packet oldest = Command(session, ArmPiChannel.Arm, 0.02, false);
            for (int i = 0; i < 257; i++) Command(session, ArmPiChannel.Base, 0.03 + i * 0.001, false);
            Assert.That(session.AcceptAck(Ack(session, oldest), 0.4, 1), Is.False);
            Assert.That(session.Arm.Connected, Is.False);
        }

        [TestCase(ArmPiChannel.Base)]
        [TestCase(ArmPiChannel.Arm)]
        public void OneChannelTimeoutDisarmsBothDespiteFreshOtherChannelAck(ArmPiChannel expired)
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            ArmPiChannel other = expired == ArmPiChannel.Base ? ArmPiChannel.Arm : ArmPiChannel.Base;
            ArmPiV3Packet delayedNeutral = Command(session, expired, 0.05, false);
            ArmPiV3Packet fresh = Command(session, other, 0.25, true);
            Assert.That(session.AcceptAck(Ack(session, fresh, "active"), 0.26, 0.3), Is.True);
            Assert.That(session.CheckTimeout(0.4, 0.3), Is.True);
            Assert.That(session.GetChannel(expired).Connected, Is.False);
            Assert.That(session.GetChannel(other).Connected, Is.True);
            Assert.That(session.Base.Armed || session.Arm.Armed, Is.False);
            Assert.That(session.Base.NeutralConfirmed || session.Arm.NeutralConfirmed, Is.False);
            Assert.That(session.AcceptAck(Ack(session, delayedNeutral), 0.41, 1), Is.True);
            Assert.That(session.GetChannel(expired).NeutralConfirmed, Is.False);
            Assert.That(Command(session, other, 0.42, true).IsNeutral, Is.True);
        }

        [Test]
        public void StartupTimeoutIsDetectedBeforeFirstAckAndRequiresFreshNeutral()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet initial = Command(session, ArmPiChannel.Base, 0, false);
            Command(session, ArmPiChannel.Arm, 0.01, false);
            Assert.That(session.CheckTimeout(0.32, 0.3), Is.True);
            Assert.That(session.Base.ServerState, Is.EqualTo("timeout"));
            Assert.That(session.Arm.ServerState, Is.EqualTo("timeout"));
            Assert.That(session.CheckTimeout(0.33, 0.3), Is.False, "Report the same outage once.");
            Assert.That(session.AcceptAck(Ack(session, initial), 0.34, 1), Is.True);
            Assert.That(session.Base.NeutralConfirmed, Is.False);
            Ready(session, ArmPiChannel.Base, 0.35);
            session.ObserveInput(ArmPiChannel.Base, true, true);
            Assert.That(session.Base.Armed, Is.True);
        }

        [Test]
        public void TransportRecoveryPreservesIdentityButRequiresNewNeutralsAndGrabs()
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            ArmPiV3Packet stale = Command(session, ArmPiChannel.Arm, 0.04, false);
            string id = session.ClientId;
            long sequence = session.LastSequence;
            session.TransportLost();
            Assert.That(session.ClientId, Is.EqualTo(id));
            Assert.That(session.LastSequence, Is.EqualTo(sequence));
            Assert.That(session.Base.Connected || session.Arm.Connected, Is.False);
            Assert.That(session.AcceptAck(Ack(session, stale), 0.05, 0.3), Is.True);
            Assert.That(session.Arm.NeutralConfirmed, Is.False);
            ArmPiV3Packet recovered = Command(session, ArmPiChannel.Arm, 0.06, false);
            Assert.That(session.AcceptAck(Ack(session, recovered), 0.07, 0.3), Is.True);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Arm.Armed, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            Ready(session, ArmPiChannel.Arm, 0.08);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Arm.Armed, Is.True);
            Assert.That(session.Base.Armed, Is.False);
        }

        [TestCase(ArmPiChannel.Base)]
        [TestCase(ArmPiChannel.Arm)]
        public void TrackingLossAndReleaseImmediatelyNeutralizeAndRequireRegrab(ArmPiChannel channel)
        {
            var session = new ArmPiV3Session();
            Ready(session, channel, 0);
            session.ObserveInput(channel, true, true);
            session.ObserveInput(channel, true, false);
            Assert.That(Command(session, channel, 0.02, true).IsNeutral, Is.True);
            session.ObserveInput(channel, true, true);
            Assert.That(session.GetChannel(channel).Armed, Is.False);
            session.ObserveInput(channel, false, false);
            Ready(session, channel, 0.03);
            session.ObserveInput(channel, true, true);
            Assert.That(session.GetChannel(channel).Armed, Is.True);
            session.ObserveInput(channel, false, false);
            Assert.That(Command(session, channel, 0.05, true).IsNeutral, Is.True);
            Assert.That(session.GetChannel(channel).NeutralConfirmed, Is.False);
        }

        [Test]
        public void FocusOrModeBlockRejectsOldNeutralAndDoesNotResumeHeldInputs()
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            ArmPiV3Packet oldBase = Command(session, ArmPiChannel.Base, 0.04, false);
            ArmPiV3Packet oldArm = Command(session, ArmPiChannel.Arm, 0.05, false);
            session.BlockAll();
            session.AcceptAck(Ack(session, oldArm), 0.06, 0.3);
            session.AcceptAck(Ack(session, oldBase), 0.07, 0.3);
            Assert.That(session.Base.NeutralConfirmed || session.Arm.NeutralConfirmed, Is.False);
            ArmPiV3Packet newBase = Command(session, ArmPiChannel.Base, 0.08, false);
            ArmPiV3Packet newArm = Command(session, ArmPiChannel.Arm, 0.09, false);
            session.AcceptAck(Ack(session, newBase), 0.1, 0.3);
            session.AcceptAck(Ack(session, newArm), 0.11, 0.3);
            session.ObserveInput(ArmPiChannel.Base, true, true);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Base.Armed || session.Arm.Armed, Is.False);
        }

        [TestCase("timeout", "neutral_required")]
        [TestCase("awaiting_neutral", "neutral_required")]
        [TestCase("fault", "fault")]
        [TestCase("emergency_stop", "emergency_stop")]
        public void ServerStopsPreventFurtherActiveCommands(string state, string reason)
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            ArmPiV3Packet active = Command(session, ArmPiChannel.Arm, 0.04, true);
            Assert.That(session.AcceptAck(Ack(session, active, state, false, reason,
                state == "emergency_stop"), 0.05, 0.3), Is.True);
            Assert.That(session.Arm.Armed, Is.False);
            Assert.That(session.Arm.NeutralConfirmed, Is.False);
            Assert.That(Command(session, ArmPiChannel.Arm, 0.06, true).IsNeutral, Is.True);
            if (state == "fault" || state == "emergency_stop")
                Assert.That(session.Base.Armed, Is.False);
        }

        [Test]
        public void NotOwnerDisarmsBothChannelsWithoutChangingIdentity()
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            string id = session.ClientId;
            ArmPiV3Packet active = Command(session, ArmPiChannel.Base, 0.04, true);
            Assert.That(session.AcceptAck(Ack(session, active, "idle", false, "not_owner"), 0.05, 0.3), Is.True);
            Assert.That(session.Base.Armed || session.Arm.Armed, Is.False);
            Assert.That(session.ClientId, Is.EqualTo(id));
        }

        [Test]
        public void EmergencyStopRetriesUseSharedSequenceUntilConfirmed()
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            session.LatchEmergency();
            Assert.That(session.EmergencyStopPending, Is.True);
            Assert.That(session.Base.Armed || session.Arm.Armed, Is.False);
            ArmPiV3Packet first = session.Event(0.04, "emergency_stop");
            ArmPiV3Packet retry = session.Event(0.09, "emergency_stop");
            Assert.That(retry.Sequence, Is.EqualTo(first.Sequence + 1));
            Assert.That(session.EmergencyStopPending, Is.True);
            Assert.That(session.AcceptAck(Ack(session, retry, "emergency_stop", true, "ok", true), 0.1, 0.3), Is.True);
            Assert.That(session.EmergencyStopPending, Is.False);
            Assert.That(session.Emergency, Is.True);
            Assert.That(session.AcceptAck(Ack(session, first, "emergency_stop", true, "ok", true), 0.11, 0.3), Is.False);
            Assert.That(Command(session, ArmPiChannel.Base, 0.12, true).IsNeutral, Is.True);
            Assert.That(Command(session, ArmPiChannel.Arm, 0.13, true).IsNeutral, Is.True);
        }

        [Test]
        public void ClearRequiresReleasedInputsAndConfirmedEmergencyStop()
        {
            var session = new ArmPiV3Session(true);
            Assert.Throws<InvalidOperationException>(() => session.Event(0, "clear_emergency"));
            ArmPiV3Packet stop = session.Event(0.01, "emergency_stop");
            session.AcceptAck(Ack(session, stop, "emergency_stop", true, "ok", true), 0.02, 0.3);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.Throws<InvalidOperationException>(() => session.Event(0.03, "clear_emergency"));
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            Assert.DoesNotThrow(() => session.Event(0.04, "clear_emergency"));
            Assert.That(session.ClearEmergencyPending, Is.True);
        }

        [Test]
        public void StopAckMustReportTheEmergencyLatchBeforeRetryStops()
        {
            var session = new ArmPiV3Session(true);
            ArmPiV3Packet stop = session.Event(0, "emergency_stop");
            Assert.That(session.AcceptAck(Ack(session, stop), 0.01, 0.3), Is.True);
            Assert.That(session.EmergencyStopPending, Is.True);
            Assert.That(session.Emergency, Is.True);
            Assert.Throws<InvalidOperationException>(() => session.Event(0.02, "clear_emergency"));
        }

        [Test]
        public void ClearAckCannotArmEitherChannelAndRequiresFreshNeutralAndGrab()
        {
            var session = new ArmPiV3Session(true);
            ArmPiV3Packet stop = session.Event(0, "emergency_stop");
            session.AcceptAck(Ack(session, stop, "emergency_stop", true, "ok", true), 0.01, 0.3);
            ArmPiV3Packet clear = session.Event(0.02, "clear_emergency");
            Assert.That(session.AcceptAck(Ack(session, clear, "awaiting_neutral"), 0.03, 0.3), Is.True);
            Assert.That(session.Emergency, Is.False);
            Assert.That(session.ClearEmergencyPending, Is.False);
            Assert.That(session.Base.NeutralConfirmed || session.Arm.NeutralConfirmed, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Arm.Armed, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            Ready(session, ArmPiChannel.Arm, 0.04);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Arm.Armed, Is.True);
            Assert.That(session.Base.Armed, Is.False);
        }

        [Test]
        public void DelayedClearAckCannotUndoANewerStopIntent()
        {
            var session = new ArmPiV3Session(true);
            ArmPiV3Packet stop = session.Event(0, "emergency_stop");
            session.AcceptAck(Ack(session, stop, "emergency_stop", true, "ok", true), 0.01, 0.3);
            ArmPiV3Packet oldClear = session.Event(0.02, "clear_emergency");
            session.LatchEmergency();
            ArmPiV3Packet freshStop = session.Event(0.03, "emergency_stop");
            Assert.That(session.AcceptAck(Ack(session, oldClear, "awaiting_neutral"), 0.04, 0.3), Is.True);
            Assert.That(session.Emergency, Is.True);
            Assert.That(session.EmergencyStopPending, Is.True);
            Assert.That(session.ClearEmergencyPending, Is.False);
            session.AcceptAck(Ack(session, freshStop, "emergency_stop", true, "ok", true), 0.05, 0.3);
            Assert.That(session.Emergency, Is.True);
        }

        [Test]
        public void ClearRetriesOnlyCompleteOnAConfirmedAwaitingNeutralAck()
        {
            var session = new ArmPiV3Session(true);
            ArmPiV3Packet stop = session.Event(0, "emergency_stop");
            session.AcceptAck(Ack(session, stop, "emergency_stop", true, "ok", true), 0.01, 0.3);
            ArmPiV3Packet unclear = session.Event(0.02, "clear_emergency");
            session.AcceptAck(Ack(session, unclear, "idle"), 0.03, 0.3);
            Assert.That(session.ClearEmergencyPending, Is.True);
            Assert.That(session.Emergency, Is.True);
            ArmPiV3Packet retry = session.Event(0.04, "clear_emergency");
            session.AcceptAck(Ack(session, retry, "awaiting_neutral"), 0.05, 0.3);
            Assert.That(session.ClearEmergencyPending, Is.False);
            Assert.That(session.Emergency, Is.False);
        }

        [Test]
        public void FaultRemainsLatchedAfterAnEmergencyClearAck()
        {
            var session = new ArmPiV3Session();
            ArmPiV3Packet command = Command(session, ArmPiChannel.Base, 0, false);
            session.AcceptAck(Ack(session, command, "fault", false, "fault"), 0.01, 0.3);
            ArmPiV3Packet clear = session.Event(0.02, "clear_emergency");
            session.AcceptAck(Ack(session, clear, "awaiting_neutral"), 0.03, 0.3);
            Assert.That(session.Faulted, Is.True);
            Assert.That(session.Base.Armed || session.Arm.Armed, Is.False);
        }

        [Test]
        public void DisconnectRetiresIdentityAndPreventsEveryFurtherOutgoingPacket()
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            ArmPiV3Packet disconnect = session.Event(0.04, "disconnect");
            Assert.That(disconnect.Json, Does.Not.Contain("control_active"));
            Assert.That(disconnect.Json, Does.Not.Contain("forward"));
            Assert.That(disconnect.Json, Does.Not.Contain("gripper"));
            Assert.That(session.Retired, Is.True);
            Assert.Throws<InvalidOperationException>(() => Command(session, ArmPiChannel.Base, 0.05, true));
            Assert.Throws<InvalidOperationException>(() => Command(session, ArmPiChannel.Arm, 0.06, true));
            Assert.Throws<InvalidOperationException>(() => session.Event(0.07, "emergency_stop"));
            var replacement = new ArmPiV3Session();
            Assert.That(replacement.ClientId, Is.Not.EqualTo(session.ClientId));
            Assert.That(replacement.LastSequence, Is.Zero);
        }

        [TestCase(double.NaN, 0.0, 0.0)]
        [TestCase(0.0, double.PositiveInfinity, 0.0)]
        [TestCase(0.0, 0.0, double.NegativeInfinity)]
        public void NonfiniteActiveBaseAxisProducesNeutralAndRequiresNewGrab(double forward, double strafe, double turn)
        {
            var session = new ArmPiV3Session();
            ReadyBoth(session);
            GrabBoth(session);
            ArmPiV3Packet neutral = session.BaseCommand(0.04, true, forward, strafe, turn);
            Assert.That(neutral.IsNeutral, Is.True);
            Assert.That(neutral.Json, Does.Contain("\"control_active\":false"));
            Assert.That(neutral.Json, Does.Not.Contain("NaN").And.Not.Contain("Infinity"));
            Assert.That(session.Base.Armed, Is.False);
            Assert.That(session.Arm.Armed, Is.True);
            session.AcceptAck(Ack(session, neutral), 0.05, 0.3);
            session.ObserveInput(ArmPiChannel.Base, true, true);
            Assert.That(session.Base.Armed, Is.False);
        }

        [Test]
        public void ActiveBaseAxesAreClampedBeforeWireEncoding()
        {
            var session = new ArmPiV3Session();
            Ready(session, ArmPiChannel.Base, 0);
            session.ObserveInput(ArmPiChannel.Base, true, true);
            ArmPiV3Packet active = session.BaseCommand(0.02, true, 4, -2, 3);
            Assert.That(active.Json, Does.Contain("\"forward\":1"));
            Assert.That(active.Json, Does.Contain("\"strafe\":-1"));
            Assert.That(active.Json, Does.Contain("\"turn\":1"));
            Assert.That(active.IsNeutral, Is.False);
        }

        [Test]
        public void LastAcceptedArmTargetOnlyChangesAfterMatchingActiveAck()
        {
            var session = new ArmPiV3Session();
            Ready(session, ArmPiChannel.Arm, 0);
            Assert.That(session.LastAcceptedArmTarget.HasValue, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            ArmPiV3Packet active = Command(session, ArmPiChannel.Arm, 0.02, true);
            Assert.That(session.LastAcceptedArmTarget.HasValue, Is.False);
            session.AcceptAck(Ack(session, active, "active"), 0.03, 0.3);
            Assert.That(session.LastAcceptedArmTarget.Value.X, Is.EqualTo(Target.X));
            var next = new ArmPiCartesianTarget(0.2, 0, 0.12, -0.8, 1);
            ArmPiV3Packet rejected = session.ArmCommand(0.04, true, next);
            session.AcceptAck(Ack(session, rejected, "idle", false, "workspace_limit"), 0.05, 0.3);
            Assert.That(session.LastAcceptedArmTarget.Value.X, Is.EqualTo(Target.X));
            ArmPiV3Packet neutral = session.ArmCommand(0.06, false, next);
            Assert.That(neutral.Json, Does.Contain("\"x\":0.11"));
            Assert.That(neutral.IsNeutral, Is.True);
        }

        [Test]
        public void InvalidTimesAndUnknownChannelsAreRejected()
        {
            var session = new ArmPiV3Session();
            Assert.Throws<ArgumentOutOfRangeException>(() => session.BaseCommand(double.NaN, false, 0, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => session.ArmCommand(-1, false, Target));
            Assert.Throws<ArgumentOutOfRangeException>(() => session.CheckTimeout(0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => session.GetChannel((ArmPiChannel)99));
            Assert.Throws<ArgumentException>(() => session.Event(0, "home"));
            Assert.That(session.LastSequence, Is.Zero);
        }
    }
}
