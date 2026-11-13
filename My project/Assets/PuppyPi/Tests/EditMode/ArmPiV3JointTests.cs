using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiV3JointTests
    {
        private const string Id = "d8b27f10-09a8-4c21-b649-1e7058d46b72";
        private const string BridgeTarget = "{\"active\":true,\"has_goal\":true,\"x\":1,\"y\":-2,\"z\":-1,\"pitch\":-1.5,\"gripper\":0.4}";
        private const string CppBridgeState = "{\"owner\":\"" + Id + "\",\"owner_addr\":\"127.0.0.1:15001\",\"arm_state\":\"active\"," +
            "\"udp_permitted\":true,\"emergency_stop\":false,\"last_sequence\":19,\"arm_target\":" + BridgeTarget + "}";
        private static readonly ArmPiJointTarget Target = new ArmPiJointTarget(0, .5, -1, .2, .3);

        private static ArmPiV3Ack Ack(ArmPiV3Session session, ArmPiV3Packet packet, string state = "idle", bool emergency = false) =>
            new ArmPiV3Ack { protocol = 3, type = "ack", client_id = session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = state, emergency_stop = emergency };

        private static void ReadyJoint(ArmPiV3Session session, double now = 0)
        {
            session.SelectArmMode(ArmPiArmMode.Joint);
            var neutral = session.JointCommand(now, false, Target);
            Assert.That(session.AcceptAck(Ack(session, neutral), now + .01, .3), Is.True);
            Assert.That(session.Arm.NeutralConfirmed, Is.True);
        }

        [Test]
        public void JointWireHasExactlySevenFieldsAndFourNumericJointValues()
        {
            string actual = ArmPiV3Json.ArmJointCommand(Id, 42, true, Target.Positions, Target.Gripper);
            Assert.That(actual, Is.EqualTo("{\"protocol\":3,\"type\":\"arm_joint_command\",\"client_id\":\"" + Id +
                "\",\"sequence\":42,\"control_active\":true,\"joints\":[0,0.5,-1,0.2],\"gripper\":0.3}"));
            Assert.That(actual, Does.Not.Contain("\"x\"").And.Not.Contain("\"pitch\"").And.Not.Contain("joint5"));
        }

        [TestCase(0)]
        [TestCase(3)]
        [TestCase(5)]
        public void JointArrayMustContainExactlyFourValues(int length)
        { Assert.Throws<ArgumentException>(() => ArmPiV3Json.ArmJointCommand(Id, 1, true, new double[length], .5)); }

        [Test]
        public void NullNonfiniteIdentityAndGripperErrorsCannotBecomePackets()
        {
            Assert.Throws<ArgumentException>(() => ArmPiV3Json.ArmJointCommand(Id, 1, true, null, .5));
            foreach (double value in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
                for (int index = 0; index < 4; index++)
                {
                    var positions = Target.Positions;
                    positions[index] = value;
                    Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.ArmJointCommand(Id, 1, false, positions, .5));
                }
            foreach (double grip in new[] { -.01, 1.01, double.NaN, double.PositiveInfinity })
                Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.ArmJointCommand(Id, 1, true, Target.Positions, grip));
            Assert.Throws<ArgumentException>(() => ArmPiV3Json.ArmJointCommand("invalid", 1, true, Target.Positions, .5));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.ArmJointCommand(Id, -1, true, Target.Positions, .5));
        }

        [Test]
        public void JointExtensionLeavesOldBaseCartesianAndEventWireSchemasUnchanged()
        {
            Assert.That(ArmPiV3Json.Command(Id, 3, false, .9, .9, .9), Is.EqualTo(
                "{\"protocol\":3,\"type\":\"command\",\"client_id\":\"" + Id + "\",\"sequence\":3," +
                "\"control_active\":false,\"forward\":0,\"strafe\":0,\"turn\":0}"));
            string cartesian = ArmPiV3Json.ArmCommand(Id, 4, false, .1, 0, .2, -1, .5);
            Assert.That(cartesian, Does.Contain("\"type\":\"arm_command\"").And.Contain("\"pitch\":-1"));
            Assert.That(cartesian, Does.Not.Contain("joints"));
            Assert.That(ArmPiV3Json.Event("emergency_stop", Id, 5), Is.EqualTo(
                "{\"protocol\":3,\"type\":\"emergency_stop\",\"client_id\":\"" + Id + "\",\"sequence\":5}"));
        }

        [Test]
        public void ModeChangeRequiresReleaseAndFreshTypedNeutralThenNewGrab()
        {
            var session = new ArmPiV3Session();
            var original = session.ArmCommand(0, false, ArmPiCartesianTarget.NeutralPlaceholder);
            session.AcceptAck(Ack(session, original), .01, .3);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.Throws<InvalidOperationException>(() => session.SelectArmMode(ArmPiArmMode.Joint));
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            var oldCartesianNeutral = session.ArmCommand(.02, false, ArmPiCartesianTarget.NeutralPlaceholder);
            session.SelectArmMode(ArmPiArmMode.Joint);
            Assert.That(session.AcceptAck(Ack(session, oldCartesianNeutral), .03, .3), Is.True);
            Assert.That(session.Arm.NeutralConfirmed, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            var jointNeutral = session.JointCommand(.04, true, Target);
            Assert.That(jointNeutral.IsNeutral, Is.True);
            session.AcceptAck(Ack(session, jointNeutral), .05, .3);
            Assert.That(session.Arm.Armed, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            var fresh = session.JointCommand(.06, false, Target);
            session.AcceptAck(Ack(session, fresh), .07, .3);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.JointCommand(.08, true, Target).IsNeutral, Is.False);
            Assert.Throws<InvalidOperationException>(() => session.ArmCommand(.09, false, ArmPiCartesianTarget.NeutralPlaceholder));
        }

        [Test]
        public void BaseJointAndEventShareOneSequenceAndIndependentChannelAcks()
        {
            var session = new ArmPiV3Session();
            session.SelectArmMode(ArmPiArmMode.Joint);
            var first = session.BaseCommand(0, false, 0, 0, 0);
            var second = session.JointCommand(.01, false, Target);
            Assert.That(second.Sequence, Is.EqualTo(first.Sequence + 1));
            session.AcceptAck(Ack(session, second), .02, .3);
            Assert.That(session.Base.NeutralConfirmed, Is.False);
            session.AcceptAck(Ack(session, first), .03, .3);
            Assert.That(session.Base.NeutralConfirmed && session.Arm.NeutralConfirmed, Is.True);
            var third = session.Event(.04, "emergency_stop");
            Assert.That(third.Sequence, Is.EqualTo(second.Sequence + 1));
        }

        [Test]
        public void JointAcceptedTargetOnlyUpdatesFromMatchingActiveAck()
        {
            var session = new ArmPiV3Session();
            ReadyJoint(session);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            var active = session.JointCommand(.02, true, Target);
            Assert.That(session.LastAcceptedJointTarget.HasValue, Is.False);
            session.AcceptAck(Ack(session, active, "active"), .03, .3);
            Assert.That(session.LastAcceptedJointTarget.Value.Q3, Is.EqualTo(Target.Q3));
            Assert.That(session.LastAcceptedArmTarget.HasValue, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            session.SelectArmMode(ArmPiArmMode.Cartesian);
            var cartesian = session.ArmCommand(.04, false, ArmPiCartesianTarget.NeutralPlaceholder);
            session.AcceptAck(Ack(session, cartesian), .05, .3);
            Assert.That(session.LastAcceptedJointTarget.Value.Q3, Is.EqualTo(Target.Q3));
        }

        [Test]
        public void JointTimeoutAndTransportRecoveryRequireTypedNeutralAndRegrab()
        {
            var session = new ArmPiV3Session();
            ReadyJoint(session);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.JointCommand(.02, true, Target).IsNeutral, Is.False);
            Assert.That(session.CheckTimeout(.4, .3), Is.True);
            Assert.That(session.JointCommand(.41, true, Target).IsNeutral, Is.True);
            session.TransportLost();
            var fresh = session.JointCommand(.42, false, Target);
            session.AcceptAck(Ack(session, fresh), .43, .3);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.Arm.Armed, Is.False);
            session.ObserveInput(ArmPiChannel.Arm, false, false);
            fresh = session.JointCommand(.44, false, Target);
            session.AcceptAck(Ack(session, fresh), .45, .3);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            Assert.That(session.JointCommand(.46, true, Target).IsNeutral, Is.False);
        }

        [Test]
        public void EmergencyAndRetirementPreventJointMotion()
        {
            var session = new ArmPiV3Session();
            ReadyJoint(session);
            session.ObserveInput(ArmPiChannel.Arm, true, true);
            session.LatchEmergency();
            Assert.That(session.JointCommand(.02, true, Target).IsNeutral, Is.True);
            var stop = session.Event(.03, "emergency_stop");
            session.AcceptAck(Ack(session, stop, "emergency_stop", true), .04, .3);
            Assert.That(session.Emergency, Is.True);
            session.Event(.05, "disconnect");
            Assert.Throws<InvalidOperationException>(() => session.JointCommand(.06, true, Target));
        }

        [TestCase("", false)]
        [TestCase(",\"supports_joint_control\":true", false)]
        [TestCase(",\"supports_joint_control\":false,\"joint_command_schema\":\"arm_joint_command_v1\"", false)]
        [TestCase(",\"supports_joint_control\":true,\"joint_command_schema\":\"arm_joint_command_v2\"", false)]
        [TestCase(",\"supports_joint_control\":true,\"joint_command_schema\":\"arm_joint_command_v1\"", true)]
        public void BridgeJointCapabilityNeedsAnExplicitKnownSchema(string fields, bool supported)
        {
            string state = "{\"source\":\"armpi_vr_bridge\"" + fields + "}";
            string envelope = "{\"op\":\"publish\",\"topic\":\"/armpi_vr_bridge/state\",\"msg\":{\"data\":\"" +
                state.Replace("\"", "\\\"") + "\"}}";
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(envelope, out var capability), Is.True);
            Assert.That(capability.SupportsJointControl, Is.EqualTo(supported));
            Assert.That(capability.ArmTarget, Is.Null);
            Assert.That(capability.Owner, Is.Null);
            Assert.That(capability.LastSequence, Is.Null);
        }

        private static string BridgeEnvelope(string state) => "{\"op\":\"publish\",\"topic\":\"/armpi_vr_bridge/state\",\"msg\":{\"data\":\"" +
            state.Replace("\\", "\\\\").Replace("\"", "\\\"") + "\"}}";

        [Test]
        public void CurrentCppBridgeWithoutSourceRetainsRequestMetadataButNeverGrantsJointCapability()
        {
            string declared = CppBridgeState.Substring(0, CppBridgeState.Length - 1) +
                ",\"supports_joint_control\":true,\"joint_command_schema\":\"arm_joint_command_v1\"}";
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope(declared), out var value), Is.True);
            Assert.That(value.Owner, Is.EqualTo(Id));
            Assert.That(value.LastSequence, Is.EqualTo(19));
            Assert.That(value.ArmState, Is.EqualTo("active"));
            Assert.That(value.ArmTarget.Value.X, Is.EqualTo(1));
            Assert.That(value.ArmTarget.Value.Z, Is.EqualTo(-1));
            Assert.That(value.ArmTarget.Value.Gripper, Is.EqualTo(.4));
            Assert.That(value.ArmTargetActive, Is.True);
            Assert.That(value.HasGoal, Is.True);
            Assert.That(value.SupportsJointControl, Is.False, "legacy target information is never capability evidence");
            Assert.That(value.JointCommandSchema, Is.Empty);
        }

        [Test]
        public void UnownedCppBridgePreservesNullOwnerAndInitialSequenceWithoutInventingAGoal()
        {
            string state = CppBridgeState.Replace("\"owner\":\"" + Id + "\"", "\"owner\":null")
                .Replace("\"owner_addr\":\"127.0.0.1:15001\"", "\"owner_addr\":null")
                .Replace("\"last_sequence\":19", "\"last_sequence\":-1")
                .Replace("\"active\":true", "\"active\":false").Replace("\"has_goal\":true", "\"has_goal\":false");
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope(state), out var value), Is.True);
            Assert.That(value.Owner, Is.Null);
            Assert.That(value.LastSequence, Is.EqualTo(-1));
            Assert.That(value.ArmTargetActive, Is.False);
            Assert.That(value.HasGoal, Is.False);
            Assert.That(value.SupportsJointControl, Is.False);
        }

        [Test]
        public void IdentifiedBridgeRetainsOptionalTargetFieldsAlongsideStrictJointCapabilities()
        {
            string state = "{\"source\":\"armpi_vr_bridge\",\"supports_joint_control\":true," +
                "\"joint_command_schema\":\"arm_joint_command_v1\"," + CppBridgeState.Substring(1);
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope(state), out var value), Is.True);
            Assert.That(value.SupportsJointControl, Is.True);
            Assert.That(value.ArmTarget.HasValue, Is.True);
            Assert.That(value.Owner, Is.EqualTo(Id));
            Assert.That(value.ArmTargetActive, Is.True);
        }

        [TestCase("\"owner\":\"" + Id + "\",")]
        [TestCase("\"owner_addr\":\"127.0.0.1:15001\",")]
        [TestCase("\"arm_state\":\"active\",")]
        [TestCase("\"udp_permitted\":true,")]
        [TestCase("\"emergency_stop\":false,")]
        [TestCase("\"last_sequence\":19,")]
        [TestCase(",\"arm_target\":" + BridgeTarget)]
        [TestCase("\"active\":true,")]
        [TestCase("\"has_goal\":true,")]
        public void SourceLessBridgeRequiresTheCompleteRecognizedStateShape(string removed)
        {
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope(CppBridgeState.Replace(removed, "")), out _), Is.False);
        }

        [TestCase("\"owner\":\"" + Id + "\"", "\"owner\":3")]
        [TestCase("\"owner\":\"" + Id + "\"", "\"owner\":\"not-a-uuid\"")]
        [TestCase("\"owner_addr\":\"127.0.0.1:15001\"", "\"owner_addr\":[]")]
        [TestCase("\"arm_state\":\"active\"", "\"arm_state\":\"mystery\"")]
        [TestCase("\"last_sequence\":19", "\"last_sequence\":19.0")]
        [TestCase("\"last_sequence\":19", "\"last_sequence\":-2")]
        [TestCase("\"last_sequence\":19", "\"last_sequence\":9007199254740992")]
        [TestCase("\"active\":true", "\"active\":1")]
        [TestCase("\"has_goal\":true", "\"has_goal\":null")]
        [TestCase("\"x\":1", "\"x\":\"1\"")]
        [TestCase("\"gripper\":0.4", "\"gripper\":2")]
        public void MalformedBridgeMetadataOrGoalCannotBecomeOptionalUnknownValues(string before, string after)
        {
            string state = CppBridgeState.Replace(before, after);
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope(state), out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope("{\"source\":\"armpi_vr_bridge\"," + state.Substring(1)), out _), Is.False);
        }

        [TestCase("\"source\":\"another_node\",")]
        [TestCase("\"source\":null,")]
        public void ExplicitInvalidBridgeSourceCannotFallBackToTheSourceLessShape(string prefix)
        {
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(BridgeEnvelope("{" + prefix + CppBridgeState.Substring(1)), out _), Is.False);
        }

#if UNITY_EDITOR
        [TestCase("ready", null)]
        [TestCase("disconnected", "disconnected")]
        [TestCase("status_missing", "fresh robot status")]
        [TestCase("status_old_epoch", "fresh robot status")]
        [TestCase("status_stale", "fresh robot status")]
        [TestCase("robot_schema", "Robot joint schema mismatch")]
        [TestCase("robot_legacy", "Robot does not advertise")]
        [TestCase("robot_disabled", "Robot does not advertise")]
        [TestCase("bridge_missing", "Waiting for bridge capability")]
        [TestCase("bridge_old_epoch", "Bridge capability is stale")]
        [TestCase("bridge_stale", "Bridge capability is stale")]
        [TestCase("bridge_schema", "Bridge joint schema mismatch")]
        [TestCase("bridge_legacy", "Bridge does not advertise")]
        [TestCase("bridge_disabled", "Bridge does not advertise")]
        public void JointDiagnosticExplainsActualUnavailableSourceWithoutEnablingIt(string scenario, string expected)
        {
            var root = new UnityEngine.GameObject("Joint capability diagnostics without networking");
            root.SetActive(false);
            try
            {
                var client = root.AddComponent<ArmPiTelemetryClient>();
                Type transportType = typeof(ArmPiTelemetryClient).GetNestedType("Transport", System.Reflection.BindingFlags.NonPublic);
                object transport = Activator.CreateInstance(transportType,
                    System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic,
                    null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
                transportType.GetField("Connected").SetValue(transport, scenario != "disconnected");
                transportType.GetField("Epoch").SetValue(transport, 7);
                DiagnosticField(client, "_transport", transport);
                DiagnosticField(client, "_statusEpoch", scenario == "status_old_epoch" ? 6 : 7);
                DiagnosticField(client, "_bridgeEpoch", scenario == "bridge_old_epoch" ? 6 : 7);
                double now = (double)System.Diagnostics.Stopwatch.GetTimestamp() / System.Diagnostics.Stopwatch.Frequency;
                DiagnosticProperty(client, "LastStatusTime", scenario == "status_stale" ? now - 5 : now);
                DiagnosticProperty(client, "LastBridgeStateTime", scenario == "bridge_stale" ? now - 5 : now);

                string supported = ",\"supports_joint_control\":true,\"joint_command_schema\":\"arm_joint_command_v1\"";
                string robotFields = scenario == "robot_legacy" ? "" : scenario == "robot_disabled" ?
                    supported.Replace(":true", ":false") : scenario == "robot_schema" ?
                    supported.Replace("arm_joint_command_v1", "arm_joint_command_v2") : supported;
                string statusJson = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                    "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":7.6," +
                    "\"battery_low\":false,\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\"," +
                    "\"arm_moving\":false,\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"" + robotFields + "}";
                Assert.That(ArmPiTelemetryParser.TryParseStatus(statusJson, out var status), Is.True);
                DiagnosticProperty(client, "Status", scenario == "status_missing" ? null : status);
                if (scenario == "status_missing") DiagnosticField(client, "_statusEpoch", -1);

                string bridgeFields = scenario == "bridge_legacy" ? "" : scenario == "bridge_disabled" ?
                    supported.Replace(":true", ":false") : scenario == "bridge_schema" ?
                    supported.Replace("arm_joint_command_v1", "arm_joint_command_v2") : supported;
                string state = "{\"source\":\"armpi_vr_bridge\"" + bridgeFields + "}";
                string envelope = "{\"op\":\"publish\",\"topic\":\"/armpi_vr_bridge/state\",\"msg\":{\"data\":\"" +
                    state.Replace("\"", "\\\"") + "\"}}";
                Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(envelope, out var capability), Is.True);
                DiagnosticProperty(client, "BridgeCapabilities", scenario == "bridge_missing" ? null : capability);
                if (scenario == "bridge_missing") DiagnosticField(client, "_bridgeEpoch", -1);

                string reason = client.JointControlUnavailableReason;
                Assert.That(reason == null, Is.EqualTo(client.JointControlAvailable),
                    "diagnostics must explain the real gate, never bypass capability or freshness");
                if (expected == null) Assert.That(reason, Is.Null);
                else Assert.That(reason, Does.Contain(expected));
                Assert.That(client.ConnectionState, Is.EqualTo("Connecting"), "the fixture never starts the transport worker");
            }
            finally { UnityEngine.Object.DestroyImmediate(root); }
        }

        private static void DiagnosticField(object target, string name, object value) =>
            target.GetType().GetField(name, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)
                .SetValue(target, value);
        private static void DiagnosticProperty(object target, string name, object value) =>
            target.GetType().GetProperty(name).GetSetMethod(true).Invoke(target, new[] { value });
#endif
    }
}
