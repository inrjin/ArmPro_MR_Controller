using System;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using UnityEngine;

namespace PuppyPi.Tests
{
    // Real Meta pointer/source interfaces and production transport buffering;
    // synthetic, complete C++ status. This fixture never ticks/opens a socket.
    public sealed class ArmPiRobotNearestSdkTests
    {
        private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        private GameObject _owner, _sourceObject;
        private ArmPiV3Client _client;
        private ArmPiTelemetryClient _telemetry;
        private ArmPiRobotModel _model;
        private ArmPiEndEffectorGrabController _grab;
        private Component _interactor;
        private ArmPiGrabHandPoseSource _hand;
        private ArmPiGrabControllerPoseSource _controller;
        private static double Now => Time.realtimeSinceStartupAsDouble;
        private static double ReceiptNow => (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
        private static readonly ArmPiCartesianTarget Seed = new ArmPiCartesianTarget(.12, .01, .10, -Math.PI / 2, .4);
        private static readonly ArmPiCartesianTarget ReportedGoal = new ArmPiCartesianTarget(.13, .02, .11, -.9, .4);

        [SetUp]
        public void Setup()
        {
            _owner = new GameObject("Nearest policy SDK fixture (no sockets)");
            _owner.transform.SetPositionAndRotation(new Vector3(.4f, .8f, -.3f), Quaternion.Euler(0, 35, 0));
            _client = _owner.AddComponent<ArmPiV3Client>();
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            _telemetry = _owner.AddComponent<ArmPiTelemetryClient>();
            Type type = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            object transport = Activator.CreateInstance(type, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            type.GetField("Connected").SetValue(transport, true);
            type.GetField("Epoch").SetValue(transport, 1);
            Field(_telemetry, "_transport", transport);
            RefreshTelemetry();
            _model = _owner.AddComponent<ArmPiRobotModel>();
            _model.visualScale = 4;
            _grab = _owner.AddComponent<ArmPiEndEffectorGrabController>();
            _grab.client = _client;
            _grab.telemetry = _telemetry;
            _grab.robotModel = _model;
            _grab.targetPolicy = ArmPiCartesianTargetPolicy.RobotNearest;
            _grab.EnsureHandle();
            Prepare(_grab.TargetGrabbable);
            Prepare(_grab.GripperHandles.LeftGrabbable);
            Prepare(_grab.GripperHandles.RightGrabbable);
            NeutralAck();
            Update();
            Assert.That(_grab.Ready && _grab.UsesRobotNearest, Is.True, _grab.Status);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [TearDown]
        public void Cleanup()
        {
            if (_sourceObject != null) UnityEngine.Object.DestroyImmediate(_sourceObject);
            if (_owner != null) UnityEngine.Object.DestroyImmediate(_owner);
        }

        [Test]
        public void ExplicitArmAnchorCanUseRobotFeedbackWithoutALocalRobotModel()
        {
            _grab.armAnchor = _owner.transform;
            _grab.robotModel = null;
            Assert.That(_grab.Ready, Is.True, "Server arm_current is the seed; local model geometry is optional");
            Update();
            CreateSource(false);
            Select(_grab.TargetGrabbable);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            AssertWire(Seed);
        }

        [TestCase("policy")]
        [TestCase("anchor")]
        public void PanelGripperCannotRacePolicyOrFrameChangesBeforeTheNextUpdate(string change)
        {
            CreateSource(false);
            Select(_grab.TargetGrabbable);
            if (change == "policy") _grab.targetPolicy = ArmPiCartesianTargetPolicy.LocalValidated;
            else _owner.transform.position += Vector3.right * .1f;
            _grab.SetGripper(.9);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(BufferedPacket().IsNeutral, Is.True);
        }

        [TestCase(false, false)] [TestCase(true, false)]
        [TestCase(false, true)] [TestCase(true, true)]
        public void FirstActiveSeedCannotBeOverwrittenBeforeItsExactAckAndWaitingMotionIsRebased(bool hand, bool jaw)
        {
            CreateSource(hand);
            Grabbable target = jaw ? _grab.GripperHandles.RightGrabbable : _grab.TargetGrabbable;
            Select(target, confirmSeed: false);
            MoveTcp(new ArmPiCartesianTarget(2, .5, 1, Seed.Pitch, Seed.Gripper));
            _grab.SetGripper(.9);
            AssertWire(Seed);
            Assert.That(_grab.CanSetGripper, Is.False);
            ArmPiV3Packet neutral = _client.Session.ArmCommand(Now, false, Seed);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = neutral.Sequence, accepted = true, reason = "ok", state = "idle" }, Now, .3), Is.True);
            Update();
            AssertWire(Seed);
            AcceptActive(BufferedPacket());
            Update();
            AssertWire(Seed);
            if (jaw)
            {
                Pose moved = SourcePose;
                moved.position += _grab.GripperHandles.OpeningAxisWorld * (.011f * _model.visualScale);
                SetPose(moved); Update();
                AssertWire(new ArmPiCartesianTarget(Seed.X, Seed.Y, Seed.Z, Seed.Pitch, .15), 2e-6);
            }
            else
            {
                MoveTcp(new ArmPiCartesianTarget(Seed.X + .001, Seed.Y, Seed.Z, Seed.Pitch, Seed.Gripper));
                AssertWire(new ArmPiCartesianTarget(Seed.X + .001, Seed.Y, Seed.Z, Seed.Pitch, Seed.Gripper));
            }
        }

        [TestCase("release")]
        [TestCase("tracking")]
        [TestCase("fault")]
        public void SeedPreparationStopsOnReleaseTrackingLossOrFaultWithoutAutoResuming(string failure)
        {
            CreateSource(false);
            Select(_grab.TargetGrabbable, confirmSeed: false);
            if (failure == "release") Release(_grab.TargetGrabbable);
            else if (failure == "tracking") _controller.valid = false;
            else RefreshTelemetry(fault: true);
            Update();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(BufferedPacket().IsNeutral, Is.True);
            _controller.valid = true;
            RefreshTelemetry(); NeutralAck(); Update();
            Assert.That(_client.Session.Arm.Armed, Is.False);
        }

        [TestCase(false, false)]
        [TestCase(true, false)]
        [TestCase(false, true)]
        [TestCase(true, true)]
        public void BothMetaSourcesSendRawRequestEvenWhenLocalIkOrWorkspaceRejectsIt(bool hand, bool outsideBox)
        {
            CreateSource(hand);
            Select(_grab.TargetGrabbable);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            AssertTarget(_grab.RequestedTarget.Value, Seed);
            var requested = outsideBox ? new ArmPiCartesianTarget(.45, .30, .50, Seed.Pitch, Seed.Gripper) :
                new ArmPiCartesianTarget(.15, 0, .12, Seed.Pitch, Seed.Gripper);
            if (!outsideBox)
                Assert.That(_model.kinematics.Inverse(requested.X, requested.Y, requested.Z, requested.Pitch, new double[4]),
                    Is.Not.EqualTo(ArmPiIkStatus.Ok), "This input must exercise the former local IK veto");
            MoveTcp(requested);
            Assert.That(_grab.Grabbed && _grab.TrackingValid && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(_grab.LocallyConstrained, Is.False, "The server owns nearest-policy corrections");
            AssertTarget(_grab.RequestedTarget.Value, requested, 2e-7);
            AssertTarget(_grab.RobotTarget.Value, ReportedGoal);
            ArmPiV3Packet packet = AssertWire(requested);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack",
                client_id = _client.Session.ClientId, sequence = packet.Sequence, accepted = true,
                reason = "ok", state = "active" }, Now, .3), Is.True);
            AssertTarget(_client.Session.LastAcceptedArmTarget.Value, requested, 2e-7);
            Assert.That(Math.Abs(_client.Session.LastAcceptedArmTarget.Value.Pitch - _grab.RobotTarget.Value.Pitch),
                Is.GreaterThan(.1), "ACK history records the request, not the server-applied goal");
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void GripperOnlyUsesServerCurrentSeedAndChangesOnlyGripperDespiteLocalBranchAndWristMismatch(bool hand)
        {
            CreateSource(hand);
            Grabbable jaw = _grab.GripperHandles.RightGrabbable;
            Select(jaw);
            Assert.That(_grab.GripperGrabbed && _client.Session.Arm.Armed, Is.True, _grab.Status);
            AssertTarget(_grab.RequestedTarget.Value, Seed);
            Pose moved = SourcePose;
            moved.position += _grab.GripperHandles.OpeningAxisWorld * (.011f * _model.visualScale);
            moved.rotation = _owner.transform.rotation * Quaternion.Euler(65, 20, 10);
            SetPose(moved);
            Update();
            var expected = new ArmPiCartesianTarget(Seed.X, Seed.Y, Seed.Z, Seed.Pitch, .15);
            AssertTarget(_grab.RequestedTarget.Value, expected, 2e-6);
            AssertWire(expected, 2e-6);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void IkDiagnosticIsSoftButFaultRemainsHardAndRequiresNewGrab(bool hand)
        {
            RefreshTelemetry(ikBlocked: true);
            Update();
            Assert.That(_grab.Ready, Is.True, _grab.Status);
            CreateSource(hand);
            Select(_grab.TargetGrabbable);
            Update();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            AssertWire(Seed);
            RefreshTelemetry(ikBlocked: true, fault: true);
            Update();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(BufferedPacket().IsNeutral, Is.True);
            RefreshTelemetry(ikBlocked: true);
            NeutralAck();
            Update();
            Assert.That(_client.Session.Arm.Armed, Is.False, "Clearing fault cannot rearm a held pointer");
            Release(_grab.TargetGrabbable);
            NeutralAck();
            Update();
            Select(_grab.TargetGrabbable);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void TrackingLossIsHardEvenThoughNearestAllowsUnreachableRequests(bool hand)
        {
            CreateSource(hand);
            Select(_grab.TargetGrabbable);
            if (hand) _hand.confidence = false; else _controller.valid = false;
            Update();
            Assert.That(_grab.TrackingValid || _client.Session.Arm.Armed, Is.False);
            Assert.That(BufferedPacket().IsNeutral, Is.True);
            if (hand) _hand.confidence = true; else _controller.valid = true;
            NeutralAck();
            Update();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(_grab.TargetGrabbable);
            NeutralAck();
            Update();
            Select(_grab.TargetGrabbable);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void MissingOrStaleServerCurrentCannotUseFkOrGoalAsASeed(bool stale)
        {
            RefreshTelemetry(includeCurrent: stale);
            if (stale) Property(_telemetry, "LastStatusTime", ReceiptNow - 100);
            Update();
            Assert.That(_grab.Ready, Is.False, "Neither joint FK nor a reported goal can substitute for fresh arm_current");
            CreateSource(false);
            Select(_grab.TargetGrabbable);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(BufferedPacket().IsNeutral, Is.True);
        }

        [TestCase("scale")]
        [TestCase("epoch")]
        public void DisplayScaleAndConnectionEpochRemainHardGuards(string change)
        {
            CreateSource(false);
            Select(_grab.TargetGrabbable);
            if (change == "scale") _model.visualScale = 5;
            else
            {
                object transport = typeof(ArmPiTelemetryClient).GetField("_transport", Private).GetValue(_telemetry);
                transport.GetType().GetField("Epoch").SetValue(transport, 2);
            }
            Update();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(BufferedPacket().IsNeutral, Is.True);
        }

        [Test]
        public void LocalValidatedRemainsTheExplicitDefaultAndRetainsItsIkDiagnosticGate()
        {
            Assert.That(new GameObject("default policy").AddComponent<ArmPiEndEffectorGrabController>().targetPolicy,
                Is.EqualTo(ArmPiCartesianTargetPolicy.LocalValidated));
            UnityEngine.Object.DestroyImmediate(GameObject.Find("default policy"));
            _grab.targetPolicy = ArmPiCartesianTargetPolicy.LocalValidated;
            RefreshTelemetry(ikBlocked: true);
            Update();
            Assert.That(_grab.UsesRobotNearest || _grab.Ready, Is.False);
            _grab.targetPolicy = ArmPiCartesianTargetPolicy.RobotNearest;
            Update();
            Assert.That(_grab.Ready, Is.True, _grab.Status);
        }

        private void RefreshTelemetry(bool includeCurrent = true, bool ikBlocked = false, bool fault = false)
        {
            string status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\","
                + "\"emergency_stop\":false,\"fault\":" + (fault ? "true" : "false") + ",\"fault_reason\":\"\",\"udp_allowed\":true,"
                + "\"battery_v\":11.8,\"battery_low\":false,\"position_source\":\"commanded\",\"arm_initialized\":true,"
                + "\"arm_mode\":\"hold\",\"arm_moving\":false,\"arm_ik_blocked\":" + (ikBlocked ? "true" : "false")
                + ",\"arm_last_target_result\":\"none\",\"arm_target\":" + TargetJson(ReportedGoal)
                + (includeCurrent ? ",\"arm_current\":" + TargetJson(Seed) : "") + "}";
            // Deliberate positive-elbow branch and mismatched fixed wrist. A
            // RobotNearest seed comes from arm_current, never local joint FK.
            const string joints = "{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":0}},"
                + "\"name\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"r_joint\"],"
                + "\"position\":[0,0.5235987755982988,0.6,-1.7592918860102842,0.2,-1.1519173063162573]}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(status, out ArmPiRuntimeStatus parsedStatus), Is.True, status);
            Assert.That(ArmPiTelemetryParser.TryParseJointStates(joints, out ArmPiJointState parsedJoints), Is.True);
            Property(_telemetry, "Status", parsedStatus);
            Property(_telemetry, "JointStates", parsedJoints);
            Property(_telemetry, "LastStatusTime", ReceiptNow);
            Property(_telemetry, "LastJointStatesTime", ReceiptNow);
            Field(_telemetry, "_statusEpoch", 1);
            Field(_telemetry, "_jointEpoch", 1);
        }

        private static string TargetJson(ArmPiCartesianTarget t) => "{\"x\":" + Number(t.X) + ",\"y\":" + Number(t.Y)
            + ",\"z\":" + Number(t.Z) + ",\"pitch\":" + Number(t.Pitch) + ",\"gripper\":" + Number(t.Gripper) + "}";
        private static string Number(double value) => value.ToString("R", CultureInfo.InvariantCulture);
        private void NeutralAck()
        {
            ArmPiV3Packet p = _client.Session.ArmCommand(Now, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = p.Sequence, accepted = true, reason = "ok", state = "idle" }, Now, .3), Is.True);
        }

        private void CreateSource(bool hand)
        {
            _sourceObject = new GameObject("Nearest tracked source");
            if (hand)
            {
                _hand = _sourceObject.AddComponent<ArmPiGrabHandPoseSource>();
                var interactor = _sourceObject.AddComponent<HandGrabInteractor>();
                interactor.InjectHand(_hand);
                _interactor = interactor;
            }
            else
            {
                _controller = _sourceObject.AddComponent<ArmPiGrabControllerPoseSource>();
                _interactor = _sourceObject.AddComponent<GrabInteractor>();
                var selector = new GameObject("Controller selector");
                selector.transform.SetParent(_sourceObject.transform, false);
                selector.AddComponent<ControllerSelector>().InjectController(_controller);
            }
            SetPose(new Pose(_grab.TargetHandle.position + new Vector3(.04f, .06f, -.03f), _owner.transform.rotation));
        }

        private Pose SourcePose => _hand != null ? _hand.pose : _controller.pose;
        private void SetPose(Pose value) { if (_hand != null) _hand.pose = value; else _controller.pose = value; }
        private void Select(Grabbable target, bool confirmSeed = true)
        {
            target.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Hover, SourcePose, _interactor));
            target.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Select, SourcePose, _interactor));
            if (confirmSeed && _client.Session.Arm.Armed && _grab.UsesRobotNearest)
            {
                AcceptActive(BufferedPacket());
                Update();
            }
        }

        private void AcceptActive(ArmPiV3Packet packet) => Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack {
            protocol = 3, type = "ack", client_id = _client.Session.ClientId, sequence = packet.Sequence,
            accepted = true, reason = "ok", state = "active" }, Now, .3), Is.True);
        private void Release(Grabbable target) => target.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Unselect, SourcePose, _interactor));
        private void MoveTcp(ArmPiCartesianTarget target)
        {
            Pose pose = SourcePose;
            var delta = new Vector3((float)-(target.Y - Seed.Y), (float)(target.Z - Seed.Z), (float)(target.X - Seed.X));
            pose.position += _owner.transform.TransformVector(delta * _model.visualScale);
            SetPose(pose);
            Update();
        }
        private void Update() => Lifecycle(_grab, "Update");
        private static void Prepare(Grabbable target)
        {
            Lifecycle(target, "Awake");
            var locker = target.GetComponent<RigidbodyKinematicLocker>() ?? target.gameObject.AddComponent<RigidbodyKinematicLocker>();
            Lifecycle(locker, "Awake");
        }
        private static void Field(object target, string name, object value) => target.GetType().GetField(name, Private).SetValue(target, value);
        private static void Property(object target, string name, object value) => target.GetType().GetProperty(name).GetSetMethod(true).Invoke(target, new[] { value });
        private static void Lifecycle(object target, string method) => target.GetType().GetMethod(method, Private).Invoke(target, null);
        private ArmPiV3Packet BufferedPacket()
        {
            bool active = (bool)typeof(ArmPiV3Transport).GetField("_armActive", Private).GetValue(_client.Transport);
            return (ArmPiV3Packet)typeof(ArmPiV3Transport).GetMethod("ArmPacket", Private).Invoke(_client.Transport, new object[] { Now, active });
        }
        [Serializable]
        private sealed class Wire { public string type; public bool control_active; public double x, y, z, pitch, gripper; }
        private ArmPiV3Packet AssertWire(ArmPiCartesianTarget expected, double tolerance = 2e-7)
        {
            ArmPiV3Packet packet = BufferedPacket();
            Assert.That(packet.IsNeutral, Is.False, _grab.Status);
            Wire wire = JsonUtility.FromJson<Wire>(packet.Json);
            Assert.That(wire.type, Is.EqualTo("arm_command"));
            Assert.That(wire.control_active, Is.True);
            AssertTarget(new ArmPiCartesianTarget(wire.x, wire.y, wire.z, wire.pitch, wire.gripper), expected, tolerance);
            return packet;
        }
        private static void AssertTarget(ArmPiCartesianTarget actual, ArmPiCartesianTarget expected, double tolerance = 1e-10)
        {
            Assert.That(actual.X, Is.EqualTo(expected.X).Within(tolerance));
            Assert.That(actual.Y, Is.EqualTo(expected.Y).Within(tolerance));
            Assert.That(actual.Z, Is.EqualTo(expected.Z).Within(tolerance));
            Assert.That(actual.Pitch, Is.EqualTo(expected.Pitch).Within(tolerance));
            Assert.That(actual.Gripper, Is.EqualTo(expected.Gripper).Within(tolerance));
        }
    }
}
