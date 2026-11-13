using System;
using System.Diagnostics;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using Oculus.Interaction.Input;
using UnityEngine;

namespace PuppyPi.Tests
{
    public sealed class ArmPiGrabControllerPoseSource : MonoBehaviour, IController
    {
        public bool valid = true;
        public Pose pose = Pose.identity;
        public Handedness Handedness => Handedness.Right;
        public float Scale => 1;
        public bool IsConnected => valid;
        public bool IsPoseValid => valid;
        public ControllerInput ControllerInput => default;
        public bool TryGetPose(out Pose value) { value = pose; return valid; }
        public bool TryGetPointerPose(out Pose value) { value = pose; return valid; }
        public bool IsButtonUsageAnyActive(ControllerButtonUsage usage) => false;
        public bool IsButtonUsageAllActive(ControllerButtonUsage usage) => false;
        public event Action WhenUpdated { add { } remove { } }
    }

    public sealed class ArmPiGrabHandPoseSource : MonoBehaviour, IHand
    {
        public bool valid = true;
        public bool confidence = true;
        public Pose pose = Pose.identity;
        public Handedness Handedness => Handedness.Right;
        public bool IsConnected => valid;
        public bool IsHighConfidence => valid && confidence;
        public bool IsTrackedDataValid => valid;
        public bool IsDominantHand => true;
        public bool IsPointerPoseValid => valid;
        public float Scale => 1;
        public int CurrentDataVersion => 1;
        public bool GetFingerIsPinching(HandFinger finger) => false;
        public bool GetIndexFingerIsPinching() => false;
        public bool GetFingerIsHighConfidence(HandFinger finger) => IsHighConfidence;
        public float GetFingerPinchStrength(HandFinger finger) => 0;
        public bool GetPointerPose(out Pose value) { value = pose; return valid; }
        public bool GetRootPose(out Pose value) { value = pose; return valid; }
        public bool GetJointPose(HandJointId joint, out Pose value) { value = pose; return valid; }
        public bool GetJointPoseLocal(HandJointId joint, out Pose value) { value = Pose.identity; return false; }
        public bool GetJointPoseFromWrist(HandJointId joint, out Pose value) { value = Pose.identity; return false; }
        public bool GetPalmPoseLocal(out Pose value) { value = Pose.identity; return false; }
        public bool GetJointPosesLocal(out ReadOnlyHandJointPoses value) { value = default; return false; }
        public bool GetJointPosesFromWrist(out ReadOnlyHandJointPoses value) { value = default; return false; }
        public event Action WhenHandUpdated { add { } remove { } }
    }

    public sealed class ArmPiEndEffectorGrabTests
    {
        private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        private GameObject _owner, _sourceObject;
        private ArmPiV3Client _client;
        private ArmPiTelemetryClient _telemetry;
        private ArmPiRobotModel _model;
        private ArmPiEndEffectorGrabController _grab;
        private Component _interactor;
        private ArmPiGrabControllerPoseSource _controllerSource;
        private ArmPiGrabHandPoseSource _handSource;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        [SetUp]
        public void Setup()
        {
            _owner = new GameObject("ArmPi end-effector fixture");
            _client = _owner.AddComponent<ArmPiV3Client>();
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            // ConnectTo only configures transport; no Tick/socket or network is used by this fixture.
            _telemetry = _owner.AddComponent<ArmPiTelemetryClient>();
            Type transportType = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            object transport = Activator.CreateInstance(transportType, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            transportType.GetField("Connected").SetValue(transport, true);
            transportType.GetField("Epoch").SetValue(transport, 1);
            Field(_telemetry, "_transport", transport);
            RefreshTelemetry();
            _model = _owner.AddComponent<ArmPiRobotModel>();
            _model.visualScale = 4;
            _grab = _owner.AddComponent<ArmPiEndEffectorGrabController>();
            _grab.client = _client;
            _grab.telemetry = _telemetry;
            _grab.robotModel = _model;
            _grab.EnsureHandle();
            Lifecycle(_grab.TargetGrabbable, "Awake");
            // Runtime AddComponent invokes this SDK Awake before the first kinematic
            // lock. EditMode fixture components need their real lifecycle invoked.
            var locker = _grab.TargetHandle.gameObject.AddComponent<RigidbodyKinematicLocker>();
            Lifecycle(locker, "Awake");
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.True, _grab.Status);
        }

        [TearDown]
        public void Cleanup()
        {
            if (_owner != null) UnityEngine.Object.DestroyImmediate(_owner);
            if (_sourceObject != null) UnityEngine.Object.DestroyImmediate(_sourceObject);
        }

        private static void Field(object target, string name, object value) => target.GetType().GetField(name, Private).SetValue(target, value);
        private static void Property(object target, string name, object value) => target.GetType().GetProperty(name).GetSetMethod(true).Invoke(target, new[] { value });
        private static void Lifecycle(object target, string method, params object[] arguments) =>
            target.GetType().GetMethod(method, Private).Invoke(target, arguments);

        private void RefreshTelemetry(double q2 = 0.5235987755982988, double fraction = 0, double wrist = 0)
        {
            const string status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":11.8,\"battery_low\":false," +
                "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"}";
            double gripperRad = (75 + fraction * 375 - 500) * Math.PI / 750;
            string joints = "{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":0}}," +
                "\"name\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"r_joint\"]," +
                "\"position\":[0," + q2.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                ",-1.361356816555577,-1.7592918860102842," + wrist.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                gripperRad.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "]}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(status, out ArmPiRuntimeStatus parsedStatus), Is.True);
            Assert.That(ArmPiTelemetryParser.TryParseJointStates(joints, out ArmPiJointState parsedJoints), Is.True);
            Property(_telemetry, "Status", parsedStatus);
            Property(_telemetry, "JointStates", parsedJoints);
            double now = (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
            Property(_telemetry, "LastStatusTime", now);
            Property(_telemetry, "LastJointStatesTime", now);
            Field(_telemetry, "_statusEpoch", 1);
            Field(_telemetry, "_jointEpoch", 1);
        }

        private void NeutralAck()
        {
            ArmPiV3Session session = _client.Session;
            ArmPiV3Packet packet = session.ArmCommand(Now, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "idle", emergency_stop = false }, Now, .3), Is.True);
        }

        private void CreateSource(bool hand)
        {
            _sourceObject = new GameObject("Tracked input fixture");
            if (hand)
            {
                _handSource = _sourceObject.AddComponent<ArmPiGrabHandPoseSource>();
                var interactor = _sourceObject.AddComponent<HandGrabInteractor>();
                interactor.InjectHand(_handSource);
                _interactor = interactor;
            }
            else
            {
                _controllerSource = _sourceObject.AddComponent<ArmPiGrabControllerPoseSource>();
                var interactor = _sourceObject.AddComponent<GrabInteractor>();
                var selectorObject = new GameObject("Controller selector");
                selectorObject.transform.SetParent(_sourceObject.transform, false);
                selectorObject.AddComponent<ControllerSelector>().InjectController(_controllerSource);
                _interactor = interactor;
            }
            SetPose(new Pose(_grab.TargetHandle.position + new Vector3(.08f, .04f, -.06f), Quaternion.identity));
        }

        private Pose SourcePose => _handSource != null ? _handSource.pose : _controllerSource.pose;
        private void SetPose(Pose value) { if (_handSource != null) _handSource.pose = value; else _controllerSource.pose = value; }

        [Serializable]
        private sealed class CartesianWireTarget
        {
            public string type;
            public bool control_active;
            public double x, y, z, pitch, gripper;
        }

        private ArmPiV3Packet BufferedArmPacket()
        {
            // Exercise the same buffered target and active flag that SendChannel
            // uses, without opening a socket or ticking the network transport.
            ArmPiV3Transport transport = _client.Transport;
            bool active = (bool)typeof(ArmPiV3Transport).GetField("_armActive", Private).GetValue(transport);
            return (ArmPiV3Packet)typeof(ArmPiV3Transport).GetMethod("ArmPacket", Private)
                .Invoke(transport, new object[] { Now, active });
        }

        private void AssertActiveValidatedTarget(double expectedGripper)
        {
            Assert.That(_grab.Grabbed && _grab.TrackingValid && _client.Session.Arm.Armed &&
                _client.Session.Arm.NeutralConfirmed, Is.True, _grab.Status);
            Assert.That(_grab.TargetGrabbable.SelectingPointsCount, Is.EqualTo(1),
                "A local geometric limit must preserve the actual SDK pointer owner");
            ArmPiCartesianTarget applied = _grab.PreviewTarget.Value;
            ArmPiV3Packet packet = BufferedArmPacket();
            Assert.That(packet.IsNeutral, Is.False, "A valid held target must keep its active watchdog stream");
            CartesianWireTarget wire = JsonUtility.FromJson<CartesianWireTarget>(packet.Json);
            Assert.That(wire.type, Is.EqualTo("arm_command"));
            Assert.That(wire.control_active, Is.True);
            Assert.That(wire.x, Is.EqualTo(applied.X).Within(1e-12));
            Assert.That(wire.y, Is.EqualTo(applied.Y).Within(1e-12));
            Assert.That(wire.z, Is.EqualTo(applied.Z).Within(1e-12));
            Assert.That(wire.pitch, Is.EqualTo(applied.Pitch).Within(1e-12));
            Assert.That(wire.gripper, Is.EqualTo(expectedGripper).Within(1e-12));
            Assert.That(_grab.workspace.Contains(new ArmPiVector3(wire.x, wire.y, wire.z)), Is.True,
                "The requested out-of-bounds pose must never become the buffered wire target");
            Assert.That(wire.pitch, Is.InRange(-Math.PI, Math.PI));
            Assert.That(_model.kinematics.Inverse(wire.x, wire.y, wire.z, wire.pitch, new double[4]),
                Is.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack",
                client_id = _client.Session.ClientId, sequence = packet.Sequence, accepted = true,
                reason = "ok", state = "active", emergency_stop = false }, Now, .3), Is.True);
        }

        private Pose ConstrainForward()
        {
            Pose outside = SourcePose;
            outside.position += Vector3.forward * 10;
            SetPose(outside);
            RefreshTelemetry();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.LocallyConstrained, Is.True, _grab.Status);
            Assert.That(_grab.LimitReason, Is.Not.Null.And.Not.Empty);
            return outside;
        }

        private void Select()
        {
            _grab.TargetGrabbable.ProcessPointerEvent(new PointerEvent(41, PointerEventType.Hover, SourcePose, _interactor));
            _grab.TargetGrabbable.ProcessPointerEvent(new PointerEvent(41, PointerEventType.Select, SourcePose, _interactor));
        }
        private void Release() => _grab.TargetGrabbable.ProcessPointerEvent(new PointerEvent(41, PointerEventType.Unselect, SourcePose, _interactor));

        [TestCase(false)]
        [TestCase(true)]
        public void BothRealMetaSourceTypesUseRelativeOffsetAndFreshFeedbackOnRegrab(bool hand)
        {
            CreateSource(hand);
            var initial = _grab.PreviewTarget.Value;
            Vector3 displayed = _grab.TargetHandle.position;
            Vector3 gripperControlPosition = _grab.GripperHandles.Root.transform.position;
            Assert.That(_grab.TargetHandle.GetComponent<HandGrabInteractable>().PointableElement, Is.SameAs(_grab.TargetGrabbable));
            Assert.That(_grab.TargetHandle.GetComponent<GrabInteractable>().PointableElement, Is.SameAs(_grab.TargetGrabbable));
            Assert.That(_grab.TargetHandle.GetComponent<Rigidbody>().isKinematic, Is.True);
            foreach (Collider collider in _grab.TargetHandle.GetComponentsInChildren<Collider>()) Assert.That(collider.isTrigger, Is.True);
            Select();
            Assert.That(_grab.Grabbed && _grab.TrackingValid && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(Vector3.Distance(_grab.TargetHandle.position, displayed), Is.LessThan(1e-6));
            Assert.That(_grab.PreviewTarget.Value.Pitch, Is.EqualTo(initial.Pitch).Within(1e-12));
            Pose moved = SourcePose;
            moved.position += new Vector3(.008f, 0, 0);
            SetPose(moved);
            Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.Y, Is.EqualTo(initial.Y - .002).Within(1e-6), "display scaling is divided exactly once");
            Assert.That(Vector3.Distance(_grab.GripperHandles.Root.transform.position, gripperControlPosition), Is.LessThan(.00001f),
                "The separate gripper control must not follow the moving TCP target");
            Assert.That(_grab.LastTrackedPose.Value.position, Is.EqualTo(moved.position));
            Assert.That(_grab.CanSetGripper, Is.True);
            _grab.SetGripper(1);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(1));
            Release();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            NeutralAck();
            Lifecycle(_grab, "Update");
            SetPose(new Pose(SourcePose.position + Vector3.one * .2f, Quaternion.identity));
            Select();
            Assert.That(_grab.PreviewTarget.Value.X, Is.EqualTo(initial.X).Within(1e-12));
            Assert.That(_grab.PreviewTarget.Value.Y, Is.EqualTo(initial.Y).Within(1e-12));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(initial.Gripper));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void TrackingLossBlocksHeldInputThroughRecoveryUntilReleaseAndFreshGrab(bool hand)
        {
            CreateSource(hand);
            Select();
            if (hand) _handSource.confidence = false; else _controllerSource.valid = false;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_grab.TrackingValid, Is.False);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            if (hand) _handSource.confidence = true; else _controllerSource.valid = true;
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "recovered tracking may not rearm a held grab");
            Release();
            NeutralAck();
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("OnApplicationFocus", false)]
        [TestCase("OnApplicationPause", true)]
        public void FocusAndPauseRequireNewGrabAfterRecovery(string method, bool blockedValue)
        {
            CreateSource(false);
            Select();
            Lifecycle(_grab, method, blockedValue);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Lifecycle(_grab, method, !blockedValue);
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
        }

        [Test]
        public void RobotInterpolationIkFailureNeutralizesAndRequiresRecoveryReleaseAndFreshGrab()
        {
            CreateSource(false);
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True);
            Property(_telemetry.Status, "ArmIkBlocked", true);
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Status, Does.Contain("Robot interpolation IK blocked"));
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            NeutralAck();
            Assert.That(_grab.Ready, Is.False, "An IK-blocked robot must not offer a fresh grab");
            RefreshTelemetry();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "Clearing the robot flag cannot recover a held grab");
            Release();
            NeutralAck();
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        private ArmPiIkRecoveryGate Recovery => (ArmPiIkRecoveryGate)typeof(ArmPiEndEffectorGrabController)
            .GetField("_ikRecovery", Private).GetValue(_grab);

        private void BlockedTelemetry()
        {
            RefreshTelemetry();
            Property(_telemetry.Status, "ArmIkBlocked", true);
        }

        private ArmPiCartesianTarget BeginBoundedRecovery(bool hand, bool select = true)
        {
            CreateSource(hand); Select();
            BlockedTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck();
            BlockedTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.False, "Neutral ACK alone cannot reuse pre-ACK robot feedback");
            BlockedTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(Recovery.Ready && _grab.Ready, Is.True, _grab.Status);
            if (select)
            {
                Select();
                Assert.That(Recovery.Active && _client.Session.Arm.Armed, Is.True, _grab.Status);
            }
            return _grab.PreviewTarget.Value;
        }

        [TestCase(false)]
        [TestCase(true)]
        public void RecoveryPreparationCannotBeReusedAfterFrameOrDisplayScaleChangesBeforeSelection(bool scale)
        {
            BeginBoundedRecovery(false, select: false);
            if (scale) _model.visualScale += 1;
            else _owner.transform.position += Vector3.right * .1f;
            Select();
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed || Recovery.Active, Is.False);
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);
        }

        [Test]
        public void CentralRecoveryRejectsChangedFixedWristEvenWhenTheClearReportArrives()
        {
            BeginBoundedRecovery(false);
            Pose start = SourcePose;
            SetPose(new Pose(start.position + Vector3.up * .01f, start.rotation));
            Lifecycle(_grab, "Update");
            ArmPiV3Packet packet = BufferedArmPacket();
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "active" }, Now, .3), Is.True);
            RefreshTelemetry(wrist: .2);
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed || Recovery.Active, Is.False);
            Assert.That(_grab.Status, Does.Contain("Fixed wrist"));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void IkRecoveryUsesOneSmallFrozenTargetAndNeedsAckThenNewClearStatusBeforeContinuing(bool hand)
        {
            ArmPiCartesianTarget seed = BeginBoundedRecovery(hand);
            Pose start = SourcePose;
            SetPose(new Pose(start.position + Vector3.up * (.02f * _model.visualScale), start.rotation));
            Lifecycle(_grab, "Update");
            Assert.That(Recovery.ProbeFrozen, Is.True, _grab.Status);
            ArmPiCartesianTarget probe = _grab.PreviewTarget.Value;
            double distance = new ArmPiVector3(probe.X - seed.X, probe.Y - seed.Y, probe.Z - seed.Z).Length;
            Assert.That(distance, Is.GreaterThan(0).And.LessThanOrEqualTo(.005000001));
            Assert.That(_model.kinematics.Inverse(probe.X, probe.Y, probe.Z, probe.Pitch, new double[4]), Is.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(_grab.CanSetGripper, Is.False, "Panel actions cannot replace the pending probe");
            _grab.SetGripper(1);
            SetPose(new Pose(start.position + Vector3.up * 2, Quaternion.Euler(50, 10, 0)));
            Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value, Is.EqualTo(probe));
            ArmPiV3Packet packet = BufferedArmPacket();
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "active" }, Now, .3), Is.True);
            RefreshTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(Recovery.ProbeFrozen, Is.True, "ACK needs a later status and joint receipt");
            RefreshTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(Recovery.Active, Is.False);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(_grab.PreviewTarget.Value.X, Is.EqualTo(probe.X).Within(1e-9));
            Assert.That(_grab.PreviewTarget.Value.Z, Is.EqualTo(probe.Z).Within(1e-9), "Hand motion during the wait must not jump the target");
            BlockedTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "A later failure must stop this same grab again");
        }

        [TestCase(false)]
        [TestCase(true)]
        public void PendingIkRecoveryStillStopsImmediatelyOnTrackingLoss(bool hand)
        {
            BeginBoundedRecovery(hand);
            Pose start = SourcePose;
            SetPose(new Pose(start.position + Vector3.up * .01f, start.rotation));
            Lifecycle(_grab, "Update");
            Assert.That(Recovery.ProbeFrozen, Is.True);
            if (hand) _handSource.valid = false; else _controllerSource.valid = false;
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(Recovery.Active, Is.False);
        }

        [TestCase("timeout")]
        [TestCase("rejected")]
        [TestCase("stale")]
        [TestCase("frame")]
        [TestCase("fault")]
        [TestCase("uninitialized")]
        public void PendingCartesianRecoveryCannotContinueAfterItsConfirmationOrSafetyConditionsFail(string failure)
        {
            BeginBoundedRecovery(false);
            Pose start = SourcePose;
            SetPose(new Pose(start.position + Vector3.up * .01f, start.rotation));
            Lifecycle(_grab, "Update");
            Assert.That(Recovery.ProbeFrozen, Is.True);
            if (failure == "timeout")
                Recovery.Tick(Now + ArmPiIkRecoveryGate.ProbeTimeoutSeconds + .1, true,
                    _client.Session.Arm.LastAckSequence, false, _telemetry.LastStatusTime, _telemetry.LastJointStatesTime);
            else if (failure == "rejected")
            {
                ArmPiV3Packet packet = BufferedArmPacket();
                Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                    sequence = packet.Sequence, accepted = false, reason = "ik_unreachable", state = "active" }, Now, .3), Is.True);
            }
            else if (failure == "stale") Field(_telemetry, "_jointEpoch", 0);
            else if (failure == "frame") _owner.transform.position += Vector3.up * .1f;
            else if (failure == "fault") Property(_telemetry.Status, "Fault", true);
            else Property(_telemetry.Status, "ArmInitialized", false);
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed || Recovery.Active, Is.False, _grab.Status);
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);
        }

        [Test]
        public void IkRecoveryCannotPrepareFromAnInvalidReportedSeed()
        {
            CreateSource(false); Select(); BlockedTelemetry(); Lifecycle(_grab, "Update");
            Release(); NeutralAck();
            for (int i = 0; i < 3; i++)
            {
                RefreshTelemetry(q2: 3);
                Property(_telemetry.Status, "ArmIkBlocked", true);
                Lifecycle(_grab, "Update");
            }
            Assert.That(Recovery.Ready || _grab.Ready || _client.Session.Arm.Armed, Is.False);
            Assert.That(_grab.TargetHandle.GetComponentInChildren<Renderer>().enabled, Is.True,
                "Invalid seed disables control while finite pose presentation remains visible");
        }

        [Test]
        public void StaleIdleFeedbackKeepsLastDisplayAndDisablesInputUntilFreshGrab()
        {
            CreateSource(false);
            Vector3 lastTcp = _grab.TargetHandle.position;
            Vector3 lastGripper = _grab.GripperHandles.Root.transform.position;
            Assert.That(_grab.TargetHandle.GetComponentInChildren<Renderer>().enabled, Is.True);
            Field(_telemetry, "_jointEpoch", 0);
            Lifecycle(_grab, "Update");
            Assert.That(_grab.TargetHandle.gameObject.activeSelf, Is.True);
            foreach (Renderer renderer in _grab.TargetHandle.GetComponentsInChildren<Renderer>())
                Assert.That(renderer.enabled, Is.True);
            foreach (Canvas canvas in _grab.TargetHandle.GetComponentsInChildren<Canvas>())
                Assert.That(canvas.enabled, Is.True);
            Assert.That(_grab.TargetHandle.position, Is.EqualTo(lastTcp));
            Assert.That(_grab.GripperHandles.Root.transform.position, Is.EqualTo(lastGripper));
            Assert.That(_grab.Ready || _client.Session.Arm.Armed, Is.False);
            foreach (Collider collider in _grab.TargetHandle.GetComponentsInChildren<Collider>()) Assert.That(collider.enabled, Is.False);
            foreach (Collider collider in _grab.GripperHandles.Root.GetComponentsInChildren<Collider>()) Assert.That(collider.enabled, Is.False);
            foreach (Renderer renderer in _grab.GripperHandles.Root.GetComponentsInChildren<Renderer>()) Assert.That(renderer.enabled, Is.True);
            RefreshTelemetry();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.TargetHandle.GetComponentInChildren<Renderer>().enabled, Is.True);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void FiniteOutOfEnvelopeFeedbackUpdatesTcpAndGripperDisplayWithoutEnablingControl()
        {
            CreateSource(false);
            ArmPiCartesianTarget command = _grab.PreviewTarget.Value;
            RefreshTelemetry(-1, .8);
            Lifecycle(_grab, "Update");
            ArmPiVector3 raw = _model.kinematics.Forward(new[] { 0.0, -1, -1.361356816555577, -1.7592918860102842 }, out _);
            ArmPiVector3 local = ArmPiFrames.ModelLocalFromRos(raw, _model.visualScale);
            Assert.That(Vector3.Distance(_grab.TargetHandle.localPosition,
                new Vector3((float)local.X, (float)local.Y, (float)local.Z)), Is.LessThan(1e-6));
            Assert.That(_grab.TargetHandle.GetComponentInChildren<Renderer>().enabled, Is.True);
            Assert.That(_grab.GripperHandles.LeftGrabbable.GetComponent<Renderer>().enabled, Is.True);
            Assert.That(_grab.GripperHandles.LeftGrabbable.transform.localPosition.x, Is.EqualTo(-(.015 + .04 * .2)).Within(1e-6));
            Assert.That(_grab.Ready || _client.Session.Arm.Armed, Is.False);
            Assert.That(_grab.PreviewTarget.Value.X, Is.EqualTo(command.X), "raw presentation cannot become a command target");
            foreach (Collider collider in _grab.TargetHandle.GetComponentsInChildren<Collider>()) Assert.That(collider.enabled, Is.False);
            foreach (Collider collider in _grab.GripperHandles.Root.GetComponentsInChildren<Collider>()) Assert.That(collider.enabled, Is.False);
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);
            RefreshTelemetry(); NeutralAck(); Lifecycle(_grab, "Update"); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void FkFailureKeepsLastFiniteDisplayButInvalidScaleHidesIt()
        {
            Vector3 lastTcp = _grab.TargetHandle.position;
            _model.kinematics.JointSigns[1] = double.Epsilon;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.TargetHandle.position, Is.EqualTo(lastTcp));
            Assert.That(_grab.TargetHandle.GetComponentInChildren<Renderer>().enabled, Is.True);
            Assert.That(_grab.GripperHandles.LeftGrabbable.GetComponent<Renderer>().enabled, Is.True);
            Assert.That(_grab.Ready || _client.Session.Arm.Armed, Is.False);
            _model.visualScale = float.NaN;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.TargetHandle.GetComponentInChildren<Renderer>().enabled, Is.False);
            Assert.That(_grab.GripperHandles.LeftGrabbable.GetComponent<Renderer>().enabled, Is.False);
        }

        [Test]
        public void UnknownMetaSourceCannotArmEvenWhenItsGameObjectIsActive()
        {
            CreateSource(false);
            _interactor = _sourceObject.transform;
            Select();
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_grab.TrackingValid, Is.False);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void SustainedLocalLimitKeepsValidatedActiveTargetAndSmallReverseRespondsWithoutRegrab(bool hand)
        {
            CreateSource(hand);
            Select();
            _grab.SetGripper(.7);
            Pose outside = ConstrainForward();
            ArmPiCartesianTarget boundary = _grab.PreviewTarget.Value;
            string limitReason = _grab.LimitReason;
            AssertActiveValidatedTarget(.7);

            for (int i = 0; i < 3; i++)
            {
                RefreshTelemetry();
                Lifecycle(_grab, "Update");
                Assert.That(_grab.LocallyConstrained, Is.True, "Stationary ownership at a limit must not flicker to ready");
                Assert.That(_grab.LimitReason, Is.EqualTo(limitReason));
                Assert.That(_grab.PreviewTarget.Value.X, Is.EqualTo(boundary.X).Within(1e-12));
                AssertActiveValidatedTarget(.7);
            }

            outside.position -= Vector3.forward * .008f;
            SetPose(outside);
            RefreshTelemetry();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.X, Is.EqualTo(boundary.X - .002).Within(2e-6),
                "A small reverse must respond immediately rather than undoing ten metres of rejected hand travel");
            Assert.That(_grab.LocallyConstrained, Is.False, _grab.Status);
            Assert.That(_grab.LimitReason, Is.Null.Or.Empty);
            AssertActiveValidatedTarget(.7);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void TrackingLossDuringLocalLimitStillNeedsReleaseNeutralAckAndFreshGrab(bool hand)
        {
            CreateSource(hand);
            Select();
            Pose initial = SourcePose;
            ConstrainForward();
            AssertActiveValidatedTarget(0);
            if (hand) _handSource.confidence = false; else _controllerSource.valid = false;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_grab.TrackingValid, Is.False);
            Assert.That(_grab.LocallyConstrained, Is.False, "A hard tracking failure must supersede the soft limit");
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);

            if (hand) _handSource.confidence = true; else _controllerSource.valid = true;
            SetPose(initial);
            RefreshTelemetry();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "Moving back inside after tracking recovery cannot rearm held input");
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);
            Release();
            NeutralAck();
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("workspace_limit")]
        [TestCase("ik_unreachable")]
        [TestCase("arm_ik_blocked")]
        public void RobotRejectionDuringLocalLimitCannotRecoverAsALocalGeometricLimit(string reason)
        {
            CreateSource(false);
            Select();
            Pose initial = SourcePose;
            ConstrainForward();
            AssertActiveValidatedTarget(0);
            if (reason == "arm_ik_blocked") Property(_telemetry.Status, "ArmIkBlocked", true);
            else
            {
                ArmPiV3Packet packet = BufferedArmPacket();
                Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack",
                    client_id = _client.Session.ClientId, sequence = packet.Sequence, accepted = false,
                    reason = reason, state = "idle", emergency_stop = false }, Now, .3), Is.True);
            }
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_grab.LocallyConstrained, Is.False, "A receiver/path rejection must supersede the local geometric limit");
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);

            SetPose(initial);
            RefreshTelemetry();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "Robot recovery and valid local motion cannot rearm the held pointer");
            Assert.That(BufferedArmPacket().IsNeutral, Is.True);
            Release();
            NeutralAck();
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void DisconnectStaleFeedbackAndModelRescalingInvalidateAnExistingGrab()
        {
            CreateSource(false);
            Select();
            _model.visualScale = 5;
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Select();
            Field(_telemetry, "_jointEpoch", 0);
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.False);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            RefreshTelemetry();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release();
            NeutralAck();
            Select();
            Assert.That(_client.Session.Arm.Armed, Is.True);
            _client.DisconnectSession();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready || _client.Session.Arm.Armed, Is.False);
        }
    }
}
