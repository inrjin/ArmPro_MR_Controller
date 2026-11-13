using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using UnityEditor;
using UnityEngine;

namespace PuppyPi.Tests
{
    public sealed class ArmPiGripperJointTests
    {
        private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        private GameObject _owner, _sourceObject;
        private ArmPiV3Client _client;
        private ArmPiTelemetryClient _telemetry;
        private ArmPiArticulatedModel _target;
        private ArmPiJointGrabController _grab;
        private Component _interactor;
        private ArmPiGrabControllerPoseSource _controller;
        private ArmPiGrabHandPoseSource _hand;
        private Grabbable _jaw;
        private Pose _start;
        private Vector3 _outward;
        private static double Now => Time.realtimeSinceStartupAsDouble;
        private static double Clock => (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;

        [SetUp]
        public void Setup()
        {
            Type builder = Type.GetType("BuildArmPiModel, Assembly-CSharp-Editor", true);
            builder.GetMethod("EnsurePrefab", BindingFlags.Public | BindingFlags.Static).Invoke(null, null);
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/PuppyPi/ArmPi/Prefabs/ArmPiPro.prefab");
            Assert.That(prefab, Is.Not.Null);
            _owner = new GameObject("Exclusive joint gripper fixture");
            _owner.transform.SetPositionAndRotation(new Vector3(.3f, .4f, -.2f), Quaternion.Euler(17, 41, -9));
            _client = _owner.AddComponent<ArmPiV3Client>();
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            // Configure only. No transport Tick, real socket or robot is used.
            _telemetry = _owner.AddComponent<ArmPiTelemetryClient>();
            Type type = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            object transport = Activator.CreateInstance(type, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            type.GetField("Connected").SetValue(transport, true);
            type.GetField("Epoch").SetValue(transport, 1);
            Field(_telemetry, "_transport", transport);
            var instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab, _owner.transform);
            _target = instance.GetComponent<ArmPiArticulatedModel>();
            _target.visualScale = 2;
            _target.SetTargetAppearance(true);
            _target.SynchronizeView();
            _grab = _owner.AddComponent<ArmPiJointGrabController>();
            _grab.client = _client; _grab.telemetry = _telemetry;
            _grab.robotModel = _owner.AddComponent<ArmPiRobotModel>();
            _grab.targetModel = _target;
            _client.Transport.SelectArmMode(ArmPiArmMode.Joint, Now);
            _grab.EnsureHandles();
            foreach (Grabbable handle in _owner.GetComponentsInChildren<Grabbable>(true))
            {
                Lifecycle(handle, "Awake");
                var locker = handle.GetComponent<RigidbodyKinematicLocker>() ?? handle.gameObject.AddComponent<RigidbodyKinematicLocker>();
                Lifecycle(locker, "Awake");
            }
            RefreshTelemetry();
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.True, _grab.Status);
            Assert.That(_grab.GripperHandles, Is.Not.Null);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [TearDown]
        public void Cleanup()
        {
            if (_owner != null) UnityEngine.Object.DestroyImmediate(_owner);
            if (_sourceObject != null) UnityEngine.Object.DestroyImmediate(_sourceObject);
        }

        private static void Field(object target, string name, object value) => target.GetType().GetField(name, Private).SetValue(target, value);
        private static void Property(object target, string name, object value) =>
            target.GetType().GetProperty(name).GetSetMethod(true).Invoke(target, new[] { value });
        private static void Lifecycle(object target, string name, params object[] arguments) =>
            target.GetType().GetMethod(name, Private).Invoke(target, arguments);

        private void RefreshTelemetry(double fraction = .4, double q1 = 0, double q5 = 0, double q2 = 0.5235987755982988)
        {
            const string status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":7.6,\"battery_low\":false," +
                "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\",\"supports_joint_control\":true," +
                "\"joint_command_schema\":\"arm_joint_command_v1\"}";
            ArmMountCalibration calibration = _target.calibration;
            int openServo = calibration != null ? calibration.backendGripperOpenServo : 75;
            int closeServo = calibration != null ? calibration.backendGripperClosedServo : 450;
            double rJoint = (openServo + fraction * (closeServo - openServo) - 500) * .24 * Math.PI / 180;
            string joints = "{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":0}}," +
                "\"name\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"r_joint\"],\"position\":[" +
                q1.ToString("R", CultureInfo.InvariantCulture) + "," + q2.ToString("R", CultureInfo.InvariantCulture) +
                ",-1.361356816555577,-1.7592918860102842," +
                q5.ToString("R", CultureInfo.InvariantCulture) + "," + rJoint.ToString("R", CultureInfo.InvariantCulture) + "]}";
            const string bridge = "{\"op\":\"publish\",\"topic\":\"/armpi_vr_bridge/state\",\"msg\":{\"data\":" +
                "\"{\\\"source\\\":\\\"armpi_vr_bridge\\\",\\\"supports_joint_control\\\":true,\\\"joint_command_schema\\\":\\\"arm_joint_command_v1\\\"}\"}}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(status, out var parsedStatus), Is.True);
            Assert.That(ArmPiTelemetryParser.TryParseJointStates(joints, out var parsedJoints), Is.True);
            Assert.That(ArmPiTelemetryParser.TryParseBridgePublication(bridge, out var capability), Is.True);
            Property(_telemetry, "Status", parsedStatus); Property(_telemetry, "JointStates", parsedJoints);
            Property(_telemetry, "BridgeCapabilities", capability);
            Property(_telemetry, "LastStatusTime", Clock); Property(_telemetry, "LastJointStatesTime", Clock);
            Property(_telemetry, "LastBridgeStateTime", Clock);
            Field(_telemetry, "_statusEpoch", 1); Field(_telemetry, "_jointEpoch", 1); Field(_telemetry, "_bridgeEpoch", 1);
        }

        private void NeutralAck()
        {
            ArmPiV3Packet packet = _client.Session.JointCommand(Now, false, new ArmPiJointTarget(0, .5, -1, 0, .5));
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "idle", emergency_stop = false }, Now, .3), Is.True);
        }

        private void Source(bool hand, int side)
        {
            _jaw = side < 0 ? _grab.GripperHandles.LeftGrabbable : _grab.GripperHandles.RightGrabbable;
            _sourceObject = new GameObject("Tracked jaw source");
            if (hand)
            {
                _hand = _sourceObject.AddComponent<ArmPiGrabHandPoseSource>();
                var interactor = _sourceObject.AddComponent<HandGrabInteractor>();
                interactor.InjectHand(_hand); _interactor = interactor;
            }
            else
            {
                _controller = _sourceObject.AddComponent<ArmPiGrabControllerPoseSource>();
                var interactor = _sourceObject.AddComponent<GrabInteractor>();
                var selector = new GameObject("Controller selector"); selector.transform.SetParent(_sourceObject.transform, false);
                selector.AddComponent<ControllerSelector>().InjectController(_controller); _interactor = interactor;
            }
            _start = new Pose(_jaw.transform.position + new Vector3(.013f, .006f, -.009f), Quaternion.Euler(11, 23, 37));
            _outward = _grab.GripperHandles.OpeningAxisWorld * side;
            SetPose(_start);
        }

        private Pose SourcePose => _hand != null ? _hand.pose : _controller.pose;
        private void SetPose(Pose pose) { if (_hand != null) _hand.pose = pose; else _controller.pose = pose; }
        private void Event(Grabbable target, PointerEventType type, int pointer = 71) =>
            target.ProcessPointerEvent(new PointerEvent(pointer, type, SourcePose, _interactor));
        private void Select()
        {
            Event(_jaw, PointerEventType.Hover); Event(_jaw, PointerEventType.Select);
        }
        private void Move(float modelMetres, Quaternion rotation)
        {
            SetPose(new Pose(_start.position + _outward * modelMetres * _target.VisualScale, rotation));
            Event(_jaw, PointerEventType.Move); Lifecycle(_grab, "Update");
        }
        private void Release() => Event(_jaw, PointerEventType.Unselect);

        [Test]
        public void ActualSdkAwakeAndStartKeepJawsConstrainedAndColliderOwnershipSeparate()
        {
            foreach (Grabbable jaw in new[] { _grab.GripperHandles.LeftGrabbable, _grab.GripperHandles.RightGrabbable })
            {
                Lifecycle(jaw, "Start");
                Assert.That(jaw.GetComponent<GrabFreeTransformer>(), Is.Null,
                    "SDK Awake/Start must preserve an explicit no-op transformer, never generate a free-transform fallback");
                var transformer = typeof(Grabbable).GetField("_oneGrabTransformer", Private).GetValue(jaw) as UnityEngine.Object;
                Assert.That(transformer, Is.Not.Null);
                Assert.That(transformer, Is.InstanceOf<ITransformer>());
                var body = jaw.GetComponent<Rigidbody>();
                Collider[] colliders = body.GetComponentsInChildren<Collider>();
                Assert.That(colliders.Length, Is.EqualTo(1));
                Assert.That(colliders[0].attachedRigidbody, Is.SameAs(body));
                Assert.That(jaw.transform.IsChildOf(_target.GetJointPivot("gripper_base_joint")), Is.False,
                    "jaw collider ownership stays separate from moving mesh branches");
            }
        }

        [TestCase(.1f)]
        [TestCase(1f)]
        [TestCase(4f)]
        public void SeparateControlClearsAllActualQGrabCollidersAtEveryDisplayScale(float scale)
        {
            _target.visualScale = scale;
            RefreshTelemetry(); Lifecycle(_grab, "Update");
            foreach (double fraction in new[] { 0.0, 1.0 })
            {
                Assert.That(_grab.GripperHandles.SetControlFrame(_target.BackendAnchor, scale, fraction), Is.True);
                for (int i = 1; i <= 4; i++)
                {
                    SphereCollider handle = _target.GetJointPivot("joint" + i).Find("Grab Q" + i + " (joint target)").GetComponent<SphereCollider>();
                    Vector3 center = handle.transform.TransformPoint(handle.center);
                    float radius = handle.radius * handle.transform.lossyScale.x;
                    foreach (Grabbable grip in new[] { _grab.GripperHandles.LeftGrabbable, _grab.GripperHandles.RightGrabbable })
                    {
                        BoxCollider collider = grip.GetComponent<BoxCollider>();
                        float gap = Vector3.Distance(center, collider.ClosestPoint(center)) - radius;
                        Assert.That(gap, Is.GreaterThanOrEqualTo(ArmPiGripperGrabHandles.MinimumArmClearanceMetres - .0001f), "Q" + i);
                        Assert.That(collider.transform.TransformVector(Vector3.right * collider.size.x).magnitude,
                            Is.EqualTo(.012f * scale).Within(.00001f));
                    }
                }
            }
            Assert.That(Vector3.Dot(_grab.GripperHandles.OpeningAxisWorld, _target.BackendAnchor.right), Is.GreaterThan(.9999f));
        }

        [Test]
        public void ReportedArmMotionLeavesTheSideControlFixedAndModelPlacementCarriesIt()
        {
            Vector3 initial = _grab.GripperHandles.Root.transform.position;
            Vector3 tcp = _target.Tcp.position;
            RefreshTelemetry(.4, .4); Lifecycle(_grab, "Update");
            Assert.That(Vector3.Distance(_target.Tcp.position, tcp), Is.GreaterThan(.01f));
            Assert.That(Vector3.Distance(_grab.GripperHandles.Root.transform.position, initial), Is.LessThan(.00001f));
            Vector3 local = _target.BackendAnchor.InverseTransformPoint(initial);
            _owner.transform.SetPositionAndRotation(new Vector3(-.2f, .8f, .3f), Quaternion.Euler(5, -20, 0));
            _target.SynchronizeView();
            Lifecycle(_grab, "Update");
            Assert.That(Vector3.Distance(_grab.GripperHandles.Root.transform.position, _target.BackendAnchor.TransformPoint(local)), Is.LessThan(.00001f));
        }

        [Test]
        public void OutOfEnvelopeFeedbackStillUpdatesSeparateGripperDisplayWithoutEnablingSelection()
        {
            double[] command = _grab.PreviewTarget.Value.Positions;
            RefreshTelemetry(.8, q2: -1);
            Lifecycle(_grab, "Update");
            Assert.That(_target.gameObject.activeSelf, Is.False, "the invalid control seed may still hide the target arm preview");
            Assert.That(_grab.GripperHandles.Root.transform.IsChildOf(_target.transform), Is.False);
            Assert.That(_grab.GripperHandles.Root.activeInHierarchy, Is.True, "UI must not inherit the hidden target prefab state");
            Assert.That(_grab.GripperHandles.LeftGrabbable.GetComponent<Renderer>().enabled, Is.True);
            Assert.That(_grab.GripperHandles.LeftGrabbable.transform.localPosition.x,
                Is.EqualTo(-(.015 + .04 * .2)).Within(1e-6));
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(command), "raw feedback cannot replace a validated command target");
            foreach (Collider collider in _grab.GripperHandles.Root.GetComponentsInChildren<Collider>()) Assert.That(collider.enabled, Is.False);
            Assert.That(_client.Session.JointCommand(Now, true, _grab.PreviewTarget.Value).IsNeutral, Is.True);
            RefreshTelemetry(); NeutralAck(); Lifecycle(_grab, "Update");
            Source(false, 1); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("stale")] [TestCase("fk")]
        public void UnavailableFeedbackOrFkKeepsLastJointGripperDisplayAndDisablesSelection(string unavailable)
        {
            Vector3 position = _grab.GripperHandles.Root.transform.position;
            Vector3 jaw = _grab.GripperHandles.LeftGrabbable.transform.localPosition;
            ArmPiRobotModel model = _owner.GetComponent<ArmPiRobotModel>();
            if (unavailable == "stale") Field(_telemetry, "_jointEpoch", 0);
            else model.kinematics.JointSigns[1] = double.Epsilon;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.GripperHandles.Root.activeInHierarchy, Is.True);
            Assert.That(_grab.GripperHandles.LeftGrabbable.GetComponent<Renderer>().enabled, Is.True);
            Assert.That(_grab.GripperHandles.Root.transform.position, Is.EqualTo(position));
            Assert.That(_grab.GripperHandles.LeftGrabbable.transform.localPosition, Is.EqualTo(jaw));
            foreach (Collider collider in _grab.GripperHandles.Root.GetComponentsInChildren<Collider>()) Assert.That(collider.enabled, Is.False);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            _target.visualScale = float.NaN;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.GripperHandles.LeftGrabbable.GetComponent<Renderer>().enabled, Is.False, "an invalid display frame cannot be retained");
        }

        [TestCase(false)] [TestCase(true)]
        public void StaleHeldJawRemainsVisibleButRecoveryStillNeedsReleaseNeutralAndNewGrab(bool hand)
        {
            Source(hand, 1); Select();
            Field(_telemetry, "_jointEpoch", 0); Lifecycle(_grab, "Update");
            Assert.That(_grab.GripperHandles.Root.activeInHierarchy, Is.True);
            Assert.That(_jaw.GetComponent<Renderer>().enabled, Is.True);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            RefreshTelemetry(); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "visible feedback is not permission to resume a held owner");
            Release(); NeutralAck(); Lifecycle(_grab, "Update"); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase(false)] [TestCase(true)]
        public void ExplicitJawIkRecoveryBoundsOpeningFreezesAllAxesAndRebasesAfterConfirmation(bool hand)
        {
            Source(hand, 1); Select();
            Property(_telemetry.Status, "ArmIkBlocked", true); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck();
            for (int receipt = 0; receipt < 2; receipt++)
            {
                RefreshTelemetry(); Property(_telemetry.Status, "ArmIkBlocked", true); Lifecycle(_grab, "Update");
            }
            Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            ArmPiJointTarget seed = _grab.PreviewTarget.Value;
            Move(.04f, _start.rotation);
            ArmPiJointTarget probe = _grab.PreviewTarget.Value;
            Assert.That(seed.Gripper - probe.Gripper, Is.GreaterThan(0).And.LessThan(.05));
            Assert.That(probe.Positions, Is.EqualTo(seed.Positions));
            Move(.2f, Quaternion.Euler(120, 30, 5));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(probe.Gripper));
            ArmPiV3Packet packet = _client.Session.JointCommand(Now, true, probe);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "active", emergency_stop = false }, Now, .3), Is.True);
            Lifecycle(_grab, "Update"); // Observe the active ACK before either confirmation receipt.
            RefreshTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            Move(.2f, _start.rotation);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(probe.Gripper).Within(2e-5), "frozen hand displacement must be discarded");
            Move(.211f, _start.rotation);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(probe.Gripper - .25).Within(2e-5));
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(seed.Positions));
        }

        [TestCase(false, -1)] [TestCase(false, 1)] [TestCase(true, -1)] [TestCase(true, 1)]
        public void EitherSourceAndJawChangesOnlyOpeningWithNoJumpOrRotationCoupling(bool hand, int side)
        {
            Source(hand, side);
            double[] q = _target.BackendAngles;
            Select();
            Assert.That(_grab.Grabbed && _grab.GripperGrabbed && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(_grab.SelectedJoint, Is.EqualTo(-1));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.4).Within(1e-10));
            Assert.That(_grab.CanSetGripper, Is.False, "panel commands cannot compete with a jaw owner");
            Move(.011f, Quaternion.Euler(150, -82, 100));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.15).Within(2e-5), "outward opens either jaw");
            Assert.That(_target.BackendAngles, Is.EqualTo(q).Within(1e-10), "q1..q5 must be frozen even when the source rotates");
            RefreshTelemetry(.9, .01, 0);
            Move(-.011f, Quaternion.Euler(-130, 20, -70));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.65).Within(2e-5), "inward closes relative to the captured fraction");
            Assert.That(_target.BackendAngles, Is.EqualTo(q).Within(1e-10), "newer reported q cannot move a held jaw target");
            ArmPiV3Packet packet = _client.Session.JointCommand(Now, true, _grab.PreviewTarget.Value);
            Assert.That(packet.IsNeutral, Is.False);
            Assert.That(packet.Json, Does.Contain("\"type\":\"arm_joint_command\"").And.Not.Contain("\"x\":").And.Not.Contain("joint_debug"));
            _grab.SetGripper(0);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.65).Within(2e-5));
            Assert.That(_client.Session.Arm.Armed, Is.True);
            Release();
            Assert.That(_grab.Grabbed || _client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
        }

        [Test]
        public void MismatchedFixedWristRefusesJawAndNeverProducesAnActiveJointPacket()
        {
            RefreshTelemetry(.4, 0, .2); Lifecycle(_grab, "Update");
            Source(false, 1); Select();
            Assert.That(_grab.GripperGrabbed, Is.True);
            Assert.That(_grab.Status, Does.Contain("Fixed wrist roll"));
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(_client.Session.JointCommand(Now, true, _grab.PreviewTarget.Value).IsNeutral, Is.True);
            RefreshTelemetry(); NeutralAck(); Move(.011f, _start.rotation);
            Assert.That(_client.Session.Arm.Armed, Is.False, "correcting the profile/feedback cannot recover a held failed grab");
            Release(); NeutralAck(); Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void AnExplicitMatchingNonzeroBackendWristProfileCanUseTheJaw()
        {
            _grab.robotModel.fixedJoint5Radians = .2;
            RefreshTelemetry(.4, 0, .2); Lifecycle(_grab, "Update");
            Source(true, -1); Select(); Move(.011f, Quaternion.Euler(100, 20, -70));
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(_target.BackendAngles[4], Is.EqualTo(.2).Within(1e-10));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.15).Within(2e-5));
        }

        [Test]
        public void NewWristMismatchDuringAJawGrabNeutralizesWithoutChangingCapturedQ()
        {
            Source(false, 1); Select();
            double[] initial = _target.BackendAngles;
            RefreshTelemetry(.4, 0, .2); Move(.011f, _start.rotation);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_target.BackendAngles, Is.EqualTo(initial).Within(1e-10));
            Assert.That(_client.Session.JointCommand(Now, true, _grab.PreviewTarget.Value).IsNeutral, Is.True);
        }

        [Test]
        public void ExplicitGripperServoProfileInitializesTheJawWithoutAnOpeningJump()
        {
            ArmMountCalibration original = _target.calibration;
            ArmMountCalibration profile = UnityEngine.Object.Instantiate(original);
            try
            {
                profile.backendGripperOpenServo = 100;
                profile.backendGripperClosedServo = 400;
                _target.calibration = profile;
                RefreshTelemetry(); Lifecycle(_grab, "Update");
                Source(false, 1); Select();
                Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
                Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.4).Within(1e-10),
                    "the grab baseline must use the same explicit servo profile as the model");
                Move(.011f, _start.rotation);
                Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.15).Within(2e-5));
            }
            finally
            {
                _target.calibration = original;
                UnityEngine.Object.DestroyImmediate(profile);
            }
        }

        [Test]
        public void JawOwnerDisablesQAndOppositeJawAndIgnoresTheirSelectAndRelease()
        {
            Source(false, 1); Select();
            Assert.That(_jaw.GetComponent<GrabInteractable>().enabled, Is.True);
            Grabbable opposite = _grab.GripperHandles.LeftGrabbable;
            Assert.That(opposite.GetComponent<GrabInteractable>().enabled, Is.False);
            Grabbable q = _target.GetJointPivot("joint1").Find("Grab Q1 (joint target)").GetComponent<Grabbable>();
            Assert.That(q.GetComponent<GrabInteractable>().enabled, Is.False);
            Event(q, PointerEventType.Hover); Event(q, PointerEventType.Select); Event(q, PointerEventType.Unselect);
            Event(opposite, PointerEventType.Hover); Event(opposite, PointerEventType.Select); Event(opposite, PointerEventType.Unselect);
            Assert.That(_grab.GripperGrabbed && _client.Session.Arm.Armed, Is.True, "ignored same-pointer events cannot release the jaw owner");
            Assert.That(_grab.SelectedJoint, Is.EqualTo(-1));
            Release(); NeutralAck(); Lifecycle(_grab, "Update");
            Event(q, PointerEventType.Hover); Event(q, PointerEventType.Select);
            Assert.That(_grab.SelectedJoint, Is.EqualTo(0));
            Event(_jaw, PointerEventType.Hover); Event(_jaw, PointerEventType.Select); Event(_jaw, PointerEventType.Unselect);
            Assert.That(_grab.Grabbed && _client.Session.Arm.Armed, Is.True);
            Assert.That(_grab.GripperGrabbed, Is.False, "jaw Select cannot steal a Q owner");
            Assert.That(_grab.SelectedJoint, Is.EqualTo(0));
            Event(q, PointerEventType.Unselect);
        }

        [TestCase(false)] [TestCase(true)]
        public void TrackingLossRequiresReleaseAndNewNeutralConfirmedGrab(bool hand)
        {
            Source(hand, -1); Select(); Move(.011f, _start.rotation);
            if (_hand != null) _hand.confidence = false; else _controller.valid = false;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.GripperGrabbed, Is.True);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            if (_hand != null) _hand.confidence = true; else _controller.valid = true;
            NeutralAck(); Move(-.011f, _start.rotation);
            Assert.That(_client.Session.Arm.Armed, Is.False, "held recovery cannot rearm the jaw");
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.15).Within(2e-5));
            Release(); NeutralAck(); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("_bridgeEpoch")] [TestCase("_statusEpoch")] [TestCase("_jointEpoch")]
        public void StaleCapabilitiesAndFeedbackStopJawUntilRelease(string staleField)
        {
            Source(false, 1); Select(); Field(_telemetry, staleField, 0); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            RefreshTelemetry(); NeutralAck(); Move(.011f, _start.rotation);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck(); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("OnApplicationFocus", false, true)] [TestCase("OnApplicationPause", true, false)]
        public void FocusAndPauseCannotResumeHeldJaw(string lifecycle, bool lost, bool restored)
        {
            Source(false, -1); Select(); Lifecycle(_grab, lifecycle, lost);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Lifecycle(_grab, lifecycle, restored); NeutralAck(); Move(.011f, _start.rotation);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck(); Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void AnchorMovementBlocksJawAndNeutralAckWhileHeldDoesNotRecover()
        {
            Source(false, 1); Select(); _owner.transform.position += new Vector3(.01f, 0, 0);
            Lifecycle(_grab, "Update"); Assert.That(_client.Session.Arm.Armed, Is.False);
            NeutralAck(); Move(.011f, _start.rotation); Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck(); Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void JawSelectedBeforeNeutralAckNeedsASecondFreshSelection()
        {
            Source(false, -1); _client.Transport.RequestNeutral(ArmPiChannel.Arm, Now); Select();
            Assert.That(_grab.GripperGrabbed, Is.True);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            NeutralAck(); Move(.011f, _start.rotation); Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck(); Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Serializable]
        private sealed class LoggedInput { public string arm_input_dof = ""; }

        [Test]
        public void JawOwnershipBlocksModeAndHomeAndIsLoggedAsGripper()
        {
            Source(false, 1); Select();
            var mode = _owner.AddComponent<ArmPiManipulationModeController>();
            mode.client = _client; mode.telemetry = _telemetry; mode.jointInput = _grab;
            Assert.That(mode.SelectMode(ArmPiArmMode.Cartesian), Is.False);
            Assert.That(mode.Mode, Is.EqualTo(ArmPiArmMode.Joint));
            var controller = _owner.AddComponent<ArmPiRobotController>();
            controller.driveClient = _client; controller.telemetry = _telemetry; controller.jointGrab = _grab;
            Assert.That(controller.InputsReleased || controller.CanHome || controller.CanClearStop, Is.False);
            var logger = _owner.AddComponent<ArmPiExperimentLogger>();
            logger.client = _client; logger.telemetry = _telemetry; logger.jointInput = _grab;
            using (var stream = new MemoryStream())
            {
                var writer = new StreamWriter(stream, new UTF8Encoding(false), 1024, true) { AutoFlush = true };
                Field(logger, "_writer", writer); Lifecycle(logger, "Update"); logger.EndTrial();
                string json = Encoding.UTF8.GetString(stream.ToArray()).Split('\n')[0];
                Assert.That(JsonUtility.FromJson<LoggedInput>(json).arm_input_dof, Is.EqualTo("gripper"));
            }
        }
    }
}
