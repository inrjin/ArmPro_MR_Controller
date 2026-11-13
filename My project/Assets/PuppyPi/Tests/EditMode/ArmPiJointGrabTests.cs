using System;
using System.Diagnostics;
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
    public sealed class ArmPiJointGrabTests
    {
        private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        private GameObject _owner, _sourceObject;
        private ArmPiV3Client _client;
        private ArmPiTelemetryClient _telemetry;
        private ArmPiRobotModel _reported;
        private ArmPiArticulatedModel _target;
        private ArmPiJointGrabController _grab;
        private ArmPiGrabControllerPoseSource _controllerSource;
        private ArmPiGrabHandPoseSource _handSource;
        private Component _interactor;
        private Grabbable _selected;
        private int _joint;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        [SetUp]
        public void Setup()
        {
            Type builder = Type.GetType("BuildArmPiModel, Assembly-CSharp-Editor", true);
            builder.GetMethod("EnsurePrefab", BindingFlags.Static | BindingFlags.Public).Invoke(null, null);
            GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/PuppyPi/ArmPi/Prefabs/ArmPiPro.prefab");
            Assert.That(prefab, Is.Not.Null);
            _owner = new GameObject("ArmPi actual joint grab fixture");
            _client = _owner.AddComponent<ArmPiV3Client>();
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            // Configure only: this fixture never ticks the socket transport.
            _telemetry = _owner.AddComponent<ArmPiTelemetryClient>();
            Type type = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            object transport = Activator.CreateInstance(type, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            type.GetField("Connected").SetValue(transport, true);
            type.GetField("Epoch").SetValue(transport, 1);
            Field(_telemetry, "_transport", transport);
            RefreshTelemetry();
            _reported = _owner.AddComponent<ArmPiRobotModel>();
            var instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab, _owner.transform);
            _target = instance.GetComponent<ArmPiArticulatedModel>();
            _target.SetTargetAppearance(true);
            _target.SynchronizeView();
            _grab = _owner.AddComponent<ArmPiJointGrabController>();
            _grab.client = _client; _grab.telemetry = _telemetry;
            _grab.robotModel = _reported; _grab.targetModel = _target;
            _client.Transport.SelectArmMode(ArmPiArmMode.Joint, Now);
            _grab.EnsureHandles();
            foreach (Grabbable handle in _owner.GetComponentsInChildren<Grabbable>(true))
            {
                Lifecycle(handle, "Awake");
                var locker = handle.GetComponent<RigidbodyKinematicLocker>() ?? handle.gameObject.AddComponent<RigidbodyKinematicLocker>();
                Lifecycle(locker, "Awake");
            }
            RefreshTelemetry(); // Prefab/SDK initialization time must not consume the fixture's freshness window.
            NeutralAck();
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.True, _grab.Status);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [TearDown]
        public void Cleanup()
        {
            if (_owner != null) UnityEngine.Object.DestroyImmediate(_owner);
            if (_sourceObject != null) UnityEngine.Object.DestroyImmediate(_sourceObject);
        }

        private static void Field(object target, string name, object value) => target.GetType().GetField(name, Private).SetValue(target, value);
        private static void Property(object target, string name, object value) => target.GetType().GetProperty(name).GetSetMethod(true).Invoke(target, new[] { value });
        private static void Lifecycle(object target, string method) => target.GetType().GetMethod(method, Private).Invoke(target, null);
        private static double Clock => (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;

        private void RefreshTelemetry()
        {
            // Synthetic values from the backend schema fixture; no physical measurement claim.
            const string status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":7.6,\"battery_low\":false," +
                "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\",\"supports_joint_control\":true," +
                "\"joint_command_schema\":\"arm_joint_command_v1\"}";
            const string joints = "{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":0}}," +
                "\"name\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"r_joint\"]," +
                "\"position\":[0,0.5235987755982988,-1.361356816555577,-1.7592918860102842,0,-1.780235837034216]}";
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
            ArmPiV3Packet packet = _client.Session.ArmMode == ArmPiArmMode.Joint ?
                _client.Session.JointCommand(Now, false, new ArmPiJointTarget(0, .5, -1, 0, 0)) :
                _client.Session.ArmCommand(Now, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Accept(packet);
        }
        private void Accept(ArmPiV3Packet packet) => Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack {
            protocol = 3, type = "ack", client_id = _client.Session.ClientId, sequence = packet.Sequence,
            accepted = true, reason = "ok", state = "idle", emergency_stop = false }, Now, .3), Is.True);

        private void Source(bool hand, int joint, float angle = 0)
        {
            _joint = joint;
            _selected = _target.GetJointPivot("joint" + (joint + 1)).Find("Grab Q" + (joint + 1) + " (joint target)").GetComponent<Grabbable>();
            Assert.That(_selected, Is.Not.Null);
            _sourceObject = new GameObject("Actual tracked source for Q" + (joint + 1));
            if (hand)
            {
                _handSource = _sourceObject.AddComponent<ArmPiGrabHandPoseSource>();
                var source = _sourceObject.AddComponent<HandGrabInteractor>(); source.InjectHand(_handSource); _interactor = source;
            }
            else
            {
                _controllerSource = _sourceObject.AddComponent<ArmPiGrabControllerPoseSource>();
                var source = _sourceObject.AddComponent<GrabInteractor>();
                var selector = new GameObject("Tracked controller selector"); selector.transform.SetParent(_sourceObject.transform, false);
                selector.AddComponent<ControllerSelector>().InjectController(_controllerSource); _interactor = source;
            }
            Rotate(angle);
        }
        private Pose SourcePose => _handSource != null ? _handSource.pose : _controllerSource.pose;
        private void Rotate(float degrees)
        {
            Transform pivot = _target.GetJointPivot("joint" + (_joint + 1));
            Pose pose = new Pose(_selected.transform.position + new Vector3(.03f, .02f, -.01f),
                pivot.parent.rotation * Quaternion.AngleAxis(degrees, _target.GetJointAxis("joint" + (_joint + 1))));
            if (_handSource != null) _handSource.pose = pose; else _controllerSource.pose = pose;
        }
        private void Select()
        {
            _selected.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Hover, SourcePose, _interactor));
            _selected.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Select, SourcePose, _interactor));
        }
        private void Release() => _selected.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Unselect, SourcePose, _interactor));

        private ArmPiIkRecoveryGate Recovery => (ArmPiIkRecoveryGate)typeof(ArmPiJointGrabController)
            .GetField("_ikRecovery", Private).GetValue(_grab);
        private void RefreshBlockedTelemetry()
        {
            RefreshTelemetry(); Property(_telemetry.Status, "ArmIkBlocked", true);
        }
        private void BeginJointRecovery(bool hand, bool select = true)
        {
            Source(hand, 0); Select();
            Property(_telemetry.Status, "ArmIkBlocked", true); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "an IK flag rising during an existing grab must stop it");
            Release(); NeutralAck(); RefreshBlockedTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(Recovery.Ready, Is.False, "the neutral ACK must precede both new reports");
            RefreshBlockedTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(Recovery.Ready && _grab.Ready, Is.True, _grab.Status);
            if (select)
            {
                Select();
                Assert.That(Recovery.Active && _client.Session.Arm.Armed, Is.True, _grab.Status);
            }
        }

        [TestCase("mode")]
        [TestCase("moving")]
        [TestCase("state")]
        public void RecoveryReadyCannotArmIfTheRobotStartsMovingBeforeTheNewGrab(string changed)
        {
            BeginJointRecovery(false, select: false);
            if (changed == "mode") Property(_telemetry.Status, "ArmMode", "joint_tracking");
            else if (changed == "moving") Property(_telemetry.Status, "ArmMoving", true);
            else Property(_telemetry.Status, "ArmState", "active");
            Select();
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed || Recovery.Active, Is.False);
        }
        private void AcceptActive(ArmPiV3Packet packet) => Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack {
            protocol = 3, type = "ack", client_id = _client.Session.ClientId, sequence = packet.Sequence,
            accepted = true, reason = "ok", state = "active", emergency_stop = false }, Now, .3), Is.True);

        [TestCase(false)] [TestCase(true)]
        public void ExplicitIkRecoveryFreezesBoundedProbeUntilActiveAckAndNewReportsThenRebasesInput(bool hand)
        {
            BeginJointRecovery(hand);
            ArmPiJointTarget seed = _grab.PreviewTarget.Value;
            Rotate(20); Lifecycle(_grab, "Update");
            ArmPiJointTarget probe = _grab.PreviewTarget.Value;
            Assert.That(Recovery.ProbeFrozen, Is.True);
            Assert.That(probe.Q1 - seed.Q1, Is.GreaterThan(0).And.LessThan(2 * ArmPiKinematics.Deg));
            Assert.That(probe.Gripper, Is.EqualTo(seed.Gripper));
            Rotate(80); Lifecycle(_grab, "Update"); _grab.SetGripper(.9);
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(probe.Positions));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(probe.Gripper));
            Assert.That(_grab.CanSetGripper, Is.False);
            AcceptActive(_client.Session.JointCommand(Now, true, probe)); Lifecycle(_grab, "Update");
            Property(_telemetry.Status, "ArmIkBlocked", false); Lifecycle(_grab, "Update");
            Assert.That(Recovery.ProbeFrozen, Is.True, "flag false with pre-ACK receipts cannot confirm this probe");
            RefreshTelemetry(); Lifecycle(_grab, "Update");
            Assert.That(Recovery.Completed && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(probe.Positions));
            Rotate(81); Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.Q1, Is.EqualTo(probe.Q1 + ArmPiKinematics.Deg).Within(2e-5),
                "hand movement accumulated while frozen must not jump after confirmation");
        }

        [Test]
        public void RecoveryPanelGripperChangeIsBoundedAndFreezesAllJointTargets()
        {
            BeginJointRecovery(false);
            ArmPiJointTarget seed = _grab.PreviewTarget.Value;
            _grab.SetGripper(1);
            ArmPiJointTarget probe = _grab.PreviewTarget.Value;
            Assert.That(Recovery.ProbeFrozen, Is.True);
            Assert.That(probe.Gripper - seed.Gripper, Is.GreaterThan(0).And.LessThan(.05));
            Rotate(30); Lifecycle(_grab, "Update"); _grab.SetGripper(0);
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(seed.Positions));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(probe.Gripper));
        }

        [TestCase("timeout")] [TestCase("rejected")] [TestCase("tracking")]
        [TestCase("stale")] [TestCase("frame")] [TestCase("fault")]
        public void UnconfirmedOrInterruptedRecoveryNeutralizesAndCannotResumeAHeldOwner(string interruption)
        {
            BeginJointRecovery(false); Rotate(5); Lifecycle(_grab, "Update");
            Assert.That(Recovery.ProbeFrozen, Is.True);
            if (interruption == "timeout") typeof(ArmPiIkRecoveryGate).GetField("_probeStartedAt", Private).SetValue(Recovery, Now - 1.1);
            else if (interruption == "tracking") _controllerSource.valid = false;
            else if (interruption == "stale") Field(_telemetry, "_jointEpoch", 0);
            else if (interruption == "frame") { _owner.transform.position += Vector3.right * .1f; _target.SynchronizeView(); }
            else if (interruption == "fault") Property(_telemetry.Status, "Fault", true);
            else
            {
                ArmPiV3Packet packet = _client.Session.JointCommand(Now, true, _grab.PreviewTarget.Value);
                Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                    sequence = packet.Sequence, accepted = false, reason = "ik_unreachable", state = "idle", emergency_stop = false }, Now, .3), Is.True);
            }
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            _controllerSource.valid = true; RefreshTelemetry(); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "fresh reports cannot recover the interrupted held input");
        }

        [Test]
        public void RecoveryPreparedOnAnEarlierEpochCannotArmAfterConnectionChanges()
        {
            Source(false, 0); Select(); Property(_telemetry.Status, "ArmIkBlocked", true); Lifecycle(_grab, "Update");
            Release(); NeutralAck(); RefreshBlockedTelemetry(); Lifecycle(_grab, "Update");
            RefreshBlockedTelemetry(); Lifecycle(_grab, "Update"); Assert.That(Recovery.Ready, Is.True);
            object transport = typeof(ArmPiTelemetryClient).GetField("_transport", Private).GetValue(_telemetry);
            transport.GetType().GetField("Epoch").SetValue(transport, 2);
            Lifecycle(_grab, "Update");
            Assert.That(Recovery.Ready, Is.False);
            NeutralAck();
            for (int observation = 0; observation < 2; observation++)
            {
                RefreshBlockedTelemetry();
                foreach (string name in new[] { "_statusEpoch", "_jointEpoch", "_bridgeEpoch" }) Field(_telemetry, name, 2);
                Lifecycle(_grab, "Update");
                if (observation == 0) Assert.That(Recovery.Ready, Is.False);
            }
            Assert.That(Recovery.Ready, Is.True, "the new epoch prepares its own evidence instead of becoming permanently failed");
            Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase(false, 0)] [TestCase(true, 0)]
        [TestCase(false, 1)] [TestCase(true, 1)]
        [TestCase(false, 2)] [TestCase(true, 2)]
        [TestCase(false, 3)] [TestCase(true, 3)]
        public void BothMetaInputTypesChangeOnlyTheSelectedJointAndEmitJointPackets(bool hand, int joint)
        {
            _owner.transform.rotation = Quaternion.Euler(12, 34, -8);
            _target.SynchronizeView();
            Source(hand, joint);
            double[] initial = _grab.PreviewTarget.Value.Positions;
            Select();
            Assert.That(_grab.SelectedJoint, Is.EqualTo(joint));
            Assert.That(_grab.TrackingValid && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Rotate(2);
            Lifecycle(_grab, "Update");
            double[] actual = _grab.PreviewTarget.Value.Positions;
            for (int i = 0; i < 4; i++) Assert.That(actual[i], Is.EqualTo(initial[i] + (i == joint ? 2 * Math.PI / 180 : 0)).Within(2e-5));
            Assert.That(_target.BackendAngles[4], Is.Zero);
            Assert.That(_reported.HasPose, Is.False, "editing the target must not transform the independent reported model");
            ArmPiV3Packet packet = _client.Session.JointCommand(Now, true, _grab.PreviewTarget.Value);
            Assert.That(packet.IsNeutral, Is.False);
            Assert.That(packet.Json, Does.Contain("\"type\":\"arm_joint_command\""));
            Assert.That(packet.Json, Does.Not.Contain("\"x\":").And.Not.Contain("joint_debug"));
            _grab.SetGripper(.7);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.7));
            Release();
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
        }

        [Test]
        public void ControllerOrientationCrossingEulerWrapDoesNotJumpTheJointTarget()
        {
            Source(false, 0, 179);
            double start = _grab.PreviewTarget.Value.Q1;
            Select(); Rotate(-179); Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.Q1, Is.EqualTo(start + 2 * Math.PI / 180).Within(2e-5));
            Assert.That(_client.Session.Arm.Armed, Is.True);
        }

        private void BeginAtLocalLimit(bool hand, string reason)
        {
            int joint;
            switch (reason)
            {
                case "workspace_limit":
                    _grab.workspace.YMax = .001; joint = 0; break;
                case "joint_limit":
                    _reported.kinematics.JointMax[0] = .01; joint = 0; break;
                case "elbow_bend_limit":
                    _reported.kinematics.MinElbowBend = 1.35; joint = 2; break;
                case "link_floor_limit":
                    _reported.kinematics.MinWristHeight = .151; joint = 1; break;
                default: throw new ArgumentException("Unknown fixture limit", nameof(reason));
            }
            Lifecycle(_grab, "Update");
            Source(hand, joint); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            _grab.SetGripper(.37);
            Rotate(8); Lifecycle(_grab, "Update");
            Assert.That(_grab.LocalLimitActive, Is.True, _grab.Status);
            Assert.That(_grab.LocalLimitReason, Is.EqualTo(reason));
        }

        [TestCase(false, "workspace_limit")] [TestCase(true, "workspace_limit")]
        [TestCase(false, "joint_limit")] [TestCase(true, "joint_limit")]
        [TestCase(false, "elbow_bend_limit")] [TestCase(true, "elbow_bend_limit")]
        [TestCase(false, "link_floor_limit")] [TestCase(true, "link_floor_limit")]
        public void LocalLimitKeepsOwnerAndValidTargetThenImmediatelyFollowsReverseMotion(bool hand, string reason)
        {
            double[] initial = _grab.PreviewTarget.Value.Positions;
            BeginAtLocalLimit(hand, reason);
            ArmPiJointTarget held = _grab.PreviewTarget.Value;
            Assert.That(_grab.Grabbed && _grab.TrackingValid && _grab.Ready, Is.True, _grab.Status);
            Assert.That(_client.Session.Arm.Armed && _client.Session.Arm.NeutralConfirmed, Is.True);
            Assert.That(ArmPiJointControlMath.Validate(held, _reported.kinematics, _grab.workspace, out string validation), Is.True, validation);
            Assert.That(held.Positions[_joint], Is.GreaterThan(initial[_joint]).And.LessThan(initial[_joint] + 8 * ArmPiKinematics.Deg));
            for (int i = 0; i < 4; i++)
                if (i != _joint) Assert.That(held.Positions[i], Is.EqualTo(initial[i]));
            Assert.That(held.Gripper, Is.EqualTo(.37));
            var feedback = new MaterialPropertyBlock();
            _selected.GetComponent<Renderer>().GetPropertyBlock(feedback);
            Color limitColor = feedback.GetColor("_BaseColor");
            Assert.That(limitColor.r, Is.EqualTo(1));
            Assert.That(limitColor.g, Is.EqualTo(.6f).Within(1e-6));
            Assert.That(limitColor.b, Is.Zero, "local limits use amber feedback rather than the hard-stop red");
            ArmPiV3Packet packet = _client.Session.JointCommand(Now, true, held);
            Assert.That(packet.IsNeutral, Is.False, "a local preview boundary does not stop the session");

            // Continuing farther outside the envelope does not build overshoot debt.
            Rotate(35); Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(held.Positions).Within(2e-7));
            Assert.That(_grab.LocalLimitActive && _client.Session.Arm.Armed, Is.True);
            Rotate(34); Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.Positions[_joint],
                Is.EqualTo(held.Positions[_joint] - ArmPiKinematics.Deg).Within(2e-5));
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(.37));
            Assert.That(_grab.LocalLimitActive, Is.False, _grab.Status);
            Assert.That(_grab.Grabbed && _client.Session.Arm.Armed, Is.True);
        }

        [TestCase(false)] [TestCase(true)]
        public void TrackingLossWhileAtLocalLimitStillNeutralizesAndRequiresNewGrab(bool hand)
        {
            BeginAtLocalLimit(hand, "workspace_limit");
            ArmPiJointTarget held = _grab.PreviewTarget.Value;
            if (hand) _handSource.confidence = false; else _controllerSource.valid = false;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.LocalLimitActive, Is.False);
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_grab.PreviewTarget.Value.Positions, Is.EqualTo(held.Positions));
            if (hand) _handSource.confidence = true; else _controllerSource.valid = true;
            Rotate(0); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "returning inside cannot recover a hard tracking stop");
            Release(); NeutralAck(); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void RobotPathFaultAtLocalLimitStillRequiresRecoveryAndFreshGrab()
        {
            BeginAtLocalLimit(false, "workspace_limit");
            Property(_telemetry.Status, "ArmIkBlocked", true);
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(_grab.LocalLimitActive, Is.False);
            Assert.That(_grab.Status, Does.Contain("joint path/FK validation blocked"));
            RefreshTelemetry(); Rotate(0); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "a backend fault is never a recoverable local limit");
        }

        [Test]
        public void NonfiniteFkAtLocalLimitIsAHardStop()
        {
            BeginAtLocalLimit(false, "workspace_limit");
            _reported.kinematics.UpperArm = _reported.kinematics.Forearm = _reported.kinematics.Hand = double.MaxValue;
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_grab.LocalLimitActive, Is.False);
            Assert.That(_grab.Status, Does.Contain("Invalid held joint geometry"));
        }

        [Test]
        public void InvalidQuaternionAtLocalLimitCannotResumeWhenPoseBecomesValid()
        {
            BeginAtLocalLimit(false, "workspace_limit");
            _controllerSource.pose = new Pose(Vector3.zero, new Quaternion(float.NaN, 0, 0, 1));
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_grab.LocalLimitActive, Is.False);
            Rotate(0); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
        }

        [Test]
        public void LargeTwistCannotJumpToTheOtherSideOfTheForbiddenElbowInterval()
        {
            _grab.workspace = new ArmPiWorkspace(-1, 1, -1, 1, -1, 1);
            _reported.kinematics.MinWristHeight = -1;
            Lifecycle(_grab, "Update");
            Source(false, 2); Select();
            Rotate(170); Lifecycle(_grab, "Update");
            Assert.That(_grab.LocalLimitReason, Is.EqualTo("elbow_bend_limit"));
            Assert.That(_grab.PreviewTarget.Value.Q3, Is.EqualTo(-_reported.kinematics.MinElbowBend).Within(2e-7));
            Assert.That(_client.Session.Arm.Armed, Is.True);
            Rotate(169); Lifecycle(_grab, "Update");
            Assert.That(_grab.PreviewTarget.Value.Q3,
                Is.EqualTo(-_reported.kinematics.MinElbowBend - ArmPiKinematics.Deg).Within(2e-5));
            Assert.That(_grab.LocalLimitActive, Is.False);
        }

        [TestCase(false)] [TestCase(true)]
        public void LostTrackingCannotAutomaticallyResumeAHeldJoint(bool hand)
        {
            Source(hand, 1); Select();
            if (hand) _handSource.confidence = false; else _controllerSource.valid = false;
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Grabbed, Is.True);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            if (hand) _handSource.confidence = true; else _controllerSource.valid = true;
            NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck(); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("_bridgeEpoch")] [TestCase("_statusEpoch")] [TestCase("_jointEpoch")]
        public void StaleCapabilitiesOrFeedbackRequireReleaseAfterRecovery(string staleField)
        {
            Source(false, 0); Select();
            Field(_telemetry, staleField, 0); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            RefreshTelemetry(); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False, "fresh data cannot recover a held stale grab");
            Release(); NeutralAck(); Select();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void ControllerPathRejectionNeutralizesAndNeedsRecoveryAndFreshGrab()
        {
            Source(false, 2); Select(); Property(_telemetry.Status, "ArmIkBlocked", true);
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Status, Does.Contain("joint path/FK validation blocked"));
            Assert.That(_client.Session.Arm.Armed, Is.False);
            RefreshTelemetry(); NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Release(); NeutralAck(); Select(); Assert.That(_client.Session.Arm.Armed, Is.True);
        }

        [Test]
        public void ModelRescalingDuringAJointGrabRequiresRelease()
        {
            Source(false, 0); Select(); _target.visualScale = 4;
            Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_client.Session.Arm.Armed, Is.False);
        }

        [Test]
        public void ModeCoordinatorRejectsHeldSwitchAndOldCapabilityAndRequiresDestinationNeutral()
        {
            var mode = _owner.AddComponent<ArmPiManipulationModeController>();
            mode.client = _client; mode.telemetry = _telemetry; mode.jointInput = _grab;
            Source(false, 0); Select();
            Assert.That(mode.SelectMode(ArmPiArmMode.Cartesian), Is.False);
            Assert.That(mode.Mode, Is.EqualTo(ArmPiArmMode.Joint));
            Release();
            ArmPiV3Packet old = _client.Session.JointCommand(Now, false, _grab.PreviewTarget.Value);
            Assert.That(mode.SelectMode(ArmPiArmMode.Cartesian), Is.True);
            Accept(old);
            Assert.That(_client.Session.Arm.NeutralConfirmed, Is.False, "an earlier joint idle ACK is not Cartesian confirmation");
            NeutralAck();
            Assert.That(_client.Session.Arm.NeutralConfirmed, Is.True);
            Property(_telemetry.BridgeCapabilities, "SupportsJointControl", false);
            Assert.That(mode.SelectMode(ArmPiArmMode.Joint), Is.False, "an older/mismatched bridge cannot enable joint control");
            RefreshTelemetry();
            Assert.That(mode.SelectMode(ArmPiArmMode.Joint), Is.True);
            Assert.That(_client.Session.Arm.NeutralConfirmed, Is.False);
            Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.False);
            NeutralAck(); Lifecycle(_grab, "Update");
            Assert.That(_grab.Ready, Is.True, _grab.Status);
            Select(); Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [Test]
        public void QuaternionNormOverflowIsRejectedBeforeAControllerCanSelect()
        {
            Source(false, 0);
            _controllerSource.pose = new Pose(Vector3.zero, new Quaternion(float.MaxValue, float.MaxValue, float.MaxValue, float.MaxValue));
            Assert.That(ArmPiTrackedGrabSource.TryGetPose(_interactor, out _), Is.False);
            _selected.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Hover, Pose.identity, _interactor));
            _selected.ProcessPointerEvent(new PointerEvent(91, PointerEventType.Select, Pose.identity, _interactor));
            Assert.That(_grab.TrackingValid || _client.Session.Arm.Armed, Is.False);
        }

        [Serializable]
        private sealed class LoggedObservation
        {
            public string position_source = "", reported_pose_source = "", reported_pose_frame = "";
            public double[] reported_q = Array.Empty<double>(), reported_tcp = Array.Empty<double>();
            public bool measurement_age_known = false;
        }

        [TestCase(false)] [TestCase(true)]
        public void TrialLogDistinguishesDerivedCommandedTcpFromStaleOrMeasuredPose(bool stale)
        {
            var logger = _owner.AddComponent<ArmPiExperimentLogger>();
            logger.client = _client; logger.telemetry = _telemetry; logger.jointInput = _grab;
            RefreshTelemetry();
            if (stale) Field(_telemetry, "_jointEpoch", 0);
            using (var stream = new MemoryStream())
            {
                var writer = new StreamWriter(stream, new UTF8Encoding(false), 1024, true) { AutoFlush = true };
                Field(logger, "_writer", writer);
                Lifecycle(logger, "Update");
                logger.EndTrial();
                string json = Encoding.UTF8.GetString(stream.ToArray()).Split('\n')[0];
                var observation = JsonUtility.FromJson<LoggedObservation>(json);
                Assert.That(observation.measurement_age_known, Is.False);
                if (stale)
                {
                    Assert.That(observation.position_source, Is.EqualTo("unknown"));
                    Assert.That(observation.reported_pose_source, Is.EqualTo("unavailable"));
                    Assert.That(observation.reported_tcp, Is.Null.Or.Empty);
                }
                else
                {
                    Assert.That(observation.position_source, Is.EqualTo("commanded"));
                    Assert.That(observation.reported_pose_source, Is.EqualTo("forward_kinematics_from_reported_q"));
                    Assert.That(observation.reported_pose_frame, Is.EqualTo("backend_ros_xyz_m_pitch_rad"));
                    ArmPiVector3 expected = _reported.kinematics.Forward(observation.reported_q, out double pitch);
                    Assert.That(observation.reported_tcp, Is.EqualTo(new[] { expected.X, expected.Y, expected.Z, pitch }).Within(1e-10));
                }
            }
        }

        [TestCase(false)] [TestCase(true)]
        public void RejectedServiceRequestDisplaysCurrentReasonInsteadOfEarlierSuccess(bool reset)
        {
            RefreshTelemetry();
            var controller = _owner.AddComponent<ArmPiRobotController>();
            controller.driveClient = _client; controller.telemetry = _telemetry;
            Assert.That(controller.CanHome, Is.True);
            Assert.That(controller.CanClearStop, Is.True);
            string request = reset ? _telemetry.ResetRobotStop() : _telemetry.HomeArm();
            Assert.That(request, Is.Not.Null);
            var previous = new ArmPiServiceResult();
            Property(previous, "Message", "Old successful service result");
            Property(_telemetry, "LastServiceResult", previous);
            if (reset) controller.ResetRobotStop(); else controller.HomeArm();
            Assert.That(controller.LastResult, Is.EqualTo("Wait for the pending robot service response."));
        }
    }
}
