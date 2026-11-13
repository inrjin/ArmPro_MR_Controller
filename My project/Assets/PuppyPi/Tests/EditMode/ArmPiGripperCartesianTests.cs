using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using Oculus.Interaction.Input;
using UnityEngine;

namespace PuppyPi.Tests
{
    public sealed class ArmPiGripperCartesianTests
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
        private object _telemetryTransport;
        private int _epoch = 1;
        private double[] _reportedQ;
        private double _reportedWrist;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        [Serializable] public sealed class WireTarget
        {
            public string type;
            public bool control_active;
            public double x, y, z, pitch, gripper;
        }

        [SetUp]
        public void Setup()
        {
            _owner = new GameObject("Cartesian single-jaw fixture");
            _reportedQ = new[] { 0, 30 * ArmPiKinematics.Deg, -78 * ArmPiKinematics.Deg, -100.8 * ArmPiKinematics.Deg };
            _reportedWrist = 0;
            _client = _owner.AddComponent<ArmPiV3Client>();
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            // No transport Tick is called: this fixture opens no UDP/WebSocket connection.
            _telemetry = _owner.AddComponent<ArmPiTelemetryClient>();
            Type transportType = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            _telemetryTransport = Activator.CreateInstance(transportType, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            transportType.GetField("Connected").SetValue(_telemetryTransport, true);
            transportType.GetField("Epoch").SetValue(_telemetryTransport, _epoch);
            Field(_telemetry, "_transport", _telemetryTransport);
            _model = _owner.AddComponent<ArmPiRobotModel>();
            _model.visualScale = 4;
            _grab = _owner.AddComponent<ArmPiEndEffectorGrabController>();
            _grab.client = _client;
            _grab.telemetry = _telemetry;
            _grab.robotModel = _model;
            _grab.EnsureHandle();
            InitializeGrabbable(_grab.TargetGrabbable);
            InitializeGrabbable(_grab.GripperHandles.LeftGrabbable);
            InitializeGrabbable(_grab.GripperHandles.RightGrabbable);
            RefreshTelemetry();
            NeutralAck();
            Tick();
            Assert.That(_grab.Ready, Is.True, _grab.Status);
        }

        [TearDown]
        public void Cleanup()
        {
            if (_owner != null) UnityEngine.Object.DestroyImmediate(_owner);
            if (_sourceObject != null) UnityEngine.Object.DestroyImmediate(_sourceObject);
        }

        private static void InitializeGrabbable(Grabbable grabbable)
        {
            Lifecycle(grabbable, "Awake");
            var locker = grabbable.gameObject.AddComponent<RigidbodyKinematicLocker>();
            Lifecycle(locker, "Awake");
            Lifecycle(grabbable, "Start");
        }

        private static void Lifecycle(object target, string method, params object[] arguments) =>
            target.GetType().GetMethod(method, Private).Invoke(target, arguments);
        private static void Field(object target, string name, object value) => target.GetType().GetField(name, Private).SetValue(target, value);
        private static void Property(object target, string name, object value) => target.GetType().GetProperty(name)
            .GetSetMethod(true).Invoke(target, new[] { value });

        private void RefreshTelemetry()
        {
            const string status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":11.8,\"battery_low\":false," +
                "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"}";
            double rJoint = (263 - 500) * Math.PI / 750;
            string values = string.Join(",", _reportedQ.Concat(new[] { _reportedWrist, rJoint })
                .Select(value => value.ToString("R", CultureInfo.InvariantCulture)));
            string joints = "{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":0}}," +
                "\"name\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"r_joint\"],\"position\":[" + values + "]}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(status, out ArmPiRuntimeStatus parsedStatus), Is.True);
            Assert.That(ArmPiTelemetryParser.TryParseJointStates(joints, out ArmPiJointState parsedJoints), Is.True);
            Property(_telemetry, "Status", parsedStatus);
            Property(_telemetry, "JointStates", parsedJoints);
            double now = (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
            Property(_telemetry, "LastStatusTime", now);
            Property(_telemetry, "LastJointStatesTime", now);
            Field(_telemetry, "_statusEpoch", _epoch);
            Field(_telemetry, "_jointEpoch", _epoch);
        }

        private void NeutralAck()
        {
            ArmPiV3Packet packet = _client.Session.ArmCommand(Now, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "idle", emergency_stop = false }, Now, .3), Is.True);
        }

        private void Tick() => Lifecycle(_grab, "Update");
        private Grabbable Jaw(int side) => side < 0 ? _grab.GripperHandles.LeftGrabbable : _grab.GripperHandles.RightGrabbable;
        private Pose SourcePose => _handSource != null ? _handSource.pose : _controllerSource.pose;
        private void SetPose(Pose value) { if (_handSource != null) _handSource.pose = value; else _controllerSource.pose = value; }
        private void CreateSource(bool hand, int side = 1)
        {
            _sourceObject = new GameObject("Tracked single-jaw source");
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
                _interactor = _sourceObject.AddComponent<GrabInteractor>();
                var selector = new GameObject("Controller selector");
                selector.transform.SetParent(_sourceObject.transform, false);
                selector.AddComponent<ControllerSelector>().InjectController(_controllerSource);
            }
            SetPose(new Pose(Jaw(side).transform.position + new Vector3(.07f, .03f, .02f), Quaternion.identity));
        }

        private void Dispatch(Grabbable target, PointerEventType type, int id = 41)
        {
            if (type == PointerEventType.Select)
                target.ProcessPointerEvent(new PointerEvent(id, PointerEventType.Hover, SourcePose, _interactor));
            target.ProcessPointerEvent(new PointerEvent(id, type, SourcePose, _interactor));
        }
        private static void AssertSameTcp(ArmPiCartesianTarget actual, ArmPiCartesianTarget expected)
        {
            Assert.That(actual.X, Is.EqualTo(expected.X).Within(1e-12));
            Assert.That(actual.Y, Is.EqualTo(expected.Y).Within(1e-12));
            Assert.That(actual.Z, Is.EqualTo(expected.Z).Within(1e-12));
            Assert.That(actual.Pitch, Is.EqualTo(expected.Pitch).Within(1e-12));
        }

        [TestCase(false, -1)]
        [TestCase(false, 1)]
        [TestCase(true, -1)]
        [TestCase(true, 1)]
        public void EitherJawWithEitherMetaSourceChangesOnlyGripperAndRetainsTcpInTheWireTarget(bool hand, int side)
        {
            CreateSource(hand, side);
            ArmPiCartesianTarget initial = _grab.PreviewTarget.Value;
            Vector3 handleBefore = Jaw(side).transform.position;
            Pose start = SourcePose;
            Vector3 outward = _grab.GripperHandles.OpeningAxisWorld * side;
            Dispatch(Jaw(side), PointerEventType.Select);
            Assert.That(_grab.GripperGrabbed && _grab.Grabbed && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(Vector3.Distance(Jaw(side).transform.position, handleBefore), Is.LessThan(1e-6));
            Assert.That(_grab.CanSetGripper, Is.False, "Panel buttons cannot compete with a direct jaw owner");
            SetPose(new Pose(start.position - outward * (.011f * _model.visualScale) +
                _grab.GripperHandles.Root.transform.forward * .12f, Quaternion.Euler(70, -110, 35)));
            Tick();
            ArmPiCartesianTarget closed = _grab.PreviewTarget.Value;
            AssertSameTcp(closed, initial);
            Assert.That(closed.Gripper, Is.EqualTo(initial.Gripper + .25).Within(.00005));
            _grab.SetGripper(0);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(closed.Gripper));
            ArmPiCartesianTarget transportTarget = (ArmPiCartesianTarget)_client.Transport.GetType().GetField("_armTarget", Private).GetValue(_client.Transport);
            WireTarget wire = JsonUtility.FromJson<WireTarget>(_client.Session.ArmCommand(Now, true, transportTarget).Json);
            Assert.That(wire.type, Is.EqualTo("arm_command"));
            Assert.That(wire.control_active, Is.True);
            AssertSameTcp(new ArmPiCartesianTarget(wire.x, wire.y, wire.z, wire.pitch, wire.gripper), initial);
            Assert.That(wire.gripper, Is.EqualTo(closed.Gripper).Within(1e-12));
            SetPose(new Pose(start.position + outward * (.011f * _model.visualScale), Quaternion.Euler(-20, 50, 160)));
            Tick();
            AssertSameTcp(_grab.PreviewTarget.Value, initial);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(initial.Gripper - .25).Within(.00005));
        }

        [TestCase(false, -1)]
        [TestCase(false, 1)]
        [TestCase(true, -1)]
        [TestCase(true, 1)]
        public void CartesianJawRecoveryKeepsTcpFixedAndRebasesAfterFreshRobotConfirmation(bool hand, int side)
        {
            CreateSource(hand, side); Dispatch(Jaw(side), PointerEventType.Select);
            Property(_telemetry.Status, "ArmIkBlocked", true); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Dispatch(Jaw(side), PointerEventType.Unselect); NeutralAck();
            RefreshTelemetry(); Property(_telemetry.Status, "ArmIkBlocked", true); Tick();
            RefreshTelemetry(); Property(_telemetry.Status, "ArmIkBlocked", true); Tick();
            Dispatch(Jaw(side), PointerEventType.Select);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            ArmPiCartesianTarget seed = _grab.PreviewTarget.Value;
            Pose start = SourcePose;
            Vector3 outward = _grab.GripperHandles.OpeningAxisWorld * side;
            SetPose(new Pose(start.position - outward * (.02f * _model.visualScale), start.rotation)); Tick();
            ArmPiCartesianTarget probe = _grab.PreviewTarget.Value;
            AssertSameTcp(probe, seed);
            Assert.That(probe.Gripper - seed.Gripper, Is.GreaterThan(0).And.LessThanOrEqualTo(.050000001));
            SetPose(new Pose(start.position + outward * .5f, Quaternion.Euler(60, 20, 0))); Tick();
            Assert.That(_grab.PreviewTarget.Value, Is.EqualTo(probe), "All probe DOFs remain fixed while awaiting confirmation");
            ArmPiV3Packet packet = _client.Session.ArmCommand(Now, true, probe);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = _client.Session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "active" }, Now, .3), Is.True);
            RefreshTelemetry(); Tick(); RefreshTelemetry(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            AssertSameTcp(_grab.PreviewTarget.Value, probe);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(probe.Gripper).Within(1e-8),
                "The confirmed jaw target must not absorb hand travel accumulated during the wait");
        }

        [Test]
        public void ActualSdkLifecycleRetainsNoOpTransformersAndKeepsAllThreeColliderOwnersSeparate()
        {
            Assert.That(_grab.GripperHandles.Root.GetComponent<Grabbable>(), Is.Null);
            Assert.That(_grab.GripperHandles.Root.GetComponent<Rigidbody>(), Is.Null);
            foreach (Grabbable jaw in new[] { Jaw(-1), Jaw(1) })
            {
                Assert.That(typeof(Grabbable).GetField("OneGrabTransformer", Private).GetValue(jaw),
                    Is.SameAs(jaw.GetComponent<ArmPiGripperHandleTransformer>()));
                Assert.That(jaw.GetComponent<GrabFreeTransformer>(), Is.Null);
                Assert.That(jaw.GetComponentsInChildren<Collider>(true).Length, Is.EqualTo(1));
                Assert.That(jaw.GetComponent<HandGrabInteractable>().PointableElement, Is.SameAs(jaw));
                Assert.That(jaw.GetComponent<GrabInteractable>().PointableElement, Is.SameAs(jaw));
                Assert.That(jaw.GetComponent<HandGrabInteractable>().Rigidbody, Is.SameAs(jaw.GetComponent<Rigidbody>()));
                Assert.That(jaw.GetComponent<GrabInteractable>().Rigidbody, Is.SameAs(jaw.GetComponent<Rigidbody>()));
                Assert.That(jaw.transform.IsChildOf(_grab.TargetHandle), Is.False);
                Assert.That(jaw.GetComponent<Collider>().isTrigger, Is.True);
            }
            Collider central = _grab.TargetHandle.GetComponentInChildren<Collider>();
            Assert.That(_grab.TargetHandle.GetComponentsInChildren<Collider>().Length, Is.EqualTo(1));
            foreach (Grabbable jaw in new[] { Jaw(-1), Jaw(1) })
                Assert.That(central.bounds.Intersects(jaw.GetComponent<Collider>().bounds), Is.False);
            Assert.That(_grab.GripperHandles.Root.GetComponentInChildren<TextMesh>().text, Does.Contain("virtual opening"));
        }

        [TestCase(.1f)]
        [TestCase(1f)]
        [TestCase(4f)]
        public void SeparateControlKeepsRealClearanceFromTcpAtEveryDisplayScale(float scale)
        {
            _owner.transform.SetPositionAndRotation(new Vector3(.2f, .8f, -.3f), Quaternion.Euler(12, 37, -8));
            _model.visualScale = scale;
            RefreshTelemetry(); Tick();
            SphereCollider tcp = _grab.TargetHandle.GetComponentInChildren<SphereCollider>();
            Vector3 center = tcp.transform.TransformPoint(tcp.center);
            float radius = tcp.radius * tcp.transform.lossyScale.x;
            foreach (double opening in new[] { 0.0, 1.0 })
            {
                Assert.That(_grab.GripperHandles.SetControlFrame(_owner.transform, scale, opening), Is.True);
                foreach (Grabbable grip in new[] { Jaw(-1), Jaw(1) })
                {
                    BoxCollider collider = grip.GetComponent<BoxCollider>();
                    float gap = Vector3.Distance(center, collider.ClosestPoint(center)) - radius;
                    Assert.That(gap, Is.GreaterThanOrEqualTo(ArmPiGripperGrabHandles.MinimumArmClearanceMetres - .0001f));
                    Assert.That(collider.transform.TransformVector(Vector3.right * collider.size.x).magnitude,
                        Is.EqualTo(.012f * scale).Within(.00001f), "Spacing must use the actual scaled collider, including miniature models");
                }
            }
            Assert.That(Vector3.Dot(_grab.GripperHandles.OpeningAxisWorld, _owner.transform.right), Is.GreaterThan(.9999f));
            string label = _grab.GripperHandles.Root.GetComponentInChildren<TextMesh>().text;
            Assert.That(label, Does.Contain("GRIPPER CONTROL").And.Contain("OUT = OPEN").And.Contain("IN = CLOSE"));
        }

        [Test]
        public void TcpFeedbackDoesNotCarryTheSideControlButModelPlacementDoesAndInvalidatesHeldInput()
        {
            Vector3 initial = _grab.GripperHandles.Root.transform.position;
            Vector3 initialTcp = _grab.TargetHandle.position;
            _reportedQ[0] = .4;
            RefreshTelemetry(); Tick();
            Assert.That(Vector3.Distance(_grab.TargetHandle.position, initialTcp), Is.GreaterThan(.01f));
            Assert.That(Vector3.Distance(_grab.GripperHandles.Root.transform.position, initial), Is.LessThan(.00001f));
            Vector3 local = _owner.transform.InverseTransformPoint(initial);
            CreateSource(false);
            Dispatch(Jaw(1), PointerEventType.Select);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            _owner.transform.SetPositionAndRotation(new Vector3(.4f, .7f, .2f), Quaternion.Euler(0, 35, 0));
            Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False, "Moving the model cannot continue a grab in the old frame");
            Assert.That(Vector3.Distance(_grab.GripperHandles.Root.transform.position, _owner.transform.TransformPoint(local)), Is.LessThan(.00001f));
            NeutralAck(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False, "Model movement requires release and a fresh grab");
        }

        [TestCase(false)]
        [TestCase(true)]
        public void TrackingRecoveryCannotRearmHeldJawUntilReleaseAndFreshGrab(bool hand)
        {
            CreateSource(hand);
            Dispatch(Jaw(1), PointerEventType.Select);
            if (hand) _handSource.confidence = false; else _controllerSource.valid = false;
            Tick();
            Assert.That(_grab.GripperGrabbed, Is.True);
            Assert.That(_grab.TrackingValid || _client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            if (hand) _handSource.confidence = true; else _controllerSource.valid = true;
            NeutralAck(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Dispatch(Jaw(1), PointerEventType.Unselect);
            NeutralAck(); RefreshTelemetry(); Tick();
            Dispatch(Jaw(1), PointerEventType.Select);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
        }

        [TestCase("OnApplicationFocus", false)]
        [TestCase("OnApplicationPause", true)]
        public void FocusOrPauseNeutralizesJawAndHeldRecoveryRemainsBlocked(string callback, bool blockedValue)
        {
            CreateSource(false);
            Dispatch(Jaw(-1), PointerEventType.Select);
            Lifecycle(_grab, callback, blockedValue);
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Lifecycle(_grab, callback, !blockedValue);
            NeutralAck(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void SimultaneousOtherDofAndItsSamePointerReleaseCannotReplaceOrReleaseTheOwner(bool centralOwner)
        {
            CreateSource(false);
            Grabbable owner = centralOwner ? _grab.TargetGrabbable : Jaw(-1);
            Grabbable other = centralOwner ? Jaw(-1) : _grab.TargetGrabbable;
            Dispatch(owner, PointerEventType.Select);
            Dispatch(other, PointerEventType.Select);
            Dispatch(other, PointerEventType.Unselect);
            Assert.That(_grab.Grabbed && _client.Session.Arm.Armed, Is.True, _grab.Status);
            Assert.That(_grab.GripperGrabbed, Is.EqualTo(!centralOwner));
            if (!centralOwner)
            {
                Dispatch(Jaw(1), PointerEventType.Select);
                Dispatch(Jaw(1), PointerEventType.Unselect);
                Assert.That(_grab.GripperGrabbed && _client.Session.Arm.Armed, Is.True);
            }
            Dispatch(owner, PointerEventType.Unselect);
            Assert.That(_grab.Grabbed || _client.Session.Arm.Armed, Is.False);
        }

        [TestCase(PointerEventType.Unselect)]
        [TestCase(PointerEventType.Cancel)]
        public void MatchingJawReleaseOrCancelNeutralizesAndRegrabStartsAtFreshReportedFraction(PointerEventType type)
        {
            CreateSource(false);
            Dispatch(Jaw(1), PointerEventType.Select);
            Pose start = SourcePose;
            SetPose(new Pose(start.position - _grab.GripperHandles.OpeningAxisWorld * .12f, Quaternion.identity));
            Tick();
            Dispatch(Jaw(1), type);
            Assert.That(_grab.GripperGrabbed || _grab.Grabbed || _client.Session.Arm.Armed, Is.False);
            NeutralAck(); RefreshTelemetry(); Tick();
            ArmPiCartesianTarget fresh = _grab.PreviewTarget.Value;
            SetPose(new Pose(start.position + Vector3.one * .3f, Quaternion.Euler(30, 80, 50)));
            Dispatch(Jaw(1), PointerEventType.Select);
            Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
            AssertSameTcp(_grab.PreviewTarget.Value, fresh);
            Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo(fresh.Gripper));
        }

        [Test]
        public void PositiveElbowBranchIsRejectedInsteadOfMovingTheArmDuringGripperOnlyControl()
        {
            _reportedQ = new[] { 0, -.8, 1.0, -1.8 };
            RefreshTelemetry(); Tick();
            Assert.That(_grab.Ready, Is.True, "The FK target itself is reachable by the other IK branch");
            CreateSource(false);
            Dispatch(Jaw(1), PointerEventType.Select);
            Assert.That(_grab.GripperGrabbed, Is.True);
            Assert.That(_client.Session.Arm.Armed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_grab.Status, Does.Contain("joint branch"));
            Assert.That(_grab.Status, Does.Contain("use joint mode"));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void NonzeroFixedWristRequiresAnExplicitMatchingBackendProfile(bool matchingProfile)
        {
            _reportedWrist = .2;
            if (matchingProfile) _model.fixedJoint5Radians = .2;
            RefreshTelemetry(); Tick();
            CreateSource(false);
            Dispatch(Jaw(1), PointerEventType.Select);
            Assert.That(_client.Session.Arm.Armed, Is.EqualTo(matchingProfile), _grab.Status);
            if (!matchingProfile) Assert.That(_grab.Status, Does.Contain("Fixed wrist"));
        }

        [Test]
        public void ExplicitBackendGripperProfileInitializesTheJawWithoutReinterpretingItsFraction()
        {
            var calibration = ScriptableObject.CreateInstance<ArmMountCalibration>();
            try
            {
                calibration.backendGripperOpenServo = 100;
                calibration.backendGripperClosedServo = 500;
                var reported = new GameObject("Explicit reported visual profile");
                reported.transform.SetParent(_owner.transform, false);
                _model.articulatedModel = reported.AddComponent<ArmPiArticulatedModel>();
                _model.articulatedModel.calibration = calibration;
                RefreshTelemetry(); Tick();
                CreateSource(false);
                Dispatch(Jaw(1), PointerEventType.Select);
                Assert.That(_client.Session.Arm.Armed, Is.True, _grab.Status);
                Assert.That(_grab.PreviewTarget.Value.Gripper, Is.EqualTo((263.0 - 100) / (500 - 100)).Within(1e-12));
                Assert.That(calibration.visualGripperMappingEnabled, Is.False);
            }
            finally { UnityEngine.Object.DestroyImmediate(calibration); }
        }

        [Test]
        public void NewWristMismatchStaleEpochAndFrameChangesCannotRecoverAnExistingJawOwner()
        {
            CreateSource(false);
            Dispatch(Jaw(1), PointerEventType.Select);
            _reportedWrist = .2;
            RefreshTelemetry(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Assert.That(_grab.Status, Does.Contain("Fixed wrist"));
            _reportedWrist = 0;
            RefreshTelemetry(); NeutralAck(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Dispatch(Jaw(1), PointerEventType.Unselect);
            NeutralAck(); Tick(); Dispatch(Jaw(1), PointerEventType.Select);
            Field(_telemetry, "_jointEpoch", 0); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            RefreshTelemetry(); NeutralAck(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Dispatch(Jaw(1), PointerEventType.Unselect);
            NeutralAck(); Tick(); Dispatch(Jaw(1), PointerEventType.Select);
            _epoch++;
            _telemetryTransport.GetType().GetField("Epoch").SetValue(_telemetryTransport, _epoch);
            RefreshTelemetry(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            Dispatch(Jaw(1), PointerEventType.Unselect);
            NeutralAck(); Tick(); Dispatch(Jaw(1), PointerEventType.Select);
            _model.visualScale = 5;
            Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            NeutralAck(); Tick();
            Assert.That(_client.Session.Arm.Armed, Is.False);
            _client.DisconnectSession(); Tick();
            Assert.That(_grab.Ready, Is.False);
        }

        [Test]
        public void InvalidPoseNeutralizesAndSharedHandlePoseValidationNeverAppliesInvalidFrames()
        {
            ArmPiGripperGrabHandles handles = _grab.GripperHandles;
            Vector3 before = handles.Root.transform.position;
            Assert.That(handles.SetPose(Vector3.one, Vector3.zero, Vector3.right, 1, .5), Is.False);
            Assert.That(handles.SetPose(Vector3.one, Vector3.forward, Vector3.forward, 1, .5), Is.False);
            Assert.That(handles.SetPose(Vector3.one, new Vector3(float.NaN, 0, 1), Vector3.right, 1, .5), Is.False);
            Assert.That(handles.Root.transform.position, Is.EqualTo(before));
            Assert.That(handles.SetPose(before, new Vector3(float.MaxValue, float.MaxValue, 0), Vector3.forward, 4, .5), Is.True,
                "Finite large basis vectors must normalize without float overflow or LookRotation errors");
            Tick();
            CreateSource(false);
            Dispatch(Jaw(1), PointerEventType.Select);
            SetPose(new Pose(new Vector3(float.NaN, 0, 0), Quaternion.identity));
            Tick();
            Assert.That(_grab.TrackingValid || _client.Session.Arm.Armed, Is.False);
        }
    }
}
