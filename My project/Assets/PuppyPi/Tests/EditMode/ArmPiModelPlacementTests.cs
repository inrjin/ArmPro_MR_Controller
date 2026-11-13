using System;
using System.Diagnostics;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using UnityEngine;
using Object = UnityEngine.Object;

namespace PuppyPi.Tests
{
    public sealed class ArmPiModelPlacementTests
    {
        private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        private GameObject _owner, _source;
        private ArmPiModelPlacement _placement;
        private ArmPiRobotController _controller;
        private ArmPiV3Client _client;
        private ArmPiRobotModel _model;
        private Transform _reported, _target;
        private ArmPiGrabControllerPoseSource _tracking;
        private GrabInteractor _interactor;
        private Pose _start;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        [SetUp]
        public void Setup()
        {
            _owner = new GameObject("Model placement fixture");
            _client = _owner.AddComponent<ArmPiV3Client>();
            _controller = _owner.AddComponent<ArmPiRobotController>(); _controller.driveClient = _client;
            var root = new GameObject("Shared reported and target display frame"); root.transform.SetParent(_owner.transform, false);
            root.transform.SetPositionAndRotation(new Vector3(.4f, .8f, .6f), Quaternion.Euler(0, 23, 0));
            _model = root.AddComponent<ArmPiRobotModel>(); _model.visualScale = 2;
            _controller.robotModel = _model;
            _reported = new GameObject("Reported robot model").transform; _reported.SetParent(root.transform, false);
            _target = new GameObject("Arm target model").transform; _target.SetParent(root.transform, false);
            _reported.localPosition = new Vector3(.1f, .2f, .3f); _target.localPosition = new Vector3(-.1f, .3f, .2f);
            _reported.localRotation = Quaternion.Euler(10, 20, 30); _target.localRotation = Quaternion.Euler(-5, 17, 9);
            _reported.gameObject.AddComponent<Rigidbody>().isKinematic = true;
            _target.gameObject.AddComponent<Rigidbody>().isKinematic = true;
            _placement = root.AddComponent<ArmPiModelPlacement>();
            _placement.modelRoot = root.transform; _placement.robotModel = _model; _placement.controller = _controller;
            _controller.modelPlacement = _placement; _placement.EnsureHandle();
            var grab = _placement.HandleGrabbable;
            Lifecycle(grab, "Awake");
            var locker = grab.GetComponent<RigidbodyKinematicLocker>() ?? grab.gameObject.AddComponent<RigidbodyKinematicLocker>();
            Lifecycle(locker, "Awake"); Lifecycle(grab, "Start");
            _source = new GameObject("Tracked model placement controller");
            _tracking = _source.AddComponent<ArmPiGrabControllerPoseSource>();
            _interactor = _source.AddComponent<GrabInteractor>();
            var selector = new GameObject("Controller selector"); selector.transform.SetParent(_source.transform, false);
            selector.AddComponent<ControllerSelector>().InjectController(_tracking);
            _start = new Pose(_placement.HandleRoot.position + new Vector3(.03f, .02f, -.01f), Quaternion.identity);
            _tracking.pose = _start;
            Physics.SyncTransforms();
        }

        [TearDown]
        public void Cleanup()
        {
            if (_owner != null) Object.DestroyImmediate(_owner);
            if (_source != null) Object.DestroyImmediate(_source);
        }

        private static void Lifecycle(object target, string method, params object[] arguments) =>
            target.GetType().GetMethod(method, Private).Invoke(target, arguments);
        private static void Property(object target, string name, object value) =>
            target.GetType().GetProperty(name).GetSetMethod(true).Invoke(target, new[] { value });
        private void Pointer(PointerEventType type, int id = 901) =>
            _placement.HandleGrabbable.ProcessPointerEvent(new PointerEvent(id, type, _tracking.pose, _interactor));
        private void Select() { Pointer(PointerEventType.Hover); Pointer(PointerEventType.Select); }

        [Test]
        public void OfflineMoveTransportsReportedTargetAndBodiesWithoutChangingTheirLocalPoseOrScale()
        {
            Vector3 reportedLocal = _reported.localPosition, targetLocal = _target.localPosition;
            Quaternion reportedRotation = _reported.localRotation, targetRotation = _target.localRotation;
            Pose destination = new Pose(new Vector3(-.3f, 1.1f, .8f), Quaternion.Euler(0, -38, 0));
            Assert.That(_placement.MoveTo(destination), Is.True);
            Assert.That(Vector3.Distance(_model.transform.position, destination.position), Is.LessThan(1e-5f));
            Assert.That(Vector3.Distance(_reported.localPosition, reportedLocal), Is.LessThan(1e-5f));
            Assert.That(Vector3.Distance(_target.localPosition, targetLocal), Is.LessThan(1e-5f));
            Assert.That(Quaternion.Angle(_reported.localRotation, reportedRotation), Is.LessThan(.001f));
            Assert.That(Quaternion.Angle(_target.localRotation, targetRotation), Is.LessThan(.001f));
            Assert.That(_model.visualScale, Is.EqualTo(2));
            Assert.That(_model.transform.localScale, Is.EqualTo(Vector3.one));
            Assert.That(_client.networkEnabled || _client.Transport.HasSocket, Is.False);
        }

        [Test]
        public void InvalidMoveLeavesTheWholeDisplayAndPhysicsUntouched()
        {
            Vector3 root = _model.transform.position, body = _reported.GetComponent<Rigidbody>().position;
            Assert.That(_placement.MoveTo(new Pose(new Vector3(float.NaN, 1, 1), Quaternion.identity)), Is.False);
            Assert.That(_placement.MoveTo(new Pose(Vector3.zero, new Quaternion(0, 0, 0, 0))), Is.False);
            Assert.That(_model.transform.position, Is.EqualTo(root));
            Assert.That(_reported.GetComponent<Rigidbody>().position, Is.EqualTo(body));
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [TestCase(false)] [TestCase(true)]
        public void RecenterUsesReachableViewerLeftPositionAndHorizontalHeading(bool lookingStraightUp)
        {
            var head = new GameObject("Viewer head");
            try
            {
                head.transform.SetPositionAndRotation(new Vector3(1, 1.6f, -2),
                    Quaternion.Euler(lookingStraightUp ? -90 : -22, 37, 0));
                Assert.That(ArmPiModelPlacement.TryGetHeadFrame(head.transform, out var origin, out var forward, out var right), Is.True);
                Assert.That(Mathf.Abs(forward.y), Is.LessThan(1e-6f));
                Assert.That(Vector3.Dot(forward, Quaternion.Euler(0, 37, 0) * Vector3.forward), Is.GreaterThan(.999f));
                Assert.That(_placement.RecenterNearHead(head.transform), Is.True);
                Assert.That(Vector3.Distance(_model.transform.position,
                    origin + forward * .45f - right * .30f - Vector3.up * .48f), Is.LessThan(1e-5f));
                Assert.That(Vector3.Dot(_model.transform.forward, forward), Is.GreaterThan(.999f));
                Assert.That(_model.visualScale, Is.EqualTo(2));
            }
            finally { Object.DestroyImmediate(head); }
        }

        [Test]
        public void TrackingRecoveryCannotResumeAHeldModelAndCancelClearsSdkSelection()
        {
            Select(); Assert.That(_placement.IsGrabbed && _client.ExternalMotionBlocked, Is.True);
            _tracking.valid = false; Lifecycle(_placement, "Update");
            Vector3 before = _model.transform.position;
            _tracking.valid = true;
            _tracking.pose = new Pose(_start.position + Vector3.right * .2f, Quaternion.Euler(80, 60, 20));
            Pointer(PointerEventType.Move); Lifecycle(_placement, "Update");
            Assert.That(_placement.IsGrabbed, Is.True, "held invalid input keeps the motion gate closed");
            Assert.That(_model.transform.position, Is.EqualTo(before));
            _placement.CancelGrab();
            Assert.That(_placement.IsGrabbed, Is.False);
            Assert.That(_placement.HandleGrabbable.SelectingPointsCount, Is.Zero);
            Assert.That(_client.ExternalMotionBlocked, Is.False);
            Select();
            _tracking.pose = new Pose(_tracking.pose.position + Vector3.right * .1f, _tracking.pose.rotation);
            Pointer(PointerEventType.Move);
            Assert.That(Vector3.Distance(_model.transform.position, before), Is.GreaterThan(.05f));
        }

        [TestCase("OnApplicationFocus", false, true)] [TestCase("OnApplicationPause", true, false)]
        public void FocusOrPauseRecoveryRequiresReleaseOfTheModelHandle(string method, bool lost, bool recovered)
        {
            Select(); Vector3 before = _model.transform.position;
            Lifecycle(_placement, method, lost); Lifecycle(_placement, method, recovered);
            _tracking.pose = new Pose(_start.position + Vector3.right * .2f, Quaternion.identity);
            Pointer(PointerEventType.Move);
            Assert.That(_placement.IsGrabbed && _client.ExternalMotionBlocked, Is.True);
            Assert.That(_model.transform.position, Is.EqualTo(before));
            Pointer(PointerEventType.Unselect); Select();
            _tracking.pose = new Pose(_tracking.pose.position + Vector3.right * .1f, Quaternion.identity);
            Pointer(PointerEventType.Move);
            Assert.That(Vector3.Distance(_model.transform.position, before), Is.GreaterThan(.05f));
        }

        [Test]
        public void PlacementImmediatelyNeutralizesBothChannelsAndBlocksOperationsAndModeSwitch()
        {
            ConfigureConnectedSessionWithoutSocket();
            Assert.That(_controller.CanHome && _controller.CanClearStop, Is.True);
            var mode = _owner.AddComponent<ArmPiManipulationModeController>();
            mode.client = _client; mode.telemetry = _controller.telemetry; _controller.manipulation = mode;
            _client.Transport.SelectArmMode(ArmPiArmMode.Joint, Now);
            NeutralAck(ArmPiChannel.Base); NeutralAck(ArmPiChannel.Arm);
            _client.Transport.SetBaseInput(true, true, .5, 0, .2, Now);
            var target = new ArmPiJointTarget(0, .5, -1, -1, .4);
            _client.SetJointInput(true, true, target);
            Assert.That(_client.Session.Base.Armed && _client.Session.Arm.Armed, Is.True);
            Select();
            Assert.That(_client.ExternalMotionBlocked, Is.True);
            Assert.That(_client.Session.Base.Armed || _client.Session.Arm.Armed, Is.False);
            Assert.That(_controller.InputsReleased || _controller.CanHome || _controller.CanClearStop, Is.False);
            Assert.That(mode.SelectMode(ArmPiArmMode.Cartesian), Is.False);
            _controller.SelectArmMode(ArmPiArmMode.Cartesian);
            Assert.That(_client.Session.ArmMode, Is.EqualTo(ArmPiArmMode.Joint));
            Assert.That(_client.Session.JointCommand(Now, true, target).IsNeutral, Is.True);
            Pointer(PointerEventType.Unselect);
            NeutralAck(ArmPiChannel.Base); NeutralAck(ArmPiChannel.Arm);
            _client.SetJointInput(true, true, target);
            Assert.That(_client.Session.Arm.Armed, Is.False, "release of placement cannot rearm a still-held control source");
            _client.SetJointInput(false, false, target);
            Assert.That(_client.Session.Arm.NeutralConfirmed, Is.False, "releasing control starts a new neutral barrier");
            NeutralAck(ArmPiChannel.Arm);
            _client.SetJointInput(true, true, target);
            Assert.That(_client.Session.Arm.Armed, Is.True);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [Test]
        public void WorkspaceRecenterInvalidatesBothArmProvidersAndKeepsHiddenCameraHidden()
        {
            _controller.armGrab = _owner.AddComponent<ArmPiEndEffectorGrabController>();
            _controller.armGrab.client = _client;
            _controller.jointGrab = _owner.AddComponent<ArmPiJointGrabController>();
            _controller.jointGrab.client = _client;
            _controller.cameraScreen = _owner.AddComponent<PuppyPiFloatingScreen>();
            var head = new GameObject("Workspace viewer");
            try
            {
                head.transform.position = new Vector3(0, 1.6f, 0);
                _controller.RecenterWorkspace(head.transform);
                Assert.That(_controller.armGrab.Status, Does.Contain("release"));
                Assert.That(_controller.jointGrab.Status, Does.Contain("release"));
                Assert.That(_controller.cameraScreen.IsVisible, Is.False);
                Assert.That(_controller.cameraScreen.ScreenRoot, Is.Null);
                Assert.That(_client.Transport.HasSocket, Is.False);
            }
            finally { Object.DestroyImmediate(head); }
        }

        [Test]
        public void PendingSystemRecenterSurvivesNormalUpdateAndRejectsFreshInputUntilExplicitCompletion()
        {
            ConfigureConnectedSessionWithoutSocket();
            _controller.SetWorkspaceRecenterPending(true);
            _controller.RefreshMotionInterlock(); Lifecycle(_controller, "Update");
            Assert.That(_controller.WorkspaceRecenterPending && _client.ExternalMotionBlocked, Is.True);
            Assert.That(_controller.InputsReleased, Is.False);
            NeutralAck(ArmPiChannel.Arm);
            _client.SetArmInput(true, true, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.Arm.Armed, Is.False, "a new grab during the tracking wait cannot bypass neutral");
            _controller.SetWorkspaceRecenterPending(false);
            Assert.That(_controller.WorkspaceRecenterPending || _client.ExternalMotionBlocked, Is.False);
            NeutralAck(ArmPiChannel.Arm);
            _client.SetArmInput(true, true, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.Arm.Armed, Is.False, "completion cannot revive a grab started during the wait");
            _client.SetArmInput(false, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.Arm.NeutralConfirmed, Is.False, "the wait-started source must release before its new neutral ACK");
            NeutralAck(ArmPiChannel.Arm);
            _client.SetArmInput(true, true, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.Arm.Armed, Is.True);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        private void NeutralAck(ArmPiChannel channel)
        {
            var session = _client.Session;
            ArmPiV3Packet packet = channel == ArmPiChannel.Base ? session.BaseCommand(Now, false, 0, 0, 0) :
                session.ArmMode == ArmPiArmMode.Joint ? session.JointCommand(Now, false, new ArmPiJointTarget()) :
                session.ArmCommand(Now, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack", client_id = session.ClientId,
                sequence = packet.Sequence, accepted = true, reason = "ok", state = "idle", emergency_stop = false }, Now, .3), Is.True);
        }

        private void ConfigureConnectedSessionWithoutSocket()
        {
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            var telemetry = _owner.AddComponent<ArmPiTelemetryClient>(); _controller.telemetry = telemetry;
            Type type = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            object transport = Activator.CreateInstance(type, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            type.GetField("Connected").SetValue(transport, true); type.GetField("Epoch").SetValue(transport, 1);
            typeof(ArmPiTelemetryClient).GetField("_transport", Private).SetValue(telemetry, transport);
            const string json = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":7.6,\"battery_low\":false," +
                "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(json, out var status), Is.True);
            Property(telemetry, "Status", status);
            Property(telemetry, "LastStatusTime", (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency);
            typeof(ArmPiTelemetryClient).GetField("_statusEpoch", Private).SetValue(telemetry, 1);
        }
    }
}
