using System;
using System.Collections;
using System.Diagnostics;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using UnityEngine;
using Object = UnityEngine.Object;

namespace PuppyPi.Tests
{
    public sealed class ArmPiHomeReturnTests
    {
        private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        private GameObject _owner;
        private ArmPiV3Client _client;
        private ArmPiTelemetryClient _telemetry;
        private ArmPiRobotController _controller;
        private object _transport;
        private int _epoch;
        private static double Now => (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
        private static double SessionNow => Time.realtimeSinceStartupAsDouble;
        private IDictionary Pending => (IDictionary)GetField(_telemetry, "_pending");

        [SetUp]
        public void Setup()
        {
            _owner = new GameObject("ArmPi initial-pose workflow fixture");
            _client = _owner.AddComponent<ArmPiV3Client>();
            _telemetry = _owner.AddComponent<ArmPiTelemetryClient>();
            InstallConnectedTelemetry(7);
            _controller = _owner.AddComponent<ArmPiRobotController>();
            _controller.driveClient = _client;
            _controller.telemetry = _telemetry;
            // Fields are normally deserialized before OnEnable. Invoke the real
            // subscription lifecycle after constructing this EditMode fixture.
            Lifecycle(_controller, "OnEnable");
            PublishStatus();
            Assert.That(_controller.CanHome, Is.True);
        }

        [TearDown]
        public void Cleanup()
        {
            if (_owner != null) Object.DestroyImmediate(_owner);
        }

        private static object GetField(object target, string name) => target.GetType().GetField(name, Private).GetValue(target);
        private static void Field(object target, string name, object value) => target.GetType().GetField(name, Private).SetValue(target, value);
        private static void Lifecycle(object target, string method, params object[] arguments) =>
            target.GetType().GetMethod(method, Private).Invoke(target, arguments);

        private void InstallConnectedTelemetry(int epoch)
        {
            Type type = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            _transport = Activator.CreateInstance(type, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
                null, new object[] { new Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            type.GetField("Connected").SetValue(_transport, true);
            type.GetField("Epoch").SetValue(_transport, epoch);
            type.GetField("State").SetValue(_transport, "Connected");
            _epoch = epoch;
            Field(_telemetry, "_transport", _transport);
            Field(_telemetry, "_observedConnected", true);
            Field(_telemetry, "_observedEpoch", epoch);
            Field(_telemetry, "_observedState", "Connected");
        }

        private void Receive(string json, int? epoch = null)
        {
            Type type = typeof(ArmPiTelemetryClient).GetNestedType("Frame", BindingFlags.NonPublic);
            object frame = Activator.CreateInstance(type, true);
            type.GetField("Json").SetValue(frame, json);
            type.GetField("Epoch").SetValue(frame, epoch ?? _epoch);
            type.GetField("ReceivedAt").SetValue(frame, Now);
            Lifecycle(_telemetry, "HandleMessage", frame);
        }

        [Serializable]
        private sealed class StringMessage { public string data; }

        private void PublishStatus(string mode = "hold", bool moving = false, bool initialized = true,
            string positionSource = "commanded", bool fault = false, bool emergency = false, string armState = "idle")
        {
            string data = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"" + armState + "\"," +
                "\"emergency_stop\":" + Boolean(emergency) + ",\"fault\":" + Boolean(fault) + ",\"fault_reason\":\"\"," +
                "\"udp_allowed\":" + Boolean(!moving) + ",\"battery_v\":11.8,\"battery_low\":false," +
                "\"position_source\":\"" + positionSource + "\",\"arm_initialized\":" + Boolean(initialized) + "," +
                "\"arm_mode\":\"" + mode + "\",\"arm_moving\":" + Boolean(moving) + "," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"}";
            Receive("{\"op\":\"publish\",\"topic\":\"/armpi/status\",\"msg\":" +
                JsonUtility.ToJson(new StringMessage { data = data }) + "}");
            Assert.That(_telemetry.StatusFresh, Is.True);
        }

        private static string Boolean(bool value) => value ? "true" : "false";

        private string HomeId()
        {
            Assert.That(Pending.Count, Is.EqualTo(1));
            foreach (DictionaryEntry entry in Pending)
            {
                object request = entry.Value;
                Assert.That(request.GetType().GetField("Service").GetValue(request), Is.EqualTo(ArmPiTelemetryClient.HomeService));
                return (string)entry.Key;
            }
            throw new AssertionException("No pending home request");
        }

        private int QueuedUncancelledHomes()
        {
            int count = 0;
            foreach (object request in (IEnumerable)_transport.GetType().GetField("Outgoing").GetValue(_transport))
                if ((int)request.GetType().GetField("Cancelled").GetValue(request) == 0 &&
                    (string)request.GetType().GetField("Service").GetValue(request) == ArmPiTelemetryClient.HomeService) count++;
            return count;
        }

        private void Respond(string id, string service = ArmPiTelemetryClient.HomeService, bool success = true, int? epoch = null)
        {
            Receive("{\"op\":\"service_response\",\"id\":\"" + id + "\",\"service\":\"" + service +
                "\",\"result\":true,\"values\":{\"success\":" + Boolean(success) + ",\"message\":\"" +
                (success ? "accepted" : "home rejected") + "\"}}", epoch);
        }

        private void HomeAndAccept()
        {
            _controller.HomeArm();
            Respond(HomeId());
            Assert.That(_telemetry.LastServiceResult.Success, Is.True);
            Assert.That(_controller.ArmReturnBusy, Is.True, "A service response confirms acceptance, not return completion");
        }

        private void ReportHomingThenIdle()
        {
            PublishStatus("homing", true);
            Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy && _client.ExternalMotionBlocked, Is.True);
            PublishStatus();
            Lifecycle(_controller, "Update");
        }

        private void NeutralAck()
        {
            ArmPiV3Packet packet = _client.Session.ArmCommand(SessionNow, false, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.AcceptAck(new ArmPiV3Ack { protocol = 3, type = "ack",
                client_id = _client.Session.ClientId, sequence = packet.Sequence, accepted = true,
                reason = "ok", state = "idle", emergency_stop = false }, SessionNow, .3), Is.True);
        }

        [Test]
        public void UninitializedArmWithoutUdpAcksOrKnownJointsQueuesOneRobotConfiguredHome()
        {
            PublishStatus("uninitialized", initialized: false, positionSource: "unknown");
            Assert.That(_client.networkEnabled || _client.Session.Base.NeutralConfirmed || _client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_telemetry.JointStates, Is.Null);
            Assert.That(_telemetry.JointControlAvailable, Is.False);
            Assert.That(_controller.CanHome, Is.True, "Home is the supported recovery path before arm initialization");
            _controller.HomeArm();
            string id = HomeId();
            object request = Pending[id];
            string json = (string)request.GetType().GetField("Json").GetValue(request);
            Assert.That(json, Does.Contain("\"op\":\"call_service\"").And.Contain("\"service\":\"/armpi/arm/home\"").And.Contain("\"args\":{}"));
            Assert.That(_controller.ArmReturnBusy && _client.ExternalMotionBlocked, Is.True);
            Assert.That(_controller.CanHome, Is.False);
            _controller.HomeArm();
            Assert.That(HomeId(), Is.EqualTo(id));
            Assert.That(QueuedUncancelledHomes(), Is.EqualTo(1));
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [TestCase("base")]
        [TestCase("arm")]
        [TestCase("dashboard")]
        [TestCase("recenter")]
        [TestCase("external")]
        public void HeldInputOrMovingWorkspaceCannotQueueInitialPose(string blocker)
        {
            if (blocker == "base") _client.Session.ObserveInput(ArmPiChannel.Base, true, true);
            else if (blocker == "arm") _client.Session.ObserveInput(ArmPiChannel.Arm, true, true);
            else if (blocker == "recenter") _controller.SetWorkspaceRecenterPending(true);
            else if (blocker == "external") _client.SetExternalMotionBlocked(true);
            else
            {
                // Use actual SDK selection state for the UI ownership gate, without
                // depending on the dashboard's visual layout or opening a scene.
                var panel = new GameObject("Selected dashboard"); panel.transform.SetParent(_owner.transform, false);
                var body = panel.AddComponent<Rigidbody>(); body.isKinematic = true; body.useGravity = false;
                var grabbable = panel.AddComponent<Grabbable>();
                grabbable.InjectOptionalRigidbody(body); grabbable.InjectOptionalTargetTransform(panel.transform);
                grabbable.InjectOptionalThrowWhenUnselected(false);
#pragma warning disable CS0618
                grabbable.InjectOptionalOneGrabTransformer(panel.AddComponent<OneGrabFreeTransformer>());
#pragma warning restore CS0618
                Lifecycle(grabbable, "Awake");
                var locker = panel.GetComponent<RigidbodyKinematicLocker>() ?? panel.AddComponent<RigidbodyKinematicLocker>();
                Lifecycle(locker, "Awake");
                Lifecycle(grabbable, "Start");
                var dashboard = _owner.AddComponent<ArmPiDashboard>(); _controller.dashboard = dashboard;
                Field(dashboard, "_grabbable", grabbable);
                grabbable.ProcessPointerEvent(new PointerEvent(93, PointerEventType.Hover, Pose.identity, _owner.transform));
                grabbable.ProcessPointerEvent(new PointerEvent(93, PointerEventType.Select, Pose.identity, _owner.transform));
                Assert.That(dashboard.IsGrabbed, Is.True);
            }
            Assert.That(_controller.CanHome, Is.False);
            _controller.HomeArm();
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(_controller.ArmReturnBusy, Is.False);
        }

        [TestCase("wrong-id")]
        [TestCase("wrong-service")]
        [TestCase("old-epoch")]
        public void UnrelatedServiceResponseCannotCompleteTheHomeOperation(string mismatch)
        {
            _controller.HomeArm(); string id = HomeId();
            Respond(mismatch == "wrong-id" ? "another-request" : id,
                mismatch == "wrong-service" ? ArmPiTelemetryClient.ResetService : ArmPiTelemetryClient.HomeService,
                epoch: mismatch == "old-epoch" ? _epoch - 1 : _epoch);
            Lifecycle(_controller, "Update");
            Assert.That(Pending.Count, Is.EqualTo(1));
            Assert.That(_telemetry.LastServiceResult, Is.Null);
            Assert.That(_controller.ArmReturnBusy && _client.ExternalMotionBlocked, Is.True);
            Respond(id);
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(_controller.ArmReturnBusy, Is.True);
        }

        [Test]
        public void AcceptedHomeWaitsForNewReportedHomingAndIdleWithoutClaimingPhysicalArrival()
        {
            HomeAndAccept();
            Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.True, "The pre-request idle snapshot cannot complete a home");
            ReportHomingThenIdle();
            Assert.That(_controller.ArmReturnBusy || _client.ExternalMotionBlocked, Is.False);
            Assert.That(_controller.ArmReturnStatus, Does.Contain("reports idle"));
            Assert.That(_telemetry.Status.PositionSource, Is.EqualTo(ArmPiPositionSource.Commanded));
            Assert.That(QueuedUncancelledHomes(), Is.Zero);
        }

        [Test]
        public void FastHomeNeedsDistinctNewIdleReportsSpanningTheFallbackDwell()
        {
            HomeAndAccept();
            PublishStatus(); Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.True, "A single post-response idle report is insufficient");
            // Advance only the operation's elapsed-time baseline. Reusing one
            // publication must not count as a second distinct idle receipt.
            Field(_controller, "_armReturnFirstIdleAt", SessionNow - 1.1);
            Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.True, "Elapsed time cannot turn the same snapshot into two reports");
            PublishStatus(); Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.False);
            Assert.That(_controller.ArmReturnStatus, Does.Contain("reports idle"));
        }

        [Test]
        public void TimedOutResponseIsUnconfirmedAndNeverAutomaticallyReplaysHome()
        {
            _controller.HomeArm(); string id = HomeId();
            object request = Pending[id];
            request.GetType().GetField("Deadline").SetValue(request, Now - .01);
            _telemetry.Tick();
            Assert.That(_telemetry.LastServiceResult.TimedOut, Is.True);
            Assert.That(_telemetry.LastServiceResult.Success, Is.False);
            Assert.That(_controller.ArmReturnBusy, Is.True, "Unconfirmed execution must still wait for new robot state");
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(QueuedUncancelledHomes(), Is.Zero);
            ReportHomingThenIdle();
            Assert.That(_controller.ArmReturnBusy, Is.False);
            for (int i = 0; i < 3; i++) { Lifecycle(_controller, "Update"); _telemetry.Tick(); }
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(QueuedUncancelledHomes(), Is.Zero);
        }

        [Test]
        public void RejectedServiceWaitsForNewReportedStateAndDoesNotRetryTheHome()
        {
            _controller.HomeArm();
            Respond(HomeId(), success: false);
            Assert.That(_telemetry.LastServiceResult.Acknowledged, Is.True);
            Assert.That(_telemetry.LastServiceResult.Success, Is.False);
            Assert.That(_controller.ArmReturnBusy && _client.ExternalMotionBlocked, Is.True);
            Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.True, "The pre-response idle report cannot finish an unconfirmed operation");
            ReportHomingThenIdle();
            Assert.That(_controller.ArmReturnBusy, Is.False);
            Assert.That(_controller.ArmReturnStatus, Does.Contain("unconfirmed").And.Contain("reports idle"));
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(QueuedUncancelledHomes(), Is.Zero);
        }

        [Test]
        public void RobotFaultCancelsAnUnsentHomeAndLateResponseCannotReviveIt()
        {
            _controller.HomeArm(); string id = HomeId();
            object request = Pending[id];
            Assert.That((bool)request.GetType().GetField("SendStarted").GetValue(request), Is.False);
            PublishStatus(fault: true); Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.False);
            Assert.That(_client.ExternalMotionBlocked, Is.True, "The robot fault must keep motion inhibited after home cancellation");
            Assert.That(Pending.Count, Is.Zero);
            Assert.That((int)request.GetType().GetField("Cancelled").GetValue(request), Is.EqualTo(1));
            Assert.That(QueuedUncancelledHomes(), Is.Zero, "Canceled queued work must not remain available to SendLoop");
            ArmPiServiceResult cancelled = _telemetry.LastServiceResult;
            Assert.That(cancelled.Success || cancelled.Acknowledged, Is.False);
            Respond(id);
            Assert.That(_telemetry.LastServiceResult, Is.SameAs(cancelled), "A late response cannot turn cancellation into acceptance");
            PublishStatus(); Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.False);
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(QueuedUncancelledHomes(), Is.Zero);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [Test]
        public void DisconnectEndsAsUnconfirmedAndReconnectDoesNotReplayHome()
        {
            _controller.HomeArm(); HomeId();
            _telemetry.Disconnect(); Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.False);
            Assert.That(_controller.ArmReturnStatus, Does.Contain("unconfirmed"));
            Assert.That(Pending.Count, Is.Zero);
            InstallConnectedTelemetry(8); PublishStatus();
            for (int i = 0; i < 3; i++) Lifecycle(_controller, "Update");
            Assert.That(_controller.ArmReturnBusy, Is.False);
            Assert.That(Pending.Count, Is.Zero);
            Assert.That(QueuedUncancelledHomes(), Is.Zero);
            Assert.That(_client.Transport.HasSocket, Is.False);
        }

        [Test]
        public void CompletingHomeCannotRearmAnInputGrabbedDuringTheReturn()
        {
            Assert.That(_client.ConnectTo("127.0.0.1", 15001, out string error), Is.True, error);
            NeutralAck();
            var cartesian = _owner.AddComponent<ArmPiEndEffectorGrabController>();
            cartesian.client = _client; cartesian.telemetry = _telemetry;
            cartesian.robotModel = _owner.AddComponent<ArmPiRobotModel>();
            _controller.armGrab = cartesian;
            const string joints = "{\"op\":\"publish\",\"topic\":\"/joint_states\",\"msg\":{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":0}}," +
                "\"name\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"r_joint\"]," +
                "\"position\":[0,0.5235987755982988,-1.361356816555577,-1.7592918860102842,0,-1.780235837034216]}}";
            Receive(joints);
            cartesian.EnsureHandle();
            Lifecycle(cartesian.TargetGrabbable, "Awake");
            var locker = cartesian.TargetHandle.GetComponent<RigidbodyKinematicLocker>() ??
                cartesian.TargetHandle.gameObject.AddComponent<RigidbodyKinematicLocker>();
            Lifecycle(locker, "Awake"); Lifecycle(cartesian.TargetGrabbable, "Start");
            var source = new GameObject("Tracked return-time input"); source.transform.SetParent(_owner.transform, false);
            var tracked = source.AddComponent<ArmPiGrabControllerPoseSource>();
            tracked.pose = new Pose(cartesian.TargetHandle.position + Vector3.up * .05f, Quaternion.identity);
            var interactor = source.AddComponent<GrabInteractor>();
            var selector = new GameObject("Controller selector"); selector.transform.SetParent(source.transform, false);
            selector.AddComponent<ControllerSelector>().InjectController(tracked);
            Action<PointerEventType> pointer = type => cartesian.TargetGrabbable.ProcessPointerEvent(
                new PointerEvent(107, type, tracked.pose, interactor));
            var joint = _owner.AddComponent<ArmPiJointGrabController>();
            joint.client = _client; _controller.jointGrab = joint;
            HomeAndAccept();
            Assert.That(cartesian.Status, Does.Contain("return").IgnoreCase);
            Assert.That(joint.Status, Does.Contain("return").IgnoreCase);
            Assert.That(_client.Session.Arm.NeutralConfirmed, Is.False, "Home starts a new neutral barrier");
            NeutralAck();
            pointer(PointerEventType.Hover); pointer(PointerEventType.Select);
            Assert.That(cartesian.Grabbed && _client.Session.Arm.Grabbed, Is.True,
                "The SDK provider must own the held source; an isolated session flag would be a different source");
            Assert.That(_client.Session.Arm.Armed, Is.False);
            ReportHomingThenIdle();
            Assert.That(_controller.ArmReturnBusy || _client.ExternalMotionBlocked, Is.False);
            NeutralAck();
            _client.SetArmInput(true, true, ArmPiCartesianTarget.NeutralPlaceholder);
            Assert.That(_client.Session.Arm.Armed, Is.False, "Completion and an ACK cannot revive a held source");
            Assert.That(cartesian.Grabbed, Is.True);
            pointer(PointerEventType.Unselect);
            Assert.That(cartesian.Grabbed || _client.Session.Arm.Grabbed, Is.False);
            NeutralAck();
            Receive(joints);
            pointer(PointerEventType.Hover); pointer(PointerEventType.Select);
            Assert.That(_client.Session.Arm.Armed, Is.True, "Only release, a later neutral ACK, and a fresh grab may arm");
            Assert.That(_client.Transport.HasSocket, Is.False);
        }
    }
}
