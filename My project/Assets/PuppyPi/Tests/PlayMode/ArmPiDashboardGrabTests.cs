#if UNITY_EDITOR
using System.Collections;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.TestTools;
using UnityEngine.UI;

namespace PuppyPi.Tests
{
    public class ArmPiDashboardGrabTests
    {
        private GameObject _fixture;
        private ArmPiDashboard _panel;
        private ArmPiRobotController _controller;
        private ArmPiV3Client _drive;
        private Transform _joystick;
        private Transform _head;

        [UnityTearDown]
        public IEnumerator Cleanup()
        {
            if (_fixture != null) Object.Destroy(_fixture);
            yield return null;
        }

        private void BuildFixture(float initialScale = 1)
        {
            _fixture = new GameObject("Dashboard grab fixture");
            _fixture.SetActive(false);
            _fixture.AddComponent<EventSystem>();
            _fixture.AddComponent<PointableCanvasModule>();
            var cameraObject = new GameObject("Fixture head", typeof(Camera));
            cameraObject.transform.SetParent(_fixture.transform, false);
            cameraObject.tag = "MainCamera";
            _head = cameraObject.transform;
            _head.position = new Vector3(1, 1.6f, -2);
            _head.rotation = Quaternion.Euler(0, 25, 0);

            var controllerObject = new GameObject("Offline robot controller");
            controllerObject.transform.SetParent(_fixture.transform, false);
            var gripBase = new GameObject("Unrelated grip base");
            gripBase.transform.SetParent(controllerObject.transform, false);
            var grip = new GameObject("Unrelated physical joystick");
            grip.transform.SetParent(gripBase.transform, false);
            _joystick = grip.transform;
            _joystick.localPosition = new Vector3(0.3f, 0.4f, 0.5f);
            var input = gripBase.AddComponent<BallGripInput>();
            input.baseFrame = gripBase.transform;
            input.grip = _joystick;
            _drive = controllerObject.AddComponent<ArmPiV3Client>();
            _drive.input = input;
            _drive.networkEnabled = false;
            _controller = controllerObject.AddComponent<ArmPiRobotController>();
            _controller.driveClient = _drive;
            var panelObject = new GameObject("Dashboard host");
            panelObject.transform.SetParent(_fixture.transform, false);
            _panel = panelObject.AddComponent<ArmPiDashboard>();
            _panel.controller = _controller;
            _panel.initialScale = initialScale;
            _panel.showDesktopPanel = false;
            _controller.dashboard = _panel;
            _fixture.SetActive(true);
            _panel.Build();
            _panel.Recenter();
        }

        private void TickCoordinator()
        {
            typeof(ArmPiRobotController).GetMethod("Update", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(_controller, null);
        }

        private static void Pointer(Grabbable grab, int id, PointerEventType kind, Pose pose) =>
            grab.ProcessPointerEvent(new PointerEvent(id, kind, pose));

        private static void Select(Grabbable grab, int id, Pose pose)
        {
            Pointer(grab, id, PointerEventType.Hover, pose);
            Pointer(grab, id, PointerEventType.Select, pose);
        }

        private Pose GripPose(string side)
        {
            Collider collider = PanelRoot.GetComponentsInChildren<Collider>()
                .Single(item => side == "Left" ? item.transform.localPosition.x < -.01f : item.transform.localPosition.x > .01f);
            return new Pose(collider.transform.position, PanelRoot.rotation);
        }

        private Button Button(string name) => PanelRoot.GetComponentsInChildren<Button>(true)
            .Single(item => item.name == name);

        private void Click(string name)
        {
            var pointer = new PointerEventData(_fixture.GetComponent<EventSystem>()) { button = PointerEventData.InputButton.Left };
            ExecuteEvents.Execute(Button(name).gameObject, pointer, ExecuteEvents.pointerClickHandler);
        }

        private Transform PanelRoot => ((GameObject)typeof(ArmPiDashboard)
            .GetField("_root", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(_panel)).transform;
        private RawImage CameraView => PanelRoot.GetComponentsInChildren<RawImage>(true).Single();
        private string EnteredAddress => (string)typeof(ArmPiDashboard)
            .GetField("_address", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(_panel);

        private ArmPiTelemetryClient EligibleQueueOnlyHomeTelemetry()
        {
            // Actual service queue and UI, with synthetic ROS state and no socket worker.
            _controller.enabled = false;
            var telemetry = _controller.gameObject.AddComponent<ArmPiTelemetryClient>();
            _controller.telemetry = telemetry;
            const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
            System.Type transportType = typeof(ArmPiTelemetryClient).GetNestedType("Transport", BindingFlags.NonPublic);
            object transport = System.Activator.CreateInstance(transportType,
                flags | BindingFlags.Public, null, new object[] { new System.Uri("ws://127.0.0.1:15090/"), 3.0 }, null);
            transportType.GetField("Connected").SetValue(transport, true);
            transportType.GetField("Epoch").SetValue(transport, 1);
            typeof(ArmPiTelemetryClient).GetField("_transport", flags).SetValue(telemetry, transport);
            const string status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
                "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":7.6,\"battery_low\":false," +
                "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
                "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(status, out var parsedStatus), Is.True);
            typeof(ArmPiTelemetryClient).GetProperty("Status").GetSetMethod(true).Invoke(telemetry, new object[] { parsedStatus });
            double now = (double)System.Diagnostics.Stopwatch.GetTimestamp() / System.Diagnostics.Stopwatch.Frequency;
            typeof(ArmPiTelemetryClient).GetProperty("LastStatusTime").GetSetMethod(true).Invoke(telemetry, new object[] { now });
            typeof(ArmPiTelemetryClient).GetField("_statusEpoch", flags).SetValue(telemetry, 1);
            _controller.enabled = true;
            TickCoordinator();
            return telemetry;
        }

        [UnityTest]
        public IEnumerator ReturnArmButtonIsBesideArmControlsAndOneClickQueuesOneHomeRequest()
        {
            BuildFixture();
            yield return null;
            ArmPiTelemetryClient telemetry = EligibleQueueOnlyHomeTelemetry();
            typeof(ArmPiDashboard).GetMethod("Refresh", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(_panel, null);
            Assert.That(_controller.CanHome, Is.True);
            Button home = Button("RETURN ARM TO START");
            Assert.That(PanelRoot.GetComponentsInChildren<Button>(true).Count(item => item.name == "RETURN ARM TO START"), Is.EqualTo(1));
            Assert.That(PanelRoot.GetComponentsInChildren<Button>(true).Any(item => item.name == "HOME ARM"), Is.False);
            var rect = (RectTransform)home.transform;
            Assert.That(rect.anchoredPosition, Is.EqualTo(new Vector2(446, -344)));
            Assert.That(rect.sizeDelta, Is.EqualTo(new Vector2(370, 48)));
            Assert.That(((RectTransform)Button("RESET ROBOT").transform).sizeDelta.x, Is.EqualTo(400));
            var notice = (Text)typeof(ArmPiDashboard).GetField("_homeNotice", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(_panel);
            Assert.That(notice.rectTransform.anchoredPosition, Is.EqualTo(new Vector2(446, -396)));
            Assert.That(notice.rectTransform.sizeDelta, Is.EqualTo(new Vector2(370, 24)));
            Assert.That(home.interactable, Is.True);

            Click("RETURN ARM TO START");
            var pending = (IDictionary)typeof(ArmPiTelemetryClient).GetField("_pending", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(telemetry);
            Assert.That(pending.Count, Is.EqualTo(1));
            object request = pending.Values.Cast<object>().Single();
            Assert.That(request.GetType().GetField("Service").GetValue(request), Is.EqualTo(ArmPiTelemetryClient.HomeService));
            Assert.That(_controller.ArmReturnBusy, Is.True);
            Assert.That(home.interactable, Is.False, "the click refreshes eligibility immediately, before the next frame");
            Assert.That(home.GetComponentInChildren<Text>().text, Is.EqualTo("RETURNING..."));
            Assert.That(home.name, Is.EqualTo("RETURN ARM TO START"), "progress changes the caption, not the button identity");
            Assert.That(notice.text, Is.EqualTo(_controller.ArmReturnStatus));
            Click("RETURN ARM TO START");
            Assert.That(pending.Count, Is.EqualTo(1), "rapid duplicate UI clicks cannot enqueue another robot movement");
            Assert.That(_drive.Transport.HasSocket, Is.False);
            Assert.That(_drive.networkEnabled, Is.False);
        }

        private void AssertUiSurfaceFollowsCanvas()
        {
            Canvas canvas = PanelRoot.GetComponentInChildren<Canvas>();
            var pointable = canvas.GetComponent<PointableCanvas>();
            var poke = canvas.GetComponentInChildren<PokeInteractable>();
            var ray = canvas.GetComponentInChildren<RayInteractable>();
            Assert.That(canvas.GetComponent<GraphicRaycaster>(), Is.Not.Null);
            Assert.That(pointable.Canvas, Is.SameAs(canvas));
            Assert.That(poke.PointableElement, Is.SameAs(pointable));
            Assert.That(ray.PointableElement, Is.SameAs(pointable));
            Assert.That(poke.SurfacePatch, Is.SameAs(ray.Surface));
            Transform surface = ray.Surface.Transform;
            Vector3 center = surface.position;
            Vector3 forward = surface.forward;
            Assert.That(ray.Surface.Raycast(new Ray(center - forward * 0.25f, forward), out var rayHit), Is.True);
            Assert.That(Vector3.Distance(rayHit.Point, center), Is.LessThan(0.001));
            Assert.That(poke.SurfacePatch.ClosestSurfacePoint(center - forward * 0.02f, out var pokeHit, 0.1f), Is.True);
            Assert.That(Vector3.Distance(pokeHit.Point, center), Is.LessThan(0.001));
            var rect = (RectTransform)canvas.transform;
            Vector3 outside = canvas.transform.TransformPoint(new Vector3(rect.rect.xMax + 10, 0, 0));
            Assert.That(ray.Surface.Raycast(new Ray(outside - forward * 0.25f, forward), out _), Is.False,
                "the button surface must stay bounded after moving or resizing the dashboard");
        }

        [UnityTest]
        public IEnumerator HeadPitchDoesNotSendRecenteredDashboardBeyondTheReachableWorkspace()
        {
            BuildFixture(.65f);
            yield return null;
            _head.rotation = Quaternion.Euler(75, 125, 0);
            _panel.Recenter(_head);
            Vector3 first = PanelRoot.position;
            Assert.That(PanelRoot.localScale.x, Is.EqualTo(.65f).Within(.001f));
            Assert.That((first - _head.position).magnitude, Is.LessThan(.75f));
            Assert.That(first.y - _head.position.y, Is.EqualTo(.05f).Within(.001f));
            _head.rotation = Quaternion.Euler(-70, 125, 0);
            _panel.Recenter(_head);
            Assert.That(Vector3.Distance(PanelRoot.position, first), Is.LessThan(.001f),
                "recenter distance and height must not depend on looking down or up");
            AssertCanvasAndRimGeometry("pitched head workspace placement");
            AssertUiSurfaceFollowsCanvas();
        }

        private Bounds InPanelBounds(Transform item, Bounds localBounds)
        {
            Bounds result = default;
            for (int i = 0; i < 8; i++)
            {
                Vector3 signs = new Vector3((i & 1) == 0 ? -1 : 1,
                    (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1);
                Vector3 local = localBounds.center + Vector3.Scale(localBounds.extents, signs);
                Vector3 point = PanelRoot.InverseTransformPoint(item.TransformPoint(local));
                if (i == 0) result = new Bounds(point, Vector3.zero);
                else result.Encapsulate(point);
            }
            return result;
        }

        private void AssertCanvasAndRimGeometry(string phase)
        {
            Canvas.ForceUpdateCanvases();
            Canvas canvas = PanelRoot.GetComponentInChildren<Canvas>();
            Assert.That(canvas.renderMode, Is.EqualTo(RenderMode.WorldSpace), phase);
            var rect = (RectTransform)canvas.transform;
            var corners = new Vector3[4];
            rect.GetWorldCorners(corners);
            Bounds face = new Bounds(PanelRoot.InverseTransformPoint(corners[0]), Vector3.zero);
            foreach (Vector3 corner in corners) face.Encapsulate(PanelRoot.InverseTransformPoint(corner));
            Assert.That(face.center.magnitude, Is.LessThan(.001f),
                phase + ": the rendered canvas must be centered on the physical frame");
            Assert.That(face.size.z, Is.LessThan(.001f), phase + ": canvas and frame must share a plane");
            Assert.That(face.size.x, Is.GreaterThan(.1f), phase);
            Assert.That(face.size.y, Is.GreaterThan(.1f), phase);

            BoxCollider[] rims = PanelRoot.GetComponentsInChildren<BoxCollider>();
            Assert.That(rims.Length, Is.EqualTo(4), phase);
            foreach (BoxCollider rim in rims)
            {
                Bounds bounds = InPanelBounds(rim.transform, new Bounds(rim.center, rim.size));
                var image = rim.GetComponent<Image>();
                Assert.That(image, Is.Not.Null,
                    phase + ": each visible rim and its grab collider must share a UI RectTransform");
                Assert.That(image.enabled, Is.True, phase);
                Assert.That(image.raycastTarget, Is.False, phase + ": borders must not intercept button events");
                Assert.That(rim.GetComponentInParent<Canvas>(), Is.SameAs(canvas),
                    phase + ": border and interface must use the same Canvas rendering path");
                Assert.That(rim.GetComponent<MeshRenderer>(), Is.Null,
                    phase + ": no separate 3D border may diverge from the Canvas in XR rendering");
                Assert.That(rim.attachedRigidbody, Is.SameAs(PanelRoot.GetComponent<Rigidbody>()), phase);
                var drawnCorners = new Vector3[4];
                image.rectTransform.GetWorldCorners(drawnCorners);
                Bounds drawn = new Bounds(PanelRoot.InverseTransformPoint(drawnCorners[0]), Vector3.zero);
                foreach (Vector3 corner in drawnCorners) drawn.Encapsulate(PanelRoot.InverseTransformPoint(corner));
                Assert.That(drawn.center.x, Is.EqualTo(bounds.center.x).Within(.001f), phase + ": visible/collider X center");
                Assert.That(drawn.center.y, Is.EqualTo(bounds.center.y).Within(.001f), phase + ": visible/collider Y center");
                Assert.That(drawn.center.z, Is.EqualTo(bounds.center.z).Within(.001f), phase + ": visible/collider plane");
                Assert.That(drawn.size.x, Is.EqualTo(bounds.size.x).Within(.001f), phase + ": visible/collider width");
                Assert.That(drawn.size.y, Is.EqualTo(bounds.size.y).Within(.001f), phase + ": visible/collider height");
                Assert.That(bounds.center.z, Is.EqualTo(face.center.z).Within(.001f), phase + ": rim depth");
                if (bounds.size.y > bounds.size.x)
                {
                    float innerFace = bounds.center.x < 0 ? bounds.max.x : bounds.min.x;
                    float canvasEdge = bounds.center.x < 0 ? face.min.x : face.max.x;
                    Assert.That(innerFace, Is.EqualTo(canvasEdge).Within(.001f), phase + ": side rim inner face");
                    Assert.That(bounds.min.y, Is.EqualTo(face.min.y).Within(.001f), phase + ": side rim bottom");
                    Assert.That(bounds.max.y, Is.EqualTo(face.max.y).Within(.001f), phase + ": side rim top");
                }
                else
                {
                    float innerFace = bounds.center.y < 0 ? bounds.max.y : bounds.min.y;
                    float canvasEdge = bounds.center.y < 0 ? face.min.y : face.max.y;
                    Assert.That(innerFace, Is.EqualTo(canvasEdge).Within(.001f), phase + ": horizontal rim inner face");
                    Assert.That(bounds.min.x, Is.EqualTo(face.min.x).Within(.001f), phase + ": horizontal rim left");
                    Assert.That(bounds.max.x, Is.EqualTo(face.max.x).Within(.001f), phase + ": horizontal rim right");
                }
            }
        }

        [UnityTest]
        public IEnumerator CanvasAndRenderedRimStayAlignedThroughSdkMoveResizeAndRecenter()
        {
            BuildFixture();
            yield return null;
            yield return null;
            AssertCanvasAndRimGeometry("initial frame/canvas rebuild");
            AssertUiSurfaceFollowsCanvas();

            Transform root = PanelRoot;
            var grab = root.GetComponent<Grabbable>();
            Vector3 initial = root.position;
            Pose first = GripPose("Left");
            Select(grab, 701, first);
            first.position += new Vector3(.16f, .09f, -.08f);
            first.rotation = Quaternion.Euler(11, 29, -13) * first.rotation;
            Pointer(grab, 701, PointerEventType.Move, first);
            yield return null;
            Assert.That(Vector3.Distance(root.position, initial), Is.GreaterThan(.05f));
            AssertCanvasAndRimGeometry("one-hand SDK movement");
            AssertUiSurfaceFollowsCanvas();
            Pointer(grab, 701, PointerEventType.Unselect, first);

            Pose left = GripPose("Left"), right = GripPose("Right");
            Select(grab, 702, left);
            Select(grab, 703, right);
            Vector3 span = right.position - left.position;
            foreach (float factor in new[] { 1.6f, 5f, .01f })
            {
                right.position = left.position + span * factor;
                Pointer(grab, 703, PointerEventType.Move, right);
                yield return null;
                Assert.That(root.localScale.x, Is.EqualTo(Mathf.Clamp(factor, .35f, 2f)).Within(.001f));
                AssertCanvasAndRimGeometry("two-hand SDK scale " + factor);
                AssertUiSurfaceFollowsCanvas();
            }

            Vector3 scale = root.localScale;
            _head.position += new Vector3(.2f, .1f, .15f);
            _panel.Recenter();
            yield return null;
            Assert.That(grab.SelectingPointsCount, Is.Zero);
            Assert.That(root.localScale, Is.EqualTo(scale));
            AssertCanvasAndRimGeometry("recenter/canvas rebuild");
            AssertUiSurfaceFollowsCanvas();
            Assert.That(_drive.networkEnabled || _drive.Transport.HasSocket, Is.False);
        }

        [UnityTest]
        public IEnumerator OneHandMovesOnlyDashboardAndBlocksDrivingUntilReleased()
        {
            BuildFixture();
            yield return null;
            Transform panelRoot = PanelRoot;
            var grab = panelRoot.GetComponent<Grabbable>();
            Vector3 hostPosition = _panel.transform.position;
            Vector3 controllerPosition = _controller.transform.position;
            Vector3 joystickPosition = _joystick.position;
            Vector3 initialPosition = panelRoot.position;
            Quaternion initialRotation = panelRoot.rotation;
            Assert.That(panelRoot.GetComponents<MonoBehaviour>().Any(item => item.GetType().Name == "OneGrabFreeTransformer"), Is.True);
            Assert.That(panelRoot.GetComponents<MonoBehaviour>().Any(item => item.GetType().Name == "TwoGrabFreeTransformer"), Is.True);
            Assert.That(panelRoot.GetComponent<HandGrabInteractable>().PointableElement, Is.SameAs(grab));
            Assert.That(panelRoot.GetComponent<GrabInteractable>().PointableElement, Is.SameAs(grab));
            Assert.That(panelRoot.GetComponent<Rigidbody>().isKinematic, Is.True);
            Assert.That(panelRoot.GetComponent<Rigidbody>().useGravity, Is.False);
            Assert.That(panelRoot.GetComponentsInChildren<DistanceHandGrabInteractable>(true), Is.Empty);
            Assert.That(panelRoot.GetComponentsInChildren<DistanceGrabInteractable>(true), Is.Empty);
            Collider[] colliders = panelRoot.GetComponentsInChildren<Collider>();
            Assert.That(colliders.Length, Is.EqualTo(4));
            Physics.SyncTransforms();
            foreach (Collider collider in colliders)
            {
                Assert.That(collider.isTrigger, Is.True);
                Assert.That(Vector3.Distance(collider.ClosestPoint(panelRoot.position), panelRoot.position), Is.GreaterThan(0.1),
                    "only the outer rim may be grabbed, not the central button area");
            }
            AssertUiSurfaceFollowsCanvas();

            Pose pose = GripPose("Left");
            Select(grab, 301, pose);
            TickCoordinator();
            Assert.That(_panel.IsGrabbed, Is.True);
            Assert.That(_drive.ExternalMotionBlocked, Is.True, "positioning a panel must force driving to neutral");
            pose.position += new Vector3(0.2f, 0.15f, -0.1f);
            pose.rotation = Quaternion.Euler(12, 30, 8) * pose.rotation;
            Pointer(grab, 301, PointerEventType.Move, pose);
            Assert.That(Vector3.Distance(panelRoot.position, initialPosition), Is.GreaterThan(0.05));
            Assert.That(Quaternion.Angle(panelRoot.rotation, initialRotation), Is.GreaterThan(10));
            Assert.That(panelRoot.localScale, Is.EqualTo(Vector3.one));
            Assert.That(_panel.transform.position, Is.EqualTo(hostPosition));
            Assert.That(_controller.transform.position, Is.EqualTo(controllerPosition));
            Assert.That(_joystick.position, Is.EqualTo(joystickPosition));
            AssertUiSurfaceFollowsCanvas();

            Pointer(grab, 301, PointerEventType.Unselect, pose);
            TickCoordinator();
            Assert.That(_panel.IsGrabbed, Is.False);
            Assert.That(_drive.ExternalMotionBlocked, Is.False);
            Vector3 releasedPosition = panelRoot.position;
            Quaternion releasedRotation = panelRoot.rotation;
            yield return new WaitForSeconds(0.15f);
            Assert.That(Vector3.Distance(panelRoot.position, releasedPosition), Is.LessThan(0.001), "release must not throw the dashboard");
            Assert.That(Quaternion.Angle(panelRoot.rotation, releasedRotation), Is.LessThan(0.1));
            Assert.That(_drive.networkEnabled, Is.False, "the fixture must never connect to a robot");
        }

        [UnityTest]
        public IEnumerator TwoHandsApplyUniformBoundsWithoutStretchingCanvasOrImageRect()
        {
            BuildFixture();
            yield return null;
            Transform root = PanelRoot;
            var grab = root.GetComponent<Grabbable>();
            Transform canvas = root.GetComponentInChildren<Canvas>().transform;
            Vector3 pixels = canvas.localScale;
            float imageRatio = CameraView.rectTransform.rect.width / CameraView.rectTransform.rect.height;
            Canvas.ForceUpdateCanvases();
            Pose left = GripPose("Left"), right = GripPose("Right");
            Select(grab, 401, left);
            Select(grab, 402, right);
            Assert.That(grab.SelectingPointsCount, Is.EqualTo(2), "the second hand must join rather than transfer selection");
            Vector3 initialSpan = right.position - left.position;
            right.position = left.position + initialSpan * 5;
            Pointer(grab, 402, PointerEventType.Move, right);
            Assert.That(root.localScale.x, Is.EqualTo(2f).Within(0.001));
            Assert.That(root.localScale.y, Is.EqualTo(root.localScale.x).Within(0.0001));
            Assert.That(root.localScale.z, Is.EqualTo(root.localScale.x).Within(0.0001));
            Assert.That(canvas.localScale, Is.EqualTo(pixels), "pixel-to-meter scale belongs to the canvas, not the grab transformer");
            AssertUiSurfaceFollowsCanvas();
            Canvas.ForceUpdateCanvases();
            Vector3[] corners = new Vector3[4];
            CameraView.rectTransform.GetWorldCorners(corners);
            Assert.That(Vector3.Distance(corners[0], corners[3]) / Vector3.Distance(corners[0], corners[1]),
                Is.EqualTo(imageRatio).Within(0.001));
            Assert.That(CameraView.uvRect, Is.EqualTo(new Rect(0, 0, 1, 1)), "resizing must not crop the source image");

            right.position = left.position + initialSpan.normalized * 0.01f;
            Pointer(grab, 402, PointerEventType.Move, right);
            Assert.That(root.localScale.x, Is.EqualTo(.35f).Within(0.001));
            Assert.That(root.localScale.y, Is.EqualTo(root.localScale.x).Within(0.0001));
            Assert.That(root.localScale.z, Is.EqualTo(root.localScale.x).Within(0.0001));
            AssertUiSurfaceFollowsCanvas();
            Pointer(grab, 401, PointerEventType.Unselect, left);
            Pointer(grab, 402, PointerEventType.Unselect, right);
        }

        [UnityTest]
        public IEnumerator RecenterKeepsChosenScaleCancelsGrabAndOrdinaryButtonsIgnoreDragging()
        {
            BuildFixture();
            yield return null;
            Transform root = PanelRoot;
            var grab = root.GetComponent<Grabbable>();
            Pose left = GripPose("Left"), right = GripPose("Right");
            Select(grab, 501, left);
            Select(grab, 502, right);
            right.position = left.position + (right.position - left.position) * 1.5f;
            Pointer(grab, 502, PointerEventType.Move, right);
            Assert.That(root.localScale.x, Is.EqualTo(1.5f).Within(0.001));
            Click("1");
            Assert.That(EnteredAddress, Is.Empty, "ordinary address buttons must be ignored while the dashboard is being grabbed");
            Click("STOP");
            Assert.That(_drive.Session.Emergency, Is.True, "STOP remains available during frame manipulation");

            Vector3 scale = root.localScale;
            Vector3 oldPosition = root.position;
            _head.position += new Vector3(0.3f, 0.1f, 0.2f);
            _panel.Recenter();
            Assert.That(root.localScale, Is.EqualTo(scale), "recenter must preserve the user's chosen size");
            Vector3 forward = Vector3.ProjectOnPlane(_head.forward, Vector3.up).normalized;
            Vector3 viewerRight = Vector3.Cross(Vector3.up, forward).normalized;
            Vector3 expected = _head.position + forward * .6f + viewerRight * .4f + Vector3.up * .05f;
            Assert.That(Vector3.Distance(root.position, expected), Is.LessThan(.001f));
            Assert.That(Quaternion.Angle(root.rotation,
                Quaternion.LookRotation(Vector3.ProjectOnPlane(expected - _head.position, Vector3.up), Vector3.up)), Is.LessThan(.001f));
            Assert.That(Vector3.Distance(root.position, oldPosition), Is.GreaterThan(0.05));
            Assert.That(grab.SelectingPointsCount, Is.Zero, "recenter must cancel obsolete hand offsets");
            Assert.That(_panel.IsGrabbed, Is.False);
            TickCoordinator();
            Assert.That(_drive.ExternalMotionBlocked, Is.False);
            AssertUiSurfaceFollowsCanvas();
            Click("1");
            Assert.That(EnteredAddress, Is.EqualTo("1"), "the same address button works after frame manipulation ends");
        }
    }
}
#endif
