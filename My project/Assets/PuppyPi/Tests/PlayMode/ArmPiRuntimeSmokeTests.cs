using System.Collections;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.Grab;
using Oculus.Interaction.HandGrab;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.TestTools;
using UnityEngine.UI;

namespace PuppyPi.Tests
{
    public sealed class ArmPiRuntimeSmokeTests
    {
        private GameObject _root;

        [UnityTearDown]
        public IEnumerator Cleanup()
        {
            if (_root != null) Object.Destroy(_root);
            yield return null;
        }

        [UnityTest]
        public IEnumerator WiredArmPiLifecycleBuildsUiAndFailsClosedWithoutConnecting()
        {
            _root = new GameObject("ArmPi offline runtime smoke fixture");
            _root.SetActive(false);
            var viewer = new GameObject("Offline viewer", typeof(Camera));
            viewer.transform.SetParent(_root.transform, false);
            viewer.transform.position = new Vector3(0, 1.5f, 0);
            viewer.tag = "MainCamera";
            var eventSystem = new GameObject("Scoped ArmPi event system", typeof(EventSystem), typeof(PointableCanvasModule));
            eventSystem.transform.SetParent(_root.transform, false);

            var grip = new GameObject("Offline console grip");
            grip.transform.SetParent(_root.transform, false);
            var input = _root.AddComponent<BallGripInput>();
            input.baseFrame = _root.transform;
            input.grip = grip.transform;
            var client = _root.AddComponent<ArmPiV3Client>();
            client.input = input;
            var telemetry = _root.AddComponent<ArmPiTelemetryClient>();
            var discovery = _root.AddComponent<ArmPiDiscovery>();
            var camera = _root.AddComponent<PuppyPiCameraStream>();
            var screen = _root.AddComponent<PuppyPiFloatingScreen>();
            screen.head = viewer.transform;
            var modelObject = new GameObject("Offline reported arm anchor");
            modelObject.transform.SetParent(_root.transform, false);
            modelObject.transform.position = new Vector3(.4f, .8f, .7f);
            var model = modelObject.AddComponent<ArmPiRobotModel>();
            var arm = _root.AddComponent<ArmPiEndEffectorGrabController>();
            arm.client = client;
            arm.telemetry = telemetry;
            arm.robotModel = model;
            arm.armAnchor = modelObject.transform;
            var controller = _root.AddComponent<ArmPiRobotController>();
            var dashboard = _root.AddComponent<ArmPiDashboard>();
            dashboard.showDesktopPanel = false;
            dashboard.controller = controller;
            controller.driveClient = client;
            controller.telemetry = telemetry;
            controller.discovery = discovery;
            controller.cameraStream = camera;
            controller.cameraScreen = screen;
            controller.dashboard = dashboard;
            controller.robotModel = model;
            controller.armGrab = arm;
            int sent = 0;
            client.Transport.PacketSent += packet => sent++;

            _root.SetActive(true);
            // Exercise real Start/Update/physics lifecycles instead of invoking private methods.
            yield return null;
            yield return new WaitForFixedUpdate();
            yield return null;

            Transform panel = _root.transform.Find("ArmPi movable VR dashboard");
            Assert.That(panel, Is.Not.Null, "the actual dashboard Start must construct its UI");
            Assert.That(panel.gameObject.activeInHierarchy, Is.True);
            Assert.That(panel.GetComponentsInChildren<Button>().Length, Is.GreaterThan(10));
            Assert.That(panel.GetComponentInChildren<Canvas>().renderMode, Is.EqualTo(RenderMode.WorldSpace));
            Assert.That(arm.TargetHandle, Is.Not.Null, "Start must construct the separate target handle");
            Assert.That(arm.Ready, Is.False);
            Assert.That(arm.CanSetGripper, Is.False);
            Assert.That(arm.Grabbed, Is.False);
            foreach (Renderer renderer in arm.TargetHandle.GetComponentsInChildren<Renderer>(true))
                Assert.That(renderer.enabled, Is.False, "unknown reported feedback must not display a usable target");
            foreach (Collider collider in arm.TargetHandle.GetComponentsInChildren<Collider>(true))
                Assert.That(collider.enabled, Is.False);
            Assert.That(arm.TargetHandle.GetComponent<HandGrabInteractable>().enabled, Is.False);
            Assert.That(arm.TargetHandle.GetComponent<GrabInteractable>().enabled, Is.False);
            Assert.That(model.HasPose, Is.False);
            Assert.That(telemetry.PositionSource, Is.EqualTo(ArmPiPositionSource.Unknown));
            Assert.That(client.Transport.Enabled, Is.False);
            Assert.That(client.Transport.HasSocket, Is.False);
            Assert.That(telemetry.ConnectionState, Is.EqualTo("Disconnected"));
            Assert.That(discovery.Searching, Is.False);
            Assert.That(camera.IsStreaming, Is.False);
            Assert.That(sent, Is.Zero, "enabling and running a disconnected cockpit must emit no robot packets");
            LogAssert.NoUnexpectedReceived();

            controller.Stop();
            Assert.That(client.Session.EmergencyStopPending, Is.True);
            _root.SetActive(false);
            yield return null;
            Assert.That(panel.gameObject.activeInHierarchy, Is.False);
            Assert.That(arm.TargetHandle.gameObject.activeInHierarchy, Is.False);
            Assert.That(client.Session.Base.Armed, Is.False);
            Assert.That(client.Session.Arm.Armed, Is.False);
            Assert.That(client.Session.Base.NeutralConfirmed, Is.False);
            Assert.That(client.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(client.Session.EmergencyStopPending, Is.True, "disabling must retain an unacknowledged stop intent");
            Assert.That(client.Transport.HasSocket, Is.False);
            Assert.That(discovery.Searching, Is.False);
            Assert.That(sent, Is.Zero);
            LogAssert.NoUnexpectedReceived();
        }
    }
}
