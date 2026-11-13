#if UNITY_EDITOR
using System.Collections;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using UnityEngine;
using UnityEngine.TestTools;

namespace PuppyPi.Tests
{
    public class ArmPiCockpitPlacementTests
    {
        private GameObject _fixture;
        private Transform _cockpit;
        private Rigidbody _gripBody;
        private SphereCollider _gripCollider;
        private ConfigurableJoint _joint;
        private BallGripInput _input;
        private ArmPiV3Client _drive;
        private ArmPiRobotController _controller;
        private PuppyPiCockpitPlacement _placement;

        [UnityTearDown]
        public IEnumerator Cleanup()
        {
            if (_fixture != null) Object.Destroy(_fixture);
            yield return null;
        }

        private void BuildFixture()
        {
            _fixture = new GameObject("Offline cockpit placement fixture");
            _fixture.SetActive(false);
            _cockpit = new GameObject("Console with authored minus ninety degree tilt").transform;
            _cockpit.SetParent(_fixture.transform, false);
            _cockpit.SetPositionAndRotation(new Vector3(1, 0.7f, 2),
                Quaternion.Euler(0, 37, 0) * Quaternion.Euler(-90, 0, 0));
            var baseBody = _cockpit.gameObject.AddComponent<Rigidbody>();
            baseBody.isKinematic = true;
            baseBody.useGravity = false;
            var grip = new GameObject("Separate dynamic driving grip");
            grip.transform.SetParent(_cockpit, false);
            _gripBody = grip.AddComponent<Rigidbody>();
            _gripBody.useGravity = false;
            _gripCollider = grip.AddComponent<SphereCollider>();
            _gripCollider.center = new Vector3(0, 0, 0.105f);
            _gripCollider.radius = 0.045f;
            _joint = grip.AddComponent<ConfigurableJoint>();
            _joint.connectedBody = baseBody;
            _joint.autoConfigureConnectedAnchor = false;
            _joint.anchor = new Vector3(0.01f, 0.02f, 0.03f);
            _joint.connectedAnchor = _joint.anchor;
            _joint.xMotion = _joint.yMotion = _joint.zMotion = ConfigurableJointMotion.Locked;
            _joint.angularXMotion = _joint.angularYMotion = _joint.angularZMotion = ConfigurableJointMotion.Locked;

            _input = _cockpit.gameObject.AddComponent<BallGripInput>();
            _input.baseFrame = _cockpit;
            _input.grip = grip.transform;
            _input.editorPreview = false;
            _drive = _cockpit.gameObject.AddComponent<ArmPiV3Client>();
            _drive.input = _input;
            _drive.networkEnabled = false;
            _placement = _cockpit.gameObject.AddComponent<PuppyPiCockpitPlacement>();
            _placement.cockpitRoot = _cockpit;
            _placement.input = _input;
            _controller = _cockpit.gameObject.AddComponent<ArmPiRobotController>();
            _controller.driveClient = _drive;
            _controller.cockpitPlacement = _placement;
            _fixture.SetActive(true);
            _placement.EnsureHandle();
        }

        private void TickCoordinator()
        {
            typeof(ArmPiRobotController).GetMethod("Update", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(_controller, null);
        }

        private static void Pointer(Grabbable grab, PointerEventType kind, Pose pose) =>
            grab.ProcessPointerEvent(new PointerEvent(601, kind, pose));

        private Pose SelectHandle()
        {
            var pose = new Pose(_placement.HandleRoot.GetComponentInChildren<Collider>().transform.position,
                _placement.HandleRoot.rotation);
            Pointer(_placement.HandleGrabbable, PointerEventType.Hover, pose);
            Pointer(_placement.HandleGrabbable, PointerEventType.Select, pose);
            return pose;
        }

        private static void AssertPosition(Vector3 actual, Vector3 expected, string message) =>
            Assert.That(Vector3.Distance(actual, expected), Is.LessThan(0.002f), message);

        [UnityTest]
        public IEnumerator SdkGrabMovesAndRotatesWholeTiltedConsoleWithoutChangingGripNeutralOrJoint()
        {
            BuildFixture();
            yield return null;
            yield return new WaitForFixedUpdate();
            Vector3 rootStart = _cockpit.position;
            Quaternion rotationStart = _cockpit.rotation;
            Vector3 gripStart = _gripBody.position;
            Quaternion gripRotationStart = _gripBody.rotation;
            Quaternion neutral = _input.Neutral;
            Quaternion relative = Quaternion.Inverse(rotationStart) * gripRotationStart;
            Vector3 anchor = _joint.anchor;
            Vector3 connectedAnchor = _joint.connectedAnchor;
            Vector3 scale = _cockpit.localScale;
            Pose hand = SelectHandle();
            Assert.That(_placement.IsGrabbed, Is.True);

            Vector3 translation = new Vector3(0.2f, 0.15f, -0.1f);
            hand.position += translation;
            Pointer(_placement.HandleGrabbable, PointerEventType.Move, hand);
            AssertPosition(_cockpit.position, rootStart + translation, "body movement must follow the selected bar");
            AssertPosition(_gripBody.position, gripStart + translation, "the dynamic joystick must receive the same world translation");
            Assert.That(Quaternion.Angle(_cockpit.rotation, rotationStart), Is.LessThan(0.1f));

            Vector3 beforeRotation = _cockpit.position;
            Quaternion beforeRotationQuaternion = _cockpit.rotation;
            Vector3 gripBeforeRotation = _gripBody.position;
            Quaternion gripRotationBeforeRotation = _gripBody.rotation;
            hand.rotation = Quaternion.Euler(12, 30, 8) * hand.rotation;
            Pointer(_placement.HandleGrabbable, PointerEventType.Move, hand);
            Quaternion delta = _cockpit.rotation * Quaternion.Inverse(beforeRotationQuaternion);
            Assert.That(Quaternion.Angle(_cockpit.rotation, rotationStart), Is.GreaterThan(15));
            AssertPosition(_gripBody.position, _cockpit.position + delta * (gripBeforeRotation - beforeRotation),
                "all child physics bodies must share the console's rigid rotation");
            Assert.That(Quaternion.Angle(_gripBody.rotation, delta * gripRotationBeforeRotation), Is.LessThan(0.1f));
            Assert.That(Quaternion.Angle(Quaternion.Inverse(_cockpit.rotation) * _gripBody.rotation, relative), Is.LessThan(0.1f));
            Assert.That(Quaternion.Angle(_input.Neutral, neutral), Is.LessThan(0.1f));
            Assert.That(_joint.anchor, Is.EqualTo(anchor));
            Assert.That(_joint.connectedAnchor, Is.EqualTo(connectedAnchor));
            Assert.That(_joint.connectedBody, Is.SameAs(_cockpit.GetComponent<Rigidbody>()));
            Assert.That(_cockpit.localScale, Is.EqualTo(scale));

            Pointer(_placement.HandleGrabbable, PointerEventType.Unselect, hand);
            Assert.That(_placement.IsGrabbed, Is.False);
            Vector3 releasedRoot = _cockpit.position;
            Quaternion releasedRotation = _cockpit.rotation;
            Vector3 releasedGrip = _gripBody.position;
            yield return new WaitForSeconds(0.15f);
            AssertPosition(_cockpit.position, releasedRoot, "releasing the move bars must leave the console fixed");
            AssertPosition(_gripBody.position, releasedGrip, "release must not throw the dynamic grip");
            Assert.That(Quaternion.Angle(_cockpit.rotation, releasedRotation), Is.LessThan(0.1f));
            Assert.That(_cockpit.localScale, Is.EqualTo(scale));
            Assert.That(_drive.networkEnabled, Is.False);
        }

        [UnityTest]
        public IEnumerator DedicatedBarCollidersExcludeDrivingGripAndSelectionBlocksMotion()
        {
            BuildFixture();
            yield return null;
            Transform handle = _placement.HandleRoot;
            Rigidbody proxy = handle.GetComponent<Rigidbody>();
            var handGrab = handle.GetComponent<HandGrabInteractable>();
            var controllerGrab = handle.GetComponent<GrabInteractable>();
            Collider[] colliders = handle.GetComponentsInChildren<Collider>();
            Assert.That(colliders.Length, Is.EqualTo(2));
            Assert.That(proxy, Is.Not.SameAs(_gripBody));
            Assert.That(proxy, Is.Not.SameAs(_cockpit.GetComponent<Rigidbody>()));
            Assert.That(proxy.isKinematic, Is.True);
            Assert.That(proxy.useGravity, Is.False);
            Assert.That(handle.lossyScale.x, Is.EqualTo(1).Within(0.0001));
            Assert.That(handle.lossyScale.y, Is.EqualTo(1).Within(0.0001));
            Assert.That(handle.lossyScale.z, Is.EqualTo(1).Within(0.0001));
            foreach (Collider collider in colliders)
            {
                Assert.That(collider.isTrigger, Is.True);
                Assert.That(collider.attachedRigidbody, Is.SameAs(proxy));
                Assert.That(Mathf.Abs(collider.transform.localPosition.x), Is.EqualTo(_placement.handleOffsetMeters.x).Within(0.0001));
            }
            Assert.That(_gripCollider.attachedRigidbody, Is.SameAs(_gripBody));
            Assert.That(handGrab.Rigidbody, Is.SameAs(proxy));
            Assert.That(controllerGrab.Rigidbody, Is.SameAs(proxy));
            Assert.That(handGrab.PointableElement, Is.SameAs(_placement.HandleGrabbable));
            Assert.That(controllerGrab.PointableElement, Is.SameAs(_placement.HandleGrabbable));
            CollectionAssert.AreEquivalent(colliders, handGrab.Colliders);
            CollectionAssert.AreEquivalent(colliders, controllerGrab.Colliders);
            Assert.That(handGrab.Colliders, Has.No.Member(_gripCollider));
            Assert.That(_placement.HandleGrabbable.MaxGrabPoints, Is.EqualTo(1));

            Pose hand = SelectHandle();
            TickCoordinator();
            Assert.That(_placement.IsGrabbed, Is.True);
            Assert.That(_drive.ExternalMotionBlocked, Is.True);
            Assert.That(_drive.Session.Base.Armed || _drive.Session.Arm.Armed, Is.False);
            Assert.That(_input.ControlActive, Is.False);
            Pointer(_placement.HandleGrabbable, PointerEventType.Unselect, hand);
            TickCoordinator();
            Assert.That(_drive.ExternalMotionBlocked, Is.False);
            Assert.That(_drive.Session.Base.Armed || _drive.Session.Arm.Armed, Is.False, "releasing a positioning handle must never arm either channel");
            Assert.That(_drive.networkEnabled, Is.False);
        }

        [UnityTest]
        public IEnumerator InvalidTeleportLeavesPhysicsUntouchedAndCancelDropsSelection()
        {
            BuildFixture();
            yield return null;
            SelectHandle();
            Vector3 rootPosition = _cockpit.position;
            Quaternion rootRotation = _cockpit.rotation;
            Vector3 gripPosition = _gripBody.position;
            Quaternion gripRotation = _gripBody.rotation;
            Vector3 scale = _cockpit.localScale;
            Vector3 connectedAnchor = _joint.connectedAnchor;
            Assert.That(_placement.MoveTo(new Pose(new Vector3(float.NaN, 0, 0), Quaternion.identity)), Is.False);
            Assert.That(_placement.MoveTo(new Pose(rootPosition, new Quaternion(0, 0, 0, 0))), Is.False);
            Assert.That(_placement.MoveTo(new Pose(rootPosition, new Quaternion(0, float.PositiveInfinity, 0, 1))), Is.False);
            _placement.CancelGrab();
            Assert.That(_placement.IsGrabbed, Is.False);
            Assert.That(_placement.HandleGrabbable.SelectingPointsCount, Is.Zero);
            AssertPosition(_cockpit.position, rootPosition, "invalid poses and cancellation must not teleport the console");
            AssertPosition(_gripBody.position, gripPosition, "invalid poses must not alter physics bodies");
            Assert.That(Quaternion.Angle(_cockpit.rotation, rootRotation), Is.LessThan(0.1f));
            Assert.That(Quaternion.Angle(_gripBody.rotation, gripRotation), Is.LessThan(0.1f));
            Assert.That(_cockpit.localScale, Is.EqualTo(scale));
            Assert.That(_joint.connectedAnchor, Is.EqualTo(connectedAnchor));
            TickCoordinator();
            Assert.That(_drive.ExternalMotionBlocked, Is.False);
        }

        private MonoBehaviour CreateSummon(Transform head)
        {
            System.Type type = System.Type.GetType("SummonCockpit, Assembly-CSharp", true);
            var summon = (MonoBehaviour)_fixture.AddComponent(type);
            type.GetField("headCamera").SetValue(summon, head);
            type.GetField("cockpitBase").SetValue(summon, _cockpit);
            type.GetField("placeWhenTrackingReady").SetValue(summon, false);
            return summon;
        }

        private static bool SummonCall(MonoBehaviour summon, string method, params object[] arguments) =>
            (bool)summon.GetType().GetMethod(method).Invoke(summon, arguments);

        [UnityTest]
        public IEnumerator SummonUsesCloseHorizontalReachAndFacingRegardlessOfLookingUpOrDown()
        {
            BuildFixture();
            var head = new GameObject("Tracked head").transform;
            head.SetParent(_fixture.transform, false);
            head.position = new Vector3(2, 1.6f, -1);
            MonoBehaviour summon = CreateSummon(head);
            yield return null;
            yield return new WaitForFixedUpdate();
            Quaternion neutral = _input.Neutral;
            Vector3 scale = _cockpit.localScale;
            Quaternion expected = Quaternion.Euler(0, 45, 0) * Quaternion.Euler(0, 180, 0) * Quaternion.Euler(-90, 0, 0);
            foreach (float pitch in new[] { -70f, 0f, 65f, 90f, -90f })
            {
                head.rotation = Quaternion.Euler(pitch, 45, 0);
                Vector3 oldPosition = _cockpit.position;
                Quaternion oldRotation = _cockpit.rotation;
                Vector3 oldGripPosition = _gripBody.position;
                Quaternion oldGripRotation = _gripBody.rotation;
                SelectHandle();
                Assert.That(_placement.IsGrabbed, Is.True);
                Assert.That(SummonCall(summon, "TrySummon"), Is.True);
                Vector3 position = head.position + Quaternion.Euler(0, 45, 0) * Vector3.forward * .30f - Vector3.up * .45f;
                AssertPosition(_cockpit.position, position, "head pitch must not increase distance or move the console vertically");
                Assert.That(Quaternion.Angle(_cockpit.rotation, expected), Is.LessThan(.01f),
                    "the explicit facing180 and authored tilt survive repeated summons and vertical gaze");
                Quaternion delta = expected * Quaternion.Inverse(oldRotation);
                AssertPosition(_gripBody.position, position + delta * (oldGripPosition - oldPosition),
                    "summon preserves the actual dynamic grip's relative position");
                Assert.That(Quaternion.Angle(_gripBody.rotation, delta * oldGripRotation), Is.LessThan(.1f));
                Assert.That(Quaternion.Angle(_input.Neutral, neutral), Is.LessThan(.001f));
                Assert.That(_cockpit.localScale, Is.EqualTo(scale));
                Assert.That(_placement.IsGrabbed, Is.False);
                Assert.That(_placement.HandleGrabbable.SelectingPointsCount, Is.Zero);
                Assert.That(_input.ControlActive, Is.False);
                Assert.That(_drive.networkEnabled || _drive.Session.Base.Armed || _drive.Session.Arm.Armed, Is.False);
            }
        }

        [UnityTest]
        public IEnumerator InitialPlacementWaitsForTrackedHeadAndNeverContinuouslyFollowsIt()
        {
            BuildFixture();
            var head = new GameObject("Head initially at untracked origin").transform;
            head.SetParent(_fixture.transform, false);
            MonoBehaviour summon = CreateSummon(head);
            summon.GetType().GetField("placeWhenTrackingReady").SetValue(summon, true);
            yield return null;
            Vector3 original = _cockpit.position;
            for (int i = 0; i < 4; i++) Assert.That(SummonCall(summon, "TryInitialPlacement", false), Is.False);
            AssertPosition(_cockpit.position, original, "startup camera origin must not reposition the cockpit");
            head.SetPositionAndRotation(new Vector3(-1, 1.5f, 2), Quaternion.Euler(-50, 110, 0));
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            Assert.That(SummonCall(summon, "TryInitialPlacement", false), Is.False, "tracking interruption resets the settling frames");
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.True);
            Vector3 placed = head.position + Quaternion.Euler(0, 110, 0) * Vector3.forward * .30f - Vector3.up * .45f;
            AssertPosition(_cockpit.position, placed, "first placement uses the actual tracked head pose");
            Assert.That((bool)summon.GetType().GetProperty("InitialPlacementComplete").GetValue(summon), Is.True);
            head.SetPositionAndRotation(new Vector3(3, 1.7f, -2), Quaternion.Euler(40, -60, 0));
            for (int i = 0; i < 5; i++) Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            AssertPosition(_cockpit.position, placed, "normal tracking updates preserve the user's positioned console");
            Assert.That(_drive.networkEnabled, Is.False);
        }

        [UnityTest]
        public IEnumerator SystemRecenterWaitsForUpdatedTrackingThenRepositionsAgainWithoutArming()
        {
            BuildFixture();
            var head = new GameObject("System-recentered head").transform;
            head.SetParent(_fixture.transform, false);
            head.SetPositionAndRotation(new Vector3(0, 1.6f, 0), Quaternion.identity);
            MonoBehaviour summon = CreateSummon(head);
            yield return null;
            Assert.That(SummonCall(summon, "TrySummon"), Is.True);
            Vector3 oldPosition = _cockpit.position;
            // Dispatch the actual SDK event delegate without asking a headset or
            // native XR origin to recenter during a software test.
            System.Type displayType = null;
            foreach (System.Reflection.Assembly assembly in System.AppDomain.CurrentDomain.GetAssemblies())
            {
                displayType = assembly.GetType("OVRDisplay", false);
                if (displayType != null) break;
            }
            Assert.That(displayType, Is.Not.Null, "The installed Meta SDK display type must be loaded");
            object display = System.Activator.CreateInstance(displayType);
            summon.GetType().GetMethod("AttachDisplay", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(summon, new object[] { display });
            FieldInfo eventField = displayType.GetField("RecenteredPose", BindingFlags.Instance | BindingFlags.NonPublic);
            var callback = (System.Action)eventField.GetValue(display);
            Assert.That(callback, Is.Not.Null, "Summon must subscribe the real Meta system recenter event");
            callback.Invoke();
            Assert.That(SummonCall(summon, "TryInitialPlacement", false), Is.False);
            AssertPosition(_cockpit.position, oldPosition, "system origin changes must settle before using the new pose");
            head.SetPositionAndRotation(new Vector3(1, 1.65f, -2), Quaternion.Euler(60, -75, 0));
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.False);
            Assert.That(SummonCall(summon, "TryInitialPlacement", true), Is.True,
                "an explicit system recenter works even when automatic first placement is disabled/already complete");
            Vector3 expected = head.position + Quaternion.Euler(0, -75, 0) * Vector3.forward * .30f - Vector3.up * .45f;
            AssertPosition(_cockpit.position, expected, "hand and controller system recenter share the same queued workflow");
            Assert.That(_input.ControlActive || _drive.Session.Base.Armed || _drive.Session.Arm.Armed, Is.False);
            Assert.That(_drive.networkEnabled, Is.False);
            summon.enabled = false;
            Assert.That(eventField.GetValue(display), Is.Null, "disabling the listener must unsubscribe the SDK event");
        }

        [UnityTest]
        public IEnumerator InvalidSummonOffsetsDoNotMoveTheConsoleOrDynamicGrip()
        {
            BuildFixture();
            var head = new GameObject("Head for invalid layout").transform;
            head.SetParent(_fixture.transform, false);
            head.position = new Vector3(0, 1.6f, 0);
            MonoBehaviour summon = CreateSummon(head);
            yield return null;
            Vector3 position = _cockpit.position;
            Vector3 gripPosition = _gripBody.position;
            foreach (float invalid in new[] { float.NaN, float.PositiveInfinity, -.1f })
            {
                summon.GetType().GetField("distanceForward").SetValue(summon, invalid);
                Assert.That(SummonCall(summon, "TrySummon"), Is.False);
                AssertPosition(_cockpit.position, position, "invalid layout must leave the console untouched");
                AssertPosition(_gripBody.position, gripPosition, "invalid layout must leave child physics untouched");
            }
        }
    }
}
#endif
