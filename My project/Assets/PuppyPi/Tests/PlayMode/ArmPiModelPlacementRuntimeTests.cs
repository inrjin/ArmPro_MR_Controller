#if UNITY_EDITOR
using System.Collections;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.GrabAPI;
using Oculus.Interaction.HandGrab;
using UnityEngine;
using UnityEngine.TestTools;

namespace PuppyPi.Tests
{
    public sealed class ArmPiModelPlacementRuntimeTests
    {
        private GameObject _fixture;
        private ArmPiModelPlacement _placement;
        private ArmPiV3Client _client;
        private ArmPiRobotModel _model;
        private Transform _reported, _target;
        private Collider _reportedCollider;
        private Component _interactor;
        private PhysicsTestHandSource _hand;
        private ArmPiStickControllerPoseSource _controller;
        private int _sent;

        [UnityTearDown]
        public IEnumerator Cleanup()
        {
            if (_fixture != null) Object.Destroy(_fixture);
            yield return null;
        }

        [UnityTest]
        public IEnumerator HandSdkMovesOnlyTheSharedDisplayFrameAndRequiresFreshGrabAfterTrackingLoss()
        { yield return Exercise(true); }

        [UnityTest]
        public IEnumerator ControllerSdkMovesOnlyTheSharedDisplayFrameAndRequiresFreshGrabAfterTrackingLoss()
        { yield return Exercise(false); }

        private void Build(bool hand)
        {
            _sent = 0; _hand = null; _controller = null;
            _fixture = new GameObject("Offline visual robot placement fixture"); _fixture.SetActive(false);
            _client = _fixture.AddComponent<ArmPiV3Client>();
            _client.Transport.PacketSent += packet => _sent++;
            var coordinator = _fixture.AddComponent<ArmPiRobotController>(); coordinator.driveClient = _client;
            var display = new GameObject("Shared reported and target frame"); display.transform.SetParent(_fixture.transform, false);
            display.transform.SetPositionAndRotation(new Vector3(1, .9f, 2), Quaternion.Euler(0, 37, 0));
            _model = display.AddComponent<ArmPiRobotModel>(); _model.visualScale = 1.5f;
            _reported = GameObject.CreatePrimitive(PrimitiveType.Cube).transform;
            _reported.name = "Reported robot"; _reported.SetParent(display.transform, false);
            _reported.localPosition = new Vector3(0, .1f, 0); _reported.localScale = Vector3.one * .1f;
            _reportedCollider = _reported.GetComponent<Collider>(); _reportedCollider.isTrigger = true;
            _reported.gameObject.AddComponent<Rigidbody>().isKinematic = true;
            _target = new GameObject("Joint target preview").transform; _target.SetParent(display.transform, false);
            _target.localPosition = new Vector3(.1f, .3f, -.05f); _target.localRotation = Quaternion.Euler(10, -20, 35);
            _target.gameObject.AddComponent<Rigidbody>().isKinematic = true;
            _placement = display.AddComponent<ArmPiModelPlacement>();
            _placement.modelRoot = display.transform; _placement.robotModel = _model; _placement.controller = coordinator;
            coordinator.robotModel = _model; coordinator.modelPlacement = _placement;

            var source = new GameObject(hand ? "Tracked hand" : "Tracked controller");
            source.transform.SetParent(_fixture.transform, false); source.transform.localPosition = Vector3.one * 10;
            var body = source.AddComponent<Rigidbody>(); body.isKinematic = true;
            var collider = source.AddComponent<SphereCollider>(); collider.isTrigger = true; collider.radius = .01f;
            if (hand)
            {
                _hand = source.AddComponent<PhysicsTestHandSource>();
                var api = source.AddComponent<HandGrabAPI>(); api.InjectHand(_hand);
                var interactor = source.AddComponent<HandGrabInteractor>();
                interactor.InjectHand(_hand); interactor.InjectHandGrabApi(api);
                interactor.InjectRigidbody(body); interactor.InjectGrabOrigin(source.transform); _interactor = interactor;
            }
            else
            {
                _controller = source.AddComponent<ArmPiStickControllerPoseSource>();
                var selectorRoot = new GameObject("Controller selector"); selectorRoot.transform.SetParent(source.transform, false);
                var selector = selectorRoot.AddComponent<ControllerSelector>(); selector.InjectController(_controller);
                var interactor = source.AddComponent<GrabInteractor>(); interactor.InjectAllGrabInteractor(selector, body);
                _interactor = interactor;
            }
            _fixture.SetActive(true);
        }

        private void Dispatch(int pointer, PointerEventType type, Pose pose)
        {
            if (_hand != null) _hand.rootPose = pose; else _controller.pose = pose;
            _placement.HandleGrabbable.ProcessPointerEvent(new PointerEvent(pointer, type, pose, _interactor));
        }

        private IEnumerator Exercise(bool hand)
        {
            Build(hand); yield return null; yield return new WaitForFixedUpdate();
            _placement.SendMessage("OnApplicationFocus", true);
            _client.SendMessage("OnApplicationFocus", true);
            Assert.That(_placement.HandleRoot.gameObject.activeInHierarchy, Is.True, "base handles must be available before any connection");
            var grab = _placement.HandleGrabbable;
            Assert.That(grab.GetComponent<GrabFreeTransformer>(), Is.Null, "the explicit placement transformer must survive real SDK Awake/Start");
            Assert.That(grab.MaxGrabPoints, Is.EqualTo(1)); Assert.That(grab.TransferOnSecondSelection, Is.False);
            Collider[] bars = _placement.HandleRoot.GetComponentsInChildren<Collider>();
            Assert.That(bars.Length, Is.EqualTo(2));
            CollectionAssert.AreEquivalent(bars, _placement.HandleRoot.GetComponent<GrabInteractable>().Colliders);
            CollectionAssert.AreEquivalent(bars, _placement.HandleRoot.GetComponent<HandGrabInteractable>().Colliders);
            Assert.That(bars, Has.No.Member(_reportedCollider), "the placement proxy must never own the robot or control-target colliders");
            foreach (Collider bar in bars) Assert.That(bar.attachedRigidbody, Is.SameAs(_placement.HandleRoot.GetComponent<Rigidbody>()));
            Vector3 initial = _model.transform.position, reportedLocal = _reported.localPosition, targetLocal = _target.localPosition;
            Quaternion rootRotation = _model.transform.rotation, targetRotation = _target.localRotation;
            int pointer = hand ? ((HandGrabInteractor)_interactor).Identifier : ((GrabInteractor)_interactor).Identifier;
            Pose pose = new Pose(bars[0].transform.position, Quaternion.identity);
            Dispatch(pointer, PointerEventType.Hover, pose); Dispatch(pointer, PointerEventType.Select, pose);
            Assert.That(_placement.IsGrabbed && _placement.TrackingValid && _client.ExternalMotionBlocked, Is.True);
            Vector3 delta = new Vector3(.17f, .1f, -.12f);
            pose.position += delta; pose.rotation = Quaternion.Euler(70, 110, -40);
            Dispatch(pointer, PointerEventType.Move, pose); yield return new WaitForFixedUpdate();
            Assert.That(Vector3.Distance(_model.transform.position, initial + delta), Is.LessThan(.002f));
            Assert.That(Quaternion.Angle(_model.transform.rotation, rootRotation), Is.LessThan(.001f), "hand rotation must not rotate the robot display");
            Assert.That(Vector3.Distance(_reported.localPosition, reportedLocal), Is.LessThan(.001f));
            Assert.That(Vector3.Distance(_target.localPosition, targetLocal), Is.LessThan(.001f));
            Assert.That(Quaternion.Angle(_target.localRotation, targetRotation), Is.LessThan(.001f));
            Assert.That(_model.visualScale, Is.EqualTo(1.5f)); Assert.That(_model.transform.localScale, Is.EqualTo(Vector3.one));

            if (_hand != null) _hand.valid = false; else _controller.valid = false;
            yield return null;
            Vector3 stopped = _model.transform.position;
            if (_hand != null) _hand.valid = true; else _controller.valid = true;
            pose.position += Vector3.right * .2f; Dispatch(pointer, PointerEventType.Move, pose); yield return null;
            Assert.That(_model.transform.position, Is.EqualTo(stopped));
            Assert.That(_placement.IsGrabbed && _client.ExternalMotionBlocked, Is.True);
            Dispatch(pointer, PointerEventType.Unselect, pose);
            Assert.That(_placement.IsGrabbed || _client.ExternalMotionBlocked, Is.False);
            pose.position = bars[0].transform.position;
            Dispatch(pointer, PointerEventType.Hover, pose); Dispatch(pointer, PointerEventType.Select, pose);
            pose.position += Vector3.forward * .1f; Dispatch(pointer, PointerEventType.Move, pose);
            Assert.That(Vector3.Distance(_model.transform.position, stopped + Vector3.forward * .1f), Is.LessThan(.002f));
            Dispatch(pointer, PointerEventType.Cancel, pose);
            Assert.That(_placement.IsGrabbed, Is.False); Assert.That(grab.SelectingPointsCount, Is.Zero);
            Assert.That(_client.Session.Base.Armed || _client.Session.Arm.Armed, Is.False);
            Assert.That(_client.networkEnabled || _client.Transport.HasSocket, Is.False); Assert.That(_sent, Is.Zero);
            LogAssert.NoUnexpectedReceived();
        }
    }
}
#endif
