#if UNITY_EDITOR
using System;
using System.Collections;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.GrabAPI;
using Oculus.Interaction.HandGrab;
using Oculus.Interaction.Input;
using UnityEngine;
using UnityEngine.TestTools;

namespace PuppyPi.Tests
{
    public sealed class ArmPiStickControllerPoseSource : MonoBehaviour, IController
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

    // Exercises the authored StickGrip scale/frame and physical pivot with SDK
    // pointer dispatch. The only socket is an ephemeral loopback ACK fixture.
    public sealed class ArmPiStickGripRuntimeTests
    {
        [Serializable]
        private sealed class WireCommand
        {
            public int protocol;
            public string type;
            public string client_id;
            public long sequence;
            public bool control_active;
            public double forward;
            public double strafe;
            public double turn;
        }

        private GameObject _root;
        private BallGripInput _input;
        private ArmPiV3Client _client;
        private Grabbable _grab;
        private Rigidbody _body;
        private ConfigurableJoint _joint;
        private Component _interactor;
        private PhysicsTestHandSource _hand;
        private ArmPiStickControllerPoseSource _controller;
        private UdpClient _server;
        private readonly List<WireCommand> _baseCommands = new List<WireCommand>();
        private int _sourcePort;
        private string _clientId;
        private long _lastSequence;
        private int _pointer;
        private Pose _start;
        private static Quaternion ViewerYaw => Quaternion.Euler(0, 137, 0);
        private static Vector3 AwayAndLeft =>
            (ViewerYaw * Vector3.forward * .065f + ViewerYaw * Vector3.left * .05f) * 2;

        [SetUp]
        public void Reset()
        {
            _baseCommands.Clear();
            _sourcePort = 0;
            _clientId = null;
            _lastSequence = 0;
            _hand = null;
            _controller = null;
        }

        [UnityTearDown]
        public IEnumerator Cleanup()
        {
            if (_root != null) UnityEngine.Object.Destroy(_root);
            yield return null;
            _server?.Close();
            _server = null;
        }

        [UnityTest]
        public IEnumerator HandPointerDrivesScaledStickAndV3PacketsWithReleaseAndTrackingBarrier()
        {
            yield return Exercise(true);
        }

        [UnityTest]
        public IEnumerator ControllerPointerDrivesScaledStickAndV3PacketsWithReleaseAndTrackingBarrier()
        {
            yield return Exercise(false);
        }

        private void Build(bool hand)
        {
            _server = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0));
            _root = new GameObject("Console_StickGrip runtime fixture");
            _root.SetActive(false);
            // Match the corrected model facing: viewer yaw + 180, then the
            // authored -90 degree tilt. Input inversion compensates the facing.
            _root.transform.SetPositionAndRotation(new Vector3(0, 30, 0),
                ViewerYaw * Quaternion.Euler(0, 180, 0) * Quaternion.Euler(-90, 0, 0));
            _root.transform.localScale = Vector3.one * 2;
            var fixedBody = _root.AddComponent<Rigidbody>();
            fixedBody.isKinematic = true;

            var handle = new GameObject("BoxLid");
            handle.transform.SetParent(_root.transform, false);
            _body = handle.AddComponent<Rigidbody>();
            _body.useGravity = false;
            _body.interpolation = RigidbodyInterpolation.Interpolate;
            _body.solverIterations = _body.solverVelocityIterations = 12;
            var collider = handle.AddComponent<CapsuleCollider>();
            collider.direction = 2;
            collider.center = new Vector3(0, 0, .1f);
            collider.radius = .025f;
            collider.height = .2f;
            _joint = handle.AddComponent<ConfigurableJoint>();
            _joint.connectedBody = fixedBody;
            _joint.autoConfigureConnectedAnchor = false;
            _joint.anchor = _joint.connectedAnchor = Vector3.zero;
            _joint.axis = Vector3.right;
            _joint.secondaryAxis = Vector3.up;
            _joint.xMotion = _joint.yMotion = _joint.zMotion = ConfigurableJointMotion.Locked;
            _joint.angularXMotion = _joint.angularYMotion = ConfigurableJointMotion.Limited;
            _joint.angularZMotion = ConfigurableJointMotion.Locked;
            _joint.lowAngularXLimit = new SoftJointLimit { limit = -40 };
            _joint.highAngularXLimit = _joint.angularYLimit = new SoftJointLimit { limit = 40 };
            _joint.enablePreprocessing = false;
            _joint.projectionMode = JointProjectionMode.PositionAndRotation;
            _joint.projectionDistance = .005f;
            _joint.projectionAngle = 1;

            _input = _root.AddComponent<BallGripInput>();
            _input.baseFrame = _root.transform;
            _input.grip = handle.transform;
            _input.editorPreview = false;
            _input.invertForward = _input.invertTurn = true;
            _grab = handle.AddComponent<Grabbable>();
            _input.grabbable = _grab;
            var driver = handle.AddComponent<BallGripJointDriver>();
            driver.input = _input;
            _grab.InjectOptionalOneGrabTransformer(driver);
            _grab.InjectOptionalTwoGrabTransformer(null);
            _grab.InjectOptionalRigidbody(_body);
            _grab.InjectOptionalKinematicWhileSelected(false);
            _grab.InjectOptionalThrowWhenUnselected(false);
            _grab.MaxGrabPoints = 1;
            _client = _root.AddComponent<ArmPiV3Client>();
            _client.input = _input;
            _client.speedScale = .4f;

            var source = new GameObject(hand ? "Tracked hand" : "Tracked controller");
            source.transform.SetParent(_root.transform, false);
            source.transform.localPosition = Vector3.one * 10;
            var sourceBody = source.AddComponent<Rigidbody>();
            sourceBody.isKinematic = true;
            var sourceCollider = source.AddComponent<SphereCollider>();
            sourceCollider.isTrigger = true;
            sourceCollider.radius = .01f;
            if (hand)
            {
                _hand = source.AddComponent<PhysicsTestHandSource>();
                var api = source.AddComponent<HandGrabAPI>();
                api.InjectHand(_hand);
                var interactor = source.AddComponent<HandGrabInteractor>();
                interactor.InjectHand(_hand);
                interactor.InjectHandGrabApi(api);
                interactor.InjectRigidbody(sourceBody);
                interactor.InjectGrabOrigin(source.transform);
                _interactor = interactor;
            }
            else
            {
                _controller = source.AddComponent<ArmPiStickControllerPoseSource>();
                var selectorObject = new GameObject("Grip button selector");
                selectorObject.transform.SetParent(source.transform, false);
                var selector = selectorObject.AddComponent<ControllerSelector>();
                selector.InjectController(_controller);
                var interactor = source.AddComponent<GrabInteractor>();
                interactor.InjectAllGrabInteractor(selector, sourceBody);
                _interactor = interactor;
            }
            _root.SetActive(true);
        }

        private void Pointer(PointerEventType type, Vector3 worldDisplacement)
        {
            Pose pose = new Pose(_start.position + worldDisplacement, _start.rotation);
            if (_hand != null) _hand.rootPose = pose;
            if (_controller != null) _controller.pose = pose;
            _grab.ProcessPointerEvent(new PointerEvent(_pointer, type, pose, _interactor));
        }

        private IEnumerator Pump(float seconds)
        {
            double until = Time.realtimeSinceStartupAsDouble + seconds;
            do
            {
                // Batchmode does not require desktop focus for synthetic tracking.
                _input.SendMessage("OnApplicationFocus", true);
                _client.SendMessage("OnApplicationFocus", true);
                for (int count = 0; count < 128 && _server.Available > 0; count++)
                {
                    var endpoint = new IPEndPoint(IPAddress.Any, 0);
                    string json = Encoding.UTF8.GetString(_server.Receive(ref endpoint));
                    WireCommand packet = JsonUtility.FromJson<WireCommand>(json);
                    Assert.That(endpoint.Address, Is.EqualTo(IPAddress.Loopback));
                    Assert.That(packet.protocol, Is.EqualTo(3));
                    if (_sourcePort == 0) { _sourcePort = endpoint.Port; _clientId = packet.client_id; }
                    Assert.That(endpoint.Port, Is.EqualTo(_sourcePort));
                    Assert.That(packet.client_id, Is.EqualTo(_clientId));
                    Assert.That(packet.sequence, Is.GreaterThan(_lastSequence));
                    _lastSequence = packet.sequence;
                    if (packet.type == "command") _baseCommands.Add(packet);
                    else
                    {
                        Assert.That(packet.type, Is.EqualTo("arm_command"));
                        Assert.That(packet.control_active, Is.False, "driving the Stick must not activate the arm");
                    }
                    byte[] ack = Encoding.UTF8.GetBytes(JsonUtility.ToJson(new ArmPiV3Ack
                    {
                        protocol = 3, type = "ack", client_id = packet.client_id, sequence = packet.sequence,
                        accepted = true, reason = "ok", state = packet.control_active ? "active" : "idle", emergency_stop = false
                    }));
                    _server.Send(ack, ack.Length, endpoint);
                }
                yield return null;
            } while (Time.realtimeSinceStartupAsDouble < until);
        }

        private WireCommand Latest => _baseCommands[_baseCommands.Count - 1];

        private void AssertNeutral()
        {
            Assert.That(_input.Axes, Is.EqualTo(Vector2.zero));
            Assert.That(Latest.control_active, Is.False);
            Assert.That(Latest.forward, Is.Zero);
            Assert.That(Latest.strafe, Is.Zero);
            Assert.That(Latest.turn, Is.Zero);
        }

        private IEnumerator Exercise(bool hand)
        {
            Build(hand);
            yield return null;
            yield return new WaitForFixedUpdate();
            Assert.That(_client.Transport.HasSocket, Is.False, "activation must not connect to a default robot");
            Assert.That(Quaternion.Angle(_input.Neutral, Quaternion.identity), Is.LessThan(.001f));
            _pointer = hand ? ((HandGrabInteractor)_interactor).Identifier : ((GrabInteractor)_interactor).Identifier;
            _start = new Pose(_root.transform.TransformPoint(new Vector3(0, 0, .15f)), _root.transform.rotation);
            Assert.That(_client.ConnectTo("127.0.0.1", ((IPEndPoint)_server.Client.LocalEndPoint).Port,
                out string error), Is.True, error);
            yield return Pump(.25f);
            Assert.That(_client.Session.Base.NeutralConfirmed, Is.True);
            AssertNeutral();

            foreach (float sign in new[] { 1f, -1f })
            {
                Pointer(PointerEventType.Hover, Vector3.zero);
                Pointer(PointerEventType.Select, Vector3.zero);
                Assert.That(_input.ControlActive, Is.True, "real SDK source must pass tracking validation");
                Pointer(PointerEventType.Move, AwayAndLeft * sign);
                Assert.That(_body.isKinematic, Is.False, "SDK grabbing must preserve the driven dynamic body");
                yield return Pump(1f);
                Assert.That(_input.Tilt.x * sign, Is.LessThan(-10), "the facing correction reverses raw local tilt");
                Assert.That(_input.Tilt.y * sign, Is.LessThan(-7));
                Assert.That(_body.transform.localPosition.magnitude, Is.LessThan(.01f), "pivot must not translate");
                Assert.That(Latest.control_active, Is.True);
                Assert.That(Latest.forward * sign, Is.GreaterThan(.05));
                Assert.That(Latest.turn * sign, Is.GreaterThan(.03));
                Assert.That(Latest.forward, Is.EqualTo(_input.Axes.x * _client.speedScale).Within(.03));
                Assert.That(Latest.turn, Is.EqualTo(_input.Axes.y * _client.speedScale).Within(.03));
                Assert.That(Latest.strafe, Is.Zero, "Stick forward/turn must preserve the existing base mapping");
                Vector3 physicalTilt = _body.rotation * Vector3.forward - _root.transform.forward;
                Assert.That(Vector3.Dot(physicalTilt, ViewerYaw * Vector3.forward) * sign,
                    Is.GreaterThan(.1f), "pushing away from the viewer produces positive forward");
                Assert.That(Vector3.Dot(physicalTilt, ViewerYaw * Vector3.left) * sign,
                    Is.GreaterThan(.1f), "tilting viewer-left produces positive turn");
                Pointer(PointerEventType.Unselect, Vector3.zero);
                Assert.That(_input.Axes, Is.EqualTo(Vector2.zero), "release neutralizes before spring return");
                yield return Pump(1.25f);
                AssertNeutral();
                Assert.That(_input.Tilt.magnitude, Is.LessThan(2), "the two-axis spring must recenter the scaled stick");
                Assert.That(_client.Session.Base.NeutralConfirmed, Is.True);
            }

            Pointer(PointerEventType.Select, Vector3.zero);
            Pointer(PointerEventType.Move, AwayAndLeft);
            yield return Pump(.6f);
            Assert.That(Latest.control_active, Is.True);
            if (_hand != null) _hand.valid = false;
            else _controller.valid = false;
            yield return Pump(.15f);
            Assert.That(_input.ControlActive, Is.False);
            AssertNeutral();
            int blockedFrom = _baseCommands.Count;
            if (_hand != null) _hand.valid = true;
            else _controller.valid = true;
            Pointer(PointerEventType.Move, AwayAndLeft);
            yield return Pump(1f);
            Assert.That(_input.TrackingValid, Is.True);
            Assert.That(_input.ControlActive, Is.False, "tracking recovery while held must require a new grab");
            Assert.That(_client.Session.Base.Armed, Is.False);
            Assert.That(_input.Tilt.magnitude, Is.LessThan(2));
            AssertNeutral();
            Assert.That(_baseCommands.GetRange(blockedFrom, _baseCommands.Count - blockedFrom)
                .TrueForAll(packet => !packet.control_active && packet.forward == 0 && packet.turn == 0), Is.True,
                "no intermediate active packet may resume while the recovered source is still held");

            Pointer(PointerEventType.Unselect, Vector3.zero);
            yield return Pump(.2f);
            Assert.That(_client.Session.Base.NeutralConfirmed, Is.True);
            Pointer(PointerEventType.Select, Vector3.zero);
            Pointer(PointerEventType.Move, AwayAndLeft);
            yield return Pump(.7f);
            Assert.That(_input.ControlActive, Is.True);
            Assert.That(Latest.control_active, Is.True, "neutral ACK plus a fresh tracked grab may rearm the base");
            Pointer(PointerEventType.Cancel, Vector3.zero);
            yield return Pump(.15f);
            Assert.That(_input.Grabbed, Is.False);
            AssertNeutral();
            LogAssert.NoUnexpectedReceived();
        }
    }
}
#endif
