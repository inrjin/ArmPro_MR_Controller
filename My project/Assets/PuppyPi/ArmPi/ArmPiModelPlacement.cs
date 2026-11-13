using Oculus.Interaction;
using Oculus.Interaction.Grab;
using Oculus.Interaction.HandGrab;
using UnityEngine;
using UnityEngine.UI;

namespace PuppyPi
{
    // Moves the display frame containing both reported and target models.
    // It never changes backend joint/TCP coordinates or opens a connection.
    [DefaultExecutionOrder(-125)]
    public sealed class ArmPiModelPlacement : MonoBehaviour, ITransformer
    {
        public ArmPiRobotController controller;
        public ArmPiRobotModel robotModel;
        public Transform modelRoot;
        public Transform HandleRoot => _handle != null ? _handle.transform : null;
        public Grabbable HandleGrabbable => _grab;
        public bool IsGrabbed => _selected && isActiveAndEnabled && _handle != null && _handle.activeInHierarchy;
        public bool TrackingValid { get; private set; }
        public string Status { get; private set; } = "Grab MOVE ROBOT DISPLAY to reposition the visual model";

        private GameObject _handle;
        private Grabbable _grab;
        private IGrabbable _grabbable;
        private Material _material;
        private Component _source;
        private Transform _selectedRoot, _selectedParent;
        private int _pointer = -1;
        private bool _selected, _blocked, _paused;
        private bool _focused = true;
        private Vector3 _grabStart, _rootStart, _lastPosition, _rootScale;
        private Quaternion _rootRotation;
        private float _displayScale;
        private const string PlacementReason = "Robot display moved; release inputs, wait for neutral ACK and grab again";

        private void Start() => EnsureHandle();

        public void EnsureHandle()
        {
            if (modelRoot == null) modelRoot = robotModel != null ? robotModel.transform : transform;
            if (robotModel == null) robotModel = modelRoot.GetComponent<ArmPiRobotModel>();
            if (_handle != null || !ValidScale(modelRoot.lossyScale)) return;
            _handle = new GameObject("MOVE ROBOT DISPLAY base handles");
            _handle.SetActive(false);
            _handle.transform.SetParent(modelRoot, false);
            var body = _handle.AddComponent<Rigidbody>();
            body.isKinematic = true; body.useGravity = false;
            Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color");
            if (shader != null)
            {
                _material = new Material(shader);
                if (_material.HasProperty("_BaseColor")) _material.SetColor("_BaseColor", Color.cyan);
                if (_material.HasProperty("_Color")) _material.SetColor("_Color", Color.cyan);
            }
            AddBar("Left robot display move bar", new Vector3(-.18f, .025f, -.045f));
            AddBar("Right robot display move bar", new Vector3(.18f, .025f, -.045f));
            var caption = new GameObject("MOVE ROBOT DISPLAY", typeof(RectTransform), typeof(Canvas));
            caption.transform.SetParent(_handle.transform, false);
            var canvas = caption.GetComponent<Canvas>(); canvas.renderMode = RenderMode.WorldSpace;
            var rect = (RectTransform)caption.transform;
            rect.sizeDelta = new Vector2(240, 36);
            rect.localPosition = new Vector3(0, .07f, -.16f);
            rect.localRotation = Quaternion.identity; rect.localScale = Vector3.one * .001f;
            var label = new GameObject("Label", typeof(RectTransform), typeof(Text));
            label.transform.SetParent(rect, false);
            var labelRect = (RectTransform)label.transform;
            labelRect.anchorMin = Vector2.zero; labelRect.anchorMax = Vector2.one; labelRect.sizeDelta = Vector2.zero;
            var text = label.GetComponent<Text>();
            text.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            text.text = "MOVE ROBOT DISPLAY"; text.fontSize = 20;
            text.alignment = TextAnchor.MiddleCenter; text.color = Color.cyan; text.raycastTarget = false;

            _grab = _handle.AddComponent<Grabbable>();
            _grab.InjectOptionalRigidbody(body); _grab.InjectOptionalTargetTransform(_handle.transform);
            _grab.InjectOptionalKinematicWhileSelected(true); _grab.InjectOptionalThrowWhenUnselected(false);
            _grab.InjectOptionalOneGrabTransformer(this); _grab.InjectOptionalTwoGrabTransformer(null);
            _grab.MaxGrabPoints = 1; _grab.TransferOnSecondSelection = false;
            _grab.WhenPointerEventRaised += OnPointer;
            var hand = _handle.AddComponent<HandGrabInteractable>();
            hand.InjectRigidbody(body); hand.InjectSupportedGrabTypes(GrabTypeFlags.All);
            hand.InjectOptionalPointableElement(_grab); hand.HandAlignment = HandAlignType.None;
            hand.ResetGrabOnGrabsUpdated = false;
            var controllerGrab = _handle.AddComponent<GrabInteractable>();
            controllerGrab.InjectRigidbody(body); controllerGrab.InjectOptionalPointableElement(_grab);
            controllerGrab.UseClosestPointAsGrabSource = true; controllerGrab.ResetGrabOnGrabsUpdated = false;
            UpdateHandleScale();
            _handle.SetActive(isActiveAndEnabled);
            Physics.SyncTransforms();
        }

        private void AddBar(string name, Vector3 position)
        {
            var bar = GameObject.CreatePrimitive(PrimitiveType.Cube);
            bar.name = name; bar.transform.SetParent(_handle.transform, false);
            bar.transform.localPosition = position; bar.transform.localScale = new Vector3(.035f, .025f, .11f);
            bar.GetComponent<BoxCollider>().isTrigger = true;
            if (_material != null) bar.GetComponent<Renderer>().sharedMaterial = _material;
        }

        private void OnPointer(PointerEvent evt)
        {
            if (evt.Type == PointerEventType.Select)
            {
                if (_selected) return;
                _selected = true; _pointer = evt.Identifier; _source = evt.Data as Component;
                TrackingValid = ArmPiTrackedGrabSource.TryGetPose(_source, out _);
                _blocked = _paused || !_focused || !TrackingValid || modelRoot == null || !ValidScale(modelRoot.lossyScale) ||
                    !ValidPose(evt.Pose) || !ValidPose(new Pose(modelRoot.position, modelRoot.rotation));
                controller?.InvalidateMotionForModelPlacement(PlacementReason);
                if (_blocked) { Status = "Valid tracked input and model frame required; release and grab again"; return; }
                _selectedRoot = modelRoot; _selectedParent = modelRoot.parent;
                _grabStart = evt.Pose.position; _rootStart = _lastPosition = modelRoot.position;
                _rootRotation = modelRoot.rotation; _rootScale = modelRoot.lossyScale;
                _displayScale = DisplayScale;
                Status = "Moving visual robot only; arm and drive inputs are neutral";
            }
            else if (evt.Identifier == _pointer && (evt.Type == PointerEventType.Unselect || evt.Type == PointerEventType.Cancel))
                Release();
        }

        public void Initialize(IGrabbable grabbable) => _grabbable = grabbable;
        public void BeginTransform() { }
        public void EndTransform() { }
        public void UpdateTransform()
        {
            if (!IsGrabbed || _blocked || _grabbable == null || _grabbable.GrabPoints.Count == 0) return;
            if (!CheckHeldFrame()) return;
            Pose current = _grabbable.GrabPoints[0];
            if (!ValidPose(current)) { Block("Invalid placement pose; release and grab again"); return; }
            // Placement is translation-only. Source rotation and a second hand
            // cannot alter the robot's orientation, scale or joint coordinates.
            MoveTo(new Pose(_rootStart + current.position - _grabStart, _rootRotation));
        }

        private void Update()
        {
            EnsureHandle();
            if (_selected && !_blocked) CheckHeldFrame();
            if (!_selected) UpdateHandleScale();
        }

        private bool CheckHeldFrame()
        {
            TrackingValid = ArmPiTrackedGrabSource.TryGetPose(_source, out _);
            if (_paused || !_focused || !TrackingValid || modelRoot == null || modelRoot != _selectedRoot ||
                modelRoot.parent != _selectedParent || !ValidScale(modelRoot.lossyScale) ||
                Vector3.Distance(modelRoot.lossyScale, _rootScale) > 1e-5f ||
                Mathf.Abs(DisplayScale - _displayScale) > 1e-5f ||
                Quaternion.Angle(modelRoot.rotation, _rootRotation) > .001f ||
                Vector3.Distance(modelRoot.position, _lastPosition) > 1e-5f)
            { Block("Tracking or model frame changed; release and grab again"); return false; }
            return true;
        }

        private void Block(string reason)
        {
            _blocked = true; Status = reason;
            controller?.InvalidateMotionForModelPlacement(PlacementReason);
        }

        private void Release()
        {
            bool owned = _selected;
            _selected = false; _blocked = false; _pointer = -1; _source = null;
            TrackingValid = false;
            if (owned) controller?.InvalidateMotionForModelPlacement(PlacementReason);
            if (controller != null && controller.isActiveAndEnabled) controller.RefreshMotionInterlock();
            Status = "Placement released; wait for neutral ACK and use a fresh control grab";
        }

        public bool MoveTo(Pose target)
        {
            if (modelRoot == null || !ValidPose(target) || !ValidScale(modelRoot.lossyScale)) return false;
            if (!IsGrabbed) controller?.InvalidateMotionForModelPlacement(PlacementReason);
            Quaternion rotation = target.rotation.normalized;
            Vector3 oldPosition = modelRoot.position;
            Quaternion delta = rotation * Quaternion.Inverse(modelRoot.rotation);
            Rigidbody[] bodies = modelRoot.GetComponentsInChildren<Rigidbody>(true);
            var positions = new Vector3[bodies.Length]; var rotations = new Quaternion[bodies.Length];
            for (int i = 0; i < bodies.Length; i++) { positions[i] = bodies[i].position; rotations[i] = bodies[i].rotation; }
            modelRoot.SetPositionAndRotation(target.position, rotation);
            for (int i = 0; i < bodies.Length; i++)
            {
                bodies[i].position = target.position + delta * (positions[i] - oldPosition);
                bodies[i].rotation = delta * rotations[i];
                if (!bodies[i].isKinematic) { bodies[i].linearVelocity = Vector3.zero; bodies[i].angularVelocity = Vector3.zero; }
            }
            _lastPosition = modelRoot.position;
            Physics.SyncTransforms();
            if (!IsGrabbed && controller != null && controller.isActiveAndEnabled) controller.RefreshMotionInterlock();
            return true;
        }

        public void CancelGrab()
        {
            if (_handle == null) { Release(); return; }
            // Explicitly cancel the owned SDK point before toggling the object.
            // EditMode does not dispatch OnDisable, and runtime callers should
            // not depend on callback ordering to clear the old grab offset.
            if (_grab != null && _selected && _pointer >= 0)
            {
                Pose pose = _grabbable != null && _grabbable.GrabPoints.Count > 0 ? _grabbable.GrabPoints[0] :
                    new Pose(_handle.transform.position, _handle.transform.rotation);
                _grab.ProcessPointerEvent(new PointerEvent(_pointer, PointerEventType.Cancel, pose, _source));
            }
            bool active = _handle.activeSelf;
            _handle.SetActive(false); Release();
            _handle.SetActive(active && isActiveAndEnabled);
        }

        public bool RecenterNearHead(Transform head)
        {
            if (!TryGetHeadFrame(head, out Vector3 origin, out Vector3 forward, out Vector3 right)) return false;
            EnsureHandle(); CancelGrab();
            return MoveTo(new Pose(origin + forward * .45f - right * .30f - Vector3.up * .48f,
                Quaternion.LookRotation(forward, Vector3.up)));
        }

        public static bool TryGetHeadFrame(Transform head, out Vector3 origin, out Vector3 forward, out Vector3 right)
        {
            origin = Vector3.zero; forward = Vector3.forward; right = Vector3.right;
            if (head == null || !Finite(head.position) || !ValidPose(new Pose(head.position, head.rotation))) return false;
            origin = head.position;
            forward = Vector3.ProjectOnPlane(head.forward, Vector3.up);
            if (forward.sqrMagnitude < 1e-6f)
                forward = Vector3.Cross(Vector3.ProjectOnPlane(head.right, Vector3.up), Vector3.up);
            if (!Finite(forward) || forward.sqrMagnitude < 1e-6f) forward = Vector3.forward;
            forward.Normalize(); right = Vector3.Cross(Vector3.up, forward).normalized;
            return true;
        }

        private float DisplayScale => robotModel != null && Finite(robotModel.visualScale) ? Mathf.Clamp(robotModel.visualScale, .1f, 10) : 1;
        private void UpdateHandleScale()
        {
            if (_handle == null || modelRoot == null || !ValidScale(modelRoot.lossyScale)) return;
            _handle.transform.localScale = Vector3.one * (DisplayScale / modelRoot.lossyScale.x);
        }
        private static bool ValidScale(Vector3 scale) => Finite(scale) && scale.x > 1e-6f &&
            Mathf.Abs(scale.x - scale.y) < 1e-5f && Mathf.Abs(scale.x - scale.z) < 1e-5f;
        private static bool ValidPose(Pose pose)
        {
            Quaternion q = pose.rotation;
            float norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            return Finite(pose.position) && Finite(q.x) && Finite(q.y) && Finite(q.z) && Finite(q.w) && Finite(norm) && norm > 1e-10f;
        }
        private static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
        private void OnEnable() { if (_handle != null) _handle.SetActive(true); }
        private void OnApplicationPause(bool paused) { _paused = paused; if (paused && _selected) Block("Paused; release the model handle"); }
        private void OnApplicationFocus(bool focused) { _focused = focused; if (!focused && _selected) Block("Focus lost; release the model handle"); }
        private void OnDisable() { CancelGrab(); if (_handle != null) _handle.SetActive(false); }
        private void OnDestroy()
        {
            if (_grab != null) _grab.WhenPointerEventRaised -= OnPointer;
            if (_handle != null) { if (Application.isPlaying) Destroy(_handle); else DestroyImmediate(_handle); }
            if (_material != null) { if (Application.isPlaying) Destroy(_material); else DestroyImmediate(_material); }
        }
    }
}
