using System;
using Oculus.Interaction;
using Oculus.Interaction.Grab;
using Oculus.Interaction.HandGrab;
using UnityEngine;

namespace PuppyPi
{
    // A separate side-mounted control for one gripper DOF. It follows the arm's
    // display frame, never its TCP. Each grip owns only its own collider.
    public sealed class ArmPiGripperGrabHandles : ITransformer, IDisposable
    {
        public static readonly Vector3 DisplayOffsetMetres = new Vector3(.55f, .12f, .10f);
        public const float MinimumArmClearanceMetres = .12f;
        private const float MaximumGripExtentMetres = .061f;
        public GameObject Root { get; private set; }
        public Grabbable LeftGrabbable => _left.Grabbable;
        public Grabbable RightGrabbable => _right.Grabbable;
        public Vector3 OpeningAxisWorld => Root != null ? Root.transform.right : Vector3.zero;
        private sealed class Jaw
        {
            public int Side;
            public GameObject Root;
            public Grabbable Grabbable;
            public HandGrabInteractable Hand;
            public GrabInteractable Controller;
            public Collider Collider;
            public Renderer Renderer;
            public Action<PointerEvent> Pointer;
        }
        private readonly Jaw _left, _right;
        private readonly Material _material;
        private readonly Renderer _caption;
        private readonly MaterialPropertyBlock _block = new MaterialPropertyBlock();
        private bool _disposed;

        public ArmPiGripperGrabHandles(Transform parent, Action<int, PointerEvent> onPointer)
        {
            if (parent == null) throw new ArgumentNullException(nameof(parent));
            if (onPointer == null) throw new ArgumentNullException(nameof(onPointer));
            Root = new GameObject("Separate gripper OPEN / CLOSE control");
            Root.SetActive(false);
            Root.transform.SetParent(parent, false);
            Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color");
            if (shader != null) _material = new Material(shader);
            AddControlFrame();
            _left = CreateJaw(-1, onPointer);
            _right = CreateJaw(1, onPointer);
            var caption = new GameObject("TARGET gripper caption", typeof(TextMesh));
            caption.transform.SetParent(Root.transform, false);
            caption.transform.localPosition = new Vector3(0, .055f, 0);
            TextMesh text = caption.GetComponent<TextMesh>();
            text.text = "GRIPPER CONTROL\nOUT = OPEN / IN = CLOSE\nvirtual opening";
            text.characterSize = .004f;
            text.fontSize = 40;
            text.anchor = TextAnchor.MiddleCenter;
            text.color = Color.cyan;
            _caption = caption.GetComponent<Renderer>();
            Root.SetActive(true);
            SetState(false, false);
        }

        private Jaw CreateJaw(int side, Action<int, PointerEvent> onPointer)
        {
            GameObject root = GameObject.CreatePrimitive(PrimitiveType.Cube);
            root.name = side < 0 ? "Left gripper control grip" : "Right gripper control grip";
            root.SetActive(false);
            root.transform.SetParent(Root.transform, false);
            root.transform.localScale = new Vector3(.012f, .018f, .045f);
            Collider collider = root.GetComponent<Collider>();
            collider.isTrigger = true;
            var body = root.AddComponent<Rigidbody>();
            body.isKinematic = true;
            body.useGravity = false;
            var transformer = root.AddComponent<ArmPiGripperHandleTransformer>();
            var grabbable = root.AddComponent<Grabbable>();
            grabbable.InjectOptionalRigidbody(body);
            grabbable.InjectOptionalTargetTransform(root.transform);
            grabbable.InjectOptionalKinematicWhileSelected(true);
            grabbable.InjectOptionalThrowWhenUnselected(false);
            // Grabbable serializes transformers as UnityEngine.Object. A plain
            // C# ITransformer would be lost by its actual Awake/Start lifecycle.
            grabbable.InjectOptionalOneGrabTransformer(transformer);
            grabbable.InjectOptionalTwoGrabTransformer(null);
            grabbable.MaxGrabPoints = 1;
            grabbable.TransferOnSecondSelection = false;
            var hand = root.AddComponent<HandGrabInteractable>();
            hand.InjectRigidbody(body);
            hand.InjectSupportedGrabTypes(GrabTypeFlags.All);
            hand.InjectOptionalPointableElement(grabbable);
            hand.HandAlignment = HandAlignType.None;
            hand.ResetGrabOnGrabsUpdated = false;
            var controller = root.AddComponent<GrabInteractable>();
            controller.InjectRigidbody(body);
            controller.InjectOptionalPointableElement(grabbable);
            controller.UseClosestPointAsGrabSource = true;
            controller.ResetGrabOnGrabsUpdated = false;
            var jaw = new Jaw { Side = side, Root = root, Grabbable = grabbable, Hand = hand,
                Controller = controller, Collider = collider, Renderer = root.GetComponent<Renderer>() };
            if (_material != null) jaw.Renderer.sharedMaterial = _material;
            jaw.Pointer = evt => onPointer(side, evt);
            grabbable.WhenPointerEventRaised += jaw.Pointer;
            root.SetActive(true);
            return jaw;
        }

        private void AddControlFrame()
        {
            var frame = new GameObject("Gripper control outline");
            frame.transform.SetParent(Root.transform, false);
            var line = frame.AddComponent<LineRenderer>();
            line.useWorldSpace = false;
            line.positionCount = 5;
            line.SetPositions(new[] { new Vector3(-.075f, -.035f, .015f), new Vector3(.075f, -.035f, .015f),
                new Vector3(.075f, .03f, .015f), new Vector3(-.075f, .03f, .015f), new Vector3(-.075f, -.035f, .015f) });
            line.startWidth = line.endWidth = .002f;
            if (_material != null) line.sharedMaterial = _material;
        }

        public bool SetControlFrame(Transform armFrame, float displayScale, double fraction, float armControlHalfWidthMetres = .36f)
        {
            if (_disposed || Root == null || armFrame == null || !Finite(displayScale) || displayScale < .1f || displayScale > 10 ||
                !Finite(armControlHalfWidthMetres) || armControlHalfWidthMetres < 0 ||
                !ArmPiV3Constants.Finite(fraction) || fraction < 0 || fraction > 1) return false;
            // Keep a real-world gap even when the displayed model is miniaturized.
            // This is UI spacing, not a physical gripper calibration or robot offset.
            float right = Mathf.Max(DisplayOffsetMetres.x * displayScale,
                (armControlHalfWidthMetres + MaximumGripExtentMetres) * displayScale + MinimumArmClearanceMetres);
            Vector3 position = armFrame.position + armFrame.right * right +
                armFrame.up * (DisplayOffsetMetres.y * displayScale) + armFrame.forward * (DisplayOffsetMetres.z * displayScale);
            if (!Finite(position)) return false;
            if (Root.transform.parent != armFrame) Root.transform.SetParent(armFrame, true);
            return SetPose(position, armFrame.forward, armFrame.right, displayScale, fraction);
        }

        public bool SetPose(Vector3 controlPosition, Vector3 toolForward, Vector3 openingAxis, float displayScale, double fraction)
        {
            if (_disposed || Root == null || !Finite(controlPosition) || !Finite(toolForward) || !Finite(openingAxis) ||
                !Finite(displayScale) || displayScale < .1f || displayScale > 10 ||
                !ArmPiV3Constants.Finite(fraction) || fraction < 0 || fraction > 1 ||
                !TryNormalize(toolForward, out Vector3 forward) || !TryNormalize(openingAxis, out Vector3 opening)) return false;
            if (!TryNormalize(opening - forward * Vector3.Dot(opening, forward), out Vector3 right) ||
                !TryNormalize(Vector3.Cross(forward, right), out Vector3 up)) return false;
            Vector3 parentScale = Root.transform.parent != null ? Root.transform.parent.lossyScale : Vector3.one;
            if (!Finite(parentScale) || parentScale.x <= 1e-6f || parentScale.y <= 1e-6f || parentScale.z <= 1e-6f ||
                Mathf.Abs(parentScale.x - parentScale.y) > 1e-5f || Mathf.Abs(parentScale.x - parentScale.z) > 1e-5f) return false;
            Quaternion rotation = Quaternion.LookRotation(forward, up);
            if (!Finite(rotation.x) || !Finite(rotation.y) || !Finite(rotation.z) || !Finite(rotation.w)) return false;
            Root.transform.SetPositionAndRotation(controlPosition, rotation);
            Root.transform.localScale = Vector3.one * (displayScale / parentScale.x);
            // UI travel only: these distances do not claim a physical jaw aperture.
            float halfGap = .015f + .04f * (1 - (float)fraction);
            _left.Root.transform.localPosition = new Vector3(-halfGap, 0, -.012f);
            _right.Root.transform.localPosition = new Vector3(halfGap, 0, -.012f);
            Physics.SyncTransforms();
            return true;
        }

        public void SetState(bool visible, bool canSelect, int selectedSide = 0, bool blocked = false)
        {
            if (_disposed) return;
            SetJawState(_left, visible, canSelect, selectedSide, blocked);
            SetJawState(_right, visible, canSelect, selectedSide, blocked);
            if (_caption != null) _caption.enabled = visible;
            LineRenderer frame = Root != null ? Root.GetComponentInChildren<LineRenderer>(true) : null;
            if (frame != null) frame.enabled = visible;
        }

        private void SetJawState(Jaw jaw, bool visible, bool canSelect, int selectedSide, bool blocked)
        {
            bool selected = selectedSide == jaw.Side;
            bool interactive = selected || (visible && canSelect && selectedSide == 0);
            jaw.Hand.enabled = jaw.Controller.enabled = interactive;
            jaw.Collider.enabled = interactive;
            jaw.Renderer.enabled = visible;
            Color color = blocked ? Color.red : selected ? Color.yellow : canSelect ? Color.cyan : new Color(.45f, .5f, .55f);
            _block.Clear();
            _block.SetColor("_BaseColor", color);
            _block.SetColor("_Color", color);
            jaw.Renderer.SetPropertyBlock(_block);
        }

        public void SetActive(bool active) { if (!_disposed && Root != null) Root.SetActive(active); }
        public void Initialize(IGrabbable grabbable) { }
        public void BeginTransform() { }
        public void UpdateTransform() { }
        public void EndTransform() { }

        public void Dispose()
        {
            if (_disposed) return;
            _disposed = true;
            if (_left.Grabbable != null) _left.Grabbable.WhenPointerEventRaised -= _left.Pointer;
            if (_right.Grabbable != null) _right.Grabbable.WhenPointerEventRaised -= _right.Pointer;
            DestroyOwned(Root);
            DestroyOwned(_material);
            Root = null;
        }

        private static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
        private static bool TryNormalize(Vector3 value, out Vector3 normalized)
        {
            normalized = Vector3.zero;
            if (!Finite(value)) return false;
            double squared = (double)value.x * value.x + (double)value.y * value.y + (double)value.z * value.z;
            if (!ArmPiV3Constants.Finite(squared) || squared < 1e-20) return false;
            double inverse = 1 / Math.Sqrt(squared);
            normalized = new Vector3((float)(value.x * inverse), (float)(value.y * inverse), (float)(value.z * inverse));
            return Finite(normalized);
        }
        private static void DestroyOwned(UnityEngine.Object value)
        {
            if (value == null) return;
            if (Application.isPlaying) UnityEngine.Object.Destroy(value); else UnityEngine.Object.DestroyImmediate(value);
        }
    }

    // Pose is written only by the validated target owner, never a free grab transform.
    public sealed class ArmPiGripperHandleTransformer : MonoBehaviour, ITransformer
    {
        public void Initialize(IGrabbable grabbable) { }
        public void BeginTransform() { }
        public void UpdateTransform() { }
        public void EndTransform() { }
    }
}
