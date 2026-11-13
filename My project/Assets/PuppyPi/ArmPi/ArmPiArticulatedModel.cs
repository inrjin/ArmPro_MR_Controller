using System;
using System.Collections.Generic;
using UnityEngine;

namespace PuppyPi
{
    // Full official link geometry. Fixed URDF transforms and dynamic joint rotations
    // live on different objects; this component never sends robot commands.
    public sealed class ArmPiArticulatedModel : MonoBehaviour
    {
        public ArmMountCalibration calibration;
        public Transform visualScaleRoot;
        public Transform chassisFrame;
        public Transform armMount;
        public Transform visualBackendFrame;
        public Transform backendAnchor;
        public Transform urdfFrame;
        public Transform tcp;
        public GameObject fpvBaseVisuals;
        public ArmPiArticulatedJoint[] jointBindings = Array.Empty<ArmPiArticulatedJoint>();
        public ArmPiWheelPivot[] wheelBindings = Array.Empty<ArmPiWheelPivot>();
        [Range(.1f, 10)] public float visualScale = 1;
        [SerializeField] private bool targetAppearance;
        private Dictionary<string, ArmPiArticulatedJoint> _byName;
        private readonly double[] _backendAngles = new double[5];
        private Renderer[] _armRenderers;
        private Renderer[] _chassisRenderers;
        private Renderer[] _fpvBaseRenderers;
        private Renderer[] _gripperRenderers;
        private MaterialPropertyBlock _block;
        private readonly double[] _wheelRates = new double[4];
        private double _lastWheelCommand = double.NegativeInfinity;
        [Header("Display-only mecanum estimate; geometry from source group centres")]
        public double wheelRadiusMetres = .0485;
        public double wheelHalfTrackMetres = .107691676;
        public double wheelHalfWheelbaseMetres = .097397147;

        public Transform BackendAnchor => backendAnchor;
        public float VisualScale => visualScale;
        // All display enlargement belongs to VisualScaleRoot. A scaled placement
        // parent is allowed for inspection, but cannot define a physical control frame.
        public bool ControlScaleValid
        {
            get
            {
                Vector3 scale = transform.lossyScale;
                return ArmPiV3Constants.Finite(scale.x) && ArmPiV3Constants.Finite(scale.y) && ArmPiV3Constants.Finite(scale.z) &&
                    Mathf.Abs(scale.x - 1) < 1e-5f && Mathf.Abs(scale.y - 1) < 1e-5f && Mathf.Abs(scale.z - 1) < 1e-5f &&
                    ArmPiV3Constants.Finite(visualScale) && visualScale >= .1f && visualScale <= 10;
            }
        }
        public Transform Tcp => tcp;
        // Source URDF tool direction is +Z, which is +Y in canonical Unity mesh coordinates.
        public Vector3 TcpForwardWorld => tcp != null ? tcp.TransformDirection(Vector3.up) : Vector3.zero;
        public ArmPiArticulatedJoint[] JointBindings => jointBindings;
        public double[] BackendAngles => (double[])_backendAngles.Clone();
        public string CalibrationNotice => (calibration != null ? calibration.Notice : "PROVISIONAL: calibration asset missing") +
            (ControlScaleValid ? "" : "; INVALID placement scale: use VisualScaleRoot; control disabled");
        public bool IsTargetPreview => targetAppearance;
        public string WheelPoseSource => "commanded estimate; no wheel feedback";

        public ArmPiArticulatedJoint GetJoint(string name)
        {
            if (_byName == null)
            {
                _byName = new Dictionary<string, ArmPiArticulatedJoint>(StringComparer.Ordinal);
                foreach (ArmPiArticulatedJoint joint in jointBindings)
                    if (joint != null && !string.IsNullOrEmpty(joint.jointName)) _byName[joint.jointName] = joint;
            }
            return name != null && _byName.TryGetValue(name, out ArmPiArticulatedJoint value) ? value : null;
        }

        public Transform GetJointPivot(string name) => GetJoint(name)?.rotationPivot;
        // Axis in the dynamic pivot's parent frame, including the backend angle sign.
        public Vector3 GetJointAxis(string name)
        {
            ArmPiArticulatedJoint joint = GetJoint(name);
            return joint != null ? joint.axisUnity * (float)joint.backendSign : Vector3.zero;
        }

        public bool ApplyBackendPose(double[] q5, double rJointRad)
        {
            if (!ArmPiGrabMapping.TryGripperFraction(rJointRad,
                calibration != null ? calibration.backendGripperOpenServo : 75,
                calibration != null ? calibration.backendGripperClosedServo : 450, out double fraction)) return false;
            return ApplyBackendTarget(q5, fraction);
        }

        public bool ApplyBackendTarget(double[] q5, double normalizedGripper)
        {
            if (q5 == null || q5.Length < 5 || !ArmPiV3Constants.Finite(normalizedGripper) ||
                normalizedGripper < 0 || normalizedGripper > 1) return false;
            var values = new Dictionary<string, double>(StringComparer.Ordinal);
            for (int i = 0; i < 5; i++)
            {
                if (!ArmPiV3Constants.Finite(q5[i])) return false;
                ArmPiArticulatedJoint binding = GetJoint("joint" + (i + 1));
                if (binding == null) return false;
                values.Add(binding.jointName, q5[i] * binding.backendSign + binding.backendOffset);
            }
            double visualGripper = calibration != null && calibration.visualGripperMappingEnabled ?
                calibration.visualOpenRadians + normalizedGripper * (calibration.visualClosedRadians - calibration.visualOpenRadians) : 0;
            if (!ArmPiV3Constants.Finite(visualGripper)) return false;
            values.Add("r_joint", visualGripper);
            foreach (ArmPiArticulatedJoint binding in jointBindings)
            {
                if (binding == null) return false;
                if (binding.jointType == "fixed") { values[binding.jointName] = 0; continue; }
                if (!Resolve(binding, values, new HashSet<string>(), out _)) return false;
            }
            foreach (ArmPiArticulatedJoint binding in jointBindings)
                if (!binding.SetUrdfAngle(values[binding.jointName])) return false;
            Array.Copy(q5, _backendAngles, 5);
            SynchronizeView();
            return true;
        }

        private bool Resolve(ArmPiArticulatedJoint binding, Dictionary<string, double> values,
            HashSet<string> visiting, out double angle)
        {
            if (values.TryGetValue(binding.jointName, out angle)) return ArmPiV3Constants.Finite(angle);
            if (string.IsNullOrEmpty(binding.mimicJoint) || !visiting.Add(binding.jointName)) return false;
            ArmPiArticulatedJoint source = GetJoint(binding.mimicJoint);
            if (source == null || !Resolve(source, values, visiting, out double parent)) return false;
            angle = parent * binding.mimicMultiplier + binding.mimicOffset;
            visiting.Remove(binding.jointName);
            if (!ArmPiV3Constants.Finite(angle)) return false;
            values[binding.jointName] = angle;
            return true;
        }

        public void SynchronizeView()
        {
            if (visualScaleRoot == null || armMount == null || visualBackendFrame == null || backendAnchor == null) return;
            float scale = float.IsNaN(visualScale) || float.IsInfinity(visualScale) ? 1 : Mathf.Clamp(visualScale, .1f, 10);
            visualScaleRoot.localScale = Vector3.one * scale;
            if (calibration != null)
            {
                armMount.localPosition = calibration.mountPositionMetres;
                armMount.localRotation = Quaternion.Euler(calibration.mountEulerDegrees);
                if (urdfFrame != null) urdfFrame.localRotation = Quaternion.Euler(calibration.urdfToBackendEulerDegrees);
                if (fpvBaseVisuals != null) fpvBaseVisuals.SetActive(calibration.showFpvBase);
            }
            // The proxy is outside VisualScaleRoot. Hand mapping removes display scale once.
            backendAnchor.SetPositionAndRotation(visualBackendFrame.position, visualBackendFrame.rotation);
            backendAnchor.localScale = Vector3.one;
        }

        public void SetTargetAppearance(bool target)
        {
            targetAppearance = target;
            if (_armRenderers == null && urdfFrame != null) _armRenderers = urdfFrame.GetComponentsInChildren<Renderer>(true);
            if (_chassisRenderers == null && chassisFrame != null) _chassisRenderers = chassisFrame.GetComponentsInChildren<Renderer>(true);
            if (_fpvBaseRenderers == null && fpvBaseVisuals != null) _fpvBaseRenderers = fpvBaseVisuals.GetComponentsInChildren<Renderer>(true);
            if (_chassisRenderers != null) foreach (Renderer renderer in _chassisRenderers) renderer.enabled = !target;
            // The target repeats only the moving arm. Keep the original fixed base
            // hierarchy intact, and display its complete geometry on the reported model.
            if (_fpvBaseRenderers != null) foreach (Renderer renderer in _fpvBaseRenderers) renderer.enabled = !target;
            if (_armRenderers == null) return;
            if (_block == null) _block = new MaterialPropertyBlock();
            _block.Clear();
            if (target)
            {
                Color color = new Color(.1f, .85f, 1, 1);
                _block.SetColor("_BaseColor", color);
                _block.SetColor("_Color", color);
            }
            foreach (Renderer renderer in _armRenderers) renderer.SetPropertyBlock(_block);
            MarkUnresolvedGripper();
        }

        public void SetFeedbackAppearance(ArmPiPositionSource source, bool stale)
        {
            if (targetAppearance) return;
            SetTargetAppearance(false);
            if (!stale && source != ArmPiPositionSource.Unknown) return;
            _block.SetColor("_BaseColor", new Color(.45f, .45f, .45f));
            _block.SetColor("_Color", new Color(.45f, .45f, .45f));
            foreach (Renderer renderer in _armRenderers) renderer.SetPropertyBlock(_block);
            MarkUnresolvedGripper();
        }

        private void MarkUnresolvedGripper()
        {
            if (calibration != null && calibration.visualGripperMappingEnabled) return;
            if (_gripperRenderers == null)
            {
                ArmPiArticulatedJoint root = GetJoint("gripper_base_joint");
                if (root == null || root.rotationPivot == null) return;
                _gripperRenderers = root.rotationPivot.GetComponentsInChildren<Renderer>(true);
            }
            var warning = new MaterialPropertyBlock();
            Color orange = new Color(1, .5f, .1f, 1);
            warning.SetColor("_BaseColor", orange);
            warning.SetColor("_Color", orange);
            foreach (Renderer renderer in _gripperRenderers) renderer.SetPropertyBlock(warning);
        }

        public void SetCommandedWheelMotion(double vx, double vy, double wz)
        {
            if (!ArmPiV3Constants.Finite(vx) || !ArmPiV3Constants.Finite(vy) || !ArmPiV3Constants.Finite(wz) ||
                !ArmPiV3Constants.Finite(wheelRadiusMetres) || wheelRadiusMetres <= 0)
            { Array.Clear(_wheelRates, 0, _wheelRates.Length); return; }
            double lever = wheelHalfTrackMetres + wheelHalfWheelbaseMetres;
            _wheelRates[0] = (vx - vy - lever * wz) / wheelRadiusMetres;
            _wheelRates[1] = (vx + vy + lever * wz) / wheelRadiusMetres;
            _wheelRates[2] = (vx + vy - lever * wz) / wheelRadiusMetres;
            _wheelRates[3] = (vx - vy + lever * wz) / wheelRadiusMetres;
            _lastWheelCommand = Time.realtimeSinceStartupAsDouble;
        }

        public void AdvanceEstimatedWheels(double deltaSeconds)
        {
            if (!ArmPiV3Constants.Finite(deltaSeconds) || deltaSeconds < 0) return;
            string[] names = { "FrontLeft", "FrontRight", "RearLeft", "RearRight" };
            double dt = Math.Min(deltaSeconds, .1);
            for (int i = 0; i < names.Length; i++)
                foreach (ArmPiWheelPivot wheel in wheelBindings)
                    if (wheel != null && wheel.logicalName == names[i]) wheel.SetEstimatedAngle(wheel.Radians + _wheelRates[i] * dt);
        }

        public ArmPiVector3 TcpInBackendMetres()
        {
            if (backendAnchor == null || tcp == null) return new ArmPiVector3(double.NaN, double.NaN, double.NaN);
            SynchronizeView();
            Vector3 local = backendAnchor.InverseTransformPoint(tcp.position) / Mathf.Clamp(visualScale, .1f, 10);
            return ArmPiFrames.RosFromUnity(new ArmPiVector3(local.x, local.y, local.z));
        }

        private void Awake() { SynchronizeView(); SetTargetAppearance(targetAppearance); }
        private void LateUpdate()
        {
            SynchronizeView();
            if (Time.realtimeSinceStartupAsDouble - _lastWheelCommand > .3) Array.Clear(_wheelRates, 0, _wheelRates.Length);
            AdvanceEstimatedWheels(Time.unscaledDeltaTime);
        }
        private void OnValidate() { _byName = null; _armRenderers = _chassisRenderers = _fpvBaseRenderers = _gripperRenderers = null; }
        private void OnDrawGizmosSelected()
        {
            if (backendAnchor == null) return;
            float size = .05f;
            Gizmos.color = Color.red; Gizmos.DrawLine(backendAnchor.position, backendAnchor.position + backendAnchor.right * size);
            Gizmos.color = Color.green; Gizmos.DrawLine(backendAnchor.position, backendAnchor.position + backendAnchor.up * size);
            Gizmos.color = Color.blue; Gizmos.DrawLine(backendAnchor.position, backendAnchor.position + backendAnchor.forward * size);
            if (tcp != null) { Gizmos.color = Color.yellow; Gizmos.DrawWireSphere(tcp.position, .008f); }
#if UNITY_EDITOR
            UnityEditor.Handles.Label(backendAnchor.position, CalibrationNotice);
#endif
        }
    }
}
