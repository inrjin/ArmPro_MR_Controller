using System;
using UnityEngine;

namespace PuppyPi
{
    // Reported-pose adapter. Uses the official articulated prefab when assigned;
    // the earlier schematic remains available for source-compatible fallback fixtures.
    public sealed class ArmPiRobotModel : MonoBehaviour
    {
        public Transform anchor;
        [Range(0.1f, 10f)] public float visualScale = 1;
        [Range(0.1f, 10f)] public float staleAfterSeconds = 2.5f;
        public ArmPiKinematics kinematics = new ArmPiKinematics();
        [Tooltip("Match the backend arm.joint5_servo_value converted to radians. The current profile fixes wrist roll at zero.")]
        public double fixedJoint5Radians;
        public ArmPiArticulatedModel articulatedModel;
        public bool HasPose { get; private set; }
        public ArmPiPositionSource PositionSource { get; private set; } = ArmPiPositionSource.Unknown;
        public double ReceiptAgeSeconds => !HasPose ? double.PositiveInfinity : _receiptAge + Math.Max(0, Now - _appliedAt);
        public bool MeasurementAgeKnown => false;
        public string Status => !HasPose ? "No reported joint pose" + (articulatedModel != null ? "; " + articulatedModel.CalibrationNotice : "") :
            (ReceiptAgeSeconds > FreshnessLimit ? "STALE " : "") + PositionSource.ToString().ToLowerInvariant() +
            (articulatedModel != null ? " articulated; " + articulatedModel.CalibrationNotice : " schematic") + "; measurement age unavailable";
        public Transform ModelRoot => articulatedModel != null ? articulatedModel.visualScaleRoot : _root != null ? _root.transform : null;

        private GameObject _root;
        private readonly Transform[] _markers = new Transform[5];
        private readonly Transform[] _links = new Transform[4];
        private Renderer[] _renderers;
        private MaterialPropertyBlock _properties;
        private double _receiptAge;
        private double _appliedAt;
        private bool _lastStale;
        private ArmPiPositionSource _lastSource = (ArmPiPositionSource)(-1);
        private static double Now => Time.realtimeSinceStartupAsDouble;
        private double FreshnessLimit => float.IsNaN(staleAfterSeconds) || float.IsInfinity(staleAfterSeconds) ||
            staleAfterSeconds <= 0 ? 2.5 : staleAfterSeconds;

        public bool FixedWristMatchesReported(ArmPiJointState state, double toleranceRadians = 1e-4)
        {
            if (state == null || !ArmPiV3Constants.Finite(fixedJoint5Radians) ||
                !ArmPiV3Constants.Finite(toleranceRadians) || toleranceRadians < 0 ||
                !state.TryGetPosition("joint5", out double reported)) return false;
            double difference = reported - fixedJoint5Radians;
            return ArmPiV3Constants.Finite(difference) &&
                Math.Abs(Math.Atan2(Math.Sin(difference), Math.Cos(difference))) <= toleranceRadians;
        }

        public bool ApplyReportedJoints(ArmPiJointState state, ArmPiPositionSource source, double receiptAgeSeconds)
        {
            if (state == null || kinematics == null || !ArmPiV3Constants.Finite(receiptAgeSeconds) || receiptAgeSeconds < 0 ||
                (source != ArmPiPositionSource.Unknown && source != ArmPiPositionSource.Commanded && source != ArmPiPositionSource.Measured))
            { SetUnavailable(); return false; }
            var values = new double[4];
            for (int i = 0; i < values.Length; i++)
                if (!state.TryGetPosition("joint" + (i + 1), out values[i]) || !ArmPiV3Constants.Finite(values[i]))
                { SetUnavailable(); return false; }
            if (articulatedModel != null)
            {
                if (!state.TryGetPosition("joint5", out double wristRoll) || !state.TryGetPosition("r_joint", out double gripperRad))
                { SetUnavailable(); return false; }
                articulatedModel.visualScale = visualScale;
                if (!articulatedModel.ApplyBackendPose(new[] { values[0], values[1], values[2], values[3], wristRoll }, gripperRad))
                { SetUnavailable(); return false; }
                anchor = articulatedModel.BackendAnchor;
                if (_root != null) _root.SetActive(false);
                HasPose = true;
                PositionSource = source;
                _receiptAge = receiptAgeSeconds;
                _appliedAt = Now;
                articulatedModel.SetFeedbackAppearance(source, receiptAgeSeconds > FreshnessLimit);
                return true;
            }
            ArmPiVector3[] points;
            try { points = kinematics.LinkPoints(values); }
            catch (ArgumentException) { SetUnavailable(); return false; }
            foreach (ArmPiVector3 point in points)
                if (Math.Abs(point.X) > float.MaxValue || Math.Abs(point.Y) > float.MaxValue || Math.Abs(point.Z) > float.MaxValue)
                { SetUnavailable(); return false; }
            EnsureModel();
            for (int i = 0; i < points.Length; i++)
            {
                ArmPiVector3 point = ArmPiFrames.UnityFromRos(points[i]);
                _markers[i].localPosition = new Vector3((float)point.X, (float)point.Y, (float)point.Z);
                if (i == 0) continue;
                Vector3 start = _markers[i - 1].localPosition, end = _markers[i].localPosition;
                Vector3 direction = end - start;
                _links[i - 1].localPosition = (start + end) * .5f;
                _links[i - 1].localRotation = direction.sqrMagnitude < 1e-12f ? Quaternion.identity :
                    Quaternion.FromToRotation(Vector3.up, direction);
                _links[i - 1].localScale = new Vector3(.012f, direction.magnitude * .5f, .012f);
            }
            HasPose = true;
            PositionSource = source;
            _receiptAge = receiptAgeSeconds;
            _appliedAt = Now;
            _root.SetActive(true);
            UpdateAppearance();
            return true;
        }

        public void SetUnavailable()
        {
            HasPose = false;
            PositionSource = ArmPiPositionSource.Unknown;
            if (_root != null) _root.SetActive(false);
            if (articulatedModel != null) articulatedModel.SetFeedbackAppearance(ArmPiPositionSource.Unknown, true);
        }

        private void EnsureModel()
        {
            if (_root != null) return;
            _root = new GameObject("ArmPi reported FK schematic (q1-q4)");
            _root.transform.SetParent(anchor != null ? anchor : transform, false);
            _properties = new MaterialPropertyBlock();
            for (int i = 0; i < _markers.Length; i++)
            {
                _markers[i] = Primitive(PrimitiveType.Sphere, i == 4 ? "Reported TCP" : "Joint marker " + i);
                _markers[i].localScale = Vector3.one * (i == 4 ? .024f : .018f);
            }
            for (int i = 0; i < _links.Length; i++) _links[i] = Primitive(PrimitiveType.Cylinder, "Kinematic link " + i);
            _renderers = _root.GetComponentsInChildren<Renderer>();
            _root.SetActive(false);
        }

        private Transform Primitive(PrimitiveType type, string label)
        {
            GameObject instance = GameObject.CreatePrimitive(type);
            instance.name = label;
            instance.transform.SetParent(_root.transform, false);
            Collider collider = instance.GetComponent<Collider>();
            collider.enabled = false;
            Destroy(collider);
            return instance.transform;
        }

        private void Update()
        {
            if (articulatedModel != null)
            {
                articulatedModel.visualScale = visualScale;
                articulatedModel.SynchronizeView();
                articulatedModel.SetFeedbackAppearance(PositionSource, !HasPose || ReceiptAgeSeconds > FreshnessLimit);
                return;
            }
            if (!HasPose || _root == null) return;
            UpdateAppearance();
        }

        private void UpdateAppearance()
        {
            float scale = float.IsNaN(visualScale) || float.IsInfinity(visualScale) ? 1 : Mathf.Clamp(visualScale, .1f, 10);
            _root.transform.localScale = Vector3.one * scale;
            bool stale = ReceiptAgeSeconds > FreshnessLimit;
            if (_lastSource == PositionSource && _lastStale == stale) return;
            Color color = stale || PositionSource == ArmPiPositionSource.Unknown ? new Color(.45f, .45f, .45f) :
                PositionSource == ArmPiPositionSource.Measured ? new Color(.2f, .85f, .45f) : new Color(1, .65f, .15f);
            _properties.SetColor("_BaseColor", color);
            _properties.SetColor("_Color", color);
            foreach (Renderer item in _renderers) item.SetPropertyBlock(_properties);
            _lastSource = PositionSource;
            _lastStale = stale;
        }

        private void OnDisable() => SetUnavailable();
        private void OnDestroy() { if (_root != null) Destroy(_root); }
    }
}
