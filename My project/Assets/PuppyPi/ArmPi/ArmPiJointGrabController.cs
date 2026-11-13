using System;
using System.Collections.Generic;
using Oculus.Interaction;
using Oculus.Interaction.Grab;
using Oculus.Interaction.HandGrab;
using UnityEngine;

namespace PuppyPi
{
    // Joint-space targets, never FK->Cartesian->IK. FK is only a preview safety check.
    [DefaultExecutionOrder(-50)]
    public sealed class ArmPiJointGrabController : MonoBehaviour, ITransformer
    {
        public ArmPiV3Client client;
        public ArmPiTelemetryClient telemetry;
        public ArmPiRobotModel robotModel;
        public ArmPiArticulatedModel targetModel;
        public ArmPiWorkspace workspace = ArmPiWorkspace.RobotDefault;
        public bool Grabbed => _selected >= 0 || GripperGrabbed;
        public bool GripperGrabbed => _gripperSide != 0;
        public ArmPiGripperGrabHandles GripperHandles { get; private set; }
        public bool TrackingValid { get; private set; }
        public bool CanSetGripper => !_ikRecovery.ProbeFrozen && !GripperGrabbed && Grabbed && !_blocked && TrackingValid && Ready && client.Session.Arm.Armed;
        public bool Ready => ReadinessReason() == null;
        public string Status { get; private set; } = "Joint mode inactive";
        public bool LocalLimitActive { get; private set; }
        public string LocalLimitReason { get; private set; }
        public Pose? LastTrackedPose { get; private set; }
        public ArmPiJointTarget? PreviewTarget { get; private set; }
        public int SelectedJoint => _selected;
        public string InputSource => _source is HandGrabInteractor ? "hand" : _source is GrabInteractor ? "controller" : "none";
        private readonly List<Handle> _handles = new List<Handle>();
        private sealed class Handle
        {
            public int Index;
            public GameObject Root;
            public Grabbable Grabbable;
            public HandGrabInteractable Hand;
            public GrabInteractable Controller;
            public Action<PointerEvent> Pointer;
            public Renderer Renderer;
        }
        private Component _source;
        private int _selected = -1, _pointer = -1, _gripperSide;
        private bool _blocked = true, _focused = true, _paused;
        private double _lastTwist, _gripper, _fixedQ5;
        private double[] _target = new double[4];
        private Quaternion _startLocalRotation;
        private Transform _selectedPivot, _anchor;
        private Pose _anchorPose;
        private Vector3 _anchorScale;
        private double _visualScale;
        private string _sessionId;
        private int _telemetryEpoch;
        private readonly ArmPiGripperGrabMapping _gripperMapping = new ArmPiGripperGrabMapping();
        private Transform _gripperDisplayFrame;
        private bool _hasGripperDisplay;
        private double _displayGripper;
        private float _displayArmHalfWidth = .36f;
        private readonly ArmPiIkRecoveryGate _ikRecovery = new ArmPiIkRecoveryGate();
        private bool _recoveryFrameCaptured;
        private ArmPiJointTarget _recoverySeed, _recoveryProbe;
        private const double RecoveryJointStep = 1.99 * ArmPiKinematics.Deg;
        private const double RecoveryGripperStep = .049;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        private void Start() => EnsureHandles();

        public void EnsureHandles()
        {
            if (targetModel == null) return;
            if (GripperHandles == null && targetModel.BackendAnchor != null)
            {
                // The target prefab may be hidden when its reported pose cannot seed
                // control. Keep UI outside that hierarchy without changing the grab frame.
                _gripperDisplayFrame = new GameObject("Joint gripper display frame").transform;
                _gripperDisplayFrame.SetParent(transform, false);
                GripperHandles = new ArmPiGripperGrabHandles(_gripperDisplayFrame, OnGripperPointer);
                GripperHandles.SetState(false, false);
                GripperHandles.SetActive(isActiveAndEnabled);
            }
            if (_handles.Count > 0) return;
            for (int i = 0; i < 4; i++)
            {
                Transform pivot = targetModel.GetJointPivot("joint" + (i + 1));
                if (pivot == null) { Status = "Articulated target joint is missing"; ClearHandles(); return; }
                var root = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                root.name = "Grab Q" + (i + 1) + " (joint target)";
                root.SetActive(false);
                root.transform.SetParent(pivot, false);
                Vector3 axis = targetModel.GetJointAxis("joint" + (i + 1)).normalized;
                Vector3 radial = Vector3.Cross(axis, Vector3.up);
                if (radial.sqrMagnitude < .01f) radial = Vector3.right;
                root.transform.localPosition = radial.normalized * .04f;
                root.transform.localScale = Vector3.one * .035f;
                root.GetComponent<Collider>().isTrigger = true;
                var body = root.AddComponent<Rigidbody>();
                body.isKinematic = true; body.useGravity = false;
                var grabbable = root.AddComponent<Grabbable>();
                grabbable.InjectOptionalRigidbody(body);
                grabbable.InjectOptionalTargetTransform(root.transform);
                grabbable.InjectOptionalKinematicWhileSelected(true);
                grabbable.InjectOptionalThrowWhenUnselected(false);
                grabbable.InjectOptionalOneGrabTransformer(this);
                grabbable.InjectOptionalTwoGrabTransformer(null);
                grabbable.MaxGrabPoints = 1;
                grabbable.TransferOnSecondSelection = false;
                var hand = root.AddComponent<HandGrabInteractable>();
                hand.InjectRigidbody(body); hand.InjectSupportedGrabTypes(GrabTypeFlags.All);
                hand.InjectOptionalPointableElement(grabbable); hand.HandAlignment = HandAlignType.None;
                hand.ResetGrabOnGrabsUpdated = false;
                var controller = root.AddComponent<GrabInteractable>();
                controller.InjectRigidbody(body); controller.InjectOptionalPointableElement(grabbable);
                controller.UseClosestPointAsGrabSource = true; controller.ResetGrabOnGrabsUpdated = false;
                var handle = new Handle { Index = i, Root = root, Grabbable = grabbable,
                    Hand = hand, Controller = controller, Renderer = root.GetComponent<Renderer>() };
                handle.Pointer = evt => OnPointer(handle.Index, evt);
                grabbable.WhenPointerEventRaised += handle.Pointer;
                _handles.Add(handle);
                var caption = new GameObject("Q" + (i + 1), typeof(TextMesh));
                caption.transform.SetParent(root.transform, false);
                caption.transform.localPosition = new Vector3(0, .8f, 0);
                TextMesh text = caption.GetComponent<TextMesh>();
                text.text = "Q" + (i + 1); text.characterSize = .25f; text.fontSize = 32;
                text.anchor = TextAnchor.MiddleCenter;
                root.SetActive(isActiveAndEnabled);
            }
            SetInteractable(false);
        }

        private void OnPointer(int index, PointerEvent evt)
        {
            if (evt.Type == PointerEventType.Select)
            {
                if (Grabbed) return;
                bool recoveryPrepared = BeginRecoveryIfNeeded();
                ClearLocalLimit();
                _selected = index; _pointer = evt.Identifier; _source = evt.Data as Component;
                TrackingValid = ArmPiTrackedGrabSource.TryGetPose(_source, out Pose pose);
                string reason = ReadinessReason();
                if (!recoveryPrepared || reason != null || !TrackingValid || !SynchronizeFromReported())
                { Invalidate(reason ?? "Fresh reported joints and tracked input are required"); return; }
                _selectedPivot = targetModel.GetJointPivot("joint" + (index + 1));
                _startLocalRotation = Quaternion.Inverse(_selectedPivot.parent.rotation) * pose.rotation;
                _lastTwist = 0;
                CaptureGrabFrame();
                _recoverySeed = CurrentTarget();
                _blocked = false; LastTrackedPose = pose;
                SetInteractable(false);
                GripperHandles?.SetState(_hasGripperDisplay && GripperFrameValid(), false);
                client.SetJointInput(true, true, CurrentTarget());
                if (!client.Session.Arm.Armed) Invalidate("Release, wait for joint-mode neutral ACK, and grab again");
                else Status = _ikRecovery.Active ? "IK recovery grab: move a little, then keep holding for confirmation" :
                    "Q" + (index + 1) + " grabbed; joint space / " + telemetry.PositionSource.ToString().ToLowerInvariant();
            }
            else if (!GripperGrabbed && index == _selected && evt.Identifier == _pointer &&
                (evt.Type == PointerEventType.Unselect || evt.Type == PointerEventType.Cancel)) Release();
        }

        private void OnGripperPointer(int side, PointerEvent evt)
        {
            if (evt.Type == PointerEventType.Select)
            {
                if (Grabbed || (side != -1 && side != 1)) return;
                bool recoveryPrepared = BeginRecoveryIfNeeded();
                ClearLocalLimit();
                _selected = -1; _gripperSide = side; _pointer = evt.Identifier; _source = evt.Data as Component;
                TrackingValid = ArmPiTrackedGrabSource.TryGetPose(_source, out Pose pose);
                string reason = ReadinessReason();
                if (!recoveryPrepared || reason != null || !TrackingValid || !SynchronizeFromReported() || !UpdateGripperPose())
                { Invalidate(reason ?? "Fresh reported joints and a tracked jaw handle are required"); return; }
                if (!robotModel.FixedWristMatchesReported(telemetry.JointStates))
                { Invalidate("Fixed wrist roll differs from the backend profile; release and home/recover before using the jaw"); return; }
                CaptureGrabFrame();
                _recoverySeed = CurrentTarget();
                Vector3 axis = _anchor.InverseTransformDirection(GripperHandles.OpeningAxisWorld * side).normalized;
                if (!_gripperMapping.Begin(GripperLocal(pose.position), new ArmPiVector3(axis.x, axis.y, axis.z),
                    _gripper, .04, .001))
                { Invalidate("Cannot initialize the gripper opening target"); return; }
                _blocked = false; LastTrackedPose = pose;
                PreviewTarget = CurrentTarget();
                SetInteractable(false);
                GripperHandles.SetState(true, false, side);
                client.SetJointInput(true, true, CurrentTarget());
                if (!client.Session.Arm.Armed) Invalidate("Release, wait for joint-mode neutral ACK, and grab again");
                else Status = _ikRecovery.Active ? "IK recovery gripper grab: move a little, then keep holding for confirmation" :
                    "Gripper control grabbed; OUT opens / IN closes; q1..q4 held";
            }
            else if (GripperGrabbed && side == _gripperSide && evt.Identifier == _pointer &&
                (evt.Type == PointerEventType.Unselect || evt.Type == PointerEventType.Cancel)) Release();
        }

        private void CaptureGrabFrame()
        {
            _anchor = targetModel.BackendAnchor;
            _anchorPose = new Pose(_anchor.position, _anchor.rotation); _anchorScale = _anchor.lossyScale;
            _visualScale = targetModel.VisualScale;
            _sessionId = client.Session.ClientId; _telemetryEpoch = telemetry.ConnectionEpoch;
        }

        private ArmPiVector3 GripperLocal(Vector3 worldPosition)
        {
            Vector3 local = _anchor.InverseTransformPoint(worldPosition) / (float)_visualScale;
            return new ArmPiVector3(local.x, local.y, local.z);
        }

        private void Update()
        {
            EnsureHandles();
            string readiness = ReadinessReason();
            if (Grabbed)
            {
                TrackingValid = ArmPiTrackedGrabSource.TryGetPose(_source, out Pose pose);
                LastTrackedPose = TrackingValid ? pose : (Pose?)null;
                if (!_blocked && (readiness != null || !TrackingValid || !SameGrabFrame()))
                    Invalidate(readiness ?? "Tracking, connection or model placement changed; release and grab again");
                if (!_blocked)
                {
                    TickRecovery(pose);
                    if (!_blocked && !_ikRecovery.ProbeFrozen)
                    {
                        if (GripperGrabbed) UpdateGripperTarget(pose);
                        else UpdateTarget(pose);
                    }
                    if (!_blocked && _ikRecovery.ProbeFrozen) Status = "Recovery target held; waiting for active ACK and fresh robot recovery reports";
                }
                bool jawPose = UpdateGripperPose();
                if (GripperGrabbed && !jawPose && !_blocked)
                    Invalidate("Gripper target frame is unavailable; release and grab again");
                client?.SetJointInput(true, !_blocked && TrackingValid, CurrentTarget());
                SetInteractable(false);
                GripperHandles?.SetState(jawPose, false, _gripperSide, _blocked);
            }
            else
            {
                TrackingValid = false; LastTrackedPose = null;
                client?.SetJointInput(false, false, CurrentTarget());
                bool fresh = SynchronizeFromReported();
                ObserveReleasedRecovery(fresh);
                readiness = ReadinessReason();
                if (targetModel != null) targetModel.gameObject.SetActive(fresh && isActiveAndEnabled);
                Status = readiness ?? (fresh ? "Joint mode ready: grab Q1..Q4 or side GRIPPER CONTROL; joint5 fixed (development setting)" :
                    "Reported joint pose is outside the configured joint/FK envelope");
                if (_ikRecovery.Ready) Status = "IK recovery ready: make a fresh grab and a small movement to retry";
                SetInteractable(readiness == null && fresh);
                bool jawPose = UpdateGripperPose();
                GripperHandles?.SetState(isActiveAndEnabled && jawPose, readiness == null && fresh && jawPose);
            }
            foreach (Handle handle in _handles)
            {
                var properties = new MaterialPropertyBlock();
                Color color = _blocked && Grabbed ? Color.red : handle.Index == _selected ?
                    (LocalLimitActive ? new Color(1, .6f, 0) : Color.yellow) : Color.cyan;
                properties.SetColor("_BaseColor", color); properties.SetColor("_Color", color);
                handle.Renderer.SetPropertyBlock(properties);
            }
        }

        private void UpdateGripperTarget(Pose pose)
        {
            if (!_gripperMapping.TryUpdate(GripperLocal(pose.position), out double fraction))
            { Invalidate("Invalid gripper drag; release and grab again"); return; }
            // The jaw owns only this DOF. The captured q1..q4 and fixed q5 never
            // follow source rotation or newer reported feedback during the grab.
            if (_ikRecovery.Active) fraction = Math.Max(_recoverySeed.Gripper - RecoveryGripperStep, Math.Min(_recoverySeed.Gripper + RecoveryGripperStep, fraction));
            if (!PrepareRecoveryProbe(new ArmPiJointTarget(_target[0], _target[1], _target[2], _target[3], fraction))) return;
            _gripper = fraction;
            PreviewTarget = CurrentTarget();
            ApplyTarget();
        }

        private bool UpdateGripperPose()
        {
            if (GripperHandles == null || _gripperDisplayFrame == null || !GripperFrameValid()) return false;
            if (Grabbed && !_blocked)
            {
                _displayGripper = _gripper;
                _hasGripperDisplay = true;
            }
            else if (!Grabbed && TryReportedGripper(out double fraction))
            {
                _displayGripper = fraction;
                _hasGripperDisplay = true;
            }
            if (!_hasGripperDisplay) return false;
            Transform anchor = targetModel.BackendAnchor;
            _gripperDisplayFrame.SetPositionAndRotation(anchor.position, anchor.rotation);
            _gripperDisplayFrame.localScale = Vector3.one / transform.lossyScale.x;
            double armWidth = Math.Max(.36, Math.Max(Math.Abs(workspace.YMin), Math.Abs(workspace.YMax)) + .09);
            if (robotModel != null && robotModel.kinematics != null)
                armWidth = Math.Max(armWidth, robotModel.kinematics.UpperArm + robotModel.kinematics.Forearm + .06);
            if (ArmPiV3Constants.Finite(armWidth) && armWidth <= float.MaxValue &&
                Finite(anchor.position + anchor.right * ((float)armWidth * targetModel.VisualScale + .2f)))
                _displayArmHalfWidth = (float)armWidth;
            return GripperHandles.SetControlFrame(_gripperDisplayFrame, targetModel.VisualScale, _displayGripper, _displayArmHalfWidth);
        }

        private bool TryReportedGripper(out double fraction)
        {
            fraction = 0;
            if (telemetry == null || !telemetry.IsFresh || telemetry.PositionSource == ArmPiPositionSource.Unknown ||
                telemetry.JointStates == null || targetModel == null ||
                !telemetry.JointStates.TryGetPosition("r_joint", out double radians)) return false;
            ArmMountCalibration calibration = targetModel.calibration;
            return ArmPiGrabMapping.TryGripperFraction(radians, calibration != null ? calibration.backendGripperOpenServo : 75,
                calibration != null ? calibration.backendGripperClosedServo : 450, out fraction);
        }

        private bool GripperFrameValid()
        {
            if (!isActiveAndEnabled || targetModel == null || !targetModel.ControlScaleValid || targetModel.BackendAnchor == null) return false;
            Transform anchor = targetModel.BackendAnchor;
            Quaternion rotation = anchor.rotation;
            double norm = (double)rotation.x * rotation.x + (double)rotation.y * rotation.y +
                (double)rotation.z * rotation.z + (double)rotation.w * rotation.w;
            return Finite(anchor.position) && ArmPiV3Constants.Finite(norm) && norm > 1e-10 &&
                PositiveUniformScale(anchor.lossyScale) && PositiveUniformScale(transform.lossyScale);
        }

        private static bool Finite(Vector3 value) => ArmPiV3Constants.Finite(value.x) &&
            ArmPiV3Constants.Finite(value.y) && ArmPiV3Constants.Finite(value.z);
        private static bool PositiveUniformScale(Vector3 value) => Finite(value) && value.x > 1e-6f &&
            value.y > 1e-6f && value.z > 1e-6f && Math.Abs(value.x - value.y) < 1e-5 && Math.Abs(value.x - value.z) < 1e-5;

        private void UpdateTarget(Pose pose)
        {
            Quaternion current = Quaternion.Inverse(_selectedPivot.parent.rotation) * pose.rotation;
            Quaternion delta = current * Quaternion.Inverse(_startLocalRotation);
            Vector3 axis = targetModel.GetJointAxis("joint" + (_selected + 1));
            if (!ArmPiJointControlMath.TryTwist(new ArmPiQuaternion(delta.x, delta.y, delta.z, delta.w),
                new ArmPiVector3(axis.x, axis.y, axis.z), out double twist))
            { Invalidate("Ambiguous rotation around the selected joint axis"); return; }
            double increment = ArmPiJointControlMath.Wrap(twist - _lastTwist);
            if (_ikRecovery.Active) increment = Math.Max(-RecoveryJointStep, Math.Min(RecoveryJointStep, increment));
            // Consume blocked hand motion too: reversing immediately moves away from a
            // local boundary, rather than first paying back an accumulated overshoot.
            _lastTwist = twist;
            if (!ArmPiV3Constants.Finite(increment) || !ValidateLocalTarget(_target, out _))
            { Invalidate("Invalid held joint geometry; release and grab again"); return; }
            double candidate = _target[_selected] + increment;
            if (!ArmPiV3Constants.Finite(candidate))
            { Invalidate("Invalid joint rotation; release and grab again"); return; }
            ArmPiKinematics kin = robotModel.kinematics;
            double desired = Math.Max(kin.JointMin[_selected], Math.Min(kin.JointMax[_selected], candidate));
            string limit = desired != candidate ? "joint_limit" : null;
            // The forbidden elbow interval can be narrower than the prefix steps.
            // Preserve the current elbow branch even for a large one-frame twist.
            if (_selected == 2 && kin.MinElbowBend > 0)
            {
                double initialElbow = (_target[2] - kin.JointOffsets[2]) / kin.JointSigns[2];
                double desiredElbow = (desired - kin.JointOffsets[2]) / kin.JointSigns[2];
                if (initialElbow < 0 && desiredElbow > -kin.MinElbowBend)
                { desired = kin.JointOffsets[2] - kin.JointSigns[2] * kin.MinElbowBend; limit = "elbow_bend_limit"; }
                else if (initialElbow > 0 && desiredElbow < kin.MinElbowBend)
                { desired = kin.JointOffsets[2] + kin.JointSigns[2] * kin.MinElbowBend; limit = "elbow_bend_limit"; }
            }
            double[] q = (double[])_target.Clone();
            double initial = q[_selected], accepted = initial, distance = desired - initial;
            if (!ArmPiV3Constants.Finite(desired) || !ArmPiV3Constants.Finite(distance) || Math.Abs(distance) > Math.PI + 1e-7)
            { Invalidate("Invalid joint increment; release and grab again"); return; }
            int steps = Math.Max(1, (int)Math.Ceiling(Math.Abs(distance) / ArmPiKinematics.Deg));
            for (int step = 1; step <= steps; step++)
            {
                q[_selected] = initial + distance * step / steps;
                if (ValidateLocalTarget(q, out string reason)) { accepted = q[_selected]; continue; }
                if (!RecoverableLimit(reason))
                { Invalidate("Invalid joint geometry: " + reason + "; release and grab again"); return; }
                limit = reason;
                double rejected = q[_selected];
                // Stop at the first failed prefix, rather than accepting a distant
                // valid endpoint beyond a locally forbidden part of the motion.
                for (int refinement = 0; refinement < 20; refinement++)
                {
                    q[_selected] = (accepted + rejected) / 2;
                    if (ValidateLocalTarget(q, out reason)) accepted = q[_selected];
                    else if (RecoverableLimit(reason)) rejected = q[_selected];
                    else { Invalidate("Invalid joint geometry: " + reason + "; release and grab again"); return; }
                }
                break;
            }
            q[_selected] = accepted;
            if (!PrepareRecoveryProbe(new ArmPiJointTarget(q[0], q[1], q[2], q[3], _gripper))) return;
            _target = q; PreviewTarget = CurrentTarget();
            ApplyTarget();
            if (limit != null)
            {
                LocalLimitActive = true; LocalLimitReason = limit;
                Status = "Local " + limit + "; target constrained, move back to continue";
            }
            else if (Math.Abs(accepted - initial) > 1e-10)
            {
                ClearLocalLimit();
                Status = "Q" + (_selected + 1) + " grabbed; joint space / " + telemetry.PositionSource.ToString().ToLowerInvariant();
            }
        }

        private bool ValidateLocalTarget(double[] q, out string reason)
        {
            reason = "invalid_joint_geometry";
            ArmPiKinematics kin = robotModel != null ? robotModel.kinematics : null;
            if (kin == null || !kin.Valid || q == null || q.Length != 4) return false;
            foreach (double value in q) if (!ArmPiV3Constants.Finite(value)) return false;
            if (!ArmPiV3Constants.Finite(workspace.XMin) || !ArmPiV3Constants.Finite(workspace.XMax) ||
                !ArmPiV3Constants.Finite(workspace.YMin) || !ArmPiV3Constants.Finite(workspace.YMax) ||
                !ArmPiV3Constants.Finite(workspace.ZMin) || !ArmPiV3Constants.Finite(workspace.ZMax) ||
                workspace.XMin > workspace.XMax || workspace.YMin > workspace.YMax || workspace.ZMin > workspace.ZMax)
                return false;
            try
            {
                // Validate reports joint_limit for nonfinite angles and can return
                // another local reason before computing FK. Neither is recoverable.
                kin.LinkPoints(q);
                return ArmPiJointControlMath.Validate(new ArmPiJointTarget(q[0], q[1], q[2], q[3], _gripper),
                    kin, workspace, out reason);
            }
            catch (ArgumentException) { return false; }
        }

        private static bool RecoverableLimit(string reason) => reason == "workspace_limit" || reason == "link_floor_limit" ||
            reason == "elbow_bend_limit" || reason == "joint_limit";

        private void ClearLocalLimit() { LocalLimitActive = false; LocalLimitReason = null; }

        public void SetGripper(double fraction)
        {
            if (_ikRecovery.ProbeFrozen) { Status = "Recovery target held; waiting for robot confirmation"; return; }
            if (!CanSetGripper) { Status = "Grab an armed joint handle before changing the gripper"; return; }
            if (!ArmPiV3Constants.Finite(fraction) || fraction < 0 || fraction > 1)
            { Invalidate("Invalid gripper input"); return; }
            if (_ikRecovery.Active) fraction = Math.Max(_recoverySeed.Gripper - RecoveryGripperStep, Math.Min(_recoverySeed.Gripper + RecoveryGripperStep, fraction));
            if (!PrepareRecoveryProbe(new ArmPiJointTarget(_target[0], _target[1], _target[2], _target[3], fraction))) return;
            _gripper = fraction; PreviewTarget = CurrentTarget(); ApplyTarget();
            client.SetJointInput(true, true, CurrentTarget());
        }

        public void Invalidate(string reason)
        {
            _ikRecovery.Reset(); _recoveryFrameCaptured = false;
            ClearLocalLimit();
            _blocked = true; Status = reason;
            _gripperMapping.End();
            client?.SetJointInput(Grabbed, false, CurrentTarget());
            if (client != null) client.Transport.RequestNeutral(ArmPiChannel.Arm, Now);
        }

        private void Release()
        {
            _ikRecovery.Reset(); _recoveryFrameCaptured = false;
            ClearLocalLimit();
            _selected = _pointer = -1; _gripperSide = 0; _source = null; _blocked = true;
            _gripperMapping.End();
            TrackingValid = false; LastTrackedPose = null;
            client?.SetJointInput(false, false, CurrentTarget());
            if (client != null) client.Transport.RequestNeutral(ArmPiChannel.Arm, Now);
            SetInteractable(false);
            GripperHandles?.SetState(false, false);
        }

        private ArmPiJointTarget CurrentTarget() => new ArmPiJointTarget(_target[0], _target[1], _target[2], _target[3], _gripper);
        private void ApplyTarget() => targetModel.ApplyBackendTarget(new[] { _target[0], _target[1], _target[2], _target[3], _fixedQ5 }, _gripper);

        private bool SynchronizeFromReported()
        {
            if (telemetry == null || !telemetry.IsFresh || telemetry.PositionSource == ArmPiPositionSource.Unknown || targetModel == null) return false;
            var q = new double[4];
            for (int i = 0; i < 4; i++) if (!telemetry.JointStates.TryGetPosition("joint" + (i + 1), out q[i])) return false;
            ArmMountCalibration calibration = targetModel.calibration;
            if (!telemetry.JointStates.TryGetPosition("joint5", out double fixedQ5) ||
                !telemetry.JointStates.TryGetPosition("r_joint", out double rJoint) ||
                !ArmPiGrabMapping.TryGripperFraction(rJoint, calibration != null ? calibration.backendGripperOpenServo : 75,
                    calibration != null ? calibration.backendGripperClosedServo : 450, out double gripper)) return false;
            try
            {
                if (robotModel == null || !ArmPiJointControlMath.Validate(
                    new ArmPiJointTarget(q[0], q[1], q[2], q[3], gripper), robotModel.kinematics, workspace, out _)) return false;
            }
            catch (ArgumentException) { return false; }
            _target = q; _gripper = gripper; _fixedQ5 = fixedQ5;
            PreviewTarget = CurrentTarget(); ApplyTarget();
            return true;
        }

        private string ReadinessReason(bool allowIkRecovery = false)
        {
            if (!isActiveAndEnabled || !_focused || _paused) return "Joint input is paused or unfocused";
            if (client == null || !client.isActiveAndEnabled || !client.networkEnabled || !client.Transport.Enabled ||
                client.Session.ArmMode != ArmPiArmMode.Joint || !client.Session.Arm.Connected || client.Session.Retired)
                return "Select joint mode on a connected server";
            if (telemetry == null || !telemetry.JointControlAvailable) return "Fresh joint capability from bridge and control is required";
            if (!telemetry.IsFresh || telemetry.PositionSource == ArmPiPositionSource.Unknown) return "Fresh reported joint feedback is required";
            if (client.ExternalMotionBlocked || client.Session.Emergency || client.Session.Faulted ||
                !telemetry.Status.ArmInitialized || telemetry.Status.EmergencyStop || telemetry.Status.Fault || !telemetry.Status.UdpAllowed)
                return "Release moved UI; check initialization, stop and fault";
            if (telemetry.Status.ArmMode != "hold" && telemetry.Status.ArmMode != "joint_tracking") return "Wait for the current arm movement or mode to finish";
            if (telemetry.Status.ArmIkBlocked && !allowIkRecovery && !_ikRecovery.Active && !( !Grabbed && _ikRecovery.Ready))
                return "Robot joint path/FK validation blocked; release, wait for fresh neutral and reports, then make a new grab to retry";
            if (!client.Session.Arm.NeutralConfirmed) return "Wait for joint-mode neutral ACK, then grab again";
            if (Grabbed && !_blocked && !client.Session.Arm.Armed) return "Joint control stopped; release and grab again";
            if (robotModel == null || robotModel.kinematics == null || !robotModel.kinematics.Valid || targetModel == null ||
                !targetModel.ControlScaleValid || targetModel.BackendAnchor == null)
                return "Articulated target and valid kinematics are required";
            if ((GripperGrabbed || _ikRecovery.Active) && !robotModel.FixedWristMatchesReported(telemetry.JointStates))
                return "Fixed wrist roll differs from the backend profile; release and home/recover before using the jaw";
            return null;
        }

        private void ObserveReleasedRecovery(bool validSeed)
        {
            bool eligible = validSeed && ReadinessReason(true) == null && GripperFrameValid() &&
                robotModel.FixedWristMatchesReported(telemetry.JointStates);
            if (!eligible || !telemetry.Status.ArmIkBlocked)
            { _ikRecovery.Reset(); _recoveryFrameCaptured = false; return; }
            if (_recoveryFrameCaptured && !SameGrabFrame())
            {
                _ikRecovery.Reset(); _recoveryFrameCaptured = false;
                client.Transport.RequestNeutral(ArmPiChannel.Arm, Now);
            }
            if (!_recoveryFrameCaptured) { CaptureGrabFrame(); _recoveryFrameCaptured = true; }
            _ikRecovery.ObserveReleased(true, client.Session.Arm.NeutralConfirmed, client.Session.ClientId,
                client.Session.Arm.LastAckSequence, telemetry.LastStatusTime, telemetry.LastJointStatesTime, true,
                telemetry.Status.ArmMode == "hold" && !telemetry.Status.ArmMoving && telemetry.Status.ArmState == "idle");
        }

        private bool BeginRecoveryIfNeeded()
        {
            if (telemetry == null || !telemetry.StatusFresh || !telemetry.Status.ArmIkBlocked)
            { _ikRecovery.Reset(); _recoveryFrameCaptured = false; return true; }
            return _ikRecovery.Ready && _recoveryFrameCaptured && SameGrabFrame() && ReadinessReason(true) == null &&
                telemetry.Status.ArmMode == "hold" && !telemetry.Status.ArmMoving && telemetry.Status.ArmState == "idle" &&
                robotModel.FixedWristMatchesReported(telemetry.JointStates) && SynchronizeFromReported() && _ikRecovery.Begin();
        }

        private bool PrepareRecoveryProbe(ArmPiJointTarget candidate)
        {
            if (!_ikRecovery.Active) return true;
            if (_ikRecovery.ProbeFrozen) return false;
            double[] q = candidate.Positions, seed = _recoverySeed.Positions;
            bool changed = Math.Abs(candidate.Gripper - _recoverySeed.Gripper) > 1e-8;
            if (!ValidateLocalTarget(q, out _) || Math.Abs(candidate.Gripper - _recoverySeed.Gripper) > RecoveryGripperStep + 1e-9)
            { Invalidate("Invalid recovery target; release and retry"); return false; }
            for (int i = 0; i < 4; i++)
            {
                if (Math.Abs(q[i] - seed[i]) > RecoveryJointStep + 1e-9)
                { Invalidate("Recovery step exceeds the bounded joint increment; release and retry"); return false; }
                changed |= Math.Abs(q[i] - seed[i]) > 1e-8;
            }
            if (!changed) return true;
            if (!_ikRecovery.FreezeProbe(Now, client.Session.LastSequence, telemetry.LastStatusTime, telemetry.LastJointStatesTime))
            { Invalidate("Recovery probe could not start; release and retry"); return false; }
            _recoveryProbe = candidate;
            return true;
        }

        private void TickRecovery(Pose pose)
        {
            if (!_ikRecovery.ProbeFrozen) return;
            ArmPiChannelState arm = client.Session.Arm;
            bool matches = arm.LastAccepted && arm.ServerState == "active" && client.Session.ArmMode == ArmPiArmMode.Joint &&
                client.Session.LastAcceptedJointTarget.HasValue && SameTarget(client.Session.LastAcceptedJointTarget.Value, _recoveryProbe);
            _ikRecovery.Tick(Now, telemetry.Status.ArmIkBlocked, arm.LastAckSequence, matches,
                telemetry.LastStatusTime, telemetry.LastJointStatesTime);
            if (_ikRecovery.Failed)
            { Invalidate("IK recovery unconfirmed: " + _ikRecovery.FailureReason + "; release and retry"); return; }
            if (!_ikRecovery.Completed) return;
            if (GripperGrabbed)
            {
                Vector3 axis = _anchor.InverseTransformDirection(GripperHandles.OpeningAxisWorld * _gripperSide).normalized;
                if (!_gripperMapping.Begin(GripperLocal(pose.position), new ArmPiVector3(axis.x, axis.y, axis.z), _gripper, .04, .001))
                { Invalidate("Cannot rebase recovered gripper input; release and retry"); return; }
            }
            else
            {
                _startLocalRotation = Quaternion.Inverse(_selectedPivot.parent.rotation) * pose.rotation;
                _lastTwist = 0;
            }
            Status = "IK recovery confirmed by active ACK and fresh robot reports; continue moving";
        }

        private static bool SameTarget(ArmPiJointTarget a, ArmPiJointTarget b) => a.Q1 == b.Q1 && a.Q2 == b.Q2 &&
            a.Q3 == b.Q3 && a.Q4 == b.Q4 && a.Gripper == b.Gripper;

        private bool SameGrabFrame() => targetModel.BackendAnchor == _anchor && client.Session.ClientId == _sessionId &&
            telemetry.ConnectionEpoch == _telemetryEpoch && Math.Abs(targetModel.VisualScale - _visualScale) < 1e-6 &&
            Vector3.Distance(_anchor.position, _anchorPose.position) < 1e-5f &&
            Quaternion.Angle(_anchor.rotation, _anchorPose.rotation) < .001f &&
            Vector3.Distance(_anchor.lossyScale, _anchorScale) < 1e-5f;

        private void SetInteractable(bool enabled)
        {
            foreach (Handle handle in _handles)
            {
                if (Grabbed && !GripperGrabbed && handle.Index == _selected) continue;
                handle.Hand.enabled = handle.Controller.enabled = enabled;
                handle.Root.GetComponent<Collider>().enabled = enabled;
            }
        }

        public void Initialize(IGrabbable grabbable) { }
        public void BeginTransform() { }
        public void UpdateTransform() { }
        public void EndTransform() { }
        private void OnEnable()
        {
            foreach (Handle handle in _handles) handle.Root.SetActive(true);
            GripperHandles?.SetActive(true);
        }
        private void OnApplicationPause(bool paused) { _paused = paused; if (paused) Invalidate("Paused; release and grab again"); }
        private void OnApplicationFocus(bool focused) { _focused = focused; if (!focused) Invalidate("Unfocused; release and grab again"); }
        private void OnDisable()
        {
            Invalidate("Joint input disabled"); Release();
            foreach (Handle handle in _handles) handle.Root.SetActive(false);
            GripperHandles?.SetActive(false);
            if (targetModel != null) targetModel.gameObject.SetActive(false);
        }
        private void OnDestroy()
        {
            ClearHandles();
            GripperHandles?.Dispose();
            GripperHandles = null;
            if (_gripperDisplayFrame != null)
            {
                if (Application.isPlaying) Destroy(_gripperDisplayFrame.gameObject); else DestroyImmediate(_gripperDisplayFrame.gameObject);
                _gripperDisplayFrame = null;
            }
        }
        private void ClearHandles()
        {
            foreach (Handle handle in _handles)
            {
                if (handle.Grabbable != null) handle.Grabbable.WhenPointerEventRaised -= handle.Pointer;
                if (handle.Root == null) continue;
                if (Application.isPlaying) Destroy(handle.Root); else DestroyImmediate(handle.Root);
            }
            _handles.Clear();
        }
    }
}
