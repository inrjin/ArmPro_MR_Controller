using System;
using Oculus.Interaction;
using Oculus.Interaction.Grab;
using Oculus.Interaction.HandGrab;
using Oculus.Interaction.Input;
using UnityEngine;
using UnityEngine.UI;

namespace PuppyPi
{
    // Existing Cartesian v3 only: relative TCP position and pitch. The schematic
    // feedback model is never transformed by this target handle.
    [DefaultExecutionOrder(-50)]
    public sealed class ArmPiEndEffectorGrabController : MonoBehaviour, ITransformer
    {
        public ArmPiV3Client client;
        public ArmPiTelemetryClient telemetry;
        public ArmPiRobotModel robotModel;
        public Transform armAnchor;
        public ArmPiWorkspace workspace = ArmPiWorkspace.RobotDefault;
        [Tooltip("RobotNearest forwards Cartesian requests to the robot's nearest policy. LocalValidated retains the older fixed-pitch local gate.")]
        public ArmPiCartesianTargetPolicy targetPolicy = ArmPiCartesianTargetPolicy.LocalValidated;
        public bool UsesRobotNearest => targetPolicy == ArmPiCartesianTargetPolicy.RobotNearest;

        public bool Enabled => isActiveAndEnabled;
        public bool Grabbed { get; private set; }
        public bool TrackingValid { get; private set; }
        public bool Ready => ReadinessReason() == null;
        public bool GripperGrabbed => Grabbed && _gripperSide != 0;
        public bool CanSetGripper => Enabled && Grabbed && !GripperGrabbed && !_blocked && !_nearestSeedPending && !_ikRecovery.ProbeFrozen && TrackingValid && Ready && client.Session.Arm.Armed;
        public string Status { get; private set; } = "Waiting for fresh arm feedback";
        public bool LocallyConstrained { get; private set; }
        public string LimitReason { get; private set; }
        public Pose? LastTrackedPose { get; private set; }
        public ArmPiCartesianTarget? PreviewTarget { get; private set; }
        public ArmPiCartesianTarget? RequestedTarget => PreviewTarget.HasValue ? _lastValid : (ArmPiCartesianTarget?)null;
        public ArmPiCartesianTarget? PredictedTarget { get; private set; }
        public ArmPiCartesianTarget? RobotTarget
        {
            get
            {
                if (telemetry == null) return null;
                if (telemetry.StatusFresh && telemetry.Status.ArmTarget.HasValue) return telemetry.Status.ArmTarget;
                ArmPiBridgeCapabilities bridge = telemetry.BridgeCapabilities;
                return telemetry.BridgeStateFresh && client != null && bridge != null &&
                    bridge.Owner == client.Session.ClientId && bridge.HasGoal == true ? bridge.ArmTarget : null;
            }
        }
        public Transform TargetHandle => _handle != null ? _handle.transform : null;
        public Grabbable TargetGrabbable => _grabbable;
        public ArmPiGripperGrabHandles GripperHandles => _gripperHandles;
        public string InputSource => _source is HandGrabInteractor ? "hand" : _source is GrabInteractor ? "controller" : "none";

        private GameObject _handle;
        private Grabbable _grabbable;
        private HandGrabInteractable _handInteractable;
        private GrabInteractable _controllerInteractable;
        private Material _material;
        private Renderer[] _renderers;
        private Canvas[] _canvases;
        private Text _targetCaption;
        private ArmPiGripperGrabHandles _gripperHandles;
        private Component _source;
        private int _pointer = -1, _gripperSide;
        private bool _blocked = true;
        private bool _targetRejected;
        private bool _targetVisible;
        private bool _hasDisplayTarget;
        private ArmPiCartesianTarget _displayTarget;
        private bool _focused = true;
        private bool _paused;
        private readonly ArmPiGrabMapping _mapping = new ArmPiGrabMapping();
        private readonly ArmPiGripperGrabMapping _gripperMapping = new ArmPiGripperGrabMapping();
        private readonly ArmPiIkRecoveryGate _ikRecovery = new ArmPiIkRecoveryGate();
        private ArmPiCartesianTarget _recoverySeed;
        private bool _rebaseAfterRecovery;
        private bool _recoveryGrab;
        private string _recoveryIdentity;
        private Transform _recoveryAnchor;
        private Pose _recoveryFramePose;
        private Vector3 _recoveryFrameScale;
        private double _recoveryVisualScale;
        private ArmPiCartesianTargetPolicy _grabPolicy;
        private ArmPiTargetProjector _projector;
        private readonly double[] _predictionJoints = new double[4];
        private double _nextPredictionAt;
        private int _predictionAdjust;
        private bool _nearestSeedPending;
        private ArmPiCartesianTarget _nearestSeed;
        private long _nearestSeedSequenceFloor;
        private ArmPiCartesianTarget _lastValid = ArmPiCartesianTarget.NeutralPlaceholder;
        private double _gripper;
        private string _sessionId;
        private int _telemetryEpoch;
        private Transform _grabAnchor;
        private Pose _anchorPose;
        private Vector3 _anchorScale;
        private double _visualScale;
        private static double Now => Time.realtimeSinceStartupAsDouble;
        private Transform Anchor => armAnchor != null ? armAnchor : robotModel != null ?
            (robotModel.anchor != null ? robotModel.anchor : robotModel.transform) : null;
        private ArmPiKinematics Kinematics => robotModel != null ? robotModel.kinematics : null;
        private double VisualScale => robotModel != null ? robotModel.visualScale : 1;

        private void Start() => EnsureHandle();

        public void EnsureHandle()
        {
            if (_handle != null || Anchor == null) return;
            _handle = new GameObject("ArmPi Cartesian TARGET TCP (position + pitch)");
            _handle.SetActive(false);
            _handle.transform.SetParent(Anchor, false);
            Rigidbody body = _handle.AddComponent<Rigidbody>();
            body.isKinematic = true;
            body.useGravity = false;
            Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color");
            if (shader != null) _material = new Material(shader);
            AddPrimitive(PrimitiveType.Sphere, "Target grab point", new Vector3(0, 0, -.07f), Vector3.one * .04f);
            AddCaption();
            _renderers = _handle.GetComponentsInChildren<Renderer>(true);
            _canvases = _handle.GetComponentsInChildren<Canvas>(true);
            _grabbable = _handle.AddComponent<Grabbable>();
            _grabbable.InjectOptionalRigidbody(body);
            _grabbable.InjectOptionalTargetTransform(_handle.transform);
            _grabbable.InjectOptionalKinematicWhileSelected(true);
            _grabbable.InjectOptionalThrowWhenUnselected(false);
            _grabbable.InjectOptionalOneGrabTransformer(this);
            _grabbable.InjectOptionalTwoGrabTransformer(null);
            _grabbable.MaxGrabPoints = 1;
            _grabbable.TransferOnSecondSelection = false;
            _grabbable.WhenPointerEventRaised += OnPointer;
            _handInteractable = _handle.AddComponent<HandGrabInteractable>();
            _handInteractable.InjectRigidbody(body);
            _handInteractable.InjectSupportedGrabTypes(GrabTypeFlags.All);
            _handInteractable.InjectOptionalPointableElement(_grabbable);
            _handInteractable.HandAlignment = HandAlignType.None;
            _handInteractable.ResetGrabOnGrabsUpdated = false;
            _controllerInteractable = _handle.AddComponent<GrabInteractable>();
            _controllerInteractable.InjectRigidbody(body);
            _controllerInteractable.InjectOptionalPointableElement(_grabbable);
            _controllerInteractable.UseClosestPointAsGrabSource = true;
            _controllerInteractable.ResetGrabOnGrabsUpdated = false;
            _gripperHandles?.Dispose();
            _gripperHandles = new ArmPiGripperGrabHandles(Anchor, OnGripperPointer);
            _handle.SetActive(Enabled);
            _gripperHandles.SetActive(Enabled);
            SetInteractable(false);
            SetTargetVisible(false);
            Paint(new Color(.45f, .45f, .45f));
            Physics.SyncTransforms();
        }

        private Transform AddPrimitive(PrimitiveType type, string label, Vector3 position, Vector3 scale)
        {
            GameObject item = GameObject.CreatePrimitive(type);
            item.name = label;
            item.transform.SetParent(_handle.transform, false);
            item.transform.localPosition = position;
            item.transform.localScale = scale;
            item.GetComponent<Collider>().isTrigger = true;
            if (_material != null) item.GetComponent<Renderer>().sharedMaterial = _material;
            return item.transform;
        }

        private void AddCaption()
        {
            var label = new GameObject("TARGET TCP caption", typeof(RectTransform), typeof(Canvas));
            label.transform.SetParent(_handle.transform, false);
            label.transform.localPosition = new Vector3(0, .05f, -.07f);
            label.transform.localScale = Vector3.one * .0003f;
            var rect = (RectTransform)label.transform;
            rect.sizeDelta = new Vector2(180, 36);
            label.GetComponent<Canvas>().renderMode = RenderMode.WorldSpace;
            var textObject = new GameObject("TARGET TCP", typeof(RectTransform));
            textObject.transform.SetParent(label.transform, false);
            var textRect = (RectTransform)textObject.transform;
            textRect.anchorMin = Vector2.zero;
            textRect.anchorMax = Vector2.one;
            textRect.sizeDelta = Vector2.zero;
            var text = textObject.AddComponent<Text>();
            _targetCaption = text;
            text.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            text.text = "TARGET TCP";
            text.fontSize = 22;
            text.alignment = TextAnchor.MiddleCenter;
            text.color = new Color(.1f, .9f, 1);
            text.raycastTarget = false;
        }

        private void OnPointer(PointerEvent evt)
        {
            if (evt.Type == PointerEventType.Select)
            {
                if (Grabbed) return;
                BeginGrab(evt, 0);
            }
            else if (Grabbed && !GripperGrabbed && evt.Identifier == _pointer &&
                (evt.Type == PointerEventType.Unselect || evt.Type == PointerEventType.Cancel))
                Release();
        }

        private void OnGripperPointer(int side, PointerEvent evt)
        {
            if (evt.Type == PointerEventType.Select)
            {
                if (Grabbed) return;
                BeginGrab(evt, side);
            }
            else if (GripperGrabbed && side == _gripperSide && evt.Identifier == _pointer &&
                (evt.Type == PointerEventType.Unselect || evt.Type == PointerEventType.Cancel))
                Release();
        }

        private void BeginGrab(PointerEvent evt, int side)
        {
            PredictedTarget = null;
            _nextPredictionAt = 0;
            _predictionAdjust = 0;
            string releasedReason = ReadinessReason();
            bool recoveryPrepared = BeginRecoveryIfNeeded();
            _recoveryGrab = _ikRecovery.Active;
            _source = evt.Data as Component;
            _pointer = evt.Identifier;
            _gripperSide = side;
            Grabbed = true;
            _targetRejected = false;
            LocallyConstrained = false;
            LimitReason = null;
            string reason = releasedReason ?? ReadinessReason();
            TrackingValid = TryTrackedPose(out Pose pose);
            LastTrackedPose = TrackingValid ? pose : (Pose?)null;
            if (!recoveryPrepared || reason != null || !TrackingValid || !TryReportedTarget(out ArmPiCartesianTarget reported))
            { Invalidate(reason ?? "Valid tracked input and reported arm pose are required"); return; }
            if (!UsesRobotNearest && (side != 0 || _ikRecovery.Active) && !ReportedCartesianBranchMatches(reported))
            { Invalidate("Gripper-only Cartesian hold would change the joint branch or fixed wrist; use joint mode or recover/home"); return; }
            _grabAnchor = Anchor;
            _anchorPose = new Pose(_grabAnchor.position, _grabAnchor.rotation);
            _anchorScale = _grabAnchor.lossyScale;
            _visualScale = VisualScale;
            _sessionId = client.Session.ClientId;
            _telemetryEpoch = telemetry.ConnectionEpoch;
            _grabPolicy = targetPolicy;
            _lastValid = reported;
            _recoverySeed = reported;
            _gripper = reported.Gripper;
            PresentTarget(reported);
            if (side == 0)
            {
                LocalInput(pose, out ArmPiVector3 position, out double pitch);
                if (!_mapping.Begin(position, pitch, reported, _visualScale))
                { Invalidate("Cannot initialize the relative TCP target"); return; }
            }
            else
            {
                Vector3 axis = Anchor.InverseTransformDirection(_gripperHandles.OpeningAxisWorld * side).normalized;
                if (!_gripperMapping.Begin(GripperLocalInput(pose), new ArmPiVector3(axis.x, axis.y, axis.z), reported.Gripper))
                { Invalidate("Cannot initialize the relative gripper target"); return; }
            }
            _blocked = false;
            _nearestSeedPending = UsesRobotNearest;
            _nearestSeed = reported;
            _nearestSeedSequenceFloor = client.Session.LastSequence;
            client.SetArmInput(true, true, _lastValid);
            if (!client.Session.Arm.Armed)
            { Invalidate("Release the target, wait for neutral ACK, then grab again"); return; }
            Status = side == 0 ? "Cartesian target grabbed (position + pitch); " + telemetry.PositionSource.ToString().ToLowerInvariant() :
                "Gripper control grabbed; OUT opens / IN closes; TCP and pitch held";
            if (UsesRobotNearest && side == 0) Status = "Robot nearest: the robot adjusts position and pitch; release to hold";
            if (_ikRecovery.Active) Status = "Recovery ready: move a little in another direction; robot limits remain active";
            SetTargetVisible(true);
            SetInteractable(false);
            _gripperHandles.SetState(true, false, side);
        }

        private void Update()
        {
            EnsureHandle();
            if (_targetCaption != null) _targetCaption.text = UsesRobotNearest ? "TCP PREVIEW" : "TARGET TCP";
            UpdateIkRecovery();
            string readiness = ReadinessReason();
            if (Grabbed)
            {
                TrackingValid = TryTrackedPose(out Pose pose);
                LastTrackedPose = TrackingValid ? pose : (Pose?)null;
                if (!_blocked && (readiness != null || !TrackingValid || !SameGrabFrame()))
                    Invalidate(readiness ?? (!TrackingValid ? "Input tracking lost; release and grab again" : "Arm anchor or connection changed; release and grab again"));
                if (!_blocked)
                {
                    if (_nearestSeedPending) ConfirmNearestSeed(pose);
                    if (_rebaseAfterRecovery && !_nearestSeedPending) RebaseRecoveryInput(pose);
                    if (!_blocked && !_nearestSeedPending && !_ikRecovery.ProbeFrozen)
                    {
                        if (GripperGrabbed) UpdateGripperTarget(pose);
                        else UpdateTarget(pose);
                    }
                    if (_ikRecovery.ProbeFrozen) Status = "Checking robot recovery; target held. Keep holding or release to stop.";
                    else if (_ikRecovery.Active) Status = "Recovery ready: move a little in another direction; robot limits remain active";
                    else if (_nearestSeedPending) Status = "Preparing the robot target; keep holding or release to stop";
                }
                client?.SetArmInput(true, !_blocked && TrackingValid, _lastValid);
            }
            else
            {
                TrackingValid = false;
                LastTrackedPose = null;
                client?.SetArmInput(false, false, _lastValid);
                bool reported = TryReportedTarget(out ArmPiCartesianTarget current);
                if (reported)
                {
                    _lastValid = current;
                    PreviewTarget = current;
                    PredictedTarget = null;
                    _gripper = current.Gripper;
                }
                // Presentation uses finite feedback, not Cartesian seed eligibility.
                // A stale/invalid seed must not make the separate gripper UI disappear.
                bool displayed = UsesRobotNearest && reported ? ShowTarget(current) :
                    TryReportedPresentation(out ArmPiCartesianTarget raw) && ShowTarget(raw);
                if (!displayed && _hasDisplayTarget) displayed = ShowTarget(_displayTarget);
                SetTargetVisible(displayed);
                if (!_targetRejected) Status = readiness ?? (_ikRecovery.Ready
                    ? "Arm stopped at a movement limit. Grab again and try another direction."
                    : UsesRobotNearest ? "Robot nearest ready: move TCP or use the side gripper control" :
                    "Ready: center moves TCP; side GRIPPER CONTROL opens/closes");
            }
            if (!PresentationFrameValid()) SetTargetVisible(false);
            else if (Grabbed && _hasDisplayTarget) SetTargetVisible(ShowTarget(_displayTarget));
            SetInteractable(readiness == null && _targetVisible);
            _gripperHandles?.SetState(_targetVisible, readiness == null && !Grabbed, GripperGrabbed ? _gripperSide : 0,
                _targetRejected || (Grabbed && _blocked));
            Paint(_targetRejected || (Grabbed && _blocked) ? new Color(1, .15f, .15f) : LocallyConstrained ||
                (UsesRobotNearest && (_predictionAdjust != 0 || telemetry != null && telemetry.StatusFresh && telemetry.Status.ArmIkBlocked)) ?
                new Color(1, .65f, .1f) : _blocked || readiness != null ?
                new Color(.6f, .5f, .25f) : new Color(.1f, .85f, 1));
        }

        private void UpdateTarget(Pose pose)
        {
            LocalInput(pose, out ArmPiVector3 position, out double pitch);
            if (UsesRobotNearest)
            {
                if (!_mapping.TryUpdateRequested(position, pitch, _gripper, out ArmPiCartesianTarget requested, out string requestReason))
                { Invalidate("Invalid target input: " + requestReason + "; release and grab again"); return; }
                _targetRejected = false;
                LocallyConstrained = false;
                LimitReason = null;
                _lastValid = requested;
                PresentTarget(requested);
                Status = "Robot nearest: position/pitch correction stays on the robot; release to hold";
                return;
            }
            if (!_mapping.TryUpdateConstrained(position, pitch, _gripper, Kinematics, workspace,
                out ArmPiCartesianTarget target, out string reason))
            {
                _targetRejected = true;
                Invalidate("Invalid target input: " + reason + "; release and grab again");
                return;
            }
            _targetRejected = false;
            LocallyConstrained = _mapping.Constrained;
            LimitReason = LocallyConstrained ? reason : null;
            if (!PrepareRecoveryProbe(ref target)) return;
            _lastValid = target;
            _gripper = target.Gripper;
            PresentTarget(target);
            Status = LocallyConstrained
                ? "Movement limit: " + reason + "; move back or along the boundary to continue"
                : "Cartesian target grabbed (position + pitch); " + telemetry.PositionSource.ToString().ToLowerInvariant();
        }

        private void UpdateGripperTarget(Pose pose)
        {
            if (!_gripperMapping.TryUpdate(GripperLocalInput(pose), out double fraction))
            { Invalidate("Invalid gripper drag; release and grab again"); return; }
            _gripper = fraction;
            var target = new ArmPiCartesianTarget(_lastValid.X, _lastValid.Y, _lastValid.Z, _lastValid.Pitch, fraction);
            if (!PrepareRecoveryProbe(ref target)) return;
            _lastValid = target;
            _gripper = target.Gripper;
            PresentTarget(_lastValid);
        }

        public void SetGripper(double fraction)
        {
            if (Grabbed && !SameGrabFrame())
            { Invalidate("Arm policy or frame changed; release and grab again"); return; }
            if (!CanSetGripper) { Status = "Grab an armed Cartesian target before changing the gripper"; return; }
            if (!ArmPiV3Constants.Finite(fraction) || fraction < 0 || fraction > 1)
            { Invalidate("Invalid gripper fraction; release and grab again"); return; }
            _gripper = fraction;
            if (TryTrackedPose(out Pose pose)) UpdateTarget(pose);
            else Invalidate("Input tracking lost; release and grab again");
            client.SetArmInput(Grabbed, !_blocked && TrackingValid, _lastValid);
        }

        public void Invalidate(string reason)
        {
            _nearestSeedPending = false;
            PredictedTarget = null;
            _predictionAdjust = 0;
            _ikRecovery.Reset();
            _rebaseAfterRecovery = false;
            _recoveryGrab = false;
            _blocked = true;
            LocallyConstrained = false;
            LimitReason = null;
            _mapping.End();
            _gripperMapping.End();
            Status = reason;
            client?.SetArmInput(Grabbed, false, _lastValid);
            if (client != null) client.Transport.RequestNeutral(ArmPiChannel.Arm, Now);
        }

        private void Release()
        {
            _nearestSeedPending = false;
            PredictedTarget = null;
            _predictionAdjust = 0;
            _ikRecovery.Reset();
            _rebaseAfterRecovery = false;
            _recoveryGrab = false;
            Grabbed = false;
            TrackingValid = false;
            LastTrackedPose = null;
            _source = null;
            _pointer = -1;
            _gripperSide = 0;
            _blocked = true;
            _targetRejected = false;
            LocallyConstrained = false;
            LimitReason = null;
            _mapping.End();
            _gripperMapping.End();
            client?.SetArmInput(false, false, _lastValid);
            if (client != null) client.Transport.RequestNeutral(ArmPiChannel.Arm, Now);
            Status = "Released; wait for neutral ACK before a new grab";
        }

        private void UpdateIkRecovery()
        {
            if (UsesRobotNearest) { _ikRecovery.Reset(); return; }
            if (client == null || telemetry == null) { _ikRecovery.Reset(); return; }
            var session = client.Session;
            ArmPiRuntimeStatus status = telemetry.Status;
            if (!Grabbed)
            {
                string identity = session.ClientId + ":" + telemetry.ConnectionEpoch;
                bool changed = _recoveryIdentity != null && (_recoveryIdentity != identity || _recoveryAnchor != Anchor ||
                    Anchor != null && (Vector3.Distance(Anchor.position, _recoveryFramePose.position) > 1e-5f ||
                    Quaternion.Angle(Anchor.rotation, _recoveryFramePose.rotation) > .001f ||
                    Vector3.Distance(Anchor.lossyScale, _recoveryFrameScale) > 1e-5f ||
                    Math.Abs(VisualScale - _recoveryVisualScale) > 1e-6));
                if (changed)
                {
                    _ikRecovery.Reset();
                    if (status != null && status.ArmIkBlocked) client.Transport.RequestNeutral(ArmPiChannel.Arm, Now);
                }
                _recoveryIdentity = identity;
                _recoveryAnchor = Anchor;
                if (Anchor != null)
                {
                    _recoveryFramePose = new Pose(Anchor.position, Anchor.rotation);
                    _recoveryFrameScale = Anchor.lossyScale;
                    _recoveryVisualScale = VisualScale;
                }
                if (status == null || !status.ArmIkBlocked) { _ikRecovery.Reset(); return; }
                bool eligible = Enabled && !_paused && _focused && client.isActiveAndEnabled && client.networkEnabled &&
                    client.Transport.Enabled && session.Arm.Connected && !session.Retired &&
                    session.ArmMode == ArmPiArmMode.Cartesian && !client.ExternalMotionBlocked &&
                    !session.Emergency && !session.Faulted && telemetry.IsFresh && status != null &&
                    status.ArmInitialized && !status.EmergencyStop && !status.Fault && status.UdpAllowed &&
                    PresentationFrameValid() && TryReportedTarget(out ArmPiCartesianTarget seed) && ReportedCartesianBranchMatches(seed);
                _ikRecovery.ObserveReleased(eligible, session.Arm.NeutralConfirmed,
                    identity, session.Arm.LastAckSequence,
                    telemetry.LastStatusTime, telemetry.LastJointStatesTime, status != null && status.ArmIkBlocked,
                    status != null && status.ArmMode == "hold" && !status.ArmMoving && status.ArmState == "idle");
                return;
            }
            if (!_ikRecovery.Active) return;
            // Completion must not consume the recovery gate before current
            // stop/fault, wrist, frame and feedback eligibility are checked.
            string unavailable = ReadinessReason(true);
            if (unavailable != null || !SameGrabFrame())
            { Invalidate(unavailable ?? "Recovery frame changed; release and grab again"); return; }
            bool matching = session.Arm.LastAccepted && session.Arm.ServerState == "active" &&
                session.ArmMode == ArmPiArmMode.Cartesian && session.LastAcceptedArmTarget.HasValue &&
                SameTarget(session.LastAcceptedArmTarget.Value, _lastValid);
            ArmPiIkRecoveryState state = _ikRecovery.Tick(Now, status == null || status.ArmIkBlocked,
                session.Arm.LastAckSequence, matching, telemetry.LastStatusTime, telemetry.LastJointStatesTime);
            if (state == ArmPiIkRecoveryState.Failed)
                Invalidate("Robot did not confirm recovery; release and try another direction, or return arm to start");
            else if (state == ArmPiIkRecoveryState.Completed)
            {
                _ikRecovery.Reset();
                _rebaseAfterRecovery = true;
            }
        }

        private bool PreparedRecoveryFrameMatches() => client != null && telemetry != null && Anchor != null &&
            _recoveryIdentity == client.Session.ClientId + ":" + telemetry.ConnectionEpoch && _recoveryAnchor == Anchor &&
            Vector3.Distance(Anchor.position, _recoveryFramePose.position) < 1e-5f &&
            Quaternion.Angle(Anchor.rotation, _recoveryFramePose.rotation) < .001f &&
            Vector3.Distance(Anchor.lossyScale, _recoveryFrameScale) < 1e-5f &&
            Math.Abs(VisualScale - _recoveryVisualScale) < 1e-6;

        private bool BeginRecoveryIfNeeded()
        {
            if (UsesRobotNearest) { _ikRecovery.Reset(); return true; }
            if (telemetry == null || !telemetry.StatusFresh || !telemetry.Status.ArmIkBlocked)
            { _ikRecovery.Reset(); return true; }
            return _ikRecovery.Ready && PreparedRecoveryFrameMatches() && ReadinessReason(true) == null &&
                telemetry.Status.ArmMode == "hold" && !telemetry.Status.ArmMoving && telemetry.Status.ArmState == "idle" &&
                TryReportedTarget(out ArmPiCartesianTarget seed) && ReportedCartesianBranchMatches(seed) && _ikRecovery.Begin();
        }

        private bool PrepareRecoveryProbe(ref ArmPiCartesianTarget target)
        {
            if (!_ikRecovery.Active) return true;
            if (_ikRecovery.ProbeFrozen) { target = _lastValid; return true; }
            if (SameTarget(target, _recoverySeed)) return true;
            // Retry only a small prefix of the already checked gesture. This uses
            // normal v3 targets and preserves all receiver IK/workspace checks.
            double dx = target.X - _recoverySeed.X, dy = target.Y - _recoverySeed.Y, dz = target.Z - _recoverySeed.Z;
            double dp = target.Pitch - _recoverySeed.Pitch, dg = target.Gripper - _recoverySeed.Gripper;
            double distance = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            double t = 1;
            if (distance > .005) t = Math.Min(t, .005 / distance);
            if (Math.Abs(dp) > .03) t = Math.Min(t, .03 / Math.Abs(dp));
            if (Math.Abs(dg) > .05) t = Math.Min(t, .05 / Math.Abs(dg));
            target = new ArmPiCartesianTarget(_recoverySeed.X + dx * t, _recoverySeed.Y + dy * t,
                _recoverySeed.Z + dz * t, _recoverySeed.Pitch + dp * t, _recoverySeed.Gripper + dg * t);
            var solved = new double[4];
            if (!workspace.Contains(new ArmPiVector3(target.X, target.Y, target.Z)) ||
                Kinematics.Inverse(target.X, target.Y, target.Z, target.Pitch, solved) != ArmPiIkStatus.Ok ||
                !_ikRecovery.FreezeProbe(Now, client.Session.LastSequence, telemetry.LastStatusTime, telemetry.LastJointStatesTime))
            { Invalidate("Recovery target is unavailable; release and return arm to start if needed"); return false; }
            return true;
        }

        private void ConfirmNearestSeed(Pose pose)
        {
            // The nearest receiver needs one reachable goal as its anchor before
            // it can pull an entirely unreachable request toward the arm.
            var session = client.Session;
            var arm = session.Arm;
            if (session.ArmMode != ArmPiArmMode.Cartesian || !arm.LastAccepted || arm.ServerState != "active" ||
                arm.LastAckSequence <= _nearestSeedSequenceFloor || !session.LastAcceptedArmTarget.HasValue ||
                !SameTarget(session.LastAcceptedArmTarget.Value, _nearestSeed)) return;
            _nearestSeedPending = false;
            RebaseRecoveryInput(pose);
        }

        private void PresentTarget(ArmPiCartesianTarget requested)
        {
            if (!UsesRobotNearest)
            {
                PredictedTarget = null;
                _predictionAdjust = 0;
                PreviewTarget = requested;
                ShowTarget(requested);
                return;
            }
            // The local model is advisory only. A stale/mismatched calibration or
            // failed preview cannot discard a valid request meant for the robot.
            bool direct = Kinematics != null && Kinematics.Valid &&
                workspace.Contains(new ArmPiVector3(requested.X, requested.Y, requested.Z)) &&
                Kinematics.Inverse(requested.X, requested.Y, requested.Z, requested.Pitch, _predictionJoints) == ArmPiIkStatus.Ok;
            if (direct)
            {
                PredictedTarget = requested;
                _predictionAdjust = 0;
            }
            else if (Now >= _nextPredictionAt || !PredictedTarget.HasValue)
            {
                if (_projector == null) _projector = new ArmPiTargetProjector(Kinematics, workspace);
                _projector.Kinematics = Kinematics;
                _projector.Box = workspace;
                ArmPiCartesianTarget? anchor = RobotTarget;
                if (!anchor.HasValue && telemetry != null && telemetry.StatusFresh) anchor = telemetry.Status.ArmCurrent;
                PredictedTarget = _projector.Project(requested, anchor, out ArmPiCartesianTarget prediction, out _predictionAdjust)
                    ? prediction : (ArmPiCartesianTarget?)null;
                // Bound expensive unreachable-position searches on the headset.
                _nextPredictionAt = Now + .1;
            }
            if (PredictedTarget.HasValue)
            {
                ArmPiCartesianTarget prediction = PredictedTarget.Value;
                prediction.Gripper = requested.Gripper;
                PredictedTarget = prediction;
            }
            PreviewTarget = PredictedTarget ?? requested;
            ShowTarget(PreviewTarget.Value);
        }

        private void RebaseRecoveryInput(Pose pose)
        {
            _rebaseAfterRecovery = false;
            bool valid;
            if (GripperGrabbed)
            {
                Vector3 axis = Anchor.InverseTransformDirection(_gripperHandles.OpeningAxisWorld * _gripperSide).normalized;
                valid = _gripperMapping.Begin(GripperLocalInput(pose), new ArmPiVector3(axis.x, axis.y, axis.z), _lastValid.Gripper);
            }
            else
            {
                LocalInput(pose, out ArmPiVector3 position, out double pitch);
                valid = _mapping.Begin(position, pitch, _lastValid, _visualScale);
            }
            if (!valid) Invalidate("Recovered input could not synchronize; release and grab again");
        }

        private static bool SameTarget(ArmPiCartesianTarget a, ArmPiCartesianTarget b) =>
            a.X == b.X && a.Y == b.Y && a.Z == b.Z && a.Pitch == b.Pitch && a.Gripper == b.Gripper;

        private string ReadinessReason(bool allowIkRecovery = false)
        {
            if (!Enabled || _paused || !_focused) return "Arm input is paused or unfocused";
            if (client == null || !client.isActiveAndEnabled || !client.networkEnabled || !client.Transport.Enabled ||
                client.Session.Retired || !client.Session.Arm.Connected || client.Session.ArmMode != ArmPiArmMode.Cartesian)
                return "Connect the UDP arm channel and select Cartesian mode first";
            if (client.ExternalMotionBlocked) return "Release the moved console or panel before controlling the arm";
            if (client.Session.Emergency || client.Session.Faulted) return "Clear the robot stop or fault before controlling the arm";
            if (Grabbed && !_blocked && !client.Session.Arm.Armed) return "Arm control stopped; release and grab the target again";
            if (!client.Session.Arm.NeutralConfirmed) return "Release the target and wait for arm neutral ACK";
            if (client.Session.Arm.ServerReason == "workspace_limit" || client.Session.Arm.ServerReason == "ik_unreachable")
                return "Robot rejected the target; release and synchronize again";
            if (telemetry == null || !telemetry.IsFresh || telemetry.PositionSource == ArmPiPositionSource.Unknown)
                return "Fresh reported arm status and joint states are required";
            if (!UsesRobotNearest && (GripperGrabbed || _recoveryGrab || allowIkRecovery) && robotModel != null && !robotModel.FixedWristMatchesReported(telemetry.JointStates))
                return "Fixed wrist roll differs from the backend profile; release and home/recover before using the jaw";
            ArmPiRuntimeStatus status = telemetry.Status;
            if (!status.ArmInitialized || status.EmergencyStop || status.Fault || !status.UdpAllowed)
                return "Robot arm is uninitialized, stopped, faulted, or unavailable";
            // A held grab always stops on a new receiver path failure. A separate,
            // neutral-confirmed fresh grab may make one bounded recovery attempt.
            if (!UsesRobotNearest && status.ArmIkBlocked && !allowIkRecovery && !_ikRecovery.Active && !_ikRecovery.Ready)
                return "Robot interpolation IK blocked; release and wait for stopped feedback, then grab again or return arm to start";
            if (status.ArmMode != "hold" && status.ArmMode != "tracking") return "Wait for homing or diagnostic movement to finish";
            if (UsesRobotNearest && !Grabbed && (status.ArmMode != "hold" || status.ArmMoving || status.ArmState != "idle"))
                return "Release the arm and wait for the robot to report its stopped pose";
            if (Anchor == null || !ValidScale(Anchor.lossyScale) ||
                !ArmPiV3Constants.Finite(VisualScale) || VisualScale < .1 || VisualScale > 10)
                return "A valid standard arm anchor and geometry are required";
            if (!UsesRobotNearest && (Kinematics == null || !Kinematics.Valid)) return "Valid arm geometry is required";
            if (robotModel != null && robotModel.articulatedModel != null && !robotModel.articulatedModel.ControlScaleValid)
                return "Use VisualScaleRoot to enlarge the robot; placement parent must keep unit scale";
            if (!TryReportedTarget(out _)) return UsesRobotNearest ? "Waiting for the robot's Cartesian arm_current pose" :
                "Reported arm pose cannot initialize a valid Cartesian target";
            return null;
        }

        private bool TryReportedTarget(out ArmPiCartesianTarget target)
        {
            target = ArmPiCartesianTarget.NeutralPlaceholder;
            if (UsesRobotNearest)
            {
                if (telemetry == null || !telemetry.IsFresh || telemetry.PositionSource == ArmPiPositionSource.Unknown ||
                    !telemetry.Status.ArmCurrent.HasValue) return false;
                target = telemetry.Status.ArmCurrent.Value;
                return ArmPiV3Constants.Finite(target.X) && ArmPiV3Constants.Finite(target.Y) && ArmPiV3Constants.Finite(target.Z) &&
                    ArmPiV3Constants.Finite(target.Pitch) && target.Pitch >= -Math.PI && target.Pitch <= Math.PI &&
                    ArmPiV3Constants.Finite(target.Gripper) && target.Gripper >= 0 && target.Gripper <= 1;
            }
            if (!TryReportedPresentation(out ArmPiCartesianTarget raw) ||
                !workspace.Contains(new ArmPiVector3(raw.X, raw.Y, raw.Z)) || raw.Pitch < -Math.PI || raw.Pitch > Math.PI) return false;
            var solved = new double[4];
            if (Kinematics.Inverse(raw.X, raw.Y, raw.Z, raw.Pitch, solved) != ArmPiIkStatus.Ok) return false;
            target = raw;
            return true;
        }

        private bool TryReportedPresentation(out ArmPiCartesianTarget target)
        {
            target = ArmPiCartesianTarget.NeutralPlaceholder;
            if (telemetry == null || !telemetry.IsFresh || telemetry.PositionSource == ArmPiPositionSource.Unknown || Kinematics == null) return false;
            var joints = new double[4];
            for (int i = 0; i < joints.Length; i++) if (!telemetry.JointStates.TryGetPosition("joint" + (i + 1), out joints[i])) return false;
            ArmMountCalibration calibration = robotModel != null && robotModel.articulatedModel != null ?
                robotModel.articulatedModel.calibration : null;
            if (!telemetry.JointStates.TryGetPosition("r_joint", out double gripperRad) ||
                !ArmPiGrabMapping.TryGripperFraction(gripperRad, calibration != null ? calibration.backendGripperOpenServo : 75,
                    calibration != null ? calibration.backendGripperClosedServo : 450, out double gripper)) return false;
            try
            {
                ArmPiVector3 position = Kinematics.Forward(joints, out double pitch);
                target = new ArmPiCartesianTarget(position.X, position.Y, position.Z, pitch, gripper);
                return true;
            }
            catch (ArgumentException) { return false; }
        }

        private bool ReportedCartesianBranchMatches(ArmPiCartesianTarget target)
        {
            var solved = new double[4];
            if (Kinematics.Inverse(target.X, target.Y, target.Z, target.Pitch, solved) != ArmPiIkStatus.Ok) return false;
            for (int i = 0; i < solved.Length; i++)
            {
                if (!telemetry.JointStates.TryGetPosition("joint" + (i + 1), out double reported)) return false;
                double difference = Math.Atan2(Math.Sin(solved[i] - reported), Math.Cos(solved[i] - reported));
                if (Math.Abs(difference) > 1e-4) return false;
            }
            // The existing Cartesian path has no independent wrist-roll target.
            return robotModel.FixedWristMatchesReported(telemetry.JointStates);
        }

        private bool TryTrackedPose(out Pose pose)
        {
            pose = Pose.identity;
            if (_source == null || !_source.gameObject.activeInHierarchy) return false;
            bool valid = false;
            if (_source is HandGrabInteractor handGrab)
            {
                IHand hand = handGrab.Hand;
                valid = handGrab.isActiveAndEnabled && hand != null && hand.IsConnected && hand.IsTrackedDataValid &&
                    hand.IsHighConfidence && hand.GetRootPose(out pose);
            }
            else if (_source is GrabInteractor controllerGrab && controllerGrab.isActiveAndEnabled)
            {
                ControllerSelector selector = controllerGrab.GetComponentInChildren<ControllerSelector>();
                IController controller = selector != null ? selector.Controller : null;
                valid = controller != null && controller.IsConnected && controller.IsPoseValid && controller.TryGetPose(out pose);
            }
            if (!valid || !Finite(pose.position) || !Finite(pose.rotation)) return false;
            pose.rotation = pose.rotation.normalized;
            return true;
        }

        private void LocalInput(Pose pose, out ArmPiVector3 position, out double pitch)
        {
            Vector3 local = Anchor.InverseTransformPoint(pose.position);
            position = new ArmPiVector3(local.x, local.y, local.z);
            Vector3 forward = Quaternion.Inverse(Anchor.rotation) * pose.rotation * Vector3.forward;
            pitch = Math.Atan2(forward.y, Math.Sqrt(forward.x * forward.x + forward.z * forward.z));
        }

        private ArmPiVector3 GripperLocalInput(Pose pose)
        {
            Vector3 local = Anchor.InverseTransformPoint(pose.position) / (float)VisualScale;
            return new ArmPiVector3(local.x, local.y, local.z);
        }

        private bool SameGrabFrame() => client != null && telemetry != null && Anchor != null &&
            targetPolicy == _grabPolicy && Anchor == _grabAnchor && client.Session.ClientId == _sessionId &&
            telemetry.ConnectionEpoch == _telemetryEpoch && Math.Abs(VisualScale - _visualScale) < 1e-6 &&
            Vector3.Distance(Anchor.position, _anchorPose.position) < 1e-5f &&
            Quaternion.Angle(Anchor.rotation, _anchorPose.rotation) < .001f &&
            Vector3.Distance(Anchor.lossyScale, _anchorScale) < 1e-5f;

        private bool PresentationFrameValid() => Anchor != null && Anchor.gameObject.activeInHierarchy &&
            Finite(Anchor.position) && Finite(Anchor.rotation) && ValidScale(Anchor.lossyScale) &&
            ArmPiV3Constants.Finite(VisualScale) && VisualScale >= .1 && VisualScale <= 10 &&
            (robotModel == null || robotModel.articulatedModel == null || robotModel.articulatedModel.ControlScaleValid);

        private bool ShowTarget(ArmPiCartesianTarget target)
        {
            if (_handle == null || !PresentationFrameValid() || !ArmPiV3Constants.Finite(target.X) ||
                !ArmPiV3Constants.Finite(target.Y) || !ArmPiV3Constants.Finite(target.Z) ||
                !ArmPiV3Constants.Finite(target.Pitch) || !ArmPiV3Constants.Finite(target.Gripper) ||
                target.Gripper < 0 || target.Gripper > 1) return false;
            ArmPiVector3 display = ArmPiFrames.ModelLocalFromRos(new ArmPiVector3(target.X, target.Y, target.Z), VisualScale);
            double yaw = Math.Atan2(target.Y, target.X), cosine = Math.Cos(target.Pitch);
            ArmPiVector3 direction = ArmPiFrames.UnityFromRos(new ArmPiVector3(cosine * Math.Cos(yaw), cosine * Math.Sin(yaw), Math.Sin(target.Pitch)));
            Vector3 forward = new Vector3((float)direction.X, (float)direction.Y, (float)direction.Z);
            Vector3 openingAxis = new Vector3((float)Math.Cos(yaw), 0, (float)Math.Sin(yaw));
            Vector3 tcpLocal = new Vector3((float)display.X, (float)display.Y, (float)display.Z);
            if (!Finite(tcpLocal) || !Finite(forward) || !Finite(openingAxis) || !Finite(Anchor.TransformPoint(tcpLocal))) return false;
            if (_handle.transform.parent != Anchor) _handle.transform.SetParent(Anchor, false);
            // The central sphere controls only TCP; gripper input has its own side control.
            _handle.transform.localPosition = tcpLocal;
            _handle.transform.localScale = Vector3.one * (float)VisualScale;
            _handle.transform.localRotation = Quaternion.LookRotation(forward, Vector3.Cross(forward, openingAxis));
            if (_gripperHandles != null)
            {
                float armWidth = Mathf.Max(.36f, (float)Math.Max(Math.Abs(workspace.YMin), Math.Abs(workspace.YMax)) + .09f);
                if (!Finite(armWidth)) armWidth = .36f;
                if (!_gripperHandles.SetControlFrame(Anchor, (float)VisualScale, target.Gripper, armWidth))
                {
                    if (GripperGrabbed && !_blocked) Invalidate("Invalid target gripper frame; release and grab again");
                    return false;
                }
            }
            _displayTarget = target;
            _hasDisplayTarget = true;
            return true;
        }

        private void SetInteractable(bool value)
        {
            if (_handInteractable == null || (Grabbed && !GripperGrabbed)) return;
            value = value && !Grabbed;
            _handInteractable.enabled = value;
            _controllerInteractable.enabled = value;
            foreach (Collider collider in _handle.GetComponentsInChildren<Collider>()) collider.enabled = value;
        }

        private void SetTargetVisible(bool value)
        {
            _targetVisible = value;
            if (_renderers != null) foreach (Renderer renderer in _renderers) renderer.enabled = value;
            if (_canvases != null) foreach (Canvas canvas in _canvases) canvas.enabled = value;
            _gripperHandles?.SetState(value, false, GripperGrabbed ? _gripperSide : 0, Grabbed && _blocked);
        }

        private void Paint(Color color)
        {
            if (_material == null || _renderers == null) return;
            if (_material.HasProperty("_BaseColor")) _material.SetColor("_BaseColor", color);
            if (_material.HasProperty("_Color")) _material.SetColor("_Color", color);
        }

        private static bool ValidScale(Vector3 value) => Finite(value) && value.x > 1e-6f && value.y > 1e-6f && value.z > 1e-6f &&
            Mathf.Abs(value.x - value.y) < 1e-5f && Mathf.Abs(value.x - value.z) < 1e-5f;
        private static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
        private static bool Finite(Quaternion value)
        {
            float squared = value.x * value.x + value.y * value.y + value.z * value.z + value.w * value.w;
            return Finite(value.x) && Finite(value.y) && Finite(value.z) && Finite(value.w) && Finite(squared) && squared > 1e-10f;
        }
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
        // No free transform is allowed to move the target independently of validated TCP mapping.
        public void Initialize(IGrabbable grabbable) { }
        public void BeginTransform() { }
        public void UpdateTransform() { }
        public void EndTransform() { }

        private void OnEnable() { if (_handle != null) _handle.SetActive(true); _gripperHandles?.SetActive(true); }
        private void OnApplicationPause(bool paused) { _paused = paused; if (paused) Invalidate("App paused; release and grab again"); }
        private void OnApplicationFocus(bool focused) { _focused = focused; if (!focused) Invalidate("App unfocused; release and grab again"); }
        private void OnDisable()
        {
            Invalidate("Arm input disabled"); Release();
            if (_handle != null) _handle.SetActive(false);
            _gripperHandles?.SetActive(false);
        }
        private void OnDestroy()
        {
            if (_grabbable != null) _grabbable.WhenPointerEventRaised -= OnPointer;
            _gripperHandles?.Dispose();
            DestroyOwned(_handle);
            DestroyOwned(_material);
        }

        private static void DestroyOwned(UnityEngine.Object value)
        {
            if (value == null) return;
            if (Application.isPlaying) Destroy(value);
            else DestroyImmediate(value);
        }
    }
}
