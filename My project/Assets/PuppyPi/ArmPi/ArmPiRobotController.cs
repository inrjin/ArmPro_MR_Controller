using UnityEngine;

namespace PuppyPi
{
    // Unity adapter for the robot's current v3 API. No Puppy action/map/media requests.
    [DefaultExecutionOrder(50)]
    public sealed class ArmPiRobotController : MonoBehaviour
    {
        public ArmPiV3Client driveClient;
        public ArmPiTelemetryClient telemetry;
        public ArmPiDiscovery discovery;
        public PuppyPiCameraStream cameraStream;
        public PuppyPiFloatingScreen cameraScreen;
        public PuppyPiCockpitPlacement cockpitPlacement;
        public ArmPiDashboard dashboard;
        public ArmPiRobotModel robotModel;
        public ArmPiModelPlacement modelPlacement;
        public ArmPiEndEffectorGrabController armGrab;
        public ArmPiJointGrabController jointGrab;
        public ArmPiManipulationModeController manipulation;
        public ArmPiExperimentLogger experimentLogger;
        [Range(1, 65535)] public int rosbridgePort = 9090;
        public string trialTask = "manual-teleop";
        public string LastResult { get; private set; } = "Search or enter the robot IPv4 address to connect.";
        public bool WorkspaceRecenterPending { get; private set; }
        public bool ArmReturnBusy { get; private set; }
        public string ArmReturnStatus { get; private set; } = "Returns arm + gripper to robot start pose.";
        private string _armReturnRequestId, _armReturnResponseMessage;
        private int _armReturnEpoch, _armReturnIdleSamples;
        private bool _armReturnResponseReceived, _armReturnAccepted, _armReturnObservedMotion;
        private double _armReturnStatusBarrier, _armReturnLastStatusTime;
        private double _armReturnFirstIdleAt = double.NaN;
        public bool JointControlAvailable => telemetry != null && telemetry.JointControlAvailable;
        public string JointControlNotice => JointControlAvailable ? "Joint mode available: Q1-Q4; wrist rotation fixed." :
            "Joint mode unavailable: " + (telemetry != null ? telemetry.JointControlUnavailableReason : "Connect robot status first.");
        public string JointModeDisabledReason
        {
            get
            {
                if (ArmReturnBusy) return "Wait for the arm return to finish.";
                if (WorkspaceRecenterPending || PlacementGrabbed) return "Release move handles before switching mode.";
                if (experimentLogger != null && experimentLogger.Recording) return "End the trial before switching mode.";
                if (driveClient == null) return "Robot controller is unavailable.";
                if (driveClient.Session.Arm.Grabbed || (armGrab != null && armGrab.Grabbed) ||
                    (jointGrab != null && jointGrab.Grabbed)) return "Release arm controls before switching mode.";
                if (driveClient.ExternalMotionBlocked) return "Wait for robot control readiness.";
                return telemetry != null ? telemetry.JointControlUnavailableReason : "Connect robot status first.";
            }
        }
        public bool CanSelectJointMode => JointModeDisabledReason == null;
        public bool InputsReleased => driveClient != null && !driveClient.Session.Base.Grabbed &&
            !driveClient.Session.Arm.Grabbed && (driveClient.input == null || !driveClient.input.Grabbed) &&
            (armGrab == null || !armGrab.Grabbed) && (jointGrab == null || !jointGrab.Grabbed) &&
            (modelPlacement == null || !modelPlacement.IsGrabbed) && !WorkspaceRecenterPending && !ArmReturnBusy;
        public bool CanSetGripper => (modelPlacement == null || !modelPlacement.IsGrabbed) && driveClient != null && (driveClient.Session.ArmMode == ArmPiArmMode.Joint
            ? jointGrab != null && jointGrab.CanSetGripper : armGrab != null && armGrab.CanSetGripper);
        public bool GripperGrabbed => (armGrab != null && armGrab.GripperGrabbed) ||
            (jointGrab != null && jointGrab.GripperGrabbed);
        private int _trialNumber;
        public bool CanClearStop => InputsReleased && driveClient.networkEnabled &&
            !driveClient.Session.EmergencyStopPending;
        private bool PlacementGrabbed => (cockpitPlacement != null && cockpitPlacement.IsGrabbed) ||
            (cameraScreen != null && cameraScreen.IsGrabbed) || (dashboard != null && dashboard.IsGrabbed) ||
            (modelPlacement != null && modelPlacement.IsGrabbed);
        public bool CanHome => InputsReleased && !PlacementGrabbed && !driveClient.ExternalMotionBlocked &&
            telemetry != null && telemetry.StatusFresh && !telemetry.HasPendingService &&
            ArmPiTelemetryParser.CanHome(telemetry.Status, true) && !driveClient.Session.Emergency;

        private void OnEnable()
        {
            BindModelPlacement();
            if (telemetry != null) telemetry.ServiceCompleted += OnServiceCompleted;
            if (driveClient != null) driveClient.Transport.PacketSent += OnPacketSent;
        }

        private void BindModelPlacement()
        {
            if (modelPlacement == null && robotModel != null) modelPlacement = robotModel.GetComponent<ArmPiModelPlacement>();
            if (modelPlacement == null) return;
            modelPlacement.controller = this;
            if (robotModel != null)
            {
                modelPlacement.robotModel = robotModel;
                modelPlacement.modelRoot = robotModel.transform;
            }
        }

        public void InvalidateMotionForModelPlacement(string reason)
        {
            driveClient?.SetExternalMotionBlocked(true);
            driveClient?.input?.Invalidate();
            armGrab?.Invalidate(reason);
            jointGrab?.Invalidate(reason);
            driveClient?.Transport.RequestNeutralAll(Time.realtimeSinceStartupAsDouble);
        }

        public void RefreshMotionInterlock()
        {
            if (driveClient == null) return;
            bool robotBlocked = telemetry != null && telemetry.StatusFresh &&
                (telemetry.Status.EmergencyStop || telemetry.Status.Fault || !telemetry.Status.UdpAllowed);
            driveClient.SetExternalMotionBlocked(PlacementGrabbed || robotBlocked || WorkspaceRecenterPending || ArmReturnBusy);
        }

        public void SetWorkspaceRecenterPending(bool pending)
        {
            WorkspaceRecenterPending = pending;
            RefreshMotionInterlock();
        }

        public void RecenterWorkspace(Transform head)
        {
            if (!ArmPiModelPlacement.TryGetHeadFrame(head, out _, out _, out _)) return;
            BindModelPlacement();
            InvalidateMotionForModelPlacement("Workspace recentered; release inputs and use a fresh neutral-confirmed grab");
            modelPlacement?.RecenterNearHead(head);
            dashboard?.Recenter(head);
            if (cameraScreen != null && cameraScreen.IsVisible) cameraScreen.ShowAndRecenter(head);
            WorkspaceRecenterPending = false;
            RefreshMotionInterlock();
            LastResult = "Workspace recentered; wait for neutral ACK and grab controls again.";
        }

        private void OnPacketSent(ArmPiV3Packet packet)
        {
            if (packet.Channel == ArmPiChannel.Base && robotModel != null && robotModel.articulatedModel != null)
                robotModel.articulatedModel.SetCommandedWheelMotion(packet.Forward * .10, packet.Strafe * .10, packet.Turn * .60);
        }

        public bool ConnectTo(string ipv4, int port)
        {
            if (driveClient == null) { LastResult = "ArmPi drive client is missing."; return false; }
            if (!driveClient.ConnectTo(ipv4, port, out string error)) { LastResult = error; return false; }
            cameraStream?.Disconnect();
            telemetry?.Disconnect();
            if (telemetry != null && !telemetry.ConnectTo(ipv4, rosbridgePort, out string statusError)) LastResult = statusError;
            else LastResult = "Waiting for both channel neutral ACKs. Release and grab again to control.";
            cameraStream?.Connect(ipv4);
            return true;
        }

        public void Disconnect()
        {
            driveClient?.DisconnectSession();
            telemetry?.Disconnect();
            cameraStream?.Disconnect();
            LastResult = "Disconnected.";
        }

        public void Search()
        {
            discovery?.BeginScan();
            LastResult = "Searching for ArmPi robots. Search does not start motion.";
        }

        public void Stop()
        {
            driveClient?.EmergencyStop();
            if (ArmReturnBusy) FinishArmReturn("Return interrupted by STOP; robot pose unconfirmed.");
            if (telemetry != null && telemetry.IsConnected) telemetry.StopRobot();
            LastResult = "Emergency stop requested; an ACK is not measured physical stop.";
        }

        public void ClearUdpStop()
        {
            if (!CanClearStop) { LastResult = "Release both inputs and confirm stop before clearing."; return; }
            LastResult = driveClient.ClearEmergency()
                ? "UDP clear requested. Wait for neutral ACKs, then grab again."
                : "UDP clear was not sent; wait for the connection and stop confirmation.";
        }

        public void ResetRobotStop()
        {
            if (!CanClearStop || telemetry == null || !telemetry.StatusFresh)
            { LastResult = "Release inputs and wait for fresh robot status before resetting."; return; }
            driveClient.Transport.RequestNeutralAll(Time.realtimeSinceStartupAsDouble);
            string id = telemetry.ResetRobotStop();
            LastResult = id != null ? "Robot reset requested. Faults remain; clear UDP stop separately if needed."
                : string.IsNullOrWhiteSpace(telemetry.LastError) ? "Robot reset was not sent." : telemetry.LastError;
        }

        public void HomeArm()
        {
            if (!CanHome)
            {
                if (!ArmReturnBusy) ArmReturnStatus = telemetry != null && telemetry.HasPendingService
                    ? "Wait for the pending robot service response."
                    : "Release controls; connect and wait for fresh idle robot status.";
                LastResult = ArmReturnStatus;
                return;
            }
            driveClient.Transport.RequestNeutralAll(Time.realtimeSinceStartupAsDouble);
            string id = telemetry.HomeArm();
            if (id == null)
            {
                ArmReturnStatus = string.IsNullOrWhiteSpace(telemetry.LastError) ? "Start-pose request was not sent." : telemetry.LastError;
                LastResult = ArmReturnStatus;
                return;
            }
            _armReturnRequestId = id;
            _armReturnEpoch = telemetry.ConnectionEpoch;
            _armReturnResponseReceived = _armReturnAccepted = _armReturnObservedMotion = false;
            _armReturnResponseMessage = "";
            _armReturnStatusBarrier = _armReturnLastStatusTime = telemetry.LastStatusTime;
            _armReturnFirstIdleAt = double.NaN;
            _armReturnIdleSamples = 0;
            ArmReturnBusy = true;
            InvalidateMotionForModelPlacement("Returning to start pose; release controls and grab again afterward");
            LastResult = ArmReturnStatus = "Sending start-pose request...";
        }

        private void UpdateArmReturn()
        {
            if (!ArmReturnBusy) return;
            if (telemetry == null || !telemetry.IsConnected || telemetry.ConnectionEpoch != _armReturnEpoch || !telemetry.StatusFresh)
            { FinishArmReturn("Return state unavailable; execution unconfirmed. Request not retried."); return; }
            var status = telemetry.Status;
            if (status.Fault || status.EmergencyStop || (driveClient != null && driveClient.Session.Emergency))
            { FinishArmReturn("Return interrupted by robot stop/fault; check robot status."); return; }
            if (status.ArmMoving || status.ArmMode == "homing")
            {
                _armReturnObservedMotion = true;
                _armReturnFirstIdleAt = double.NaN;
                _armReturnIdleSamples = 0;
                ArmReturnStatus = _armReturnResponseReceived && !_armReturnAccepted
                    ? "Home response unconfirmed; robot arm is moving."
                    : "Returning to robot start pose...";
                return;
            }
            if (!_armReturnResponseReceived || telemetry.LastStatusTime <= _armReturnStatusBarrier ||
                telemetry.LastStatusTime <= _armReturnLastStatusTime) return;
            _armReturnLastStatusTime = telemetry.LastStatusTime;
            if (status.ArmState == "active")
            { FinishArmReturn("Robot arm is controlled elsewhere; return execution unconfirmed."); return; }
            // Status has no server sequence/time. Require observed motion -> new idle,
            // or several post-response idle receipts over a one-second observation window
            // for zero/short home durations. Neither establishes measured arrival.
            if (double.IsNaN(_armReturnFirstIdleAt)) _armReturnFirstIdleAt = Time.realtimeSinceStartupAsDouble;
            _armReturnIdleSamples++;
            if (!_armReturnObservedMotion && (_armReturnIdleSamples < 2 ||
                Time.realtimeSinceStartupAsDouble - _armReturnFirstIdleAt < 1)) return;
            FinishArmReturn(_armReturnAccepted ? "Robot reports idle after start-pose request."
                : "Return request unconfirmed/rejected: " + _armReturnResponseMessage + ". Robot reports idle; request not retried.");
        }

        private void FinishArmReturn(string message)
        {
            string requestId = _armReturnRequestId;
            ArmReturnBusy = false;
            _armReturnRequestId = null;
            if (telemetry != null) telemetry.CancelServiceRequest(requestId, "Return wait cancelled; execution is unconfirmed.");
            LastResult = ArmReturnStatus = message;
            InvalidateMotionForModelPlacement("Return ended; release controls, wait for neutral ACK and grab again");
            RefreshMotionInterlock();
        }

        public void ShowCamera() => cameraScreen?.ShowAndRecenter();
        public void SetGripper(double fraction)
        {
            if (driveClient == null) return;
            if (modelPlacement != null && modelPlacement.IsGrabbed)
            { LastResult = "Release the robot display handle before using arm controls."; return; }
            if (driveClient.Session.ArmMode == ArmPiArmMode.Joint) jointGrab?.SetGripper(fraction);
            else armGrab?.SetGripper(fraction);
        }

        public void SelectArmMode(ArmPiArmMode mode)
        {
            if (ArmReturnBusy) { LastResult = ArmReturnStatus; return; }
            if (mode == ArmPiArmMode.Joint && !CanSelectJointMode)
            { LastResult = JointModeDisabledReason; return; }
            if (modelPlacement != null && modelPlacement.IsGrabbed)
            { LastResult = "Release the robot display handle before switching mode."; return; }
            if (experimentLogger != null && experimentLogger.Recording)
            { LastResult = "End the current trial before changing condition."; return; }
            manipulation?.SelectMode(mode);
            LastResult = manipulation != null ? manipulation.Status : "Manipulation mode controller is missing.";
        }

        public void BeginTrial()
        {
            if (experimentLogger == null || driveClient == null || !InputsReleased || !driveClient.Session.Arm.NeutralConfirmed)
            { LastResult = "Release inputs and wait for arm neutral ACK before starting a trial."; return; }
            if (experimentLogger.Recording) { LastResult = "A trial is already recording."; return; }
            string trial = (++_trialNumber).ToString(System.Globalization.CultureInfo.InvariantCulture);
            LastResult = experimentLogger.BeginTrial(driveClient.Session.ArmMode.ToString(), trial, trialTask)
                ? "Recording trial " + trial + ": " + driveClient.Session.ArmMode
                : experimentLogger.LastError;
        }

        public void EndTrial()
        {
            experimentLogger?.EndTrial();
            LastResult = "Trial ended. Outcomes are experimenter annotations, not automatic physical success.";
        }

        public void MarkTrialOutcome(bool success)
        {
            if (experimentLogger == null || !experimentLogger.Recording) return;
            experimentLogger.MarkOutcome(success ? "success" : "failure");
            LastResult = success ? "Experimenter marked success." : "Experimenter marked failure.";
        }

        private void Update()
        {
            if (driveClient == null) return;
            // Retain the existing console/screen placement interlock. Telemetry disconnection
            // is shown separately; no new research policy is silently imposed on base motion.
            BindModelPlacement();
            UpdateArmReturn();
            RefreshMotionInterlock();
            if (OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.RTouch)) Stop();
            if (OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.LTouch)) ClearUdpStop();
            if (cameraScreen != null && cameraStream != null)
                cameraScreen.SetFrame(cameraStream.Texture, cameraStream.IsStreaming, cameraStream.FrameAgeSeconds, cameraStream.Status);
            if (robotModel != null)
            {
                if (jointGrab != null && jointGrab.targetModel != null)
                {
                    jointGrab.targetModel.visualScale = robotModel.visualScale;
                    jointGrab.targetModel.SynchronizeView();
                }
                if (!driveClient.networkEnabled && robotModel.articulatedModel != null)
                    robotModel.articulatedModel.SetCommandedWheelMotion(0, 0, 0);
                if (telemetry != null && telemetry.IsFresh)
                    robotModel.ApplyReportedJoints(telemetry.JointStates, telemetry.PositionSource,
                        telemetry.JointStatesAgeSeconds);
                else robotModel.SetUnavailable();
            }
        }

        private void OnServiceCompleted(ArmPiServiceResult result)
        {
            if (result == null) return;
            if (ArmReturnBusy && result.Id == _armReturnRequestId && result.Service == ArmPiTelemetryClient.HomeService)
            {
                _armReturnResponseReceived = true;
                _armReturnAccepted = result.Success && result.Acknowledged && !result.TimedOut;
                _armReturnResponseMessage = result.Message;
                _armReturnStatusBarrier = telemetry != null ? telemetry.LastStatusTime : double.PositiveInfinity;
                if (telemetry != null && telemetry.StatusFresh &&
                    (telemetry.Status.ArmMoving || telemetry.Status.ArmMode == "homing")) _armReturnObservedMotion = true;
                LastResult = ArmReturnStatus = _armReturnAccepted
                    ? "Start-pose request accepted; waiting for robot state..."
                    : "Return response unconfirmed/rejected; waiting for robot state...";
            }
            else LastResult = result.Message;
        }
        private void OnDisable()
        {
            if (ArmReturnBusy)
            {
                string requestId = _armReturnRequestId;
                ArmReturnBusy = false;
                _armReturnRequestId = null;
                if (telemetry != null) telemetry.CancelServiceRequest(requestId, "Controller disabled; return execution is unconfirmed.");
                ArmReturnStatus = "Return interrupted; execution unconfirmed.";
            }
            if (telemetry != null) telemetry.ServiceCompleted -= OnServiceCompleted;
            if (driveClient != null) driveClient.Transport.PacketSent -= OnPacketSent;
            driveClient?.SetExternalMotionBlocked(true);
        }
    }
}
