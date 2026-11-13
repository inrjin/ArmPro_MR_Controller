using UnityEngine;

namespace PuppyPi
{
    [DefaultExecutionOrder(-150)]
    public sealed class ArmPiManipulationModeController : MonoBehaviour
    {
        public ArmPiV3Client client;
        public ArmPiTelemetryClient telemetry;
        public ArmPiEndEffectorGrabController cartesianInput;
        public ArmPiJointGrabController jointInput;
        public ArmPiExperimentLogger experimentLogger;
        public ArmPiArmMode Mode => client != null ? client.Session.ArmMode : ArmPiArmMode.Cartesian;
        public bool JointAvailable => telemetry != null && telemetry.JointControlAvailable;
        public string Status { get; private set; } = "Cartesian mode";
        private bool _hadCapability;

        public bool SelectMode(ArmPiArmMode mode)
        {
            if (client == null) return false;
            if (mode == Mode) return true;
            if (client.ExternalMotionBlocked)
            { Status = "Release placement handles before switching mode"; return false; }
            if (experimentLogger != null && experimentLogger.Recording)
            { Status = "End the active trial before changing manipulation condition"; return false; }
            if (client.Session.Arm.Grabbed || (cartesianInput != null && cartesianInput.Grabbed) ||
                (jointInput != null && jointInput.Grabbed))
            { Status = "Release the arm handle before switching mode"; return false; }
            if (mode == ArmPiArmMode.Joint && !JointAvailable)
            { Status = "Joint mode unavailable: fresh matching bridge and control capabilities required"; return false; }
            if (cartesianInput != null) cartesianInput.enabled = false;
            if (jointInput != null) jointInput.enabled = false;
            client.Transport.SelectArmMode(mode, Time.realtimeSinceStartupAsDouble);
            SynchronizeInputs();
            Status = mode + ": wait for destination-mode neutral ACK, then grab again";
            return true;
        }

        private void Update()
        {
            bool capability = JointAvailable;
            if (Mode == ArmPiArmMode.Joint && !capability && _hadCapability)
            {
                jointInput?.Invalidate("Joint capability expired; release and verify the server");
                Status = "Joint capability unavailable; no active joint commands";
            }
            _hadCapability = capability;
            SynchronizeInputs();
        }

        private void SynchronizeInputs()
        {
            if (cartesianInput != null) cartesianInput.enabled = Mode == ArmPiArmMode.Cartesian;
            if (jointInput != null) jointInput.enabled = Mode == ArmPiArmMode.Joint;
        }

        private void OnDisable()
        {
            if (cartesianInput != null) cartesianInput.enabled = false;
            if (jointInput != null) jointInput.enabled = false;
        }
    }
}
