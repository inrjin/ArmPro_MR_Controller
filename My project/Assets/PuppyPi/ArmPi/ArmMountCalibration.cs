using UnityEngine;

namespace PuppyPi
{
    [CreateAssetMenu(menuName = "ArmPi/Arm mount calibration", fileName = "ArmMountCalibration")]
    public sealed class ArmMountCalibration : ScriptableObject
    {
        [Header("CAD-derived manufacturer reference; not a measured hardware transform")]
        public Vector3 mountPositionMetres = new Vector3(.00007025f, .0929551f, .0667921f);
        public Vector3 mountEulerDegrees;
        public bool mountVerified;
        public bool chassisForwardVerified;
        public string mountSourceKind = "CAD-derived manufacturer assembly reference";
        public bool baseConfigurationReferenceVerified = true;
        public string baseConfigurationReference = "https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/_static/media/chapter_1/section_2_1/07.jpg";
        public double factorySpacerLengthMetres = .008;
        public string factorySpacerReference = "https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/_static/media/chapter_1/section_2_1/01.jpg";
        [TextArea] public string mountEvidence = "Factory complete FPV plate retained on M4x8 spacers. Canonical chassis deck top Y=.0849551m; FPV mainplate underside raw z=0m; horizontal mainplate centering yields X=.00007025,Z=.0667921m. Hole correspondence and physical transform unverified. See docs/armpi/mount_geometry_evidence.json.";
        public string chassisForwardDefinition = "Unity +Z = source STEP -Y; preview convention, not measured robot front";
        public bool showFpvBase = true;

        [Header("Software frame alignment from pinned URDF and backend FK")]
        public Vector3 urdfToBackendEulerDegrees = new Vector3(0, 90, 0);
        public double[] backendToUrdfSigns = { 1, 1, 1, 1, 1 };
        public double[] backendToUrdfOffsets = { 0, 0, 0, 0, 0 };
        public bool softwareFrameVerified;

        [Header("Gripper appearance: separate from backend servo calibration")]
        public int backendGripperOpenServo = 75;
        public int backendGripperClosedServo = 450;
        public bool visualGripperMappingEnabled;
        public bool visualGripperMappingConfirmed;
        public double visualOpenRadians = -1.4;
        public double visualClosedRadians;
        [TextArea] public string gripperEvidence = "No validated pulse-to-gap/URDF-jaw profile for the current backend. Candidate -1.4/0 endpoints are geometry tests only and remain disabled. Source geometry is preserved; no nominal opening specification is used to stretch or calibrate the meshes.";

        [Header("Pinned source identity")]
        public string armSourceCommit = "5ab5b48bd79ab9ef58ac5fb388dd551cce493eed";
        public string chassisSourceSha256 = "68b44f2bb2bd043cdd185635d7735bb6160eb348ce56df14e4507b0d24419229";

        public bool Provisional => !mountVerified || !chassisForwardVerified || !visualGripperMappingConfirmed;
        public string Notice => (mountVerified ? "Measured mount" : "PROVISIONAL CAD/reference mount; hole alignment unverified") +
            (chassisForwardVerified ? "" : "; provisional chassis front") +
            (baseConfigurationReferenceVerified ? "; factory complete FPV base retained" : "; base configuration unverified") +
            (!visualGripperMappingEnabled ? "; gripper pulse-gap unresolved" :
                visualGripperMappingConfirmed ? "; gripper appearance provisional (not physical calibration)" : "; candidate gripper preview");
    }
}
