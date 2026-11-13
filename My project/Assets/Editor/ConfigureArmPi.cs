using System;
using System.Linq;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using PuppyPi;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class ConfigureArmPi
{
    public const string ScenePath = "Assets/Scenes/ArmPiScene.unity";

    [MenuItem("ArmPi/Configure ArmPi cockpit scene")]
    public static void Run()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Configure the ArmPi scene outside Play mode.");
        if (!System.IO.File.Exists(ScenePath))
            throw new InvalidOperationException("Restore the repository's ArmPiScene asset before configuring the cockpit.");
        var scene = EditorSceneManager.OpenScene(ScenePath);
        var roots = scene.GetRootGameObjects();
        var components = roots.SelectMany(root => root.GetComponentsInChildren<MonoBehaviour>(true)).ToArray();
        var input = ConfigureStickGrip(roots);

        var controller = components.OfType<ArmPiRobotController>().FirstOrDefault();
        var host = controller != null ? controller.gameObject : new GameObject("ArmPi Pro Unity controller");
        controller = GetOrAdd<ArmPiRobotController>(host);
        controller.driveClient = GetOrAdd<ArmPiV3Client>(host);
        controller.driveClient.input = input;
        controller.driveClient.networkEnabled = false;
        controller.driveClient.robotAddress = "";
        controller.telemetry = GetOrAdd<ArmPiTelemetryClient>(host);
        controller.discovery = GetOrAdd<ArmPiDiscovery>(host);
        controller.cameraStream = GetOrAdd<PuppyPiCameraStream>(host);
        controller.cameraStream.enabled = true;
        controller.cameraScreen = GetOrAdd<PuppyPiFloatingScreen>(host);
        controller.cameraScreen.enabled = true;
        controller.cockpitPlacement = input.GetComponent<PuppyPiCockpitPlacement>();
        controller.dashboard = GetOrAdd<ArmPiDashboard>(host);
        controller.dashboard.controller = controller;
        controller.dashboard.initialScale = 0.65f;
        var logger = GetOrAdd<ArmPiExperimentLogger>(host);
        controller.experimentLogger = logger;
        logger.client = controller.driveClient;
        logger.telemetry = controller.telemetry;

        if (controller.robotModel == null)
        {
            var anchor = new GameObject("ArmPi arm anchor (Unity forward +Z, up +Y)");
            anchor.transform.position = new Vector3(0.42f, 0.85f, 0.65f);
            anchor.transform.rotation = Quaternion.identity;
            controller.robotModel = anchor.AddComponent<ArmPiRobotModel>();
        }
        if (controller.robotModel.articulatedModel == null)
        {
            controller.robotModel.articulatedModel = BuildArmPiModel.InstantiateModel(controller.robotModel.transform);
            controller.robotModel.articulatedModel.name = "ArmPi Pro reported model (official meshes)";
        }
        controller.robotModel.articulatedModel.SetTargetAppearance(false);
        controller.robotModel.articulatedModel.SynchronizeView();
        controller.robotModel.anchor = controller.robotModel.articulatedModel.BackendAnchor;
        controller.modelPlacement = GetOrAdd<ArmPiModelPlacement>(controller.robotModel.gameObject);
        controller.modelPlacement.controller = controller;
        controller.modelPlacement.robotModel = controller.robotModel;
        controller.modelPlacement.modelRoot = controller.robotModel.transform;
        EditorUtility.SetDirty(controller.modelPlacement);
        foreach (var root in roots)
            foreach (var summon in root.GetComponentsInChildren<SummonCockpit>(true))
            { summon.workspaceController = controller; EditorUtility.SetDirty(summon); }
        controller.armGrab = GetOrAdd<ArmPiEndEffectorGrabController>(host);
        controller.armGrab.client = controller.driveClient;
        controller.armGrab.telemetry = controller.telemetry;
        controller.armGrab.robotModel = controller.robotModel;
        controller.armGrab.targetPolicy = ArmPiCartesianTargetPolicy.RobotNearest;
        logger.armInput = controller.armGrab;
        controller.jointGrab = GetOrAdd<ArmPiJointGrabController>(host);
        controller.jointGrab.client = controller.driveClient;
        controller.jointGrab.telemetry = controller.telemetry;
        controller.jointGrab.robotModel = controller.robotModel;
        if (controller.jointGrab.targetModel == null)
        {
            controller.jointGrab.targetModel = BuildArmPiModel.InstantiateModel(controller.robotModel.transform);
            controller.jointGrab.targetModel.name = "ArmPi Pro JOINT TARGET preview";
        }
        controller.jointGrab.targetModel.SetTargetAppearance(true);
        controller.jointGrab.targetModel.gameObject.SetActive(false);
        controller.jointGrab.enabled = false;
        controller.manipulation = GetOrAdd<ArmPiManipulationModeController>(host);
        controller.manipulation.client = controller.driveClient;
        controller.manipulation.telemetry = controller.telemetry;
        controller.manipulation.cartesianInput = controller.armGrab;
        controller.manipulation.jointInput = controller.jointGrab;
        controller.manipulation.experimentLogger = logger;
        logger.jointInput = controller.jointGrab;
        foreach (MonoBehaviour component in host.GetComponents<MonoBehaviour>()) EditorUtility.SetDirty(component);
        EditorUtility.SetDirty(controller.robotModel);
        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene);
        var buildScenes = EditorBuildSettings.scenes.Where(entry => entry.path != ScenePath &&
            System.IO.File.Exists(entry.path)).ToList();
        buildScenes.Insert(0, new EditorBuildSettingsScene(ScenePath, true));
        EditorBuildSettings.scenes = buildScenes.ToArray();
        AssetDatabase.SaveAssets();
        Debug.Log("ARMPI_COCKPIT_CONFIGURED: " + ScenePath + "; StickGrip two-axis console; official articulated meshes; explicit connection and joint capability required.");
    }

    private static BallGripInput ConfigureStickGrip(GameObject[] roots)
    {
        GameObject stick = roots.SingleOrDefault(root => root.name.Trim() == "Console_StickGrip");
        if (stick == null) throw new InvalidOperationException("The cockpit scene has no Console_StickGrip assembly.");
        stick.name = "Console_StickGrip";
        stick.SetActive(false);
        Transform grip = stick.transform.Find("BoxLid");
        if (grip == null) throw new InvalidOperationException("StickGrip has no BoxLid control pivot.");
        Rigidbody body = grip.GetComponent<Rigidbody>();
        Grabbable grabbable = grip.GetComponent<Grabbable>();
        if (body == null || grabbable == null)
            throw new InvalidOperationException("StickGrip needs its existing handle Rigidbody and Grabbable.");
        // Preserve the authored +Z-up frame, meshes, placement and input tuning.
        var input = GetOrAdd<BallGripInput>(stick);
        input.grip = grip;
        input.baseFrame = stick.transform;
        input.grabbable = grabbable;
        input.enabled = true;
        // The reversed authored console faces the viewer; preserve viewer-relative drive directions.
        input.invertForward = true;
        input.invertTurn = true;

        UnityEngine.Object.DestroyImmediate(grip.GetComponent<OneGrabPhysicsJointTransformer>());
        UnityEngine.Object.DestroyImmediate(grip.GetComponent<HingeJoint>());
        var baseBody = GetOrAdd<Rigidbody>(stick);
        baseBody.useGravity = false;
        baseBody.isKinematic = true;
        var joint = GetOrAdd<ConfigurableJoint>(grip.gameObject);
        joint.connectedBody = baseBody;
        joint.anchor = Vector3.zero;
        joint.autoConfigureConnectedAnchor = false;
        joint.connectedAnchor = Vector3.zero;
        joint.axis = Vector3.right;
        joint.secondaryAxis = Vector3.up;
        joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = joint.angularYMotion = ConfigurableJointMotion.Limited;
        joint.angularZMotion = ConfigurableJointMotion.Locked;
        float limit = Mathf.Clamp(input.maxTiltDegrees, 5, 60);
        joint.lowAngularXLimit = new SoftJointLimit { limit = -limit };
        joint.highAngularXLimit = joint.angularYLimit = new SoftJointLimit { limit = limit };
        joint.rotationDriveMode = RotationDriveMode.XYAndZ;
        joint.targetRotation = Quaternion.identity;
        joint.enablePreprocessing = false;
        joint.enableCollision = false;
        joint.projectionMode = JointProjectionMode.PositionAndRotation;
        joint.projectionDistance = .005f;
        joint.projectionAngle = 1;
        body.useGravity = false;
        body.isKinematic = false;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.solverIterations = body.solverVelocityIterations = 12;
        var driver = GetOrAdd<BallGripJointDriver>(grip.gameObject);
        driver.input = input;
        driver.enabled = true;
        var drive = new JointDrive { positionSpring = driver.spring, positionDamper = driver.damper, maximumForce = driver.maximumForce };
        joint.angularXDrive = joint.angularYZDrive = drive;
        grabbable.InjectOptionalOneGrabTransformer(driver);
        grabbable.InjectOptionalTwoGrabTransformer(null);
        grabbable.InjectOptionalKinematicWhileSelected(false);
        grabbable.InjectOptionalThrowWhenUnselected(false);
        grabbable.MaxGrabPoints = 1;

        // Installation helpers target the fixed base and must not compete with the grip.
        foreach (var hand in stick.GetComponentsInChildren<HandGrabInteractable>(true))
            if (hand.Rigidbody == baseBody) hand.gameObject.SetActive(false);
        foreach (var controller in stick.GetComponentsInChildren<GrabInteractable>(true))
            if (controller.Rigidbody == baseBody) controller.gameObject.SetActive(false);
        var placement = GetOrAdd<PuppyPiCockpitPlacement>(stick);
        placement.input = input;
        placement.cockpitRoot = stick.transform;
        placement.enabled = true;
        placement.captionFacingYawDegrees = 180;
        placement.MoveTo(new Pose(stick.transform.position,
            Quaternion.Euler(0, 180, 0) * Quaternion.Euler(-90, 0, 0)));
        foreach (var root in roots)
            foreach (var summon in root.GetComponentsInChildren<SummonCockpit>(true))
            {
                summon.cockpitBase = stick.transform;
                summon.distanceForward = 0.30f;
                summon.distanceDown = 0.45f;
                summon.authoredTiltEulerDegrees = new Vector3(-90, 0, 0);
                summon.facingYawDegrees = 180;
                summon.placeWhenTrackingReady = true;
                EditorUtility.SetDirty(summon);
            }
        stick.SetActive(true);
        foreach (Component component in stick.GetComponentsInChildren<Component>(true))
            if (component != null) EditorUtility.SetDirty(component);
        return input;
    }

    private static T GetOrAdd<T>(GameObject host) where T : Component
    {
        var component = host.GetComponent<T>();
        return component != null ? component : host.AddComponent<T>();
    }
}
