using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

namespace PuppyPi.Tests
{
    public sealed class ArmPiStickGripSceneTests
    {
        private const string ScenePath = "Assets/Scenes/ArmPiScene.unity";
        private const string StickMeshPath = "Assets/다학제간 조이스틱 3번 모델링 파츠 별 레이어.fbx";
        private SceneSetup[] _previousSetup;
        private EditorBuildSettingsScene[] _previousBuildScenes;
        private Scene _scene;

        [SetUp]
        public void Setup()
        {
            _previousSetup = EditorSceneManager.GetSceneManagerSetup();
            _previousBuildScenes = EditorBuildSettings.scenes
                .Select(value => new EditorBuildSettingsScene(value.path, value.enabled)).ToArray();
            _scene = EditorSceneManager.OpenScene(ScenePath);
        }

        [TearDown]
        public void Cleanup()
        {
            try
            {
                if (_previousSetup != null && _previousSetup.Any(value => value.isLoaded && value.isActive))
                    EditorSceneManager.RestoreSceneManagerSetup(_previousSetup);
                else
                    EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            }
            finally { EditorBuildSettings.scenes = _previousBuildScenes; }
        }

        [Test]
        public void ArmPiSelectsStickInputAndRoutesPlacementAndSummonToThatConsole()
        {
            GameObject stick = Root(_scene, "Console_StickGrip");
            Assert.That(stick.activeSelf, Is.True);
            ArmPiRobotController controller = Controller(_scene);
            BallGripInput input = controller.driveClient.input;
            Assert.That(input, Is.SameAs(stick.GetComponent<BallGripInput>()));
            Assert.That(input.isActiveAndEnabled, Is.True);
            Assert.That(input.baseFrame, Is.SameAs(stick.transform));
            Assert.That(input.grip, Is.SameAs(stick.transform.Find("BoxLid")));
            Assert.That(input.grabbable, Is.SameAs(input.grip.GetComponent<Grabbable>()));
            Assert.That(Components<BallGripInput>(_scene).Count(value => value.isActiveAndEnabled), Is.EqualTo(1));
            Assert.That(controller.cockpitPlacement, Is.SameAs(stick.GetComponent<PuppyPiCockpitPlacement>()));
            Assert.That(controller.cockpitPlacement.cockpitRoot, Is.SameAs(stick.transform));
            Assert.That(controller.cockpitPlacement.input, Is.SameAs(input));
            MonoBehaviour[] summons = NamedComponents(_scene, "SummonCockpit");
            Assert.That(summons, Is.Not.Empty);
            foreach (MonoBehaviour summon in summons)
            {
                var settings = new SerializedObject(summon);
                Assert.That(settings.FindProperty("cockpitBase").objectReferenceValue, Is.SameAs(stick.transform));
                Assert.That(settings.FindProperty("workspaceController").objectReferenceValue, Is.SameAs(controller));
                Assert.That(settings.FindProperty("facingYawDegrees").floatValue, Is.EqualTo(180));
                Assert.That(settings.FindProperty("placeWhenTrackingReady").boolValue, Is.True);
            }
            Assert.That(input.invertForward && input.invertTurn, Is.True);
            Assert.That(controller.modelPlacement, Is.Not.Null);
            Assert.That(controller.modelPlacement.modelRoot, Is.SameAs(controller.robotModel.transform));
            Assert.That(controller.modelPlacement.controller, Is.SameAs(controller));
            Assert.That(controller.driveClient.networkEnabled, Is.False);
            Assert.That(controller.armGrab.targetPolicy, Is.EqualTo(ArmPiCartesianTargetPolicy.RobotNearest));
        }

        [Test]
        public void BuildSettingsLaunchArmPiAndContainOnlyResolvableScenes()
        {
            EditorBuildSettingsScene[] scenes = EditorBuildSettings.scenes;
            Assert.That(scenes.Where(value => value.enabled).First().path, Is.EqualTo(ScenePath));
            Assert.That(scenes.Count(value => value.path == ScenePath), Is.EqualTo(1));
            foreach (EditorBuildSettingsScene scene in scenes)
                Assert.That(AssetDatabase.LoadAssetAtPath<SceneAsset>(scene.path), Is.Not.Null, scene.path);
        }

        [Test]
        public void StickHandleUsesOneSpringCentredTwoAxisJointOnItsAuthoredPivot()
        {
            BallGripInput input = Controller(_scene).driveClient.input;
            ConfigurableJoint joint = input.grip.GetComponent<ConfigurableJoint>();
            Assert.That(input.grip.GetComponents<ConfigurableJoint>().Length, Is.EqualTo(1));
            Assert.That(input.grip.GetComponent<HingeJoint>(), Is.Null);
            Assert.That(input.grip.GetComponent<FixedJoint>(), Is.Null);
            Assert.That(input.grip.GetComponent<OneGrabPhysicsJointTransformer>(), Is.Null);
            Assert.That(joint.connectedBody, Is.SameAs(input.baseFrame.GetComponent<Rigidbody>()));
            Assert.That(joint.connectedBody.isKinematic, Is.True);
            Assert.That(input.grip.GetComponent<Rigidbody>().isKinematic, Is.False);
            Assert.That(input.grip.GetComponent<Rigidbody>().useGravity, Is.False);
            Assert.That(joint.anchor, Is.EqualTo(Vector3.zero));
            Assert.That(joint.connectedAnchor, Is.EqualTo(Vector3.zero));
            Assert.That(joint.axis, Is.EqualTo(Vector3.right));
            Assert.That(joint.secondaryAxis, Is.EqualTo(Vector3.up));
            Assert.That(joint.xMotion, Is.EqualTo(ConfigurableJointMotion.Locked));
            Assert.That(joint.yMotion, Is.EqualTo(ConfigurableJointMotion.Locked));
            Assert.That(joint.zMotion, Is.EqualTo(ConfigurableJointMotion.Locked));
            Assert.That(joint.angularXMotion, Is.EqualTo(ConfigurableJointMotion.Limited));
            Assert.That(joint.angularYMotion, Is.EqualTo(ConfigurableJointMotion.Limited));
            Assert.That(joint.angularZMotion, Is.EqualTo(ConfigurableJointMotion.Locked));
            Assert.That(joint.lowAngularXLimit.limit, Is.EqualTo(-input.maxTiltDegrees));
            Assert.That(joint.highAngularXLimit.limit, Is.EqualTo(input.maxTiltDegrees));
            Assert.That(joint.angularYLimit.limit, Is.EqualTo(input.maxTiltDegrees));
            Assert.That(joint.angularXDrive.positionSpring, Is.GreaterThan(0));
            Assert.That(joint.angularYZDrive.positionSpring, Is.GreaterThan(0));
            BallGripJointDriver driver = input.grip.GetComponent<BallGripJointDriver>();
            Assert.That(driver, Is.Not.Null);
            Assert.That(driver.input, Is.SameAs(input));
            Assert.That(new SerializedObject(input.grabbable).FindProperty("_oneGrabTransformer").objectReferenceValue, Is.SameAs(driver));
            Assert.That(new SerializedObject(input.grabbable).FindProperty("_twoGrabTransformer").objectReferenceValue, Is.Null);
            Assert.That(new SerializedObject(input.grabbable).FindProperty("_kinematicWhileSelected").boolValue, Is.False);
            Assert.That(new SerializedObject(input.grabbable).FindProperty("_throwWhenUnselected").boolValue, Is.False);
        }

        [Test]
        public void BothMetaGrabPathsSelectTheDrivenStickAndExcludeFixedBaseInstallationHelpers()
        {
            BallGripInput input = Controller(_scene).driveClient.input;
            Rigidbody movingBody = input.grip.GetComponent<Rigidbody>();
            Rigidbody fixedBody = input.baseFrame.GetComponent<Rigidbody>();
            HandGrabInteractable[] hands = input.grip.GetComponentsInChildren<HandGrabInteractable>(true);
            GrabInteractable[] controllers = input.grip.GetComponentsInChildren<GrabInteractable>(true);
            Assert.That(hands.Any(value => value.isActiveAndEnabled), Is.True);
            Assert.That(controllers.Any(value => value.isActiveAndEnabled), Is.True);
            foreach (Component interactable in hands.Cast<Component>().Concat(controllers))
            {
                var serialized = new SerializedObject(interactable);
                Object body = serialized.FindProperty("_rigidbody").objectReferenceValue;
                if (body == fixedBody)
                {
                    Assert.That(interactable.gameObject.activeInHierarchy, Is.False,
                        "Installation helpers must not grab the fixed console through the stick colliders");
                    continue;
                }
                Assert.That(body, Is.SameAs(movingBody));
                Assert.That(serialized.FindProperty("_pointableElement").objectReferenceValue, Is.SameAs(input.grabbable));
            }
        }

        [Test]
        public void StickSelectionPreservesAuthoredScaleTiltAndAllOriginalConsoleMeshGroups()
        {
            GameObject stick = Root(_scene, "Console_StickGrip");
            Assert.That(stick.transform.localScale, Is.EqualTo(Vector3.one * 2));
            Assert.That(Quaternion.Angle(stick.transform.rotation,
                Quaternion.Euler(0, 180, 0) * Quaternion.Euler(-90, 0, 0)), Is.LessThan(.001f));
            var groups = new Dictionary<string, int> {
                { "Console_StickGrip_Base", 8 },
                { "BoxLid/Console_StickGrip_Body", 2 },
                { "BoxLid/Console_StickGrip_Head", 5 }
            };
            foreach (var group in groups)
            {
                Transform transform = stick.transform.Find(group.Key);
                Assert.That(transform, Is.Not.Null, group.Key);
                MeshFilter[] meshes = transform.GetComponentsInChildren<MeshFilter>(true);
                Assert.That(meshes.Length, Is.EqualTo(group.Value), group.Key);
                foreach (MeshFilter mesh in meshes)
                {
                    Assert.That(mesh.sharedMesh, Is.Not.Null);
                    Assert.That(AssetDatabase.GetAssetPath(mesh.sharedMesh), Is.EqualTo(StickMeshPath));
                }
            }
            Assert.That(AssetDatabase.AssetPathToGUID(StickMeshPath), Is.EqualTo("877f8acf08bb0e348ad5aecad8bc3add"));
        }

        [TestCase(26f, 0f, true, 1f)]
        [TestCase(-26f, 0f, true, -1f)]
        [TestCase(0f, 26f, false, 1f)]
        [TestCase(0f, -26f, false, -1f)]
        public void AuthoredStickFrameProducesIndependentForwardAndTurn(float x, float y, bool forward, float sign)
        {
            GameObject clone = Object.Instantiate(Controller(_scene).driveClient.input.gameObject);
            try
            {
                BallGripInput input = clone.GetComponent<BallGripInput>();
                input.editorPreview = true;
                input.previewGrabbed = true;
                input.previewTracking = true;
                typeof(BallGripInput).GetMethod("Awake", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(input, null);
                // Positive input means authored forward (-Y) or left (-X), with +Z upright.
                Quaternion delta = Quaternion.AngleAxis(x, Vector3.right) * Quaternion.AngleAxis(-y, Vector3.up);
                input.grip.rotation = input.baseFrame.rotation * input.Neutral * delta;
                typeof(BallGripInput).GetMethod("Update", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(input, null);
                Assert.That(input.ControlActive, Is.True);
                float active = forward ? input.Axes.x : input.Axes.y;
                float other = forward ? input.Axes.y : input.Axes.x;
                bool inverted = forward ? input.invertForward : input.invertTurn;
                Assert.That(active * sign * (inverted ? -1 : 1), Is.GreaterThan(.05f));
                Assert.That(other, Is.EqualTo(0).Within(.0001f));
            }
            finally { Object.DestroyImmediate(clone); }
        }

        [Test]
        public void SceneHasNoMissingScriptsOrObsoleteControlComponents()
        {
            var obsolete = new HashSet<string> { "PuppyPiV2Client", "PuppyPiRobotController", "PuppyPiConnection",
                "PuppyPiConnectionPanel", "PuppyPiVrPanel", "RobotRosBridge", "PuppyPiMediaClient",
                "BallGripHud", "UDP_Joystick_Sender", "JoystickDebugHUD", "PuppyPiController" };
            foreach (GameObject root in _scene.GetRootGameObjects())
            {
                Assert.That(root.name.Trim(), Is.Not.EqualTo("Console_BallGrip"));
                foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
                    Assert.That(GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(child.gameObject), Is.Zero, child.name);
            }
            foreach (MonoBehaviour component in Components<MonoBehaviour>(_scene))
                Assert.That(obsolete.Contains(component.GetType().Name), Is.False, component.GetType().Name);
        }

        [Test]
        public void ReconfigureKeepsSelectedObjectIdentitiesAndDoesNotDuplicateInputOrModelInstances()
        {
            Dictionary<string, string> before = Identities(_scene);
            string sceneGuid = AssetDatabase.AssetPathToGUID(ScenePath);
            EditorBuildSettingsScene[] otherBuildEntries = EditorBuildSettings.scenes
                .Where(value => value.path != ScenePath && System.IO.File.Exists(value.path)).ToArray();
            Type configurator = Type.GetType("ConfigureArmPi, Assembly-CSharp-Editor", true);
            for (int i = 0; i < 2; i++) configurator.GetMethod("Run", BindingFlags.Public | BindingFlags.Static).Invoke(null, null);
            _scene = SceneManager.GetSceneByPath(ScenePath);
            CollectionAssert.AreEquivalent(before, Identities(_scene));
            Assert.That(AssetDatabase.AssetPathToGUID(ScenePath), Is.EqualTo(sceneGuid));
            Assert.That(Components<ArmPiRobotController>(_scene).Length, Is.EqualTo(1));
            Assert.That(Root(_scene, "Console_StickGrip").GetComponents<BallGripInput>().Length, Is.EqualTo(1));
            Assert.That(Components<ArmPiArticulatedModel>(_scene).Length, Is.EqualTo(2));
            foreach (EditorBuildSettingsScene entry in otherBuildEntries)
            {
                EditorBuildSettingsScene after = EditorBuildSettings.scenes.Single(value => value.path == entry.path);
                Assert.That(after.enabled, Is.EqualTo(entry.enabled));
            }
            BuildSettingsLaunchArmPiAndContainOnlyResolvableScenes();
        }

        private static Dictionary<string, string> Identities(Scene scene)
        {
            ArmPiRobotController controller = Controller(scene);
            BallGripInput input = controller.driveClient.input;
            return new Dictionary<string, string> {
                { "console", Id(input.gameObject) }, { "input", Id(input) }, { "handle", Id(input.grip) },
                { "driver", Id(input.grip.GetComponent<BallGripJointDriver>()) },
                { "joint", Id(input.grip.GetComponent<ConfigurableJoint>()) },
                { "placement", Id(controller.cockpitPlacement) }, { "controller", Id(controller) },
                { "reported", Id(controller.robotModel.articulatedModel) }, { "target", Id(controller.jointGrab.targetModel) }
            };
        }

        private static string Id(Object value) => GlobalObjectId.GetGlobalObjectIdSlow(value).ToString();
        private static GameObject Root(Scene scene, string name) => scene.GetRootGameObjects().Single(value => value.name.Trim() == name);
        private static ArmPiRobotController Controller(Scene scene) => Components<ArmPiRobotController>(scene).Single();
        private static MonoBehaviour[] NamedComponents(Scene scene, string name) => Components<MonoBehaviour>(scene)
            .Where(value => value != null && value.GetType().Name == name).ToArray();
        private static T[] Components<T>(Scene scene) where T : Component => scene.GetRootGameObjects()
            .SelectMany(value => value.GetComponentsInChildren<T>(true)).ToArray();
    }
}
