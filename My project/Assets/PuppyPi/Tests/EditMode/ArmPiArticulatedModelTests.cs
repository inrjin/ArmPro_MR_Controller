using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;

namespace PuppyPi.Tests
{
    public sealed class ArmPiArticulatedModelTests
    {
        private const string PrefabPath = "Assets/PuppyPi/ArmPi/Prefabs/ArmPiPro.prefab";
        private GameObject _instance;
        private ArmPiArticulatedModel _model;
        private ArmMountCalibration _calibration;
        private static Type Builder => Type.GetType("BuildArmPiModel, Assembly-CSharp-Editor", true);
        [Serializable] public sealed class FkReferences { public string source_commit, source_cpp_sha256; public FkSample[] samples; }
        [Serializable] public sealed class FkSample { public double[] q, position; public double pitch; }

        [SetUp]
        public void Setup()
        {
            Builder.GetMethod("EnsurePrefab", BindingFlags.Public | BindingFlags.Static).Invoke(null, null);
            GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
            Assert.That(prefab, Is.Not.Null);
            _instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
            _model = _instance.GetComponent<ArmPiArticulatedModel>();
            _calibration = UnityEngine.Object.Instantiate(_model.calibration);
            _model.calibration = _calibration;
            _model.SynchronizeView();
        }

        [TearDown]
        public void Cleanup()
        {
            if (_instance != null) UnityEngine.Object.DestroyImmediate(_instance);
            if (_calibration != null) UnityEngine.Object.DestroyImmediate(_calibration);
        }

        [Test]
        public void OfficialHierarchyPreservesAllLinksFixedFramesMimicBranchesAndTcp()
        {
            string[] names = _instance.GetComponentsInChildren<Transform>(true).Select(item => item.name).ToArray();
            Assert.That(names.Count(name => name.StartsWith("Link_", StringComparison.Ordinal)), Is.EqualTo(16));
            Assert.That(_model.JointBindings.Length, Is.EqualTo(15));
            Assert.That(_model.urdfFrame.GetComponentsInChildren<MeshFilter>(true).Length, Is.EqualTo(14));
            Assert.That(_model.GetJoint("camera_joint").parentLink, Is.EqualTo("link4"));
            Assert.That(_model.GetJoint("camera_joint").jointType, Is.EqualTo("fixed"));
            Assert.That(_model.Tcp.name, Is.EqualTo("Link_grasping_frame"));
            Assert.That(_model.GetJoint("grasping_frame_joint").FixedOrigin.localPosition.y, Is.EqualTo(.1126f).Within(1e-7));
            Assert.That(_model.GetJoint("joint3").FixedOrigin.parent.name, Is.EqualTo("Link_link2"));
            Assert.That(_model.GetJointPivot("joint3").parent, Is.EqualTo(_model.GetJoint("joint3").FixedOrigin));
            Assert.That(Vector3.Distance(_model.GetJointAxis("joint2"), Vector3.back), Is.LessThan(1e-6));
            Assert.That(_model.GetJoint("l_joint").mimicMultiplier, Is.EqualTo(-1));
            Assert.That(_model.GetJoint("r_out_joint").mimicJoint, Is.EqualTo("r_joint"));
            Assert.That(_calibration.mountVerified, Is.False);
            Assert.That(_model.CalibrationNotice, Does.Contain("PROVISIONAL"));
        }

        [Test]
        public void AsymmetricJointSamplesMatchBackendTcpAndPitchWithinSoftwareTolerance()
        {
            var kinematics = new ArmPiKinematics();
            string referencePath = Path.GetFullPath(Path.Combine(Application.dataPath, "../../docs/armpi/backend_fk_reference.json"));
            FkReferences references = JsonUtility.FromJson<FkReferences>(File.ReadAllText(referencePath));
            Assert.That(references.source_commit, Is.EqualTo("942a6feddd10eeabee421048f3e411d14b81d9a4"));
            Assert.That(references.source_cpp_sha256.Length, Is.EqualTo(64));
            Assert.That(references.samples.Length, Is.EqualTo(9));
            foreach (FkSample reference in references.samples)
            {
                double[] q = reference.q;
                Assert.That(_model.ApplyBackendTarget(q, .4), Is.True);
                var expected = new ArmPiVector3(reference.position[0], reference.position[1], reference.position[2]);
                double expectedPitch = reference.pitch;
                ArmPiVector3 csharp = kinematics.Forward(q, out double csharpPitch);
                Assert.That((csharp - expected).Length, Is.LessThan(1e-12), "C# preview must match the actual pinned C++ FK");
                Assert.That(csharpPitch, Is.EqualTo(expectedPitch).Within(1e-12));
                Assert.That((_model.TcpInBackendMetres() - expected).Length, Is.LessThan(.001));
                Vector3 unityDirection = _model.BackendAnchor.InverseTransformDirection(_model.TcpForwardWorld);
                ArmPiVector3 direction = ArmPiFrames.RosFromUnity(new ArmPiVector3(unityDirection.x, unityDirection.y, unityDirection.z));
                double actualPitch = Math.Atan2(direction.Z, direction.X * Math.Cos(q[0]) + direction.Y * Math.Sin(q[0]));
                double difference = Math.Atan2(Math.Sin(actualPitch - expectedPitch), Math.Cos(actualPitch - expectedPitch));
                Assert.That(Math.Abs(difference), Is.LessThan(Math.PI / 180));
            }
        }

        [Test]
        public void DynamicRotationsDoNotOverwriteFixedOriginsAndAllMimicsFollowTheSource()
        {
            var original = _model.JointBindings.ToDictionary(joint => joint.jointName,
                joint => new Pose(joint.FixedOrigin.localPosition, joint.FixedOrigin.localRotation));
            _calibration.visualGripperMappingEnabled = true; // Candidate preview only; production decision is separate.
            _calibration.visualOpenRadians = -1.4;
            _calibration.visualClosedRadians = 0;
            Assert.That(_model.ApplyBackendTarget(new[] { .2, .3, -.9, -.2, .4 }, .25), Is.True);
            double source = _model.GetJoint("r_joint").CurrentRadians;
            foreach (ArmPiArticulatedJoint joint in _model.JointBindings)
            {
                Assert.That(Vector3.Distance(joint.FixedOrigin.localPosition, original[joint.jointName].position), Is.LessThan(1e-7));
                Assert.That(Quaternion.Angle(joint.FixedOrigin.localRotation, original[joint.jointName].rotation), Is.LessThan(.001));
                if (!string.IsNullOrEmpty(joint.mimicJoint))
                    Assert.That(joint.CurrentRadians, Is.EqualTo(source * joint.mimicMultiplier + joint.mimicOffset).Within(1e-12));
            }
        }

        [Test]
        public void DisplayScaleAndProvisionalMountNeverAlterPhysicalKinematics()
        {
            double[] pose = { -.4, .2, -1.1, -.3, 0 };
            _model.ApplyBackendTarget(pose, .5);
            ArmPiVector3 expected = _model.TcpInBackendMetres();
            Vector3 before = _model.Tcp.position - _model.BackendAnchor.position;
            _model.visualScale = 4;
            _calibration.mountPositionMetres = new Vector3(.02f, .12f, .05f);
            _calibration.mountEulerDegrees = new Vector3(0, 25, 0);
            _model.SynchronizeView();
            Assert.That((_model.TcpInBackendMetres() - expected).Length, Is.LessThan(1e-6));
            Assert.That((_model.Tcp.position - _model.BackendAnchor.position).magnitude,
                Is.EqualTo(before.magnitude * 4).Within(1e-6));
            Assert.That(Vector3.Distance(_model.BackendAnchor.lossyScale, Vector3.one), Is.LessThan(1e-6));
        }

        [Test]
        public void PlacementParentScaleIsExplicitlyInvalidForPhysicalControl()
        {
            Assert.That(_model.ControlScaleValid, Is.True);
            _instance.transform.localScale = Vector3.one * 2;
            _model.SynchronizeView();
            Assert.That(_model.ControlScaleValid, Is.False);
            Assert.That(_model.CalibrationNotice, Does.Contain("control disabled"));
        }

        [Test]
        public void WheelGroupingKeepsGlobalCadVerticesAndEstimatedMotionDoesNotMoveTheRobotRoot()
        {
            Assert.That(_model.wheelBindings.Length, Is.EqualTo(4));
            var solids = new HashSet<int>();
            foreach (ArmPiWheelPivot wheel in _model.wheelBindings)
            {
                Assert.That(wheel.sourceSolids.Length, Is.EqualTo(24));
                foreach (int solid in wheel.sourceSolids) Assert.That(solids.Add(solid), Is.True);
                MeshFilter mesh = wheel.GetComponentInChildren<MeshFilter>();
                Vector3 canonicalVertex = mesh.sharedMesh.vertices[0];
                Vector3 actual = _model.chassisFrame.InverseTransformPoint(mesh.transform.TransformPoint(canonicalVertex));
                Assert.That(Vector3.Distance(actual, canonicalVertex), Is.LessThan(1e-6), wheel.logicalName);
            }
            Vector3 rootPosition = _instance.transform.position;
            Quaternion rootRotation = _instance.transform.rotation;
            _model.SetCommandedWheelMotion(.1, 0, 0);
            _model.AdvanceEstimatedWheels(.1);
            foreach (ArmPiWheelPivot wheel in _model.wheelBindings) Assert.That(wheel.Radians, Is.GreaterThan(0));
            Assert.That(_instance.transform.position, Is.EqualTo(rootPosition));
            Assert.That(_instance.transform.rotation, Is.EqualTo(rootRotation));
            Assert.That(_model.WheelPoseSource, Is.EqualTo("commanded estimate; no wheel feedback"));
        }

        [Test]
        public void CandidateVisualGripperRangeClosesMonotonicallyWithoutCrossingOuterJaws()
        {
            _calibration.visualGripperMappingEnabled = true;
            _calibration.visualOpenRadians = -1.4;
            _calibration.visualClosedRadians = 0;
            Transform gripperBase = _model.GetJoint("r_joint").FixedOrigin.parent;
            MeshFilter right = _model.GetJoint("r_out_joint").rotationPivot.GetComponentInChildren<MeshFilter>();
            MeshFilter left = _model.GetJoint("l_out_joint").rotationPivot.GetComponentInChildren<MeshFilter>();
            double previousGap = double.PositiveInfinity;
            for (int sample = 0; sample <= 10; sample++)
            {
                _model.ApplyBackendTarget(new[] { 0, .5, -1.2, -.5, 0.0 }, sample / 10.0);
                float rightMinimum = float.PositiveInfinity, leftMaximum = float.NegativeInfinity;
                foreach (Vector3 vertex in right.sharedMesh.vertices)
                    rightMinimum = Mathf.Min(rightMinimum, gripperBase.InverseTransformPoint(right.transform.TransformPoint(vertex)).z);
                foreach (Vector3 vertex in left.sharedMesh.vertices)
                    leftMaximum = Mathf.Max(leftMaximum, gripperBase.InverseTransformPoint(left.transform.TransformPoint(vertex)).z);
                double gap = rightMinimum - leftMaximum;
                Assert.That(gap, Is.GreaterThanOrEqualTo(0), "The provisional jaws must not cross");
                Assert.That(gap, Is.LessThanOrEqualTo(previousGap + .0001), "Closing should monotonically reduce the displayed gap");
                previousGap = gap;
            }
            Assert.That(previousGap, Is.InRange(.0001, .003));
            Assert.That(_calibration.visualGripperMappingConfirmed, Is.False, "Candidate geometry checks are not physical calibration or user approval");
        }

        [Test]
        public void TargetAppearanceHidesOnlyChassisAndDoesNotChangeSharedOriginalMaterials()
        {
            Renderer arm = _model.urdfFrame.GetComponentInChildren<Renderer>();
            Material material = arm.sharedMaterial;
            string property = material.HasProperty("_BaseColor") ? "_BaseColor" : "_Color";
            Color original = material.GetColor(property);
            _model.SetTargetAppearance(true);
            foreach (Renderer renderer in _model.chassisFrame.GetComponentsInChildren<Renderer>(true)) Assert.That(renderer.enabled, Is.False);
            Assert.That(arm.sharedMaterial, Is.SameAs(material));
            Assert.That(material.GetColor(property), Is.EqualTo(original));
            var block = new MaterialPropertyBlock();
            arm.GetPropertyBlock(block);
            Assert.That(block.GetColor("_BaseColor").b, Is.GreaterThan(.9f));
            _model.SetTargetAppearance(false);
            foreach (Renderer renderer in _model.chassisFrame.GetComponentsInChildren<Renderer>(true)) Assert.That(renderer.enabled, Is.True);
        }

        [Test]
        public void TargetHidesFixedBaseAndChassisWhileReportedModelRetainsCompleteSourceGeometry()
        {
            GameObject targetInstance = (GameObject)PrefabUtility.InstantiatePrefab(AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath));
            try
            {
                ArmPiArticulatedModel target = targetInstance.GetComponent<ArmPiArticulatedModel>();
                target.calibration = _calibration;
                _calibration.showFpvBase = true;
                Transform[] originalHierarchy = targetInstance.GetComponentsInChildren<Transform>(true);
                Renderer[] fixedBase = target.fpvBaseVisuals.GetComponentsInChildren<Renderer>(true);
                Assert.That(fixedBase, Is.Not.Empty);

                _model.SetTargetAppearance(false);
                target.SetTargetAppearance(true);
                target.SynchronizeView();

                Assert.That(target.fpvBaseVisuals.activeSelf, Is.True, "Visibility must not remove or deactivate the source base hierarchy");
                foreach (Renderer renderer in fixedBase) Assert.That(renderer.enabled, Is.False);
                foreach (Renderer renderer in target.chassisFrame.GetComponentsInChildren<Renderer>(true)) Assert.That(renderer.enabled, Is.False);
                foreach (Renderer renderer in target.urdfFrame.GetComponentsInChildren<Renderer>(true).Except(fixedBase))
                    Assert.That(renderer.enabled, Is.True, "The moving arm must remain visible in the target preview");
                foreach (Renderer renderer in _model.fpvBaseVisuals.GetComponentsInChildren<Renderer>(true)) Assert.That(renderer.enabled, Is.True);
                foreach (Renderer renderer in _model.chassisFrame.GetComponentsInChildren<Renderer>(true)) Assert.That(renderer.enabled, Is.True);
                CollectionAssert.AreEqual(originalHierarchy, targetInstance.GetComponentsInChildren<Transform>(true));

                target.SetTargetAppearance(false);
                foreach (Renderer renderer in fixedBase) Assert.That(renderer.enabled, Is.True, "Leaving the target role must restore the complete base");
            }
            finally { UnityEngine.Object.DestroyImmediate(targetInstance); }
        }

        [Test]
        public void UnresolvedGripperProfileIsMarkedWithoutChangingItsOriginalMaterial()
        {
            _calibration.visualGripperMappingEnabled = false;
            Renderer renderer = _model.GetJoint("r_out_joint").rotationPivot.GetComponentInChildren<Renderer>();
            Material original = renderer.sharedMaterial;
            _model.SetFeedbackAppearance(ArmPiPositionSource.Commanded, false);
            var block = new MaterialPropertyBlock();
            renderer.GetPropertyBlock(block);
            Color color = block.GetColor("_BaseColor");
            Assert.That(color.r, Is.GreaterThan(.9f));
            Assert.That(color.g, Is.InRange(.4f, .6f));
            Assert.That(color.b, Is.LessThan(.2f));
            Assert.That(renderer.sharedMaterial, Is.SameAs(original));
            Assert.That(_model.CalibrationNotice, Does.Contain("gripper pulse-gap unresolved"));
        }

        [Test]
        public void RebuildPreservesPrefabGuidCalibrationAndInstanceOverrideWithoutDuplicates()
        {
            string guid = AssetDatabase.AssetPathToGUID(PrefabPath);
            string calibrationJson = EditorJsonUtility.ToJson(AssetDatabase.LoadAssetAtPath<ArmMountCalibration>(
                "Assets/PuppyPi/ArmPi/Config/ArmMountCalibration.asset"));
            var userChild = new GameObject("User instance override fixture");
            userChild.transform.SetParent(_instance.transform, false);
            Builder.GetMethod("Run", BindingFlags.Public | BindingFlags.Static).Invoke(null, null);
            Builder.GetMethod("Run", BindingFlags.Public | BindingFlags.Static).Invoke(null, null);
            Assert.That(AssetDatabase.AssetPathToGUID(PrefabPath), Is.EqualTo(guid));
            Assert.That(_instance.transform.Find("User instance override fixture"), Is.Not.Null);
            Assert.That(EditorJsonUtility.ToJson(AssetDatabase.LoadAssetAtPath<ArmMountCalibration>(
                "Assets/PuppyPi/ArmPi/Config/ArmMountCalibration.asset")), Is.EqualTo(calibrationJson));
            GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
            string[] names = prefab.GetComponentsInChildren<Transform>(true).Select(item => item.name).ToArray();
            Assert.That(names.Distinct().Count(), Is.EqualTo(names.Length));
            Assert.That(prefab.GetComponentsInChildren<ArmPiArticulatedJoint>(true).Length, Is.EqualTo(15));
        }
    }
}
