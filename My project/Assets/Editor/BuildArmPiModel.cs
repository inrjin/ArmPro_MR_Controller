using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using PuppyPi;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

// Reconstructs managed objects in place, preserving prefab GUIDs, calibration assets,
// custom components and unrelated user children. Source CAD and URDF are never edited.
public static class BuildArmPiModel
{
    public const string ModelRoot = "Assets/PuppyPi/ArmPi/Models";
    public const string GeneratedRoot = ModelRoot + "/Generated";
    public const string PrefabPath = "Assets/PuppyPi/ArmPi/Prefabs/ArmPiPro.prefab";
    public const string CalibrationPath = "Assets/PuppyPi/ArmPi/Config/ArmMountCalibration.asset";
    public const string ArmManifestPath = GeneratedRoot + "/arm_urdf.json";
    public const string ChassisManifestPath = GeneratedRoot + "/chassis_groups.json";
    public const string ArmCommit = "5ab5b48bd79ab9ef58ac5fb388dd551cce493eed";
    public const string ChassisSha256 = "68b44f2bb2bd043cdd185635d7735bb6160eb348ce56df14e4507b0d24419229";

    [Serializable] public sealed class ArmManifest
    {
        public int schema_version;
        public string source_commit, root_link;
        public Link[] links;
        public Joint[] joints;
    }
    [Serializable] public sealed class Link { public string name; public Visual[] visuals; }
    [Serializable] public sealed class Visual
    {
        public string mesh;
        public double[] origin_xyz, origin_rpy, scale, rgba;
    }
    [Serializable] public sealed class Joint
    {
        public string name, type, parent, child, mimic_joint;
        public double[] origin_xyz, origin_rpy, axis;
        public double lower, upper, mimic_multiplier = 1, mimic_offset;
    }
    [Serializable] public sealed class ChassisManifest
    {
        public int schema_version;
        public string source_sha256, output_units, vertices_are, front_status;
        public ChassisGroup[] groups;
    }
    [Serializable] public sealed class ChassisGroup
    {
        public string name, mesh, evidence;
        public double[] pivot_xyz, axis_xyz, bounds;
        public int[] source_solids;
        public int triangles;
    }

    [MenuItem("ArmPi/Rebuild official articulated model prefab")]
    public static void Run()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Rebuild outside Play mode.");
        ArmManifest arm = Read<ArmManifest>(ArmManifestPath);
        ChassisManifest chassis = Read<ChassisManifest>(ChassisManifestPath);
        Validate(arm, chassis);
        EnsureFolder(Path.GetDirectoryName(PrefabPath).Replace('\\', '/'));
        EnsureFolder(Path.GetDirectoryName(CalibrationPath).Replace('\\', '/'));
        ArmMountCalibration calibration = AssetDatabase.LoadAssetAtPath<ArmMountCalibration>(CalibrationPath);
        if (calibration == null)
        {
            calibration = ScriptableObject.CreateInstance<ArmMountCalibration>();
            AssetDatabase.CreateAsset(calibration, CalibrationPath);
        }
        GameObject existing = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        GameObject root = existing != null ? PrefabUtility.LoadPrefabContents(PrefabPath) : new GameObject("ArmPiProRoot");
        try
        {
            ArmPiArticulatedModel model = BuildHierarchy(root, arm, chassis, calibration);
            VerifyKinematicAlignment(model);
            calibration.softwareFrameVerified = true;
            EditorUtility.SetDirty(calibration);
            EditorUtility.SetDirty(model);
            PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            AssetDatabase.SaveAssets();
        }
        finally
        {
            if (existing != null) PrefabUtility.UnloadPrefabContents(root);
            else UnityEngine.Object.DestroyImmediate(root);
        }
        Debug.Log("ARMPI_ARTICULATED_PREFAB_BUILT: " + PrefabPath + "; source meshes preserved; mount provisional.");
    }

    public static GameObject EnsurePrefab()
    {
        GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
        if (prefab == null) { Run(); prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath); }
        return prefab;
    }

    public static ArmPiArticulatedModel InstantiateModel(Transform parent = null)
    {
        GameObject instance = (GameObject)PrefabUtility.InstantiatePrefab(EnsurePrefab(), parent);
        return instance.GetComponent<ArmPiArticulatedModel>();
    }

    public static ArmPiArticulatedModel BuildHierarchy(GameObject root, ArmManifest arm,
        ChassisManifest chassis, ArmMountCalibration calibration)
    {
        ArmPiArticulatedModel model = GetOrAdd<ArmPiArticulatedModel>(root);
        model.calibration = calibration;
        Transform visual = Child(root.transform, "VisualScaleRoot");
        Transform chassisFrame = Child(visual, "ChassisFrame");
        Transform bodyFrame = Child(chassisFrame, "ChassisVisuals");
        Transform wheels = Child(chassisFrame, "WheelPivots");
        Transform mount = Child(visual, "ArmMount");
        Transform visualBackend = Child(mount, "VisualBackendFrame");
        Transform backendProxy = Child(root.transform, "BackendAnchor");
        Transform urdfFrame = Child(visualBackend, "ArmKinematicFrame");
        model.visualScaleRoot = visual;
        model.chassisFrame = chassisFrame;
        model.armMount = mount;
        model.visualBackendFrame = visualBackend;
        model.backendAnchor = backendProxy;
        model.urdfFrame = urdfFrame;
        var wheelBindings = new List<ArmPiWheelPivot>();
        foreach (ChassisGroup group in chassis.groups)
        {
            bool body = group.name == "Body";
            Transform parent = body ? bodyFrame : Child(wheels, group.name);
            Vector3 pivot = Vector(group.pivot_xyz);
            if (!body)
            {
                parent.localPosition = pivot;
                parent.localRotation = Quaternion.identity;
                ArmPiWheelPivot wheel = GetOrAdd<ArmPiWheelPivot>(parent.gameObject);
                wheel.logicalName = group.name;
                wheel.axisUnity = Vector(group.axis_xyz).normalized;
                wheel.sourceSolids = group.source_solids;
                wheel.evidence = group.evidence;
                wheelBindings.Add(wheel);
            }
            Transform meshObject = Child(parent, "Visual_Chassis_" + group.name);
            meshObject.localPosition = body ? Vector3.zero : -pivot;
            meshObject.localRotation = Quaternion.identity;
            meshObject.localScale = Vector3.one;
            SetMesh(meshObject.gameObject, group.mesh, body ? new Color(.18f, .19f, .2f) : new Color(.08f, .08f, .09f));
        }
        model.wheelBindings = wheelBindings.ToArray();
        ChassisGroup frontLeft = chassis.groups.Single(group => group.name == "FrontLeft");
        ChassisGroup frontRight = chassis.groups.Single(group => group.name == "FrontRight");
        ChassisGroup rearLeft = chassis.groups.Single(group => group.name == "RearLeft");
        model.wheelHalfTrackMetres = Math.Abs(frontRight.pivot_xyz[0] - frontLeft.pivot_xyz[0]) / 2;
        model.wheelHalfWheelbaseMetres = Math.Abs(frontLeft.pivot_xyz[2] - rearLeft.pivot_xyz[2]) / 2;
        model.wheelRadiusMetres = chassis.groups.Where(group => group.name != "Body")
            .Average(group => (group.bounds[4] - group.bounds[1]) / 2);

        var links = arm.links.ToDictionary(link => link.name, StringComparer.Ordinal);
        var incoming = arm.joints.ToDictionary(joint => joint.child, StringComparer.Ordinal);
        var transforms = new Dictionary<string, Transform>(StringComparer.Ordinal);
        var bindings = new List<ArmPiArticulatedJoint>();
        Transform MakeLink(string name)
        {
            if (transforms.TryGetValue(name, out Transform ready)) return ready;
            Transform parent;
            if (!incoming.TryGetValue(name, out Joint sourceJoint)) parent = urdfFrame;
            else
            {
                Transform parentLink = MakeLink(sourceJoint.parent);
                Transform fixedOrigin = Child(parentLink, "Origin_" + sourceJoint.name);
                fixedOrigin.localPosition = RosVector(sourceJoint.origin_xyz);
                fixedOrigin.localRotation = RosRotation(sourceJoint.origin_rpy);
                fixedOrigin.localScale = Vector3.one;
                Transform pivot = Child(fixedOrigin, "Pivot_" + sourceJoint.name);
                pivot.localPosition = Vector3.zero;
                pivot.localScale = Vector3.one;
                pivot.localRotation = Quaternion.identity;
                ArmPiArticulatedJoint binding = GetOrAdd<ArmPiArticulatedJoint>(fixedOrigin.gameObject);
                binding.jointName = sourceJoint.name;
                binding.jointType = sourceJoint.type;
                binding.parentLink = sourceJoint.parent;
                binding.childLink = sourceJoint.child;
                binding.rotationPivot = pivot;
                binding.sourceOriginXyzRos = Vector(sourceJoint.origin_xyz);
                binding.sourceOriginRpyRos = Vector(sourceJoint.origin_rpy);
                binding.sourceAxisRos = Vector(sourceJoint.axis);
                // Rotation axes are axial vectors under the handedness reflection, not positions.
                Vector3 raw = binding.sourceAxisRos;
                binding.axisUnity = new Vector3(raw.y, -raw.z, -raw.x).normalized;
                binding.urdfLowerRadians = sourceJoint.lower;
                binding.urdfUpperRadians = sourceJoint.upper;
                binding.mimicJoint = sourceJoint.mimic_joint;
                binding.mimicMultiplier = sourceJoint.mimic_multiplier;
                binding.mimicOffset = sourceJoint.mimic_offset;
                binding.backendIndex = sourceJoint.name.Length == 6 && sourceJoint.name.StartsWith("joint", StringComparison.Ordinal) &&
                    sourceJoint.name[5] >= '1' && sourceJoint.name[5] <= '5' ? sourceJoint.name[5] - '1' : -1;
                if (binding.backendIndex >= 0)
                {
                    binding.backendSign = calibration.backendToUrdfSigns[binding.backendIndex];
                    binding.backendOffset = calibration.backendToUrdfOffsets[binding.backendIndex];
                }
                bindings.Add(binding);
                parent = pivot;
            }
            Transform linkTransform = Child(parent, "Link_" + name);
            linkTransform.localPosition = Vector3.zero;
            linkTransform.localRotation = Quaternion.identity;
            linkTransform.localScale = Vector3.one;
            transforms.Add(name, linkTransform);
            Visual[] visuals = links[name].visuals ?? Array.Empty<Visual>();
            for (int i = 0; i < visuals.Length; i++)
            {
                Visual sourceVisual = visuals[i];
                Transform visualObject = Child(linkTransform, "Visual_" + name + "_" + i);
                visualObject.localPosition = RosVector(sourceVisual.origin_xyz);
                visualObject.localRotation = RosRotation(sourceVisual.origin_rpy);
                // Diagonal scale is permuted as polar coordinates; signs are not introduced here.
                Vector3 scale = sourceVisual.scale == null ? Vector3.one : Vector(sourceVisual.scale);
                visualObject.localScale = new Vector3(scale.y, scale.z, scale.x);
                double[] rgba = sourceVisual.rgba;
                Color color = rgba != null && rgba.Length == 4 ? new Color((float)rgba[0], (float)rgba[1], (float)rgba[2], (float)rgba[3]) : Color.gray;
                SetMesh(visualObject.gameObject, sourceVisual.mesh, color);
                if (name == "base_link") model.fpvBaseVisuals = visualObject.gameObject;
            }
            return linkTransform;
        }
        foreach (Link link in arm.links) MakeLink(link.name);
        model.jointBindings = bindings.ToArray();
        model.tcp = transforms["grasping_frame"];
        model.SynchronizeView();
        model.SetTargetAppearance(false);
        if (!model.ApplyBackendTarget(new[] { 0, 30 * ArmPiKinematics.Deg, -78 * ArmPiKinematics.Deg, -100.8 * ArmPiKinematics.Deg, 0 }, 0))
            throw new InvalidOperationException("Could not initialize articulated backend home pose.");
        return model;
    }

    public static void VerifyKinematicAlignment(ArmPiArticulatedModel model)
    {
        var kinematics = new ArmPiKinematics();
        double[][] samples = {
            new[] { 0, 0, 0, 0, 0.0 },
            new[] { .3, .2, -.8, -.4, 0.0 },
            new[] { -.5, -.3, -1.1, .4, 0.0 },
            new[] { .7, .4, -1.4, -.6, .2 },
            new[] { 0, 30 * ArmPiKinematics.Deg, -78 * ArmPiKinematics.Deg, -100.8 * ArmPiKinematics.Deg, 0 },
            new[] { .4, 0, 0, 0, 0.0 }, new[] { 0, .4, 0, 0, 0.0 },
            new[] { 0, 0, -.7, 0, 0.0 }, new[] { 0, 0, 0, -.5, 0.0 }
        };
        foreach (double[] sample in samples)
        {
            if (!model.ApplyBackendTarget(sample, .5)) throw new InvalidOperationException("Joint model application failed.");
            ArmPiVector3 expected = kinematics.Forward(sample, out double expectedPitch);
            ArmPiVector3 actual = model.TcpInBackendMetres();
            double error = (expected - actual).Length;
            Vector3 forward = model.BackendAnchor.InverseTransformDirection(model.TcpForwardWorld);
            ArmPiVector3 direction = ArmPiFrames.RosFromUnity(new ArmPiVector3(forward.x, forward.y, forward.z));
            double measuredPitch = Math.Atan2(direction.Z,
                direction.X * Math.Cos(sample[0]) + direction.Y * Math.Sin(sample[0]));
            double angleError = Math.Abs(Math.Atan2(Math.Sin(measuredPitch - expectedPitch), Math.Cos(measuredPitch - expectedPitch)));
            if (error > .001 || angleError > Math.PI / 180)
                throw new InvalidOperationException($"URDF/backend FK mismatch: {error:R} m, {angleError:R} rad.");
        }
        model.ApplyBackendTarget(samples[4], 0);
    }

    private static T Read<T>(string path) => JsonUtility.FromJson<T>(File.ReadAllText(Disk(path)));
    private static void Validate(ArmManifest arm, ChassisManifest chassis)
    {
        if (arm == null || arm.schema_version != 1 || arm.source_commit != ArmCommit || arm.root_link != "base_footprint" ||
            arm.links == null || arm.links.Length != 16 || arm.joints == null || arm.joints.Length != 15)
            throw new InvalidDataException("Pinned official arm manifest is missing or inconsistent.");
        if (chassis == null || chassis.schema_version != 1 || chassis.source_sha256 != ChassisSha256 ||
            chassis.output_units != "metres" || chassis.groups == null || chassis.groups.Length != 5)
            throw new InvalidDataException("Verified chassis manifest is missing or inconsistent.");
        if (arm.links.Select(link => link.name).Distinct().Count() != arm.links.Length ||
            arm.joints.Select(joint => joint.name).Distinct().Count() != arm.joints.Length ||
            arm.joints.Select(joint => joint.child).Distinct().Count() != arm.joints.Length)
            throw new InvalidDataException("URDF contains duplicate names or child ownership.");
        var names = new HashSet<string>(arm.links.Select(link => link.name), StringComparer.Ordinal);
        foreach (Joint joint in arm.joints)
            if (!names.Contains(joint.parent) || !names.Contains(joint.child) || joint.parent == joint.child)
                throw new InvalidDataException("URDF link relationship is invalid.");
        string[] wheelNames = { "Body", "FrontLeft", "FrontRight", "RearLeft", "RearRight" };
        foreach (string name in wheelNames) if (chassis.groups.Count(group => group.name == name) != 1)
            throw new InvalidDataException("Chassis grouping must contain exactly one " + name);
        int[] solids = chassis.groups.SelectMany(group => group.source_solids ?? Array.Empty<int>()).ToArray();
        if (solids.Length != 255 || solids.Distinct().Count() != 255)
            throw new InvalidDataException("All 255 source CAD solids must belong to exactly one visual group.");
    }

    private static void SetMesh(GameObject target, string relativePath, Color color)
    {
        string safe = relativePath?.Replace('\\', '/');
        if (string.IsNullOrEmpty(safe) || safe.StartsWith("/", StringComparison.Ordinal) || safe.Contains(".."))
            throw new InvalidDataException("Unsafe generated mesh path.");
        string source = GeneratedRoot + "/" + safe;
        string name = safe.Replace('/', '_').Replace(".obj", "");
        string meshFolder = ModelRoot + "/Meshes";
        string materialFolder = ModelRoot + "/Materials";
        EnsureFolder(meshFolder);
        EnsureFolder(materialFolder);
        string meshPath = meshFolder + "/" + name + ".asset";
        Mesh generated = ReadCanonicalObj(Disk(source));
        generated.name = name;
        Mesh mesh = AssetDatabase.LoadAssetAtPath<Mesh>(meshPath);
        if (mesh == null) { mesh = generated; AssetDatabase.CreateAsset(mesh, meshPath); }
        else { EditorUtility.CopySerialized(generated, mesh); UnityEngine.Object.DestroyImmediate(generated); EditorUtility.SetDirty(mesh); }
        string materialPath = materialFolder + "/" + name + ".mat";
        Material material = AssetDatabase.LoadAssetAtPath<Material>(materialPath);
        if (material == null)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            if (shader == null) throw new InvalidOperationException("No supported model shader is installed.");
            material = new Material(shader) { name = name };
            if (material.HasProperty("_BaseColor")) material.SetColor("_BaseColor", color);
            if (material.HasProperty("_Color")) material.SetColor("_Color", color);
            AssetDatabase.CreateAsset(material, materialPath);
        }
        GetOrAdd<MeshFilter>(target).sharedMesh = mesh;
        MeshRenderer renderer = GetOrAdd<MeshRenderer>(target);
        if (renderer.sharedMaterial == null) renderer.sharedMaterial = material;
    }

    // Read the already-canonical vertices directly. Unity's OBJ model importer can
    // apply another handedness conversion and is intentionally not used for geometry.
    public static Mesh ReadCanonicalObj(string path)
    {
        var positions = new List<Vector3>();
        var normals = new List<Vector3>();
        var vertices = new List<Vector3>();
        var outputNormals = new List<Vector3>();
        var triangles = new List<int>();
        var index = new Dictionary<string, int>(StringComparer.Ordinal);
        bool hasNormals = true;
        foreach (string line in File.ReadLines(path))
        {
            if (line.StartsWith("v ", StringComparison.Ordinal)) positions.Add(ParseVector(line.Substring(2)));
            else if (line.StartsWith("vn ", StringComparison.Ordinal)) normals.Add(ParseVector(line.Substring(3)).normalized);
            else if (line.StartsWith("f ", StringComparison.Ordinal))
            {
                string[] corners = line.Substring(2).Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (corners.Length != 3) throw new InvalidDataException("Canonical mesh must contain triangles only.");
                foreach (string corner in corners)
                {
                    if (!index.TryGetValue(corner, out int mapped))
                    {
                        string[] fields = corner.Split('/');
                        int position = ObjIndex(fields[0], positions.Count);
                        int normal = fields.Length > 2 && fields[2].Length != 0 ? ObjIndex(fields[2], normals.Count) : -1;
                        mapped = vertices.Count;
                        vertices.Add(positions[position]);
                        outputNormals.Add(normal >= 0 ? normals[normal] : Vector3.zero);
                        hasNormals &= normal >= 0;
                        index.Add(corner, mapped);
                    }
                    triangles.Add(mapped);
                }
            }
        }
        if (vertices.Count == 0 || triangles.Count == 0) throw new InvalidDataException("Canonical OBJ is empty.");
        var mesh = new Mesh { indexFormat = vertices.Count > 65535 ? IndexFormat.UInt32 : IndexFormat.UInt16 };
        mesh.SetVertices(vertices);
        mesh.SetTriangles(triangles, 0);
        if (hasNormals) mesh.SetNormals(outputNormals); else mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        return mesh;
    }

    private static int ObjIndex(string value, int count)
    {
        int parsed = int.Parse(value, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture);
        int result = parsed > 0 ? parsed - 1 : count + parsed;
        if (parsed == 0 || result < 0 || result >= count) throw new InvalidDataException("OBJ index is out of range.");
        return result;
    }
    private static Vector3 ParseVector(string value)
    {
        string[] fields = value.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
        if (fields.Length != 3) throw new InvalidDataException("OBJ vector must have three components.");
        var vector = new Vector3(float.Parse(fields[0], CultureInfo.InvariantCulture),
            float.Parse(fields[1], CultureInfo.InvariantCulture), float.Parse(fields[2], CultureInfo.InvariantCulture));
        if (!Finite(vector.x) || !Finite(vector.y) || !Finite(vector.z)) throw new InvalidDataException("OBJ vector is not finite.");
        return vector;
    }
    private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    private static Vector3 Vector(double[] value) => value == null || value.Length != 3 ? Vector3.zero :
        new Vector3((float)value[0], (float)value[1], (float)value[2]);
    private static Vector3 RosVector(double[] value)
    {
        Vector3 source = Vector(value);
        return new Vector3(-source.y, source.z, source.x);
    }
    private static Quaternion RosRotation(double[] rpy)
    {
        Vector3 value = Vector(rpy) * Mathf.Rad2Deg;
        Quaternion ros = Quaternion.AngleAxis(value.z, Vector3.forward) * Quaternion.AngleAxis(value.y, Vector3.up) *
            Quaternion.AngleAxis(value.x, Vector3.right);
        return new Quaternion(ros.y, -ros.z, -ros.x, ros.w);
    }
    private static Transform Child(Transform parent, string name)
    {
        Transform child = parent.Find(name);
        if (child != null) return child;
        child = new GameObject(name).transform;
        child.SetParent(parent, false);
        return child;
    }
    private static T GetOrAdd<T>(GameObject target) where T : Component
    {
        T component = target.GetComponent<T>();
        return component != null ? component : target.AddComponent<T>();
    }
    private static string Disk(string assetPath) => Path.GetFullPath(Path.Combine(Application.dataPath, "..", assetPath));
    private static void EnsureFolder(string path)
    {
        if (AssetDatabase.IsValidFolder(path)) return;
        string parent = Path.GetDirectoryName(path).Replace('\\', '/');
        EnsureFolder(parent);
        AssetDatabase.CreateFolder(parent, Path.GetFileName(path));
    }
}
