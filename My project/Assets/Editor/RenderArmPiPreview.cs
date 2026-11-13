using System;
using System.Collections.Generic;
using System.IO;
using PuppyPi;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;

// Render the actual generated articulated prefab, never a replacement image.
// Use a graphics-enabled Unity Editor; no Play mode, sockets, or robot components.
public static class RenderArmPiPreview
{
    private const int PreviewLayer = 31;
    [Serializable] private sealed class Record
    {
        public string file, role;
        public double[] backend_q;
        public double normalized_gripper;
        public bool candidate_gripper_mapping;
        public int non_background_pixels;
    }
    [Serializable] private sealed class Report
    {
        public string prefab, unity_version, graphics_device, calibration_notice, output_kind;
        public bool source_fpv_base_visible;
        public bool candidate_gripper_mapping_applied_to_product;
        public List<Record> renders = new List<Record>();
    }

    [MenuItem("ArmPi/Render articulated model verification images")]
    public static void Run()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Render previews outside Play mode.");
        if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            throw new InvalidOperationException("Preview needs a graphics device; launch Unity without -nographics.");
        string output = Path.GetFullPath(Path.Combine(Application.dataPath, "../../TestResults/armpi_model_preview"));
        Directory.CreateDirectory(output);
        Scene scene = EditorSceneManager.NewPreviewScene();
        GameObject instance = null, cameraObject = null;
        ArmMountCalibration temporaryCalibration = null;
        var temporaryMaterials = new List<Material>();
        try
        {
            instance = UnityEngine.Object.Instantiate(BuildArmPiModel.EnsurePrefab());
            SceneManager.MoveGameObjectToScene(instance, scene);
            instance.transform.SetPositionAndRotation(Vector3.zero, Quaternion.identity);
            instance.transform.localScale = Vector3.one;
            ArmPiArticulatedModel model = instance.GetComponent<ArmPiArticulatedModel>();
            temporaryCalibration = UnityEngine.Object.Instantiate(model.calibration);
            model.calibration = temporaryCalibration;
            temporaryCalibration.showFpvBase = true; // Source comparison, independent of the product visibility choice.
            model.visualScale = 1;
            model.SetTargetAppearance(false);
            SetLayer(instance);

            cameraObject = new GameObject("ArmPi asset verification camera");
            SceneManager.MoveGameObjectToScene(cameraObject, scene);
            Camera camera = cameraObject.AddComponent<Camera>();
            camera.cameraType = CameraType.Preview;
            camera.scene = scene;
            camera.overrideSceneCullingMask = EditorSceneManager.GetSceneCullingMask(scene);
            camera.enabled = false;
            camera.orthographic = true;
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = new Color(.055f, .065f, .08f, 1);
            camera.nearClipPlane = .001f;
            camera.farClipPlane = 10;
            camera.cullingMask = 1 << PreviewLayer;
            camera.stereoTargetEye = StereoTargetEyeMask.None;
            AddLight(scene, new Vector3(40, -35, 0), 2.5f);
            AddLight(scene, new Vector3(25, 140, 0), 1.5f);

            var report = new Report { prefab = BuildArmPiModel.PrefabPath, unity_version = Application.unityVersion,
                graphics_device = SystemInfo.graphicsDeviceName, calibration_notice = model.CalibrationNotice,
                source_fpv_base_visible = true, candidate_gripper_mapping_applied_to_product = false,
                output_kind = "Actual Unity articulated-prefab rendering; no physical/Quest result" };
            double[] home = { 0, 30 * ArmPiKinematics.Deg, -78 * ArmPiKinematics.Deg, -100.8 * ArmPiKinematics.Deg, 0 };
            double[] asymmetric = { .45, .2, -1.15, -.35, 0 };
            void Capture(string name, double[] q, double gripper, bool closeup, bool candidate)
            {
                temporaryCalibration.visualGripperMappingEnabled = candidate;
                temporaryCalibration.visualOpenRadians = -1.4;
                temporaryCalibration.visualClosedRadians = 0;
                if (!model.ApplyBackendTarget(q, gripper)) throw new InvalidOperationException("Cannot pose preview sample " + name);
                Bounds bounds = BoundsOf(closeup ? model.GetJoint("r_joint").FixedOrigin.parent : model.transform);
                Vector3 view = closeup ? model.GetJoint("r_joint").FixedOrigin.parent.TransformDirection(new Vector3(1, .2f, .2f)).normalized :
                    new Vector3(.65f, .45f, .85f).normalized;
                Vector3 up = closeup ? model.GetJoint("r_joint").FixedOrigin.parent.up : Vector3.up;
                Frame(camera, bounds, view, up);
                GameObject annotations = CreateAxes(model, scene, temporaryMaterials, closeup);
                int visiblePixels = Save(camera, Path.Combine(output, name));
                UnityEngine.Object.DestroyImmediate(annotations);
                report.renders.Add(new Record { file = name, role = closeup ? "UNAPPROVED CANDIDATE TEST ONLY; not applied to prefab; physical calibration awaited" :
                    "Complete original meshes; provisional mount; backend pose sample", backend_q = q,
                    normalized_gripper = gripper, candidate_gripper_mapping = candidate, non_background_pixels = visiblePixels });
            }
            Capture("home_full_source.png", home, 0, false, false);
            Capture("asymmetric_full_source.png", asymmetric, .5, false, false);
            Capture("gripper_candidate_open.png", home, 0, true, true);
            Capture("gripper_candidate_mid.png", home, .5, true, true);
            Capture("gripper_candidate_closed.png", home, 1, true, true);
            File.WriteAllText(Path.Combine(output, "render_manifest.json"), JsonUtility.ToJson(report, true));
            Debug.Log("ARMPI_MODEL_PREVIEWS_RENDERED: " + output);
        }
        finally
        {
            if (instance != null) UnityEngine.Object.DestroyImmediate(instance);
            if (cameraObject != null) UnityEngine.Object.DestroyImmediate(cameraObject);
            if (temporaryCalibration != null) UnityEngine.Object.DestroyImmediate(temporaryCalibration);
            foreach (Material material in temporaryMaterials) if (material != null) UnityEngine.Object.DestroyImmediate(material);
            EditorSceneManager.ClosePreviewScene(scene);
        }
    }

    private static void AddLight(Scene scene, Vector3 euler, float intensity)
    {
        var root = new GameObject("ArmPi preview directional light");
        SceneManager.MoveGameObjectToScene(root, scene);
        root.transform.rotation = Quaternion.Euler(euler);
        Light light = root.AddComponent<Light>();
        light.type = LightType.Directional;
        light.intensity = intensity;
        light.cullingMask = 1 << PreviewLayer;
        light.shadows = LightShadows.None;
    }

    private static Bounds BoundsOf(Transform root)
    {
        Renderer[] renderers = root.GetComponentsInChildren<Renderer>(true);
        if (renderers.Length == 0) throw new InvalidOperationException("Preview has no actual mesh renderers.");
        Bounds bounds = renderers[0].bounds;
        foreach (Renderer renderer in renderers) bounds.Encapsulate(renderer.bounds);
        return bounds;
    }

    private static void Frame(Camera camera, Bounds bounds, Vector3 direction, Vector3 up)
    {
        camera.aspect = 1.4f;
        Quaternion rotation = Quaternion.LookRotation(-direction, up);
        camera.transform.SetPositionAndRotation(bounds.center + direction * Math.Max(.5f, bounds.size.magnitude * 2), rotation);
        Vector3 extents = bounds.extents;
        float horizontal = 0, vertical = 0;
        for (int x = -1; x <= 1; x += 2)
            for (int y = -1; y <= 1; y += 2)
                for (int z = -1; z <= 1; z += 2)
                {
                    Vector3 local = Quaternion.Inverse(rotation) * Vector3.Scale(extents, new Vector3(x, y, z));
                    horizontal = Math.Max(horizontal, Mathf.Abs(local.x));
                    vertical = Math.Max(vertical, Mathf.Abs(local.y));
                }
        camera.orthographicSize = Math.Max(vertical, horizontal / camera.aspect) * 1.2f;
    }

    private static GameObject CreateAxes(ArmPiArticulatedModel model, Scene scene, List<Material> materials, bool closeup)
    {
        var root = new GameObject("Rendered frame annotations");
        SceneManager.MoveGameObjectToScene(root, scene);
        if (!closeup)
        {
            Axis(root.transform, model.BackendAnchor.position, model.BackendAnchor.right * .065f, Color.red, materials);
            Axis(root.transform, model.BackendAnchor.position, model.BackendAnchor.up * .065f, Color.green, materials);
            Axis(root.transform, model.BackendAnchor.position, model.BackendAnchor.forward * .065f, Color.blue, materials);
            foreach (ArmPiArticulatedJoint joint in model.JointBindings)
                if (joint.backendIndex >= 0) Axis(root.transform, joint.rotationPivot.position - joint.WorldAxis * .03f,
                    joint.WorldAxis * .06f, Color.magenta, materials);
        }
        Axis(root.transform, model.Tcp.position, model.TcpForwardWorld * .025f, Color.yellow, materials);
        SetLayer(root);
        return root;
    }

    private static void Axis(Transform parent, Vector3 origin, Vector3 direction, Color color, List<Material> materials)
    {
        var root = new GameObject("Frame axis");
        root.transform.SetParent(parent, false);
        var line = root.AddComponent<LineRenderer>();
        line.positionCount = 2;
        line.SetPositions(new[] { origin, origin + direction });
        line.startWidth = line.endWidth = .0015f;
        Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color");
        if (shader != null)
        {
            var material = new Material(shader);
            material.SetColor(material.HasProperty("_BaseColor") ? "_BaseColor" : "_Color", color);
            materials.Add(material);
            line.sharedMaterial = material;
        }
    }

    private static void SetLayer(GameObject root)
    {
        foreach (Transform transform in root.GetComponentsInChildren<Transform>(true)) transform.gameObject.layer = PreviewLayer;
    }

    private static int Save(Camera camera, string path)
    {
        var texture = new RenderTexture(1400, 1000, 24, RenderTextureFormat.ARGB32);
        var pixels = new Texture2D(1400, 1000, TextureFormat.RGBA32, false);
        RenderTexture before = RenderTexture.active;
        try
        {
            texture.Create();
            if (GraphicsSettings.currentRenderPipeline != null)
            {
                var request = new RenderPipeline.StandardRequest { destination = texture, mipLevel = 0, slice = 0, face = CubemapFace.Unknown };
                RenderPipeline.SubmitRenderRequest(camera, request);
            }
            else { camera.targetTexture = texture; camera.Render(); camera.targetTexture = null; }
            RenderTexture.active = texture;
            pixels.ReadPixels(new Rect(0, 0, 1400, 1000), 0, 0);
            pixels.Apply();
            Color32[] colors = pixels.GetPixels32();
            Color32 background = colors[0];
            int visible = 0;
            foreach (Color32 color in colors)
                if (Math.Abs(color.r - background.r) + Math.Abs(color.g - background.g) + Math.Abs(color.b - background.b) > 12) visible++;
            if (visible < 1000) throw new InvalidOperationException("Preview rendered no model geometry; scene culling or render pipeline must be fixed: " + path);
            File.WriteAllBytes(path, pixels.EncodeToPNG());
            return visible;
        }
        finally
        {
            RenderTexture.active = before;
            texture.Release();
            UnityEngine.Object.DestroyImmediate(texture);
            UnityEngine.Object.DestroyImmediate(pixels);
        }
    }
}
