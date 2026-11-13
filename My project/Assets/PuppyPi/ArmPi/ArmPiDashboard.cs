using System;
using Oculus.Interaction;
using Oculus.Interaction.Grab;
using Oculus.Interaction.HandGrab;
using Oculus.Interaction.Surfaces;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace PuppyPi
{
    // The UI, visible rim, and grab colliders share one world-space Canvas frame.
    public sealed class ArmPiDashboard : MonoBehaviour
    {
        public ArmPiRobotController controller;
        public bool showDesktopPanel = true;
        [Range(0.35f, 2f)] public float initialScale = 0.65f;
        public bool IsGrabbed => _grabbable != null && _grabbable.SelectingPointsCount > 0;
        private const float Width = 840, Height = 1020;
        private const float MetersPerPixel = 0.0009f;
        private static readonly Color Ink = new Color(0.035f, 0.06f, 0.085f, 0.98f);
        private static readonly Color Accent = new Color(0.21f, 0.76f, 0.66f, 1);
        private static readonly Color Muted = new Color(0.66f, 0.76f, 0.81f, 1);
        private GameObject _root;
        private Grabbable _grabbable;
        private Font _font;
        private Text _summary, _result, _addressLabel, _cameraNotice, _deviceLabel;
        private Text _armNotice, _homeNotice, _homeTitle;
        private Text _modeNotice;
        private Text _calibrationNotice;
        private RawImage _camera;
        private Button _clear, _reset, _home, _search, _openGripper, _closeGripper;
        private Button _jointMode, _beginTrial, _endTrial, _success, _failure;
        private string _address = "", _port = "5001";
        private bool _editingPort;
        private int _deviceIndex;
        private double _nextRefresh;

        private void Start()
        {
            if (controller == null) controller = GetComponent<ArmPiRobotController>();
            Build();
            Recenter();
        }

        public void Recenter() => Recenter(Camera.main != null ? Camera.main.transform : null);

        public void Recenter(Transform viewer)
        {
            if (_root == null) return;
            if (!ArmPiModelPlacement.TryGetHeadFrame(viewer, out Vector3 origin, out Vector3 forward, out Vector3 right))
            { origin = transform.position; forward = Vector3.forward; right = Vector3.right; }
            Vector3 position = origin + forward * 0.6f + right * 0.4f + Vector3.up * 0.05f;
            _root.SetActive(false);
            _root.transform.SetPositionAndRotation(position,
                Quaternion.LookRotation(Vector3.ProjectOnPlane(position - origin, Vector3.up), Vector3.up));
            _root.SetActive(true);
            Physics.SyncTransforms();
        }

        public void Build()
        {
            if (_root != null) return;
            _font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            _root = new GameObject("ArmPi movable VR dashboard");
            _root.SetActive(false);
            _root.transform.SetParent(transform, false);
            _root.transform.localScale = Vector3.one * Mathf.Clamp(initialScale, 0.35f, 2f);
            var canvasRect = new GameObject("ArmPi dashboard", typeof(RectTransform)).GetComponent<RectTransform>();
            canvasRect.SetParent(_root.transform, false);
            var canvas = canvasRect.gameObject.AddComponent<Canvas>();
            canvas.renderMode = RenderMode.WorldSpace;
            // Initialize the complete frame after leaving Canvas's default screen-space mode.
            canvasRect.anchorMin = canvasRect.anchorMax = new Vector2(0.5f, 0.5f);
            canvasRect.pivot = new Vector2(0.5f, 0.5f);
            canvasRect.sizeDelta = new Vector2(Width, Height);
            canvasRect.localPosition = Vector3.zero;
            canvasRect.localRotation = Quaternion.identity;
            canvasRect.localScale = Vector3.one * MetersPerPixel;
            canvas.worldCamera = Camera.main;
            canvas.sortingOrder = 30;
            canvasRect.gameObject.AddComponent<GraphicRaycaster>();
            var background = canvasRect.gameObject.AddComponent<Image>();
            background.color = Ink; background.raycastTarget = false;
            ConfigureInteraction(canvasRect.gameObject, canvas);
            ConfigureGrab(canvasRect);

            Label(canvasRect, "ARMPI PRO  /  VR CONSOLE", 24, 16, 600, 36, 26, Color.white);
            MakeButton(canvasRect, "RECENTER", 662, 18, 154, 36, Recenter);
            _summary = Label(canvasRect, "Disconnected", 24, 64, 792, 112, 17, Muted);
            MakeButton(canvasRect, "STOP", 24, 184, 180, 48, () => controller?.Stop(), new Color(0.7f, 0.18f, 0.22f));
            _clear = MakeButton(canvasRect, "CLEAR UDP", 220, 184, 180, 48, () => controller?.ClearUdpStop());
            _reset = MakeButton(canvasRect, "RESET ROBOT", 416, 184, 400, 48, () => controller?.ResetRobotStop());

            _camera = Rect(canvasRect, "Robot camera", 24, 250, 400, 225).gameObject.AddComponent<RawImage>();
            _camera.raycastTarget = false;
            _cameraNotice = Label(canvasRect, "NO CAMERA", 24, 480, 400, 32, 15, Muted);
            _armNotice = Label(canvasRect, "Center handle: move TCP.\nSide gripper control: open / close.\nBase handles: move model.", 446, 250, 370, 90, 19, Color.white);
            _home = MakeButton(canvasRect, "RETURN ARM TO START", 446, 344, 370, 48,
                () => { controller?.HomeArm(); Refresh(); }, Accent);
            _homeTitle = _home.GetComponentInChildren<Text>();
            _homeNotice = Label(canvasRect, "Returns arm + gripper to robot start pose.", 446, 396, 370, 24, 14, Muted);
            MakeButton(canvasRect, "OPEN CAMERA WINDOW", 446, 426, 370, 48, () => controller?.ShowCamera());
            _openGripper = MakeButton(canvasRect, "OPEN GRIPPER", 446, 482, 177, 32, () => controller?.SetGripper(0));
            _closeGripper = MakeButton(canvasRect, "CLOSE GRIPPER", 639, 482, 177, 32, () => controller?.SetGripper(1));

            MakeButton(canvasRect, "CARTESIAN / TCP", 24, 526, 386, 40, () => controller?.SelectArmMode(ArmPiArmMode.Cartesian));
            _jointMode = MakeButton(canvasRect, "JOINT DIRECT", 430, 526, 386, 40, () => controller?.SelectArmMode(ArmPiArmMode.Joint));
            _modeNotice = Label(canvasRect, "", 24, 570, 792, 36, 14, Muted);
            _search = MakeButton(canvasRect, "SEARCH ROBOTS", 24, 610, 240, 42, () => controller?.Search());
            MakeButton(canvasRect, "DISCONNECT", 280, 610, 240, 42, () => controller?.Disconnect());
            MakeButton(canvasRect, "<", 536, 610, 72, 42, () => _deviceIndex = Math.Max(0, _deviceIndex - 1));
            MakeButton(canvasRect, ">", 624, 610, 72, 42, () => _deviceIndex++);
            MakeButton(canvasRect, "USE", 712, 610, 104, 42, ConnectSelected);
            _deviceLabel = Label(canvasRect, "Search to list available robots", 24, 658, 792, 32, 17, Muted);
            _addressLabel = Label(canvasRect, "IP:  :5001", 24, 698, 380, 38, 20, Accent);
            MakeButton(canvasRect, "IP / PORT", 24, 746, 180, 42, () => _editingPort = !_editingPort);
            MakeButton(canvasRect, "CONNECT", 220, 746, 184, 42, ConnectManual);
            string[] keys = { "1", "2", "3", "4", "5", "6", "7", "8", "9", ".", "0", "DEL" };
            for (int i = 0; i < keys.Length; i++)
            {
                string key = keys[i];
                MakeButton(canvasRect, key, 438 + i % 3 * 126, 698 + i / 3 * 46, 114, 38, () => TypeAddress(key));
            }
            _result = Label(canvasRect, "", 24, 802, 380, 90, 16, Muted);
            _beginTrial = MakeButton(canvasRect, "BEGIN TRIAL", 24, 908, 180, 42, () => controller?.BeginTrial());
            _endTrial = MakeButton(canvasRect, "END TRIAL", 220, 908, 180, 42, () => controller?.EndTrial());
            _success = MakeButton(canvasRect, "MARK SUCCESS", 416, 908, 192, 42, () => controller?.MarkTrialOutcome(true));
            _failure = MakeButton(canvasRect, "MARK FAILURE", 624, 908, 192, 42, () => controller?.MarkTrialOutcome(false));
            _calibrationNotice = Label(canvasRect, "PROVISIONAL assembly", 24, 956, 792, 26, 13, Muted);
            Label(canvasRect, "Touch / ray: buttons   |   Grab rim: move   |   Two hands: resize", 24, 984, 792, 20, 14, Muted);
            _root.SetActive(true);
            Refresh();
        }

        private void Update()
        {
            if (_root == null || Time.realtimeSinceStartupAsDouble < _nextRefresh) return;
            _nextRefresh = Time.realtimeSinceStartupAsDouble + 0.1;
            Refresh();
        }

        private void Refresh()
        {
            if (controller == null || controller.driveClient == null) return;
            ArmPiV3Session session = controller.driveClient.Session;
            var telemetry = controller.telemetry;
            string status = telemetry != null && telemetry.StatusFresh
                ? $"{telemetry.Status.Hardware} | {telemetry.PositionSource} | battery {telemetry.Status.BatteryVolts?.ToString("F1") ?? "--"} V\n" +
                    $"IK blocked {telemetry.Status.ArmIkBlocked} | {telemetry.Status.ArmLastTargetResult}"
                : "Robot status stale / unavailable";
            _summary.text = $"BASE: {session.Base.ServerState} / {session.Base.ServerReason} | neutral {session.Base.NeutralConfirmed} | armed {session.Base.Armed}\n" +
                $"ARM: {session.Arm.ServerState} / {session.Arm.ServerReason} | neutral {session.Arm.NeutralConfirmed} | armed {session.Arm.Armed}\n" +
                $"{status}\n{controller.driveClient.TransportStatus}";
            _clear.interactable = controller.CanClearStop && !IsGrabbed;
            _reset.interactable = controller.CanClearStop && telemetry != null && telemetry.StatusFresh && !IsGrabbed;
            _home.interactable = controller.CanHome && !IsGrabbed;
            _homeTitle.text = controller.ArmReturnBusy ? "RETURNING..." : "RETURN ARM TO START";
            _homeNotice.text = string.IsNullOrWhiteSpace(controller.ArmReturnStatus)
                ? "Returns arm + gripper to robot start pose." : controller.ArmReturnStatus;
            _search.interactable = controller.discovery != null && !controller.discovery.Searching;
            _armNotice.text = session.ArmMode == ArmPiArmMode.Joint
                ? controller.jointGrab?.Status ?? "Joint input unavailable" : controller.armGrab?.Status ?? "Arm input unavailable";
            if (controller.GripperGrabbed) _armNotice.text = "GRIPPER ONLY / ARM TARGET HELD\n" + _armNotice.text;
            string jointUnavailable = controller.JointModeDisabledReason;
            _modeNotice.text = jointUnavailable != null
                ? "JOINT DIRECT: " + jointUnavailable
                : session.ArmMode + " | " + (controller.manipulation?.Status ?? controller.JointControlNotice);
            bool recording = controller.experimentLogger != null && controller.experimentLogger.Recording;
            _jointMode.interactable = controller.CanSelectJointMode;
            _openGripper.interactable = _closeGripper.interactable = !IsGrabbed && controller.CanSetGripper;
            _beginTrial.interactable = !IsGrabbed && !recording && controller.InputsReleased && session.Arm.NeutralConfirmed;
            _endTrial.interactable = _success.interactable = _failure.interactable = !IsGrabbed && recording;
            _calibrationNotice.text = controller.robotModel != null && controller.robotModel.articulatedModel != null
                ? controller.robotModel.articulatedModel.CalibrationNotice : "No articulated model; schematic only";
            _addressLabel.text = (_editingPort ? "PORT" : "IP") + ": " + _address + ":" + _port;
            _result.text = controller.LastResult;
            var devices = controller.discovery?.Devices;
            if (devices != null && devices.Count > 0)
            {
                _deviceIndex = Mathf.Clamp(_deviceIndex, 0, devices.Count - 1);
                var device = devices[_deviceIndex];
                _deviceLabel.text = $"{_deviceIndex + 1}/{devices.Count} {device.Name}  {device.Address}:{device.ControlPort}";
            }
            else _deviceLabel.text = controller.discovery?.Status ?? "No discovery component";
            var camera = controller.cameraStream;
            _camera.texture = camera?.Texture;
            bool live = camera != null && camera.IsStreaming;
            _camera.color = live ? Color.white : new Color(0.2f, 0.2f, 0.2f);
            _cameraNotice.text = live ? $"LIVE | frame age {camera.FrameAgeSeconds:F1}s" : camera?.Status ?? "NO CAMERA";
        }

        private void ConnectManual()
        {
            if (!IsGrabbed && int.TryParse(_port, out int port)) controller?.ConnectTo(_address, port);
        }

        private void ConnectSelected()
        {
            var devices = controller?.discovery?.Devices;
            if (IsGrabbed || devices == null || devices.Count == 0) return;
            var device = devices[Mathf.Clamp(_deviceIndex, 0, devices.Count - 1)];
            _address = device.Address; _port = device.ControlPort.ToString();
            ConnectManual();
        }

        private void TypeAddress(string key)
        {
            string text = _editingPort ? _port : _address;
            if (key == "DEL") text = text.Length == 0 ? "" : text.Substring(0, text.Length - 1);
            else if (text.Length < (_editingPort ? 5 : 15) && (!_editingPort || key != ".")) text += key;
            if (_editingPort) _port = text;
            else _address = text;
        }

        private static void ConfigureInteraction(GameObject root, Canvas canvas)
        {
            var module = FindFirstObjectByType<PointableCanvasModule>();
            if (module == null)
            {
                var system = EventSystem.current ?? FindFirstObjectByType<EventSystem>();
                if (system == null) system = new GameObject("ArmPi UI EventSystem", typeof(EventSystem)).GetComponent<EventSystem>();
                module = system.gameObject.AddComponent<PointableCanvasModule>();
            }
            module.ExclusiveMode = true;
            var pointable = root.AddComponent<PointableCanvas>();
            pointable.InjectCanvas(canvas);
            var surface = new GameObject("ArmPi UI interaction surface");
            surface.transform.SetParent(root.transform, false);
            var plane = surface.AddComponent<PlaneSurface>();
            plane.Facing = PlaneSurface.NormalFacing.Backward;
            var clip = surface.AddComponent<BoundsClipper>();
            clip.Size = new Vector3(Width, Height, 0.01f);
            var patch = surface.AddComponent<ClippedPlaneSurface>();
            patch.InjectAllClippedPlaneSurface(plane, new IBoundsClipper[] { clip });
            var poke = surface.AddComponent<PokeInteractable>();
            poke.InjectSurfacePatch(patch);
            poke.InjectOptionalPointableElement(pointable);
            var ray = surface.AddComponent<RayInteractable>();
            ray.InjectSurface(patch);
            ray.InjectOptionalSelectSurface(plane);
            ray.InjectOptionalPointableElement(pointable);
        }

        private void ConfigureGrab(RectTransform canvasRect)
        {
            var body = _root.AddComponent<Rigidbody>(); body.isKinematic = true; body.useGravity = false;
            float w = Width * MetersPerPixel, h = Height * MetersPerPixel;
            AddGrip(canvasRect, new Vector3(0, h / 2 + 0.015f, 0), new Vector3(w, 0.03f, 0.035f));
            AddGrip(canvasRect, new Vector3(0, -h / 2 - 0.015f, 0), new Vector3(w, 0.03f, 0.035f));
            AddGrip(canvasRect, new Vector3(w / 2 + 0.015f, 0, 0), new Vector3(0.03f, h, 0.035f));
            AddGrip(canvasRect, new Vector3(-w / 2 - 0.015f, 0, 0), new Vector3(0.03f, h, 0.035f));
            _grabbable = _root.AddComponent<Grabbable>();
            _grabbable.InjectOptionalRigidbody(body);
            _grabbable.InjectOptionalTargetTransform(_root.transform);
            _grabbable.InjectOptionalKinematicWhileSelected(true);
            _grabbable.InjectOptionalThrowWhenUnselected(false);
            _grabbable.TransferOnSecondSelection = false;
            _grabbable.MaxGrabPoints = 2;
#pragma warning disable CS0618
            var one = _root.AddComponent<OneGrabFreeTransformer>();
            var two = _root.AddComponent<TwoGrabFreeTransformer>();
            two.InjectOptionalConstraints(new TwoGrabFreeTransformer.TwoGrabFreeConstraints {
                ConstraintsAreRelative = false,
                MinScale = new FloatConstraint { Constrain = true, Value = 0.35f },
                MaxScale = new FloatConstraint { Constrain = true, Value = 2 },
                ConstrainXScale = true, ConstrainYScale = true, ConstrainZScale = true });
            _grabbable.InjectOptionalOneGrabTransformer(one);
            _grabbable.InjectOptionalTwoGrabTransformer(two);
#pragma warning restore CS0618
            var hand = _root.AddComponent<HandGrabInteractable>();
            hand.InjectRigidbody(body); hand.InjectSupportedGrabTypes(GrabTypeFlags.All);
            hand.InjectOptionalPointableElement(_grabbable); hand.HandAlignment = HandAlignType.None;
            hand.ResetGrabOnGrabsUpdated = false;
            var grab = _root.AddComponent<GrabInteractable>();
            grab.InjectRigidbody(body); grab.InjectOptionalPointableElement(_grabbable);
            grab.UseClosestPointAsGrabSource = true; grab.ResetGrabOnGrabsUpdated = false;
        }

        private void AddGrip(RectTransform canvasRect, Vector3 position, Vector3 size)
        {
            var rect = new GameObject("ArmPi dashboard rim", typeof(RectTransform)).GetComponent<RectTransform>();
            rect.SetParent(canvasRect, false);
            rect.anchorMin = rect.anchorMax = new Vector2(0.5f, 0.5f);
            rect.pivot = new Vector2(0.5f, 0.5f);
            rect.localPosition = position / MetersPerPixel;
            rect.sizeDelta = new Vector2(size.x, size.y) / MetersPerPixel;
            var image = rect.gameObject.AddComponent<Image>();
            image.color = Accent;
            image.raycastTarget = false;
            // Keep the physical grab thickness while rendering the border on the UI plane.
            var collider = rect.gameObject.AddComponent<BoxCollider>();
            collider.size = size / MetersPerPixel;
            collider.isTrigger = true;
        }

        private Button MakeButton(Transform parent, string title, float x, float y, float width, float height, Action action, Color? color = null)
        {
            var rect = Rect(parent, title, x, y, width, height);
            var image = rect.gameObject.AddComponent<Image>(); image.color = color ?? new Color(0.12f, 0.21f, 0.26f);
            var button = rect.gameObject.AddComponent<Button>(); button.targetGraphic = image;
            button.navigation = new Navigation { mode = Navigation.Mode.None };
            Label(rect, title, 4, 2, width - 8, height - 4, 17, Color.white, TextAnchor.MiddleCenter);
            button.onClick.AddListener(() => { if (title == "STOP" || !IsGrabbed) action(); });
            return button;
        }

        private Text Label(Transform parent, string text, float x, float y, float width, float height, int size, Color color, TextAnchor alignment = TextAnchor.UpperLeft)
        {
            var label = Rect(parent, text, x, y, width, height).gameObject.AddComponent<Text>();
            label.font = _font; label.fontSize = size; label.text = text; label.color = color;
            label.supportRichText = false; label.raycastTarget = false; label.alignment = alignment;
            return label;
        }

        private static RectTransform Rect(Transform parent, string name, float x, float y, float width, float height)
        {
            var rect = new GameObject(name, typeof(RectTransform)).GetComponent<RectTransform>();
            rect.SetParent(parent, false); rect.anchorMin = rect.anchorMax = new Vector2(0, 1);
            rect.pivot = new Vector2(0, 1); rect.anchoredPosition = new Vector2(x, -y);
            rect.sizeDelta = new Vector2(width, height); return rect;
        }

#if UNITY_EDITOR || UNITY_STANDALONE
        private void OnGUI()
        {
            if (!showDesktopPanel || controller == null) return;
            GUILayout.BeginArea(new Rect(10, 10, 520, 350), GUI.skin.box);
            GUILayout.Label("ARMPI PRO | " + controller.LastResult);
            GUILayout.BeginHorizontal();
            _address = GUILayout.TextField(_address, 15);
            _port = GUILayout.TextField(_port, 5, GUILayout.Width(60));
            if (GUILayout.Button("Connect")) ConnectManual();
            if (GUILayout.Button("Search")) controller.Search();
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("STOP")) controller.Stop();
            if (GUILayout.Button("Clear UDP")) controller.ClearUdpStop();
            if (GUILayout.Button("Disconnect")) controller.Disconnect();
            GUILayout.EndHorizontal();
            GUILayout.Label(_summary != null ? _summary.text : "Waiting for dashboard");
            GUILayout.Label(controller.JointControlNotice);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("TCP mode")) controller.SelectArmMode(ArmPiArmMode.Cartesian);
            if (GUILayout.Button("Joint mode")) controller.SelectArmMode(ArmPiArmMode.Joint);
            if (GUILayout.Button("Open gripper")) controller.SetGripper(0);
            if (GUILayout.Button("Close gripper")) controller.SetGripper(1);
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Begin trial")) controller.BeginTrial();
            if (GUILayout.Button("End trial")) controller.EndTrial();
            if (GUILayout.Button("Success")) controller.MarkTrialOutcome(true);
            if (GUILayout.Button("Failure")) controller.MarkTrialOutcome(false);
            GUILayout.EndHorizontal();
            GUILayout.EndArea();
        }
#endif
        private void OnDisable() { if (_root != null) _root.SetActive(false); }
        private void OnEnable() { if (_root != null) _root.SetActive(true); }
    }
}
