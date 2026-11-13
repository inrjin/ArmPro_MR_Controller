using System;
using System.Net;
using UnityEngine;

namespace PuppyPi
{
    [DefaultExecutionOrder(100)]
    public sealed class ArmPiV3Client : MonoBehaviour
    {
        public BallGripInput input;
        public bool networkEnabled;
        public string robotAddress = "";
        public int port = 5001;
        [Range(0, 1)] public float speedScale = 1;
        public bool ExternalMotionBlocked { get; private set; }
        public ArmPiV3Session Session => _transport.Session;
        public ArmPiV3Transport Transport => _transport;
        public string TransportStatus => _transport.Status;
        private readonly ArmPiV3Transport _transport = new ArmPiV3Transport();
        private bool _paused;
        private bool _focused = true;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        public bool ConnectTo(string address, int targetPort, out string error)
        {
#if UNITY_EDITOR
            if (input != null && input.editorPreview && IPAddress.TryParse(address, out IPAddress parsed) &&
                !IPAddress.IsLoopback(parsed))
            {
                error = "Turn off Editor Preview before connecting to a robot.";
                return false;
            }
#endif
            if (!_transport.ConnectTo(address, targetPort, Now, out error)) return false;
            robotAddress = address;
            port = targetPort;
            input?.Invalidate();
            networkEnabled = true;
            return true;
        }

        public void DisconnectSession()
        {
            networkEnabled = false;
            _transport.Disconnect(Now);
            input?.Invalidate();
        }

        public void SetArmInput(bool grabbed, bool valid, ArmPiCartesianTarget target)
        {
            _transport.SetArmInput(grabbed, valid && CanMove, target, Now);
        }

        public void SetJointInput(bool grabbed, bool valid, ArmPiJointTarget target) =>
            _transport.SetJointInput(grabbed, valid && CanMove, target, Now);

        public void SetExternalMotionBlocked(bool blocked)
        {
            if (ExternalMotionBlocked == blocked) return;
            ExternalMotionBlocked = blocked;
            if (blocked)
            {
                input?.Invalidate();
                _transport.RequestNeutralAll(Now);
            }
        }

        public void EmergencyStop()
        {
            _transport.EmergencyStop(Now);
            input?.Invalidate();
        }

        public bool ClearEmergency() => _transport.ClearEmergency(Now);
        private bool CanMove => !_paused && _focused && !ExternalMotionBlocked;
        private void RequestBaseNeutral() => _transport.RequestNeutral(ArmPiChannel.Base, Now);

        private void OnEnable()
        {
            if (input != null) input.NeutralRequested += RequestBaseNeutral;
            _transport.Resume(Now);
        }

        private void Update()
        {
            if (!networkEnabled)
            {
                if (_transport.Enabled) _transport.Disconnect(Now);
                return;
            }
            bool valid = CanMove && input != null && input.ControlActive;
#if UNITY_EDITOR
            if (input != null && input.editorPreview &&
                (!IPAddress.TryParse(robotAddress, out IPAddress address) || !IPAddress.IsLoopback(address))) valid = false;
#endif
            Vector2 axes = input != null ? input.Axes : Vector2.zero;
            float scale = float.IsNaN(speedScale) || float.IsInfinity(speedScale) ? 0 : Mathf.Clamp01(speedScale);
            // Preserve the existing two-axis console. A lateral input binding is a separate user decision.
            _transport.SetBaseInput(input != null && input.Grabbed, valid, axes.x * scale, 0, axes.y * scale, Now);
            _transport.Tick(Now);
        }

        private void OnApplicationPause(bool paused)
        {
            _paused = paused;
            if (paused) { input?.Invalidate(); _transport.RequestNeutralAll(Now); }
        }

        private void OnApplicationFocus(bool focused)
        {
            _focused = focused;
            if (!focused) { input?.Invalidate(); _transport.RequestNeutralAll(Now); }
        }

        private void OnDisable()
        {
            if (input != null) input.NeutralRequested -= RequestBaseNeutral;
            input?.Invalidate();
            _transport.Suspend(Now);
        }

        private void OnApplicationQuit() => _transport.Disconnect(Now);
        private void OnDestroy() => _transport.Disconnect(Now);
    }
}
