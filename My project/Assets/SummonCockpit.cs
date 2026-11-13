using UnityEngine;

[DefaultExecutionOrder(100)]
public class SummonCockpit : MonoBehaviour
{
    [Header("연결할 부품들")]
    public Transform headCamera;
    public Transform cockpitBase;
    public PuppyPi.ArmPiRobotController workspaceController;

    [Header("머리 기준 배치 (미터)")]
    public float distanceForward = 0.30f;
    public float distanceDown = 0.45f;
    public Vector3 authoredTiltEulerDegrees = new Vector3(-90, 0, 0);
    public float facingYawDegrees = 180;
    public bool placeWhenTrackingReady = true;
    public bool InitialPlacementComplete => _initialPlacementComplete;

    private bool _initialPlacementComplete;
    private bool _recenterPending;
    private int _trackedFrames;
    private OVRDisplay _display;

    private void OnEnable() => SubscribeDisplay();

    private void SubscribeDisplay() => AttachDisplay(OVRManager.display);

    private void AttachDisplay(OVRDisplay display)
    {
        if (_display == display) return;
        if (_display != null) _display.RecenteredPose -= RequestRecenter;
        _display = display;
        if (_display != null) _display.RecenteredPose += RequestRecenter;
    }

    private void OnDisable()
    {
        if (_display != null) _display.RecenteredPose -= RequestRecenter;
        _display = null;
        if (_recenterPending && workspaceController != null) workspaceController.SetWorkspaceRecenterPending(false);
        _recenterPending = false;
        _trackedFrames = 0;
    }

    private void Update()
    {
        SubscribeDisplay();
        if (OVRInput.GetDown(OVRInput.Button.One, OVRInput.Controller.RTouch)) Summon();
    }

    private void LateUpdate()
    {
        if (!_recenterPending && (!placeWhenTrackingReady || _initialPlacementComplete)) return;
        bool tracked = OVRManager.isHmdPresent &&
            OVRPlugin.GetNodePositionTracked(OVRPlugin.Node.EyeCenter) &&
            OVRPlugin.GetNodeOrientationTracked(OVRPlugin.Node.EyeCenter);
        TryInitialPlacement(tracked);
    }

    // Wait past startup's untracked camera origin. Tracking recovery after this
    // first placement never moves a console the user has deliberately positioned.
    public bool TryInitialPlacement(bool headTracked)
    {
        if (!_recenterPending && (!placeWhenTrackingReady || _initialPlacementComplete)) return false;
        if (!headTracked || !TryGetTargetPose(out _))
        {
            _trackedFrames = 0;
            return false;
        }
        if (++_trackedFrames < 3) return false;
        return TrySummon();
    }

    // Meta's system hand/controller recenter changes the tracking origin first.
    // Stop held inputs immediately, then use the updated head pose after settling.
    public void RequestRecenter()
    {
        _recenterPending = true;
        _trackedFrames = 0;
        if (cockpitBase != null)
        {
            cockpitBase.GetComponent<PuppyPi.BallGripInput>()?.Invalidate();
            cockpitBase.GetComponent<PuppyPi.PuppyPiCockpitPlacement>()?.CancelGrab();
        }
        if (workspaceController != null)
        {
            workspaceController.SetWorkspaceRecenterPending(true);
            workspaceController.modelPlacement?.CancelGrab();
            workspaceController.InvalidateMotionForModelPlacement("Tracking origin recentered; release and grab again");
        }
    }

    public bool TryGetTargetPose(out Pose target)
    {
        target = Pose.identity;
        if (headCamera == null || !headCamera.gameObject.activeInHierarchy || cockpitBase == null || !Finite(headCamera.position) ||
            !ValidRotation(headCamera.rotation) || !Finite(authoredTiltEulerDegrees) || !Finite(facingYawDegrees) ||
            !Finite(distanceForward) || distanceForward < 0 || !Finite(distanceDown) || distanceDown < 0) return false;
        if (!PuppyPi.ArmPiModelPlacement.TryGetHeadFrame(headCamera, out Vector3 origin, out Vector3 forward, out _)) return false;
        Vector3 position = origin + forward * distanceForward - Vector3.up * distanceDown;
        Quaternion rotation = Quaternion.LookRotation(forward, Vector3.up) *
            Quaternion.Euler(0, facingYawDegrees, 0) * Quaternion.Euler(authoredTiltEulerDegrees);
        if (!Finite(position) || !ValidRotation(rotation)) return false;
        target = new Pose(position, rotation.normalized);
        return true;
    }

    public void Summon() => TrySummon();

    public bool TrySummon()
    {
        if (!TryGetTargetPose(out Pose target)) return false;
        var input = cockpitBase.GetComponent<PuppyPi.BallGripInput>();
        input?.Invalidate();
        var placement = cockpitBase.GetComponent<PuppyPi.PuppyPiCockpitPlacement>();
        if (placement != null)
        {
            placement.CancelGrab();
            if (!placement.MoveTo(target)) return false;
        }
        else
        {
            Vector3 oldPosition = cockpitBase.position;
            Quaternion delta = target.rotation * Quaternion.Inverse(cockpitBase.rotation);
            var bodies = cockpitBase.GetComponentsInChildren<Rigidbody>(true);
            var positions = new Vector3[bodies.Length];
            var rotations = new Quaternion[bodies.Length];
            for (int i = 0; i < bodies.Length; i++)
            {
                positions[i] = bodies[i].position;
                rotations[i] = bodies[i].rotation;
            }
            cockpitBase.SetPositionAndRotation(target.position, target.rotation);
            for (int i = 0; i < bodies.Length; i++)
            {
                bodies[i].position = target.position + delta * (positions[i] - oldPosition);
                bodies[i].rotation = delta * rotations[i];
                if (!bodies[i].isKinematic)
                {
                    bodies[i].linearVelocity = Vector3.zero;
                    bodies[i].angularVelocity = Vector3.zero;
                }
            }
            Physics.SyncTransforms();
        }
        _initialPlacementComplete = true;
        _recenterPending = false;
        _trackedFrames = 0;
        if (workspaceController != null) workspaceController.RecenterWorkspace(headCamera);
        return true;
    }

    private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    private static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
    private static bool ValidRotation(Quaternion value)
    {
        float squared = value.x * value.x + value.y * value.y + value.z * value.z + value.w * value.w;
        return Finite(value.x) && Finite(value.y) && Finite(value.z) && Finite(value.w) &&
            Finite(squared) && squared > 1e-10f;
    }
}
