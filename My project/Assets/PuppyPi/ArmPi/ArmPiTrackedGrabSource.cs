using Oculus.Interaction;
using Oculus.Interaction.HandGrab;
using Oculus.Interaction.Input;
using UnityEngine;

namespace PuppyPi
{
    public static class ArmPiTrackedGrabSource
    {
        public static bool TryGetPose(Component source, out Pose pose)
        {
            pose = Pose.identity;
            if (source == null || !source.gameObject.activeInHierarchy) return false;
            bool valid = false;
            if (source is HandGrabInteractor handGrab)
            {
                IHand hand = handGrab.Hand;
                valid = handGrab.isActiveAndEnabled && hand != null && hand.IsConnected && hand.IsTrackedDataValid &&
                    hand.IsHighConfidence && hand.GetRootPose(out pose);
            }
            else if (source is GrabInteractor grab && grab.isActiveAndEnabled)
            {
                ControllerSelector selector = grab.GetComponentInChildren<ControllerSelector>();
                IController controller = selector != null ? selector.Controller : null;
                valid = controller != null && controller.IsConnected && controller.IsPoseValid && controller.TryGetPose(out pose);
            }
            Vector3 p = pose.position;
            Quaternion q = pose.rotation;
            float squaredNorm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (!valid || !Finite(p.x) || !Finite(p.y) || !Finite(p.z) ||
                !Finite(q.x) || !Finite(q.y) || !Finite(q.z) || !Finite(q.w) ||
                !Finite(squaredNorm) || squaredNorm < 1e-10f) return false;
            pose.rotation = q.normalized;
            return Finite(pose.rotation.x) && Finite(pose.rotation.y) && Finite(pose.rotation.z) && Finite(pose.rotation.w);
        }

        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
