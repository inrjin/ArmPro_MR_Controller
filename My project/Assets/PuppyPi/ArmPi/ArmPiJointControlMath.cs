using System;

namespace PuppyPi
{
    public static class ArmPiJointControlMath
    {
        // Quaternion twist is usable even when the grabbed point lies on the rotation axis.
        public static bool TryTwist(ArmPiQuaternion delta, ArmPiVector3 axis, out double radians)
        {
            radians = 0;
            double length = axis.Length;
            double norm = Math.Sqrt(delta.X * delta.X + delta.Y * delta.Y + delta.Z * delta.Z + delta.W * delta.W);
            if (!axis.IsFinite || !ArmPiV3Constants.Finite(length) || length < 1e-12 ||
                !ArmPiV3Constants.Finite(norm) || norm < 1e-12) return false;
            double projected = (delta.X * axis.X + delta.Y * axis.Y + delta.Z * axis.Z) / length;
            if (projected * projected + delta.W * delta.W < 1e-16) return false;
            radians = Wrap(2 * Math.Atan2(projected, delta.W));
            return ArmPiV3Constants.Finite(radians);
        }

        public static double Wrap(double angle) => Math.Atan2(Math.Sin(angle), Math.Cos(angle));
        public static double Unwrap(double previous, double currentWrapped) => previous + Wrap(currentWrapped - Wrap(previous));

        public static bool Validate(ArmPiJointTarget target, ArmPiKinematics kinematics, ArmPiWorkspace workspace, out string reason)
        {
            reason = "invalid_joint_target";
            if (kinematics == null || !kinematics.Valid || !ArmPiV3Constants.Finite(target.Gripper) ||
                target.Gripper < 0 || target.Gripper > 1) return false;
            double[] q = target.Positions;
            for (int i = 0; i < q.Length; i++)
                if (!ArmPiV3Constants.Finite(q[i]) || q[i] < kinematics.JointMin[i] || q[i] > kinematics.JointMax[i])
                { reason = "joint_limit"; return false; }
            double elbow = Math.Abs((q[2] - kinematics.JointOffsets[2]) / kinematics.JointSigns[2]);
            if (elbow < kinematics.MinElbowBend) { reason = "elbow_bend_limit"; return false; }
            ArmPiVector3[] points = kinematics.LinkPoints(q);
            if (!workspace.Contains(points[points.Length - 1])) { reason = "workspace_limit"; return false; }
            if (points[2].Z < kinematics.MinWristHeight || points[3].Z < kinematics.MinWristHeight)
            { reason = "link_floor_limit"; return false; }
            // These FK envelopes do not establish mesh-to-mesh or real-world collision safety.
            reason = "ok";
            return true;
        }
    }
}
