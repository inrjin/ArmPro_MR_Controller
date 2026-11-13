using System;

namespace PuppyPi
{
    public enum ArmPiCartesianTargetPolicy { LocalValidated, RobotNearest }

    // Grab-relative Cartesian targets in the arm anchor's local Unity frame.
    // visualScale is applied once here; callers must not also divide by ModelRoot scale.
    // The robot remains responsible for motion interpolation, speed limits and hardware validation.
    public sealed class ArmPiGrabMapping
    {
        public bool Begun { get; private set; }
        public ArmPiCartesianTarget Target { get; private set; }
        public ArmPiCartesianTarget LastValid => Target;
        public ArmPiCartesianTarget Candidate { get; private set; }
        public bool HasCandidate { get; private set; }
        public bool Constrained { get; private set; }

        private ArmPiVector3 _initialHand;
        private double _initialHandPitch;
        private double _visualScale;
        private ArmPiCartesianTarget _initialTarget;
        private readonly double[] _joints = new double[4];
        private string _constraintReason;

        public bool Begin(ArmPiVector3 handLocalUnity, double handPitch,
            ArmPiCartesianTarget reported, double visualScale)
        {
            End();
            if (!handLocalUnity.IsFinite || !Angle(handPitch) || !Pose(reported) ||
                !ArmPiV3Constants.Finite(visualScale) || visualScale <= 0) return false;
            _initialHand = handLocalUnity;
            _initialHandPitch = handPitch;
            _initialTarget = reported;
            _visualScale = visualScale;
            Target = Candidate = reported;
            HasCandidate = true;
            Begun = true;
            return true;
        }

        public bool TryUpdate(ArmPiVector3 currentHandLocalUnity, double currentHandPitch, double gripper,
            ArmPiKinematics kinematics, ArmPiWorkspace workspace,
            out ArmPiCartesianTarget target, out string reason)
        {
            Constrained = false;
            _constraintReason = null;
            target = Target;
            HasCandidate = false;
            if (!Begun) { reason = "not_grabbed"; return false; }
            if (!currentHandLocalUnity.IsFinite || !Angle(currentHandPitch))
            { reason = "invalid_pose"; return false; }
            if (!ArmPiV3Constants.Finite(gripper) || gripper < 0 || gripper > 1)
            { reason = "invalid_gripper"; return false; }

            ArmPiVector3 displacement = ArmPiFrames.RosFromUnity(currentHandLocalUnity - _initialHand) * (1 / _visualScale);
            var position = new ArmPiVector3(_initialTarget.X, _initialTarget.Y, _initialTarget.Z) + displacement;
            double pitchDifference = currentHandPitch - _initialHandPitch;
            if (pitchDifference > Math.PI) pitchDifference -= 2 * Math.PI;
            else if (pitchDifference < -Math.PI) pitchDifference += 2 * Math.PI;
            double pitch = _initialTarget.Pitch + pitchDifference;
            if (!position.IsFinite || !ArmPiV3Constants.Finite(pitch))
            { reason = "invalid_pose"; return false; }
            Candidate = new ArmPiCartesianTarget(position.X, position.Y, position.Z, pitch, gripper);
            HasCandidate = true;
            if (!Angle(pitch)) { reason = "pitch_limit"; return false; }
            if (!ValidWorkspace(workspace)) { reason = "invalid_workspace"; return false; }
            if (!workspace.Contains(position)) { reason = "workspace_limit"; return false; }
            if (kinematics == null || !kinematics.Valid) { reason = "invalid_kinematics"; return false; }
            ArmPiIkStatus status = kinematics.Inverse(position.X, position.Y, position.Z, pitch, _joints);
            if (status != ArmPiIkStatus.Ok)
            {
                reason = status == ArmPiIkStatus.JointLimit ? "joint_limit" : "ik_unreachable";
                return false;
            }
            Target = Candidate;
            target = Target;
            reason = "ok";
            return true;
        }

        // Robot nearest policy (upstream 4ab02ad): preserve the requested Cartesian
        // pose. The receiver owns projection to its calibrated reachable envelope.
        // A local prediction must never silently replace this wire request.
        public bool TryUpdateRequested(ArmPiVector3 currentHandLocalUnity, double currentHandPitch, double gripper,
            out ArmPiCartesianTarget target, out string reason)
        {
            target = Target;
            Constrained = false;
            _constraintReason = null;
            HasCandidate = false;
            if (!Begun) { reason = "not_grabbed"; return false; }
            if (!currentHandLocalUnity.IsFinite || !Angle(currentHandPitch))
            { reason = "invalid_pose"; return false; }
            if (!ArmPiV3Constants.Finite(gripper) || gripper < 0 || gripper > 1)
            { reason = "invalid_gripper"; return false; }
            ArmPiVector3 displacement = ArmPiFrames.RosFromUnity(currentHandLocalUnity - _initialHand) * (1 / _visualScale);
            ArmPiVector3 position = new ArmPiVector3(_initialTarget.X, _initialTarget.Y, _initialTarget.Z) + displacement;
            double delta = currentHandPitch - _initialHandPitch;
            if (delta > Math.PI) delta -= 2 * Math.PI;
            else if (delta < -Math.PI) delta += 2 * Math.PI;
            double pitch = _initialTarget.Pitch + delta;
            if (!position.IsFinite || !ArmPiV3Constants.Finite(pitch))
            { reason = "invalid_pose"; return false; }
            Candidate = new ArmPiCartesianTarget(position.X, position.Y, position.Z, pitch, gripper);
            HasCandidate = true;
            Target = target = new ArmPiCartesianTarget(position.X, position.Y, position.Z,
                Clamp(pitch, -Math.PI, Math.PI), gripper);
            // This is a protocol angle bound, not a local robot workspace/IK gate.
            if (!Angle(pitch))
            {
                _initialHandPitch = currentHandPitch;
                _initialTarget.Pitch = target.Pitch;
            }
            reason = "ok";
            return true;
        }

        // Geometric limits constrain this gesture rather than requiring a new
        // grab. Invalid input/configuration still fails closed. The receiver
        // remains responsible for its continuous path and hardware checks.
        public bool TryUpdateConstrained(ArmPiVector3 currentHandLocalUnity, double currentHandPitch, double gripper,
            ArmPiKinematics kinematics, ArmPiWorkspace workspace,
            out ArmPiCartesianTarget target, out string reason)
        {
            bool wasConstrained = Constrained;
            string previousReason = _constraintReason;
            Constrained = false;
            _constraintReason = null;
            target = Target;
            HasCandidate = false;
            if (!Begun) { reason = "not_grabbed"; return false; }
            if (!currentHandLocalUnity.IsFinite || !Angle(currentHandPitch))
            { reason = "invalid_pose"; return false; }
            if (!ArmPiV3Constants.Finite(gripper) || gripper < 0 || gripper > 1)
            { reason = "invalid_gripper"; return false; }
            if (!ValidWorkspace(workspace)) { reason = "invalid_workspace"; return false; }
            if (kinematics == null || !kinematics.Valid) { reason = "invalid_kinematics"; return false; }

            ArmPiVector3 displacement = ArmPiFrames.RosFromUnity(currentHandLocalUnity - _initialHand) * (1 / _visualScale);
            var position = new ArmPiVector3(_initialTarget.X, _initialTarget.Y, _initialTarget.Z) + displacement;
            double pitchDifference = currentHandPitch - _initialHandPitch;
            if (pitchDifference > Math.PI) pitchDifference -= 2 * Math.PI;
            else if (pitchDifference < -Math.PI) pitchDifference += 2 * Math.PI;
            double pitch = _initialTarget.Pitch + pitchDifference;
            if (!position.IsFinite || !ArmPiV3Constants.Finite(pitch))
            { reason = "invalid_pose"; return false; }
            Candidate = new ArmPiCartesianTarget(position.X, position.Y, position.Z, pitch, gripper);
            HasCandidate = true;
            if (!ValidatePoint(Target, kinematics, workspace, out string startReason))
            {
                reason = startReason == "invalid_kinematics" ? startReason : "invalid_start_target";
                return false;
            }

            var requested = new ArmPiCartesianTarget(
                Clamp(position.X, workspace.XMin, workspace.XMax),
                Clamp(position.Y, workspace.YMin, workspace.YMax),
                Clamp(position.Z, workspace.ZMin, workspace.ZMax), Clamp(pitch, -Math.PI, Math.PI), gripper);
            reason = !Angle(pitch) ? "pitch_limit" :
                !workspace.Contains(position) ? "workspace_limit" : "ok";
            double dx = requested.X - Target.X, dy = requested.Y - Target.Y,
                dz = requested.Z - Target.Z, dp = requested.Pitch - Target.Pitch;
            if (!ArmPiV3Constants.Finite(dx) || !ArmPiV3Constants.Finite(dy) ||
                !ArmPiV3Constants.Finite(dz) || !ArmPiV3Constants.Finite(dp))
            { reason = "invalid_pose"; return false; }

            // Check intermediate points even if the requested endpoint is valid.
            // Nominal 2 mm / .02 rad spacing is capped at 64 checks per update.
            double steps = Math.Max(Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz))) / .002, Math.Abs(dp) / .02);
            int samples = (int)Math.Ceiling(Clamp(steps, 4, 64));
            ArmPiCartesianTarget accepted = new ArmPiCartesianTarget(Target.X, Target.Y, Target.Z, Target.Pitch, gripper);
            double validT = 0;
            for (int i = 1; i <= samples; i++)
            {
                double t = (double)i / samples;
                ArmPiCartesianTarget sample = Interpolate(Target, requested, t, gripper);
                if (ValidatePoint(sample, kinematics, workspace, out string sampleReason))
                {
                    accepted = sample;
                    validT = t;
                    continue;
                }
                if (!Geometric(sampleReason)) { reason = sampleReason; return false; }
                reason = sampleReason;
                double invalidT = t;
                for (int iteration = 0; iteration < 18; iteration++)
                {
                    double middle = (validT + invalidT) / 2;
                    sample = Interpolate(Target, requested, middle, gripper);
                    if (ValidatePoint(sample, kinematics, workspace, out sampleReason))
                    {
                        accepted = sample;
                        validT = middle;
                    }
                    else
                    {
                        if (!Geometric(sampleReason)) { reason = sampleReason; return false; }
                        invalidT = middle;
                    }
                }
                break;
            }

            bool stationary = Candidate.X == Target.X && Candidate.Y == Target.Y &&
                Candidate.Z == Target.Z && Candidate.Pitch == Target.Pitch;
            if (reason == "ok" && wasConstrained && stationary) reason = previousReason;
            Target = target = accepted;
            Constrained = reason != "ok";
            if (Constrained)
            {
                _constraintReason = reason;
                // Clutch away rejected travel. A millimetre inward or sideways
                // responds immediately instead of first undoing prior overshoot.
                _initialHand = currentHandLocalUnity;
                _initialHandPitch = currentHandPitch;
                _initialTarget = accepted;
            }
            return true;
        }

        public void End()
        {
            Begun = false;
            HasCandidate = false;
            Constrained = false;
            _constraintReason = null;
        }

        private bool ValidatePoint(ArmPiCartesianTarget value, ArmPiKinematics kinematics,
            ArmPiWorkspace workspace, out string reason)
        {
            if (!Pose(value)) { reason = "invalid_pose"; return false; }
            if (!workspace.Contains(new ArmPiVector3(value.X, value.Y, value.Z)))
            { reason = "workspace_limit"; return false; }
            ArmPiIkStatus status = kinematics.Inverse(value.X, value.Y, value.Z, value.Pitch, _joints);
            if (status == ArmPiIkStatus.Invalid) { reason = "invalid_kinematics"; return false; }
            if (status != ArmPiIkStatus.Ok)
            {
                reason = status == ArmPiIkStatus.JointLimit ? "joint_limit" : "ik_unreachable";
                return false;
            }
            reason = "ok";
            return true;
        }

        private static ArmPiCartesianTarget Interpolate(ArmPiCartesianTarget from, ArmPiCartesianTarget to,
            double t, double gripper) => new ArmPiCartesianTarget(from.X + (to.X - from.X) * t,
                from.Y + (to.Y - from.Y) * t, from.Z + (to.Z - from.Z) * t,
                from.Pitch + (to.Pitch - from.Pitch) * t, gripper);

        private static bool Geometric(string reason) => reason == "workspace_limit" || reason == "pitch_limit" ||
            reason == "joint_limit" || reason == "ik_unreachable";
        private static double Clamp(double value, double lower, double upper) => Math.Max(lower, Math.Min(upper, value));

        // r_joint is radians derived from servo ID 1, not the v3 0..1 gripper value.
        // Defaults match the recorded robot config; recalibrated endpoints must be supplied explicitly.
        public static bool TryGripperFraction(double rJointRad, out double fraction) =>
            TryGripperFraction(rJointRad, 75, 450, out fraction);

        public static bool TryGripperFraction(double rJointRad, int openServo, int closeServo, out double fraction)
        {
            fraction = 0;
            if (!ArmPiV3Constants.Finite(rJointRad) || openServo < 0 || openServo > 1000 ||
                closeServo < 0 || closeServo > 1000 || openServo == closeServo) return false;
            double servo = 500 + rJointRad * (750 / Math.PI);
            if (!ArmPiV3Constants.Finite(servo) || servo < -1e-9 || servo > 1000 + 1e-9) return false;
            servo = Math.Max(0, Math.Min(1000, Math.Round(servo, MidpointRounding.ToEven)));
            fraction = Math.Max(0, Math.Min(1, (servo - openServo) / (closeServo - openServo)));
            return true;
        }

        private static bool Pose(ArmPiCartesianTarget target) =>
            ArmPiV3Constants.Finite(target.X) && ArmPiV3Constants.Finite(target.Y) &&
            ArmPiV3Constants.Finite(target.Z) && Angle(target.Pitch) &&
            ArmPiV3Constants.Finite(target.Gripper) && target.Gripper >= 0 && target.Gripper <= 1;

        private static bool Angle(double value) => ArmPiV3Constants.Finite(value) && value >= -Math.PI && value <= Math.PI;

        private static bool ValidWorkspace(ArmPiWorkspace value) =>
            ArmPiV3Constants.Finite(value.XMin) && ArmPiV3Constants.Finite(value.XMax) && value.XMin <= value.XMax &&
            ArmPiV3Constants.Finite(value.YMin) && ArmPiV3Constants.Finite(value.YMax) && value.YMin <= value.YMax &&
            ArmPiV3Constants.Finite(value.ZMin) && ArmPiV3Constants.Finite(value.ZMax) && value.ZMin <= value.ZMax;
    }
}
