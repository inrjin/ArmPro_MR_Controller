// Adapted from Ksyear/ArmPro_Cpp_ROS2, feat/arm-target-nearest-logind (Apache-2.0).
// Copyright 2026 ArmPro_Cpp_ROS2 contributors. See LICENSE.txt and NOTICE.txt.
// clients/vr_handoff/ArmPiV3Messages.cs blob d5fdfdd5264b1bf7abd4c5592c5df2cd3897edc1
// ros2_ws/src/armpi_kinematics/include/armpi_kinematics/reachability.hpp blob c37a7f1f63ef72fc6cba09133967714d47fb0974
// ros2_ws/src/armpi_kinematics/src/reachability.cpp blob 5e5c42bd2e090955190fb370c34cf813df1f139c
// https://github.com/Ksyear/ArmPro_Cpp_ROS2/tree/feat/arm-target-nearest-logind
// Modified 2026-11-12: PuppyPi types, input/option validation and bounded search work.

using System;

namespace PuppyPi
{
    // Mirrors the robot's nearest policy; this is not a collision checker or a
    // globally nearest Euclidean solution. Existing robot geometry is unchanged.
    public sealed class ArmPiTargetProjector
    {
        public const int AdjustBox = 1, AdjustPitch = 2, AdjustPosition = 4;
        public const int MaximumIkChecks = 32768;
        public ArmPiKinematics Kinematics;
        public ArmPiWorkspace Box;
        public double MaxPitchChange = Math.PI / 2;
        public double PitchStep = Math.PI / 180;
        public double PitchMin = -Math.PI / 2;
        public double PitchMax = Math.PI / 6;
        public bool AllowPositionChange = true;
        public int BisectIterations = 14;
        private const double Epsilon = 1e-9;
        private readonly double[] _joints = new double[4];

        public ArmPiTargetProjector(ArmPiKinematics kinematics, ArmPiWorkspace box)
        { Kinematics = kinematics; Box = box; }

        public bool Validate(out string error)
        {
            error = "";
            if (!ValidGeometry()) error = "invalid_geometry";
            else if (!Finite(MaxPitchChange) || MaxPitchChange < 0 || MaxPitchChange > Math.PI ||
                !Finite(PitchStep) || PitchStep < 1e-4 || PitchStep > .5 ||
                !Finite(PitchMin) || !Finite(PitchMax) || PitchMin >= PitchMax ||
                PitchMin < -Math.PI || PitchMax > Math.PI || BisectIterations < 1 || BisectIterations > 40)
                error = "invalid_options";
            else
            {
                // Validate before division/casting/looping. Include both pitch
                // directions, the cap endpoint, anchor fallback and every bisect.
                double samples = Math.Floor(MaxPitchChange / PitchStep + Epsilon) + 1;
                double budget = (2 * samples + 2) * (AllowPositionChange ? BisectIterations + 1 : 1) + 2;
                if (budget > MaximumIkChecks) error = "search_budget_exceeded";
            }
            return error.Length == 0;
        }

        public bool Reachable(ArmPiCartesianTarget target) => ValidGeometry() && PoseFinite(target) &&
            Box.Contains(new ArmPiVector3(target.X, target.Y, target.Z)) && IkOk(target.X, target.Y, target.Z, target.Pitch);

        public bool Project(ArmPiCartesianTarget target, ArmPiCartesianTarget? anchor,
            out ArmPiCartesianTarget result, out int adjust)
        {
            result = target; adjust = 0;
            if (!Validate(out _) || !PoseFinite(target) || !Finite(target.Gripper) || target.Gripper < 0 || target.Gripper > 1)
                return false;
            var point = new ArmPiCartesianTarget(Clamp(target.X, Box.XMin, Box.XMax),
                Clamp(target.Y, Box.YMin, Box.YMax), Clamp(target.Z, Box.ZMin, Box.ZMax), target.Pitch, target.Gripper);
            if (point.X != target.X || point.Y != target.Y || point.Z != target.Z) adjust |= AdjustBox;
            if (IkOk(point.X, point.Y, point.Z, point.Pitch)) { result = point; return true; }
            double? prefer = anchor.HasValue && Finite(anchor.Value.Pitch) ? anchor.Value.Pitch : (double?)null;
            if (FindPitch(point.X, point.Y, point.Z, point.Pitch, prefer, null, out double pitch))
            {
                result = new ArmPiCartesianTarget(point.X, point.Y, point.Z, pitch, target.Gripper);
                adjust |= AdjustPitch;
                return true;
            }
            if (!AllowPositionChange || !anchor.HasValue || !Reachable(anchor.Value)) return false;
            ArmPiCartesianTarget start = anchor.Value;
            var best = new ArmPiCartesianTarget(start.X, start.Y, start.Z, start.Pitch, target.Gripper);
            double lo = 0, hi = 1;
            for (int iteration = 0; iteration < BisectIterations; iteration++)
            {
                double fraction = (lo + hi) / 2;
                double x = start.X + fraction * (point.X - start.X);
                double y = start.Y + fraction * (point.Y - start.Y);
                double z = start.Z + fraction * (point.Z - start.Z);
                if (FindPitch(x, y, z, point.Pitch, prefer, start.Pitch, out pitch))
                {
                    lo = fraction;
                    best = new ArmPiCartesianTarget(x, y, z, pitch, target.Gripper);
                }
                else hi = fraction;
            }
            result = best;
            adjust |= AdjustPosition;
            if (best.Pitch != point.Pitch) adjust |= AdjustPitch;
            return Reachable(result);
        }

        private bool FindPitch(double x, double y, double z, double want, double? prefer, double? extra, out double pitch)
        {
            pitch = want;
            // The unchanged requested pitch is tried even outside PitchMin/Max.
            if (IkOk(x, y, z, want)) return true;
            if (MaxPitchChange > 0)
            {
                int count = (int)Math.Floor(MaxPitchChange / PitchStep + Epsilon);
                for (int i = 1; i <= count + 1; i++)
                {
                    double delta = i <= count ? i * PitchStep : MaxPitchChange;
                    if (i == count + 1 && Math.Abs(delta - count * PitchStep) < Epsilon) break;
                    double first = want - delta, second = want + delta;
                    if (prefer.HasValue && Math.Abs(second - prefer.Value) < Math.Abs(first - prefer.Value))
                    { double swap = first; first = second; second = swap; }
                    if (AllowedPitch(first) && IkOk(x, y, z, first)) { pitch = first; return true; }
                    if (AllowedPitch(second) && IkOk(x, y, z, second)) { pitch = second; return true; }
                }
            }
            // The original policy explicitly permits the exact valid anchor
            // pitch as the last fallback, outside the sampled range/change cap.
            if (extra.HasValue && Finite(extra.Value) && IkOk(x, y, z, extra.Value))
            { pitch = extra.Value; return true; }
            return false;
        }

        private bool AllowedPitch(double value) => value >= PitchMin - Epsilon && value <= PitchMax + Epsilon;
        private bool IkOk(double x, double y, double z, double pitch) => pitch >= -Math.PI && pitch <= Math.PI &&
            Kinematics.Inverse(x, y, z, pitch, _joints) == ArmPiIkStatus.Ok;

        private bool ValidGeometry() => Kinematics != null && Kinematics.Valid &&
            Interval(Box.XMin, Box.XMax) && Interval(Box.YMin, Box.YMax) && Interval(Box.ZMin, Box.ZMax);
        private static bool Interval(double min, double max) => Finite(min) && Finite(max) && min < max && Finite(max - min);
        private static bool PoseFinite(ArmPiCartesianTarget value) => Finite(value.X) && Finite(value.Y) && Finite(value.Z) &&
            Finite(value.Pitch) && value.Pitch >= -Math.PI && value.Pitch <= Math.PI;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static double Clamp(double value, double min, double max) => Math.Max(min, Math.Min(max, value));
    }
}
