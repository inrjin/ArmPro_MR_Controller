// Adapted from ArmPro_Cpp_ROS2 armpi_kinematics and clients/vr_handoff,
// commit 942a6feddd10eeabee421048f3e411d14b81d9a4 (Apache-2.0).
// Copyright 2026 ArmPro_Cpp_ROS2 contributors. See LICENSE.txt and NOTICE.txt.
// Modified 2026-11-04: Unity-independent types, full sign/offset calibration,
// bounded input validation and link points for a read-only schematic.

using System;

namespace PuppyPi
{
    [Serializable]
    public struct ArmPiVector3
    {
        public double X, Y, Z;
        public ArmPiVector3(double x, double y, double z) { X = x; Y = y; Z = z; }
        public bool IsFinite => ArmPiV3Constants.Finite(X) && ArmPiV3Constants.Finite(Y) && ArmPiV3Constants.Finite(Z);
        public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);
        public static ArmPiVector3 operator +(ArmPiVector3 a, ArmPiVector3 b) => new ArmPiVector3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static ArmPiVector3 operator -(ArmPiVector3 a, ArmPiVector3 b) => new ArmPiVector3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static ArmPiVector3 operator *(ArmPiVector3 a, double scale) => new ArmPiVector3(a.X * scale, a.Y * scale, a.Z * scale);
    }

    [Serializable]
    public struct ArmPiQuaternion
    {
        public double X, Y, Z, W;
        public ArmPiQuaternion(double x, double y, double z, double w) { X = x; Y = y; Z = z; W = w; }

        public static ArmPiQuaternion AxisAngle(ArmPiVector3 axis, double angle)
        {
            double length = axis.Length;
            if (!axis.IsFinite || !ArmPiV3Constants.Finite(angle) || !ArmPiV3Constants.Finite(length) || length < 1e-12)
                throw new ArgumentException("A finite nonzero axis and angle are required.");
            double sine = Math.Sin(angle / 2) / length;
            return new ArmPiQuaternion(axis.X * sine, axis.Y * sine, axis.Z * sine, Math.Cos(angle / 2));
        }

        // The caller supplies a unit quaternion, as Unity Transform rotations do.
        public ArmPiVector3 Rotate(ArmPiVector3 value)
        {
            double tx = 2 * (Y * value.Z - Z * value.Y);
            double ty = 2 * (Z * value.X - X * value.Z);
            double tz = 2 * (X * value.Y - Y * value.X);
            return new ArmPiVector3(value.X + W * tx + Y * tz - Z * ty,
                value.Y + W * ty + Z * tx - X * tz, value.Z + W * tz + X * ty - Y * tx);
        }
    }

    public static class ArmPiFrames
    {
        // Arm anchor only: Unity +Z forward, +Y up, +X right. Units remain metres.
        public static ArmPiVector3 RosFromUnity(ArmPiVector3 value) => new ArmPiVector3(value.Z, -value.X, value.Y);
        public static ArmPiVector3 UnityFromRos(ArmPiVector3 value) => new ArmPiVector3(-value.Y, value.Z, value.X);
        public static ArmPiQuaternion RosFromUnity(ArmPiQuaternion value) => new ArmPiQuaternion(-value.Z, value.X, -value.Y, value.W);
        public static ArmPiQuaternion UnityFromRos(ArmPiQuaternion value) => new ArmPiQuaternion(value.Y, -value.Z, -value.X, value.W);

        public static ArmPiVector3 ModelLocalFromRos(ArmPiVector3 metres, double visualScale)
        {
            CheckScale(visualScale);
            return UnityFromRos(metres) * visualScale;
        }

        public static ArmPiVector3 RosFromModelLocal(ArmPiVector3 displayPosition, double visualScale)
        {
            CheckScale(visualScale);
            return RosFromUnity(displayPosition * (1 / visualScale));
        }

        private static void CheckScale(double value)
        {
            if (!ArmPiV3Constants.Finite(value) || value <= 0) throw new ArgumentOutOfRangeException(nameof(value));
        }
    }

    public enum ArmPiIkStatus { Ok, OutOfReach, JointLimit, Invalid }

    [Serializable]
    public struct ArmPiWorkspace
    {
        public double XMin, XMax, YMin, YMax, ZMin, ZMax;
        public ArmPiWorkspace(double xMin, double xMax, double yMin, double yMax, double zMin, double zMax)
        { XMin = xMin; XMax = xMax; YMin = yMin; YMax = yMax; ZMin = zMin; ZMax = zMax; }
        public static ArmPiWorkspace RobotDefault => new ArmPiWorkspace(.05, .32, -.25, .25, -.08, .32);
        // This is only the receiver TCP box, not a collision or full-arm safety check.
        public bool Contains(ArmPiVector3 point) => point.IsFinite && point.X >= XMin && point.X <= XMax &&
            point.Y >= YMin && point.Y <= YMax && point.Z >= ZMin && point.Z <= ZMax;
    }

    // Existing robot math for joint1..4. joint5 roll and gripper are not IK variables.
    // Defaults match armpi_bringup/config/armpi.yaml at the recorded reference commit.
    [Serializable]
    public sealed class ArmPiKinematics
    {
        public const double Deg = Math.PI / 180;
        public double BaseHeight = .064605;
        public double UpperArm = .10048;
        public double Forearm = .094714;
        public double Hand = .16331;
        public double MinWristHeight;
        public double MinElbowBend = .05;
        // joint = sign * geometric_angle + offset, for every joint independently.
        public double[] JointSigns = { 1, 1, 1, 1 };
        public double[] JointOffsets = { 0, -Math.PI / 2, 0, 0 };
        public double[] JointMin = { -120 * Deg, -90 * Deg, -120 * Deg, -105 * Deg };
        public double[] JointMax = { 120 * Deg, 90 * Deg, 120 * Deg, 105 * Deg };

        public bool Valid
        {
            get
            {
                if (!ArmPiV3Constants.Finite(BaseHeight) || !Positive(UpperArm) || !Positive(Forearm) ||
                    !ArmPiV3Constants.Finite(Hand) || Hand < 0 || !ArmPiV3Constants.Finite(MinWristHeight) ||
                    !ArmPiV3Constants.Finite(MinElbowBend) || MinElbowBend < 0 ||
                    !Four(JointSigns) || !Four(JointOffsets) || !Four(JointMin) || !Four(JointMax)) return false;
                for (int i = 0; i < 4; i++)
                    if (!ArmPiV3Constants.Finite(JointSigns[i]) || JointSigns[i] == 0 ||
                        !ArmPiV3Constants.Finite(JointOffsets[i]) || !ArmPiV3Constants.Finite(JointMin[i]) ||
                        !ArmPiV3Constants.Finite(JointMax[i]) || JointMin[i] >= JointMax[i]) return false;
                return true;
            }
        }

        public ArmPiIkStatus Inverse(double x, double y, double z, double pitch, double[] joints)
        {
            if (!Valid || joints == null || joints.Length < 4 || !ArmPiV3Constants.Finite(x) ||
                !ArmPiV3Constants.Finite(y) || !ArmPiV3Constants.Finite(z) || !ArmPiV3Constants.Finite(pitch))
                return ArmPiIkStatus.Invalid;
            double radius = Hypot(x, y);
            double yaw = radius < 1e-9 ? 0 : Math.Atan2(y, x);
            double wristRadius = radius - Hand * Math.Cos(pitch);
            double wristZ = z - BaseHeight - Hand * Math.Sin(pitch);
            if (wristZ + BaseHeight < MinWristHeight - 1e-12) return ArmPiIkStatus.OutOfReach;
            double cosine = (wristRadius * wristRadius + wristZ * wristZ - UpperArm * UpperArm - Forearm * Forearm) /
                (2 * UpperArm * Forearm);
            if (!ArmPiV3Constants.Finite(cosine) || cosine > 1 + 1e-9 || cosine < -1 - 1e-9)
                return ArmPiIkStatus.OutOfReach;
            cosine = Math.Max(-1, Math.Min(1, cosine));
            double elbow = -Math.Acos(cosine); // The same single elbow-up branch as the receiver.
            if (-elbow < MinElbowBend) return ArmPiIkStatus.OutOfReach;
            double shoulder = Math.Atan2(wristZ, wristRadius) -
                Math.Atan2(Forearm * Math.Sin(elbow), UpperArm + Forearm * Math.Cos(elbow));
            double wrist = pitch - shoulder - elbow;
            double[] geometric = { yaw, shoulder, elbow, wrist };
            bool limited = false;
            for (int i = 0; i < 4; i++)
            {
                joints[i] = JointSigns[i] * geometric[i] + JointOffsets[i];
                if (!ArmPiV3Constants.Finite(joints[i]) || joints[i] < JointMin[i] - 1e-9 || joints[i] > JointMax[i] + 1e-9)
                    limited = true;
            }
            return limited ? ArmPiIkStatus.JointLimit : ArmPiIkStatus.Ok;
        }

        public ArmPiVector3 Forward(double[] joints, out double pitch)
        {
            double[] angles = Geometric(joints);
            double shoulder = angles[1], elbow = shoulder + angles[2];
            pitch = elbow + angles[3];
            double radius = UpperArm * Math.Cos(shoulder) + Forearm * Math.Cos(elbow) + Hand * Math.Cos(pitch);
            var point = new ArmPiVector3(radius * Math.Cos(angles[0]), radius * Math.Sin(angles[0]),
                BaseHeight + UpperArm * Math.Sin(shoulder) + Forearm * Math.Sin(elbow) + Hand * Math.Sin(pitch));
            if (!point.IsFinite || !ArmPiV3Constants.Finite(pitch)) throw new ArgumentException("Forward kinematics overflowed.");
            return point;
        }

        // ROS metre positions: arm origin, shoulder, elbow, wrist, and TCP.
        public ArmPiVector3[] LinkPoints(double[] joints)
        {
            double[] angles = Geometric(joints);
            double yaw = angles[0], shoulder = angles[1], elbow = shoulder + angles[2], pitch = elbow + angles[3];
            var origin = new ArmPiVector3(0, 0, 0);
            var basePoint = new ArmPiVector3(0, 0, BaseHeight);
            ArmPiVector3 upper = Segment(UpperArm, shoulder, yaw), lower = Segment(Forearm, elbow, yaw), hand = Segment(Hand, pitch, yaw);
            ArmPiVector3[] points = { origin, basePoint, basePoint + upper, basePoint + upper + lower, basePoint + upper + lower + hand };
            foreach (ArmPiVector3 point in points) if (!point.IsFinite) throw new ArgumentException("Link points overflowed.");
            return points;
        }

        private double[] Geometric(double[] joints)
        {
            if (!Valid || joints == null || joints.Length < 4) throw new ArgumentException("Valid geometry and four joint angles are required.");
            var result = new double[4];
            for (int i = 0; i < result.Length; i++)
            {
                if (!ArmPiV3Constants.Finite(joints[i])) throw new ArgumentException("Joint angles must be finite.");
                result[i] = (joints[i] - JointOffsets[i]) / JointSigns[i];
                if (!ArmPiV3Constants.Finite(result[i])) throw new ArgumentException("Joint conversion overflowed.");
            }
            return result;
        }

        private static ArmPiVector3 Segment(double length, double angle, double yaw) =>
            new ArmPiVector3(length * Math.Cos(angle) * Math.Cos(yaw), length * Math.Cos(angle) * Math.Sin(yaw), length * Math.Sin(angle));
        private static bool Positive(double value) => ArmPiV3Constants.Finite(value) && value > 0;
        private static bool Four(double[] value) => value != null && value.Length == 4;
        private static double Hypot(double x, double y)
        {
            double larger = Math.Max(Math.Abs(x), Math.Abs(y)), smaller = Math.Min(Math.Abs(x), Math.Abs(y));
            if (larger == 0) return 0;
            double ratio = smaller / larger;
            return larger * Math.Sqrt(1 + ratio * ratio);
        }
    }
}
