using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiKinematicsTests
    {
        private static double[] Home => new[] { 0, 30 * ArmPiKinematics.Deg, -78 * ArmPiKinematics.Deg, -100.8 * ArmPiKinematics.Deg };

        [Test]
        public void HomeForwardMatchesRecordedCppReferenceAndLinkLengths()
        {
            var kinematics = new ArmPiKinematics();
            ArmPiVector3 tcp = kinematics.Forward(Home, out double pitch);
            Assert.That(tcp.X, Is.EqualTo(.104745).Within(1e-6));
            Assert.That(tcp.Y, Is.EqualTo(0).Within(1e-12));
            Assert.That(tcp.Z, Is.EqualTo(.0753097).Within(1e-6));
            Assert.That(pitch, Is.EqualTo(-1.0262536001726656).Within(1e-12));
            ArmPiVector3[] points = kinematics.LinkPoints(Home);
            double[] lengths = { kinematics.BaseHeight, kinematics.UpperArm, kinematics.Forearm, kinematics.Hand };
            for (int i = 0; i < lengths.Length; i++)
                Assert.That((points[i + 1] - points[i]).Length, Is.EqualTo(lengths[i]).Within(1e-12));
            Assert.That((points[4] - tcp).Length, Is.LessThan(1e-12));
            Assert.That(ArmPiWorkspace.RobotDefault.Contains(tcp), Is.True);
        }

        [Test]
        public void ElbowUpForwardInverseRoundtripPreservesAllFourJointAngles()
        {
            var kinematics = new ArmPiKinematics();
            for (int yaw = -30; yaw <= 30; yaw += 15)
            {
                double[] expected = Home;
                expected[0] = yaw * ArmPiKinematics.Deg;
                ArmPiVector3 pose = kinematics.Forward(expected, out double pitch);
                var actual = new double[4];
                Assert.That(kinematics.Inverse(pose.X, pose.Y, pose.Z, pitch, actual), Is.EqualTo(ArmPiIkStatus.Ok));
                for (int joint = 0; joint < 4; joint++) Assert.That(actual[joint], Is.EqualTo(expected[joint]).Within(1e-12));
            }
        }

        [Test]
        public void NondefaultSignsAndOffsetsAreAppliedInBothDirections()
        {
            var original = new ArmPiKinematics();
            var calibrated = new ArmPiKinematics {
                JointSigns = new[] { -1.0, 1.0, -1.0, 1.0 },
                JointOffsets = new[] { .1, -.2, .15, -.1 },
                JointMin = new[] { -4.0, -4.0, -4.0, -4.0 }, JointMax = new[] { 4.0, 4.0, 4.0, 4.0 }
            };
            var q = new double[4];
            for (int i = 0; i < q.Length; i++)
                q[i] = calibrated.JointSigns[i] * ((Home[i] - original.JointOffsets[i]) / original.JointSigns[i]) + calibrated.JointOffsets[i];
            ArmPiVector3 expected = original.Forward(Home, out double expectedPitch);
            ArmPiVector3 actual = calibrated.Forward(q, out double actualPitch);
            Assert.That((actual - expected).Length, Is.LessThan(1e-12));
            Assert.That(actualPitch, Is.EqualTo(expectedPitch).Within(1e-12));
            var restored = new double[4];
            Assert.That(calibrated.Inverse(actual.X, actual.Y, actual.Z, actualPitch, restored), Is.EqualTo(ArmPiIkStatus.Ok));
            for (int i = 0; i < q.Length; i++) Assert.That(restored[i], Is.EqualTo(q[i]).Within(1e-12));
        }

        [Test]
        public void WorkspaceBoxDoesNotPretendAnUnreachableTargetHasAnIkSolution()
        {
            var kinematics = new ArmPiKinematics();
            var point = new ArmPiVector3(.15, 0, .12);
            Assert.That(ArmPiWorkspace.RobotDefault.Contains(point), Is.True);
            Assert.That(kinematics.Inverse(point.X, point.Y, point.Z, -Math.PI / 2, new double[4]), Is.EqualTo(ArmPiIkStatus.OutOfReach));
            Assert.That(kinematics.Inverse(10, 0, .1, 0, new double[4]), Is.EqualTo(ArmPiIkStatus.OutOfReach));
            kinematics.MinWristHeight = 1;
            ArmPiVector3 home = new ArmPiKinematics().Forward(Home, out double pitch);
            Assert.That(kinematics.Inverse(home.X, home.Y, home.Z, pitch, new double[4]), Is.EqualTo(ArmPiIkStatus.OutOfReach));
        }

        [Test]
        public void InverseRejectsJointLimitsStraightElbowInvalidGeometryAndNonfiniteInput()
        {
            var kinematics = new ArmPiKinematics();
            ArmPiVector3 home = kinematics.Forward(Home, out double pitch);
            kinematics.JointMax[1] = .1;
            Assert.That(kinematics.Inverse(home.X, home.Y, home.Z, pitch, new double[4]), Is.EqualTo(ArmPiIkStatus.JointLimit));
            kinematics = new ArmPiKinematics();
            double maximum = kinematics.UpperArm + kinematics.Forearm + kinematics.Hand;
            Assert.That(kinematics.Inverse(maximum, 0, kinematics.BaseHeight, 0, new double[4]), Is.EqualTo(ArmPiIkStatus.OutOfReach));
            Assert.That(kinematics.Inverse(double.NaN, 0, .1, 0, new double[4]), Is.EqualTo(ArmPiIkStatus.Invalid));
            Assert.That(kinematics.Inverse(.1, 0, .1, double.PositiveInfinity, new double[4]), Is.EqualTo(ArmPiIkStatus.Invalid));
            Assert.That(kinematics.Inverse(.1, 0, .1, 0, new double[3]), Is.EqualTo(ArmPiIkStatus.Invalid));
            kinematics.JointSigns[2] = 0;
            Assert.That(kinematics.Valid, Is.False);
            Assert.That(kinematics.Inverse(.1, 0, .1, 0, new double[4]), Is.EqualTo(ArmPiIkStatus.Invalid));
            Assert.Throws<ArgumentException>(() => kinematics.Forward(Home, out _));
        }

        [Test]
        public void FrameBasisAndDisplayScaleRoundtripKeepPhysicalMetresSeparate()
        {
            ArmPiVector3 forward = ArmPiFrames.RosFromUnity(new ArmPiVector3(0, 0, 1));
            ArmPiVector3 right = ArmPiFrames.RosFromUnity(new ArmPiVector3(1, 0, 0));
            ArmPiVector3 up = ArmPiFrames.RosFromUnity(new ArmPiVector3(0, 1, 0));
            Assert.That(forward.X, Is.EqualTo(1));
            Assert.That(right.Y, Is.EqualTo(-1));
            Assert.That(up.Z, Is.EqualTo(1));
            var physical = new ArmPiVector3(.1, .02, .15);
            ArmPiVector3 display = ArmPiFrames.ModelLocalFromRos(physical, 4);
            Assert.That(display.X, Is.EqualTo(-.08).Within(1e-12));
            Assert.That(display.Y, Is.EqualTo(.6).Within(1e-12));
            Assert.That(display.Z, Is.EqualTo(.4).Within(1e-12));
            Assert.That((ArmPiFrames.RosFromModelLocal(display, 4) - physical).Length, Is.LessThan(1e-12));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiFrames.RosFromModelLocal(display, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiFrames.ModelLocalFromRos(physical, double.NaN));
        }

        [Test]
        public void QuaternionFrameConversionMatchesPointRotationAcrossHandedness()
        {
            var random = new Random(20261104);
            for (int i = 0; i < 100; i++)
            {
                var axis = new ArmPiVector3(random.NextDouble() + .01, random.NextDouble(), random.NextDouble());
                ArmPiQuaternion rotation = ArmPiQuaternion.AxisAngle(axis, random.NextDouble() * 2 * Math.PI);
                var point = new ArmPiVector3(random.NextDouble(), random.NextDouble(), random.NextDouble());
                ArmPiVector3 expected = ArmPiFrames.RosFromUnity(rotation.Rotate(point));
                ArmPiVector3 actual = ArmPiFrames.RosFromUnity(rotation).Rotate(ArmPiFrames.RosFromUnity(point));
                Assert.That((actual - expected).Length, Is.LessThan(1e-12));
                ArmPiQuaternion restored = ArmPiFrames.UnityFromRos(ArmPiFrames.RosFromUnity(rotation));
                Assert.That(restored.X, Is.EqualTo(rotation.X));
                Assert.That(restored.Y, Is.EqualTo(rotation.Y));
                Assert.That(restored.Z, Is.EqualTo(rotation.Z));
                Assert.That(restored.W, Is.EqualTo(rotation.W));
            }
        }
    }
}
