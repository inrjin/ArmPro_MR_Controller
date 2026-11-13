using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiJointControlMathTests
    {
        [Test]
        public void TwistUsesSelectedSignedAxisAndIgnoresOrthogonalSwing()
        {
            var axis = new ArmPiVector3(0, 1, 0);
            var rotation = ArmPiQuaternion.AxisAngle(axis, .7);
            Assert.That(ArmPiJointControlMath.TryTwist(rotation, axis, out double angle), Is.True);
            Assert.That(angle, Is.EqualTo(.7).Within(1e-12));
            Assert.That(ArmPiJointControlMath.TryTwist(rotation, axis * -1, out angle), Is.True);
            Assert.That(angle, Is.EqualTo(-.7).Within(1e-12));
            var swing = ArmPiQuaternion.AxisAngle(new ArmPiVector3(1, 0, 0), .6);
            Assert.That(ArmPiJointControlMath.TryTwist(swing, axis, out angle), Is.True);
            Assert.That(angle, Is.EqualTo(0).Within(1e-12));
        }

        [Test]
        public void QuaternionDoubleCoverAndFiniteScaleYieldTheSameTwist()
        {
            var axis = new ArmPiVector3(1, 0, 0);
            var q = ArmPiQuaternion.AxisAngle(axis, 2.9);
            var negative = new ArmPiQuaternion(-q.X, -q.Y, -q.Z, -q.W);
            Assert.That(ArmPiJointControlMath.TryTwist(q, axis, out double first), Is.True);
            Assert.That(ArmPiJointControlMath.TryTwist(negative, axis, out double second), Is.True);
            Assert.That(ArmPiJointControlMath.Wrap(second - first), Is.EqualTo(0).Within(1e-12));
            var scaled = new ArmPiQuaternion(q.X * 3, q.Y * 3, q.Z * 3, q.W * 3);
            Assert.That(ArmPiJointControlMath.TryTwist(scaled, axis, out second), Is.True);
            Assert.That(second, Is.EqualTo(first).Within(1e-12));
        }

        [Test]
        public void UnwrapPreservesContinuityAcrossBothPiBoundariesAndMultipleTurns()
        {
            Assert.That(ArmPiJointControlMath.Unwrap(3.12, -3.12), Is.EqualTo(2 * Math.PI - 3.12).Within(1e-12));
            Assert.That(ArmPiJointControlMath.Unwrap(-3.12, 3.12), Is.EqualTo(-2 * Math.PI + 3.12).Within(1e-12));
            Assert.That(ArmPiJointControlMath.Unwrap(12 * Math.PI + .1, .2), Is.EqualTo(12 * Math.PI + .2).Within(1e-12));
        }

        [Test]
        public void InvalidAxesQuaternionsAndSingularSwingDoNotProduceAnAngle()
        {
            var identity = new ArmPiQuaternion(0, 0, 0, 1);
            Assert.That(ArmPiJointControlMath.TryTwist(identity, new ArmPiVector3(), out _), Is.False);
            Assert.That(ArmPiJointControlMath.TryTwist(identity, new ArmPiVector3(double.NaN, 0, 0), out _), Is.False);
            Assert.That(ArmPiJointControlMath.TryTwist(new ArmPiQuaternion(), new ArmPiVector3(1, 0, 0), out _), Is.False);
            Assert.That(ArmPiJointControlMath.TryTwist(new ArmPiQuaternion(double.PositiveInfinity, 0, 0, 1),
                new ArmPiVector3(1, 0, 0), out _), Is.False);
            Assert.That(ArmPiJointControlMath.TryTwist(new ArmPiQuaternion(1, 0, 0, 0), new ArmPiVector3(0, 1, 0), out _), Is.False);
        }

        [Test]
        public void PositiveElbowJointTargetIsValidatedByFkWithoutIkBranchReplacement()
        {
            var kin = new ArmPiKinematics();
            var target = new ArmPiJointTarget(0, -1.2, .6, -1.3, .5);
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out string reason), Is.True, reason);
            var position = kin.Forward(target.Positions, out double pitch);
            var inverse = new double[4];
            Assert.That(kin.Inverse(position.X, position.Y, position.Z, pitch, inverse), Is.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(inverse[2], Is.LessThan(0));
            Assert.That(target.Q3, Is.GreaterThan(0), "Validation must preserve the requested joint branch.");
        }

        [Test]
        public void InvalidGripperJointLimitsAndElbowBendAreRejected()
        {
            var kin = new ArmPiKinematics();
            var target = new ArmPiJointTarget(kin.JointMax[0] + .01, -1.2, .6, -1.3, .5);
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("joint_limit"));
            target.Q1 = 0;
            target.Q3 = 0;
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("elbow_bend_limit"));
            target.Q3 = .6;
            target.Gripper = double.NaN;
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out _), Is.False);
            target.Gripper = .5;
            target.Q2 = double.NaN;
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out _), Is.False);
        }

        [Test]
        public void TcpInsideWorkspaceDoesNotBypassLinkFloorConstraints()
        {
            var kin = new ArmPiKinematics();
            kin.JointOffsets[1] = 0;
            var target = new ArmPiJointTarget(0, -1, 1, 0, .5);
            ArmPiVector3 tcp = kin.Forward(target.Positions, out _);
            Assert.That(ArmPiWorkspace.RobotDefault.Contains(tcp), Is.True);
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("link_floor_limit"));
        }

        [Test]
        public void TcpWorkspaceAndCalibratedWristFloorAreAppliedToFk()
        {
            var kin = new ArmPiKinematics();
            var target = new ArmPiJointTarget(0, -1.2, .6, -1.3, .5);
            var box = ArmPiWorkspace.RobotDefault;
            box.XMax = .2;
            Assert.That(ArmPiJointControlMath.Validate(target, kin, box, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("workspace_limit"));
            kin.MinWristHeight = .2;
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("link_floor_limit"));
        }

        [Test]
        public void ConfiguredLinkFloorAlsoProtectsTheElbowWhenWristAndTcpAreAboveIt()
        {
            var kin = new ArmPiKinematics();
            kin.JointOffsets[1] = 0;
            kin.MinWristHeight = .08;
            var target = new ArmPiJointTarget(0, 0, .6, 0, .5);
            ArmPiVector3[] points = kin.LinkPoints(target.Positions);
            Assert.That(points[2].Z, Is.LessThan(kin.MinWristHeight));
            Assert.That(points[3].Z, Is.GreaterThan(kin.MinWristHeight));
            Assert.That(ArmPiWorkspace.RobotDefault.Contains(points[4]), Is.True);
            Assert.That(ArmPiJointControlMath.Validate(target, kin, ArmPiWorkspace.RobotDefault, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("link_floor_limit"));
        }
    }
}
