using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiGrabMappingTests
    {
        private ArmPiKinematics _kinematics;
        private ArmPiCartesianTarget _home;
        private ArmPiGrabMapping _mapping;

        [SetUp]
        public void SetUp()
        {
            _kinematics = new ArmPiKinematics();
            ArmPiVector3 tcp = _kinematics.Forward(new[] { 0.0, 30 * ArmPiKinematics.Deg,
                -78 * ArmPiKinematics.Deg, -100.8 * ArmPiKinematics.Deg }, out double pitch);
            _home = new ArmPiCartesianTarget(tcp.X, tcp.Y, tcp.Z, pitch, .4);
            _mapping = new ArmPiGrabMapping();
        }

        private bool Update(ArmPiVector3 position, double pitch, out ArmPiCartesianTarget target, out string reason) =>
            _mapping.TryUpdate(position, pitch, _home.Gripper, _kinematics, ArmPiWorkspace.RobotDefault, out target, out reason);

        [Test]
        public void RobotNearestRequestPreservesFixedPitchThatTheOldLocalIkWouldReject()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            var want = new ArmPiVector3(.15, 0, .12);
            ArmPiVector3 delta = ArmPiFrames.UnityFromRos(want - new ArmPiVector3(_home.X, _home.Y, _home.Z));
            Assert.That(_mapping.TryUpdateRequested(delta, -Math.PI / 2 - _home.Pitch, .8, out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(want.X).Within(1e-12));
            Assert.That(target.Z, Is.EqualTo(want.Z).Within(1e-12));
            Assert.That(target.Pitch, Is.EqualTo(-Math.PI / 2).Within(1e-12));
            Assert.That(target.Gripper, Is.EqualTo(.8));
            Assert.That(_kinematics.Inverse(target.X, target.Y, target.Z, target.Pitch, new double[4]), Is.Not.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(_mapping.Constrained, Is.False);
        }

        [Test]
        public void RobotNearestRequestDoesNotUseTheClonedWorkspaceAsAWireLimit()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(_mapping.TryUpdateRequested(new ArmPiVector3(0, 0, 1), 0, .4, out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X + 1).Within(1e-12));
            Assert.That(ArmPiWorkspace.RobotDefault.Contains(new ArmPiVector3(target.X, target.Y, target.Z)), Is.False);
            Assert.That(_mapping.Target.X, Is.EqualTo(target.X));
        }

        [TestCase(.1)] [TestCase(1.0)] [TestCase(4.0)]
        public void RobotNearestRelativeRequestRemovesDisplayScaleOnlyOnce(double scale)
        {
            var hand = new ArmPiVector3(.7, 1.2, -.4);
            _mapping.Begin(hand, .2, _home, scale);
            Assert.That(_mapping.TryUpdateRequested(hand + new ArmPiVector3(0, 0, .02 * scale), .2, .4,
                out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X + .02).Within(1e-12));
            Assert.That(target.Pitch, Is.EqualTo(_home.Pitch).Within(1e-12));
        }

        [Test]
        public void RobotNearestProtocolPitchBoundDoesNotAccumulateBlockedRotation()
        {
            var seed = new ArmPiCartesianTarget(_home.X, _home.Y, _home.Z, Math.PI - .001, .4);
            _mapping.Begin(new ArmPiVector3(), 0, seed, 1);
            Assert.That(_mapping.TryUpdateRequested(new ArmPiVector3(), .01, .4, out var target, out _), Is.True);
            Assert.That(target.Pitch, Is.EqualTo(Math.PI));
            Assert.That(_mapping.TryUpdateRequested(new ArmPiVector3(), .009, .4, out target, out _), Is.True);
            Assert.That(target.Pitch, Is.EqualTo(Math.PI - .001).Within(1e-12));
        }

        [TestCase(double.NaN, 0, .4)]
        [TestCase(double.PositiveInfinity, 0, .4)]
        [TestCase(0, double.NaN, .4)]
        [TestCase(0, 0, double.PositiveInfinity)]
        [TestCase(0, 0, 1.1)]
        public void RobotNearestStillRejectsInvalidInputsAndPreservesItsPreviousRequest(double position, double pitch, double gripper)
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(_mapping.TryUpdateRequested(new ArmPiVector3(position, 0, 0), pitch, gripper, out var held, out _), Is.False);
            Assert.That(held, Is.EqualTo(_home));
            Assert.That(_mapping.HasCandidate, Is.False);
        }

        [Test]
        public void ReleasedRobotNearestMappingCannotProduceAnotherActiveTarget()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            _mapping.End();
            Assert.That(_mapping.TryUpdateRequested(new ArmPiVector3(0, 0, .1), 0, .4, out _, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("not_grabbed"));
        }

        [Test]
        public void InitialGrabOffsetDoesNotSnapTcpToTheHand()
        {
            var hand = new ArmPiVector3(.8, 1.3, -.4);
            Assert.That(_mapping.Begin(hand, .2, _home, 1), Is.True);
            Assert.That(Update(hand, .2, out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X).Within(1e-12));
            Assert.That(target.Y, Is.EqualTo(_home.Y).Within(1e-12));
            Assert.That(target.Z, Is.EqualTo(_home.Z).Within(1e-12));
            Assert.That(target.Pitch, Is.EqualTo(_home.Pitch).Within(1e-12));
            Assert.That(target.Gripper, Is.EqualTo(_home.Gripper));
        }

        [TestCase(0.0, 0.0, .003, .003, 0.0, 0.0)]
        [TestCase(.003, 0.0, 0.0, 0.0, -.003, 0.0)]
        [TestCase(0.0, .003, 0.0, 0.0, 0.0, .003)]
        public void AnchorLocalHandTranslationMapsToRosAxes(double x, double y, double z, double dx, double dy, double dz)
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(Update(new ArmPiVector3(x, y, z), 0, out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X + dx).Within(1e-12));
            Assert.That(target.Y, Is.EqualTo(_home.Y + dy).Within(1e-12));
            Assert.That(target.Z, Is.EqualTo(_home.Z + dz).Within(1e-12));
        }

        [Test]
        public void DisplayScaleIsRemovedExactlyOnce()
        {
            var hand = new ArmPiVector3(.4, .7, -.2);
            _mapping.Begin(hand, 0, _home, 3);
            Assert.That(Update(hand + new ArmPiVector3(0, 0, .03), 0, out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X + .01).Within(1e-12));
            Assert.That(target.Y, Is.EqualTo(_home.Y).Within(1e-12));
        }

        [Test]
        public void ReleaseAndRegrabCaptureFreshOffsetsInsteadOfReusingPriorHandPose()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(Update(new ArmPiVector3(0, 0, .005), 0, out var first, out string reason), Is.True, reason);
            _mapping.End();
            Assert.That(Update(new ArmPiVector3(0, 0, 1), 0, out var held, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("not_grabbed"));
            Assert.That(held.X, Is.EqualTo(first.X));
            var nextHand = new ArmPiVector3(-1, 2, 3);
            Assert.That(_mapping.Begin(nextHand, .3, first, 2), Is.True);
            Assert.That(Update(nextHand, .3, out var next, out reason), Is.True, reason);
            Assert.That(next.X, Is.EqualTo(first.X).Within(1e-12));
            Assert.That(next.Pitch, Is.EqualTo(first.Pitch).Within(1e-12));
        }

        [Test]
        public void PitchWrapUsesShortestDifferenceAndPreservesGrabPitchOffset()
        {
            _mapping.Begin(new ArmPiVector3(), Math.PI - .01, _home, 1);
            Assert.That(Update(new ArmPiVector3(), -Math.PI + .01, out var target, out string reason), Is.True, reason);
            Assert.That(target.Pitch, Is.EqualTo(_home.Pitch + .02).Within(1e-12));
        }

        [Test]
        public void WorkspaceRejectionRetainsLastValidTargetAndExposesFiniteCandidate()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            var workspace = new ArmPiWorkspace(.05, _home.X + .001, -.25, .25, -.08, .32);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(0, 0, .01), 0, .7, _kinematics, workspace,
                out var target, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("workspace_limit"));
            Assert.That(target.X, Is.EqualTo(_home.X));
            Assert.That(target.Gripper, Is.EqualTo(_home.Gripper));
            Assert.That(_mapping.HasCandidate, Is.True);
            Assert.That(_mapping.Candidate.X, Is.EqualTo(_home.X + .01).Within(1e-12));
            Assert.That(_mapping.LastValid.X, Is.EqualTo(_home.X));
        }

        [Test]
        public void WorkspaceInsideButUnreachableIkTargetFreezesAndCanRecover()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            ArmPiVector3 delta = ArmPiFrames.UnityFromRos(new ArmPiVector3(.15 - _home.X, -_home.Y, .12 - _home.Z));
            double pitch = -Math.PI / 2 - _home.Pitch;
            Assert.That(Update(delta, pitch, out var target, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("ik_unreachable"));
            Assert.That(target.X, Is.EqualTo(_home.X));
            Assert.That(_mapping.Candidate.X, Is.EqualTo(.15).Within(1e-12));
            Assert.That(Update(new ArmPiVector3(), 0, out target, out reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X));
        }

        [Test]
        public void TargetPitchOutsideWireBoundsIsRejectedWithoutClampingJump()
        {
            _home.Pitch = Math.PI - .01;
            Assert.That(_mapping.Begin(new ArmPiVector3(), 0, _home, 1), Is.True);
            Assert.That(Update(new ArmPiVector3(), .02, out var target, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("pitch_limit"));
            Assert.That(target.Pitch, Is.EqualTo(_home.Pitch));
            Assert.That(_mapping.Candidate.Pitch, Is.GreaterThan(Math.PI));
        }

        [TestCase(0.0)]
        [TestCase(-1.0)]
        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        public void InvalidScaleCannotBeginAndTerminatesPreviousGrab(double scale)
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), 0, _home, 1), Is.True);
            Assert.That(_mapping.Begin(new ArmPiVector3(), 0, _home, scale), Is.False);
            Assert.That(_mapping.Begun, Is.False);
            Assert.That(_mapping.HasCandidate, Is.False);
        }

        [Test]
        public void NonfiniteHandPosePitchOrGripperNeverCreatesANewTarget()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(Update(new ArmPiVector3(double.NaN, 0, 0), 0, out var target, out _), Is.False);
            Assert.That(_mapping.HasCandidate, Is.False);
            Assert.That(Update(new ArmPiVector3(), double.PositiveInfinity, out target, out _), Is.False);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(), 0, double.NaN, _kinematics,
                ArmPiWorkspace.RobotDefault, out target, out _), Is.False);
            Assert.That(target.X, Is.EqualTo(_home.X));
            Assert.That(_mapping.Begun, Is.True, "The controller decides whether an invalid input requires release.");
        }

        [Test]
        public void InvalidWorkspaceOrKinematicsCannotBypassPreviewValidation()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            var invalid = ArmPiWorkspace.RobotDefault;
            invalid.XMax = double.PositiveInfinity;
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(), 0, .5, _kinematics, invalid,
                out _, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_workspace"));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(), 0, .5, null, ArmPiWorkspace.RobotDefault,
                out _, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_kinematics"));
        }

        [TestCase(75, 0.0)]
        [TestCase(450, 1.0)]
        [TestCase(500, 1.0)]
        [TestCase(0, 0.0)]
        [TestCase(262, 187.0 / 375.0)]
        public void ReportedGripperRadiansConvertThroughActualServoScale(int servo, double expected)
        {
            double radians = (servo - 500) * Math.PI / 750;
            Assert.That(ArmPiGrabMapping.TryGripperFraction(radians, out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(expected).Within(1e-12));
        }

        [Test]
        public void GripperCalibrationSupportsReversedEndpointsAndRejectsInvalidData()
        {
            Assert.That(ArmPiGrabMapping.TryGripperFraction(0, 100, 900, out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.5));
            Assert.That(ArmPiGrabMapping.TryGripperFraction(0, 900, 100, out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.5));
            Assert.That(ArmPiGrabMapping.TryGripperFraction(0, 75, 75, out _), Is.False);
            Assert.That(ArmPiGrabMapping.TryGripperFraction(double.NaN, out _), Is.False);
            Assert.That(ArmPiGrabMapping.TryGripperFraction(501 * Math.PI / 750, out _), Is.False);
        }

        private bool Constrain(ArmPiVector3 hand, double pitch, double gripper, ArmPiWorkspace workspace,
            out ArmPiCartesianTarget target, out string reason) =>
            _mapping.TryUpdateConstrained(hand, pitch, gripper, _kinematics, workspace, out target, out reason);

        private void AssertValid(ArmPiCartesianTarget target, ArmPiWorkspace workspace)
        {
            Assert.That(workspace.Contains(new ArmPiVector3(target.X, target.Y, target.Z)), Is.True);
            Assert.That(_kinematics.Inverse(target.X, target.Y, target.Z, target.Pitch, new double[4]), Is.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(target.Pitch, Is.InRange(-Math.PI, Math.PI));
        }

        [Test]
        public void ConstrainedWorkspaceDiscardsSustainedOvershootAndSmallReturnImmediatelyResumes()
        {
            var workspace = new ArmPiWorkspace(.05, _home.X + .001, -.25, .25, -.08, .32);
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            ArmPiCartesianTarget target = default;
            for (int i = 1; i <= 100; i++)
            {
                Assert.That(Constrain(ArmPiFrames.UnityFromRos(new ArmPiVector3(i * .01, 0, 0)), 0, .7, workspace,
                    out target, out string reason), Is.True, reason);
                Assert.That(_mapping.Begun && _mapping.Constrained, Is.True);
                Assert.That(reason, Is.EqualTo("workspace_limit"));
                Assert.That(target.X, Is.EqualTo(workspace.XMax).Within(1e-12));
                Assert.That(target.Gripper, Is.EqualTo(.7), "clamping arm geometry must not restore an old gripper value");
                AssertValid(target, workspace);
            }
            Assert.That(Constrain(ArmPiFrames.UnityFromRos(new ArmPiVector3(1, 0, 0)), 0, .8, workspace,
                out target, out string heldReason), Is.True);
            Assert.That(_mapping.Constrained, Is.True, "stationary samples retain the boundary indication after clutching");
            Assert.That(heldReason, Is.EqualTo("workspace_limit"));
            Assert.That(target.Gripper, Is.EqualTo(.8));
            Assert.That(Constrain(ArmPiFrames.UnityFromRos(new ArmPiVector3(.999, 0, 0)), 0, .8, workspace,
                out target, out string returnReason), Is.True);
            Assert.That(returnReason, Is.EqualTo("ok"));
            Assert.That(_mapping.Constrained, Is.False);
            Assert.That(target.X, Is.EqualTo(workspace.XMax - .001).Within(1e-12), "the metre of rejected travel must not stick to the hand");
            AssertValid(target, workspace);
        }

        [Test]
        public void ConstrainedWorkspaceAllowsSidewaysMotionAlongTheBoundary()
        {
            var workspace = new ArmPiWorkspace(.05, _home.X + .001, -.25, .25, -.08, .32);
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            var outward = new ArmPiVector3(.01, 0, 0);
            Assert.That(Constrain(ArmPiFrames.UnityFromRos(outward), 0, .4, workspace, out _, out _), Is.True);
            Assert.That(Constrain(ArmPiFrames.UnityFromRos(outward + new ArmPiVector3(0, .002, 0)), 0, .4, workspace,
                out var target, out string reason), Is.True, reason);
            Assert.That(reason, Is.EqualTo("ok"));
            Assert.That(target.X, Is.EqualTo(workspace.XMax).Within(1e-12));
            Assert.That(target.Y, Is.EqualTo(_home.Y + .002).Within(1e-12));
            AssertValid(target, workspace);
        }

        [Test]
        public void ConstrainedMappingPreservesGrabOffsetAndRemovesVisualScaleOnlyOnce()
        {
            var workspace = new ArmPiWorkspace(.05, _home.X + .001, -.25, .25, -.08, .32);
            var start = new ArmPiVector3(.8, 1.3, -.4);
            _mapping.Begin(start, .2, _home, 4);
            Assert.That(Constrain(start, .2, .6, workspace, out var target, out string reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(_home.X));
            var outside = start + ArmPiFrames.UnityFromRos(new ArmPiVector3(.04, 0, 0));
            Assert.That(Constrain(outside, .2, .6, workspace, out target, out reason), Is.True, reason);
            Assert.That(_mapping.Candidate.X, Is.EqualTo(_home.X + .01).Within(1e-12));
            Assert.That(target.X, Is.EqualTo(workspace.XMax).Within(1e-12));
            Assert.That(Constrain(outside + ArmPiFrames.UnityFromRos(new ArmPiVector3(-.002, 0, 0)), .2, .6, workspace,
                out target, out reason), Is.True, reason);
            Assert.That(target.X, Is.EqualTo(workspace.XMax - .0005).Within(1e-12));
            Assert.That(target.Pitch, Is.EqualTo(_home.Pitch).Within(1e-12));
        }

        [Test]
        public void UnreachableRequestProjectsToAValidBoundaryWithoutDroppingTheGesture()
        {
            _kinematics.JointMin = new[] { -10.0, -10, -10, -10 };
            _kinematics.JointMax = new[] { 10.0, 10, 10, 10 };
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            var delta = ArmPiFrames.UnityFromRos(new ArmPiVector3(.15 - _home.X, -_home.Y, .12 - _home.Z));
            double pitch = -Math.PI / 2 - _home.Pitch;
            Assert.That(Constrain(delta, pitch, .3, ArmPiWorkspace.RobotDefault, out var target, out string reason), Is.True, reason);
            Assert.That(_mapping.Constrained && _mapping.Begun && _mapping.HasCandidate, Is.True);
            Assert.That(reason, Is.EqualTo("ik_unreachable"));
            Assert.That(_mapping.Candidate.X, Is.EqualTo(.15).Within(1e-12));
            Assert.That(target.X, Is.LessThan(.15));
            AssertValid(target, ArmPiWorkspace.RobotDefault);
            Assert.That(Constrain(delta, pitch, .3, ArmPiWorkspace.RobotDefault, out var held, out reason), Is.True);
            Assert.That(held.X, Is.EqualTo(target.X));
            Assert.That(_mapping.Constrained, Is.True);
        }

        [Test]
        public void JointLimitsRemainEnforcedAndAnInwardMoveClearsTheConstraint()
        {
            _kinematics.JointMin[0] = -.03;
            _kinematics.JointMax[0] = .03;
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            var outside = ArmPiFrames.UnityFromRos(new ArmPiVector3(0, .05, 0));
            Assert.That(Constrain(outside, 0, .4, ArmPiWorkspace.RobotDefault, out var target, out string reason), Is.True);
            Assert.That(reason, Is.EqualTo("joint_limit"));
            Assert.That(_mapping.Constrained, Is.True);
            double[] q = new double[4];
            Assert.That(_kinematics.Inverse(target.X, target.Y, target.Z, target.Pitch, q), Is.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(q[0], Is.LessThanOrEqualTo(.03 + 1e-9));
            double boundaryY = target.Y;
            Assert.That(Constrain(outside + ArmPiFrames.UnityFromRos(new ArmPiVector3(0, -.001, 0)), 0, .4,
                ArmPiWorkspace.RobotDefault, out target, out reason), Is.True);
            Assert.That(reason, Is.EqualTo("ok"));
            Assert.That(target.Y, Is.EqualTo(boundaryY - .001).Within(1e-10));
            AssertValid(target, ArmPiWorkspace.RobotDefault);
        }

        [Test]
        public void WristFloorIsNeverWeakenedByProjection()
        {
            _kinematics.MinWristHeight = .20;
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(Constrain(ArmPiFrames.UnityFromRos(new ArmPiVector3(0, 0, -.08)), 0, .4,
                ArmPiWorkspace.RobotDefault, out var target, out string reason), Is.True, reason);
            Assert.That(_mapping.Constrained, Is.True);
            Assert.That(target.Z - _kinematics.Hand * Math.Sin(target.Pitch), Is.GreaterThanOrEqualTo(.20 - 1e-12));
            AssertValid(target, ArmPiWorkspace.RobotDefault);
        }

        [Test]
        public void AValidEndpointCannotSkipAnIntermediateInvalidJointDomain()
        {
            _kinematics.BaseHeight = 0;
            _kinematics.UpperArm = _kinematics.Forearm = .1;
            _kinematics.Hand = 0;
            _kinematics.JointMin[2] = -Math.PI / 2;
            var start = new ArmPiCartesianTarget(.12, .12, .05, 0, .4);
            var end = new ArmPiCartesianTarget(.12, -.12, .05, 0, .4);
            AssertValid(start, ArmPiWorkspace.RobotDefault);
            AssertValid(end, ArmPiWorkspace.RobotDefault);
            Assert.That(_kinematics.Inverse(.12, 0, .05, 0, new double[4]), Is.EqualTo(ArmPiIkStatus.JointLimit));
            _mapping.Begin(new ArmPiVector3(), 0, start, 1);
            Assert.That(Constrain(ArmPiFrames.UnityFromRos(new ArmPiVector3(0, -.24, 0)), 0, .4,
                ArmPiWorkspace.RobotDefault, out var target, out string reason), Is.True, reason);
            Assert.That(reason, Is.EqualTo("joint_limit"));
            Assert.That(target.Y, Is.InRange(.05, .12), "the segment must stop before the detected invalid middle instead of teleporting to a valid far endpoint");
            AssertValid(target, ArmPiWorkspace.RobotDefault);
        }

        [Test]
        public void PitchWireBoundaryClampsAndClutchesWithoutAnOvershootDeadband()
        {
            _kinematics.Hand = 0;
            _kinematics.JointMin = new[] { -10.0, -10, -10, -10 };
            _kinematics.JointMax = new[] { 10.0, 10, 10, 10 };
            _home.Pitch = Math.PI - .01;
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(Constrain(new ArmPiVector3(), .02, .4, ArmPiWorkspace.RobotDefault,
                out var target, out string reason), Is.True, reason);
            Assert.That(reason, Is.EqualTo("pitch_limit"));
            Assert.That(target.Pitch, Is.EqualTo(Math.PI));
            Assert.That(Constrain(new ArmPiVector3(), .019, .4, ArmPiWorkspace.RobotDefault,
                out target, out reason), Is.True, reason);
            Assert.That(reason, Is.EqualTo("ok"));
            Assert.That(target.Pitch, Is.EqualTo(Math.PI - .001).Within(1e-12));
            AssertValid(target, ArmPiWorkspace.RobotDefault);
        }

        [Test]
        public void InvalidInitialPoseOrChangedConfigurationCannotBecomeASoftConstraint()
        {
            var outside = _home;
            outside.X = .04;
            _mapping.Begin(new ArmPiVector3(), 0, outside, 1);
            Assert.That(Constrain(new ArmPiVector3(), 0, .4, ArmPiWorkspace.RobotDefault, out _, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_start_target"));
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            _kinematics.JointMax[0] = -.1;
            Assert.That(Constrain(new ArmPiVector3(), 0, .4, ArmPiWorkspace.RobotDefault, out _, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_start_target"));
            Assert.That(_mapping.Constrained, Is.False);
        }

        [Test]
        public void InvalidPoseGripperWorkspaceAndKinematicsStillFailClosed()
        {
            _mapping.Begin(new ArmPiVector3(), 0, _home, 1);
            Assert.That(Constrain(new ArmPiVector3(double.NaN, 0, 0), 0, .4,
                ArmPiWorkspace.RobotDefault, out var target, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_pose"));
            Assert.That(Constrain(new ArmPiVector3(), double.PositiveInfinity, .4,
                ArmPiWorkspace.RobotDefault, out target, out reason), Is.False);
            Assert.That(Constrain(new ArmPiVector3(), 0, double.NaN,
                ArmPiWorkspace.RobotDefault, out target, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_gripper"));
            var badWorkspace = ArmPiWorkspace.RobotDefault;
            badWorkspace.ZMin = double.NegativeInfinity;
            Assert.That(Constrain(new ArmPiVector3(), 0, .4, badWorkspace, out target, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_workspace"));
            _kinematics.JointSigns[2] = 0;
            Assert.That(Constrain(new ArmPiVector3(), 0, .4, ArmPiWorkspace.RobotDefault, out target, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_kinematics"));
            Assert.That(target.X, Is.EqualTo(_home.X));
            Assert.That(_mapping.Constrained, Is.False);
            _mapping.End();
            Assert.That(Constrain(new ArmPiVector3(), 0, .4, ArmPiWorkspace.RobotDefault, out _, out reason), Is.False);
            Assert.That(reason, Is.EqualTo("not_grabbed"));
        }

        [Test]
        public void OverflowedRelativePoseIsAHardFailureRatherThanWorkspaceClamping()
        {
            _mapping.Begin(new ArmPiVector3(0, 0, -double.MaxValue), 0, _home, 1);
            Assert.That(Constrain(new ArmPiVector3(0, 0, double.MaxValue), 0, .4,
                ArmPiWorkspace.RobotDefault, out var target, out string reason), Is.False);
            Assert.That(reason, Is.EqualTo("invalid_pose"));
            Assert.That(_mapping.HasCandidate || _mapping.Constrained, Is.False);
            Assert.That(target.X, Is.EqualTo(_home.X));
        }
    }
}
