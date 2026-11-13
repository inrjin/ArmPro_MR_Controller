using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiTargetProjectorTests
    {
        private ArmPiTargetProjector _projector;
        private ArmPiCartesianTarget _home;

        [SetUp]
        public void Setup()
        {
            var kinematics = new ArmPiKinematics();
            ArmPiVector3 point = kinematics.Forward(new[] { 0.0, .5235987755982988, -1.361356816555577, -1.7592918860102842 }, out double pitch);
            _home = new ArmPiCartesianTarget(point.X, point.Y, point.Z, pitch, .4);
            _projector = new ArmPiTargetProjector(kinematics, ArmPiWorkspace.RobotDefault);
        }

        private void Valid(ArmPiCartesianTarget result, double gripper)
        {
            Assert.That(_projector.Reachable(result), Is.True);
            Assert.That(_projector.Box.Contains(new ArmPiVector3(result.X, result.Y, result.Z)), Is.True);
            Assert.That(_projector.Kinematics.Inverse(result.X, result.Y, result.Z, result.Pitch, new double[4]), Is.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(result.Gripper, Is.EqualTo(gripper));
        }

        [Test]
        public void UnreachableRequestedPitchFindsNearestValidPitchAtExactlyTheSamePositionWithoutAnAnchor()
        {
            var target = new ArmPiCartesianTarget(.10, 0, .20, -Math.PI / 2, .63);
            Assert.That(_projector.Kinematics.Inverse(target.X, target.Y, target.Z, target.Pitch, new double[4]), Is.Not.EqualTo(ArmPiIkStatus.Ok));
            Assert.That(_projector.Project(target, null, out var result, out int adjust), Is.True);
            Assert.That(result.X, Is.EqualTo(target.X)); Assert.That(result.Y, Is.EqualTo(target.Y)); Assert.That(result.Z, Is.EqualTo(target.Z));
            Assert.That(adjust, Is.EqualTo(ArmPiTargetProjector.AdjustPitch));
            Assert.That(Math.Abs(result.Pitch - target.Pitch), Is.LessThanOrEqualTo(_projector.MaxPitchChange + 1e-12));
            Valid(result, target.Gripper);
        }

        [Test]
        public void ReachableRequestedPitchIsPreservedEvenOutsideThePitchSearchRange()
        {
            _projector.PitchMin = -.1; _projector.PitchMax = .1;
            Assert.That(_projector.Project(_home, null, out var result, out int adjust), Is.True);
            Assert.That(result.Pitch, Is.EqualTo(_home.Pitch));
            Assert.That(adjust, Is.Zero); Valid(result, .4);
        }

        [Test]
        public void BoxClampChangesPositionBeforeSearchingAndRetainsTheRequestedGripper()
        {
            var target = new ArmPiCartesianTarget(10, 0, _home.Z, 0, .37);
            Assert.That(_projector.Project(target, null, out var result, out int adjust), Is.True);
            Assert.That(result.X, Is.EqualTo(ArmPiWorkspace.RobotDefault.XMax));
            Assert.That(result.Y, Is.Zero); Assert.That(result.Z, Is.EqualTo(target.Z));
            Assert.That(adjust, Is.EqualTo(ArmPiTargetProjector.AdjustBox));
            Valid(result, .37);
        }

        [TestCase(-1)]
        [TestCase(1)]
        public void EqualDistancePitchCandidatesPreferTheAnchorSide(int side)
        {
            _projector = SymmetricPitchFixture();
            var target = new ArmPiCartesianTarget(.2, 0, 0, 0, .8);
            var anchor = new ArmPiCartesianTarget(.2, 0, 0, side * .3, .2);
            Assert.That(_projector.Reachable(anchor), Is.True);
            Assert.That(_projector.Project(target, anchor, out var result, out int adjust), Is.True);
            Assert.That(result.Pitch, Is.EqualTo(side * .3).Within(1e-12));
            Assert.That(adjust, Is.EqualTo(ArmPiTargetProjector.AdjustPitch)); Valid(result, .8);
        }

        [Test]
        public void SearchChecksTheExactChangeCapWhenItIsNotAnIntegerStep()
        {
            _projector = SymmetricPitchFixture();
            _projector.PitchStep = .2; _projector.MaxPitchChange = .25;
            Assert.That(_projector.Project(new ArmPiCartesianTarget(.2, 0, 0, 0, .5), null, out var result, out _), Is.True);
            Assert.That(result.Pitch, Is.EqualTo(-.25).Within(1e-12)); Valid(result, .5);
        }

        [Test]
        public void MissingOrUnreachableAnchorCannotInventAPositionFallback()
        {
            _projector.MaxPitchChange = 0;
            var target = new ArmPiCartesianTarget(.32, .25, .32, Math.PI, .2);
            Assert.That(_projector.Project(target, null, out _, out _), Is.False);
            var bad = new ArmPiCartesianTarget(99, 0, 0, 0, .2);
            Assert.That(_projector.Project(target, bad, out _, out _), Is.False);
            _projector.AllowPositionChange = false;
            Assert.That(_projector.Project(target, _home, out _, out _), Is.False);
        }

        [Test]
        public void AnchorExactPitchIsTheLastFallbackEvenOutsideTheSampledRangeAndCap()
        {
            _projector.MaxPitchChange = 0; _projector.PitchMin = -.1; _projector.PitchMax = .1;
            var target = new ArmPiCartesianTarget(_home.X, _home.Y, _home.Z, Math.PI, 1);
            Assert.That(_projector.Project(target, _home, out var result, out int adjust), Is.True);
            Assert.That(result.Pitch, Is.EqualTo(_home.Pitch));
            Assert.That(adjust, Is.EqualTo(ArmPiTargetProjector.AdjustPosition | ArmPiTargetProjector.AdjustPitch));
            Valid(result, 1);
        }

        [Test]
        public void MoreBisectionIterationsKeepAMonotonicValidPrefixOnTheAnchorToBoxTargetLine()
        {
            _projector.MaxPitchChange = 0;
            var target = new ArmPiCartesianTarget(.32, .25, .32, Math.PI, .91);
            double previous = -1;
            foreach (int iterations in new[] { 1, 4, 8, 14, 20 })
            {
                _projector.BisectIterations = iterations;
                Assert.That(_projector.Project(target, _home, out var result, out int adjust), Is.True);
                double fraction = (result.X - _home.X) / (target.X - _home.X);
                Assert.That(fraction, Is.InRange(0, 1));
                Assert.That(fraction, Is.GreaterThanOrEqualTo(previous)); previous = fraction;
                Assert.That(result.Y, Is.EqualTo(_home.Y + fraction * (target.Y - _home.Y)).Within(1e-12));
                Assert.That(result.Z, Is.EqualTo(_home.Z + fraction * (target.Z - _home.Z)).Within(1e-12));
                Assert.That(adjust & ArmPiTargetProjector.AdjustPosition, Is.Not.Zero); Valid(result, .91);
            }
        }

        [TestCase("cap")]
        [TestCase("step")]
        [TestCase("range")]
        [TestCase("iterations")]
        [TestCase("budget")]
        public void InvalidOrExcessiveSearchOptionsFailBeforeSearching(string invalid)
        {
            if (invalid == "cap") _projector.MaxPitchChange = double.PositiveInfinity;
            if (invalid == "step") _projector.PitchStep = 0;
            if (invalid == "range") _projector.PitchMin = _projector.PitchMax;
            if (invalid == "iterations") _projector.BisectIterations = int.MaxValue;
            if (invalid == "budget") { _projector.MaxPitchChange = Math.PI; _projector.PitchStep = 1e-4; _projector.BisectIterations = 40; }
            Assert.That(_projector.Validate(out string error), Is.False); Assert.That(error, Is.Not.Empty);
            Assert.That(_projector.Project(_home, _home, out _, out _), Is.False);
        }

        [TestCase("x")]
        [TestCase("y")]
        [TestCase("z")]
        [TestCase("pitch")]
        [TestCase("gripper")]
        [TestCase("gripper-range")]
        [TestCase("pitch-range")]
        public void InvalidTargetsFailWithoutReplacingTheirValues(string invalid)
        {
            var target = _home;
            if (invalid == "x") target.X = double.NaN;
            if (invalid == "y") target.Y = double.PositiveInfinity;
            if (invalid == "z") target.Z = double.NegativeInfinity;
            if (invalid == "pitch") target.Pitch = double.NaN;
            if (invalid == "gripper") target.Gripper = double.NaN;
            if (invalid == "gripper-range") target.Gripper = 1.1;
            if (invalid == "pitch-range") target.Pitch = Math.PI + .01;
            Assert.That(_projector.Project(target, _home, out _, out _), Is.False);
        }

        [TestCase("workspace")]
        [TestCase("overflow")]
        [TestCase("kinematics")]
        [TestCase("missing")]
        public void InvalidGeometryCannotProduceAReachableResult(string invalid)
        {
            if (invalid == "workspace") _projector.Box.XMin = double.NaN;
            if (invalid == "overflow") { _projector.Box.XMin = -double.MaxValue; _projector.Box.XMax = double.MaxValue; }
            if (invalid == "kinematics") _projector.Kinematics.UpperArm = double.NaN;
            if (invalid == "missing") _projector.Kinematics = null;
            Assert.That(_projector.Validate(out _), Is.False);
            Assert.That(_projector.Reachable(_home), Is.False);
            Assert.That(_projector.Project(_home, _home, out _, out _), Is.False);
        }

        private static ArmPiTargetProjector SymmetricPitchFixture()
        {
            // Synthetic planar geometry gives two equally near valid pitches;
            // the production RobotDefault geometry/ranges are never modified.
            var kinematics = new ArmPiKinematics { BaseHeight = 0, UpperArm = .1, Forearm = .06, Hand = .2,
                MinWristHeight = -1, MinElbowBend = 0, JointOffsets = new double[4],
                JointMin = new[] { -4.0, -4, -4, -4 }, JointMax = new[] { 4.0, 4, 4, 4 } };
            return new ArmPiTargetProjector(kinematics, new ArmPiWorkspace(-1, 1, -1, 1, -1, 1)) {
                MaxPitchChange = .3, PitchStep = .1, PitchMin = -.4, PitchMax = .4, AllowPositionChange = false };
        }
    }
}
