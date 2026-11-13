using System;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiGripperGrabMappingTests
    {
        private ArmPiGripperGrabMapping _mapping;

        [SetUp]
        public void SetUp() => _mapping = new ArmPiGripperGrabMapping();

        [TestCase(1.0)]
        [TestCase(-1.0)]
        public void EitherJawUsesItsOwnOutwardAxisToOpenAndInwardAxisToClose(double side)
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(side, 0, 0), .5), Is.True);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(side * .011, 0, 0), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.25).Within(1e-12));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(-side * .011, 0, 0), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.75).Within(1e-12));
        }

        [TestCase(0.0)]
        [TestCase(.37)]
        [TestCase(1.0)]
        public void GrabbingAtAnArbitraryPositionPreservesInitialFractionWithoutJump(double initial)
        {
            var start = new ArmPiVector3(.3, -.7, 1.2);
            Assert.That(_mapping.Begin(start, new ArmPiVector3(0, 0, 8), initial), Is.True);
            Assert.That(_mapping.Active, Is.True);
            Assert.That(_mapping.TryUpdate(start, out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(initial));
        }

        [Test]
        public void OnlySignedAxisProjectionAffectsTheFraction()
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(3, 4, 0), .4, .04, 0), Is.True);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(-.008, .006, 7), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.4).Within(1e-12));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(.006, .008, 3), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.15).Within(1e-12));
        }

        [TestCase(2.0)]
        [TestCase(1e200)]
        [TestCase(1e-200)]
        [TestCase(double.MaxValue)]
        [TestCase(double.Epsilon)]
        public void FiniteNonzeroAxisMagnitudeDoesNotChangeInputGain(double length)
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(0, length, 0), .5, .04, 0), Is.True);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(0, .01, 0), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.25).Within(1e-12));
        }

        [TestCase(.25)]
        [TestCase(1.0)]
        [TestCase(3.0)]
        public void CallerRemovingDisplayScaleOnceProducesTheSameInput(double displayScale)
        {
            var displayStart = new ArmPiVector3(.2, .3, -.4) * displayScale;
            var displayCurrent = displayStart + new ArmPiVector3(.01, 0, 0) * displayScale;
            Assert.That(_mapping.Begin(displayStart * (1 / displayScale), new ArmPiVector3(1, 0, 0), .5, .04, 0), Is.True);
            Assert.That(_mapping.TryUpdate(displayCurrent * (1 / displayScale), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.25).Within(1e-12));
        }

        [TestCase(-.001)]
        [TestCase(-.0005)]
        [TestCase(0.0)]
        [TestCase(.0005)]
        [TestCase(.001)]
        public void DeadzonePreservesTheGrabFractionOnBothSides(double movement)
        {
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(movement, 0, 0), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.5));
        }

        [TestCase(1.0)]
        [TestCase(-1.0)]
        public void DeadzoneIsSubtractedContinuouslyWithoutABoundaryJump(double sign)
        {
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(sign * (.001 + 1e-8), 0, 0), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.5 - sign * 1e-8 / .04).Within(1e-12));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(sign * .021, 0, 0), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(sign > 0 ? 0 : 1).Within(1e-12));
        }

        [TestCase(.2, 0.0)]
        [TestCase(-.2, 1.0)]
        public void FiniteTravelBeyondEndpointsClampsWithoutChangingTheBaseline(double movement, double expected)
        {
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .4);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(movement, 0, 0), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(expected));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.4));
        }

        [Test]
        public void ConfiguredTravelIsInputGainAndEachUpdateUsesTheCapturedBaseline()
        {
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .8, .1, 0);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(.02, 0, 0), out double fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.6).Within(1e-12));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(.02, 0, 0), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.6).Within(1e-12));
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(.03, 0, 0), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.5).Within(1e-12));
        }

        [Test]
        public void InactiveUpdatesFailAndRegrabCapturesFreshPositionAndFraction()
        {
            Assert.That(_mapping.Active, Is.False);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(), out double fraction), Is.False);
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5, .04, 0);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(.01, 0, 0), out fraction), Is.True);
            _mapping.End();
            Assert.That(_mapping.Active, Is.False);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(-1, 2, 3), out fraction), Is.False);
            Assert.That(fraction, Is.EqualTo(.25).Within(1e-12));
            var nextStart = new ArmPiVector3(4, -2, 3);
            Assert.That(_mapping.Begin(nextStart, new ArmPiVector3(0, -1, 0), .7), Is.True);
            Assert.That(_mapping.TryUpdate(nextStart, out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.7));
        }

        [TestCase(-.01)]
        [TestCase(1.01)]
        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        [TestCase(double.NegativeInfinity)]
        public void InvalidInitialFractionEndsAnyPreviousGrab(double initial)
        {
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5);
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), initial), Is.False);
            Assert.That(_mapping.Active, Is.False);
        }

        [TestCase(0.0)]
        [TestCase(-.01)]
        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        public void InvalidTravelCannotBegin(double travel)
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5, travel), Is.False);
            Assert.That(_mapping.Active, Is.False);
        }

        [TestCase(-.001)]
        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        public void InvalidDeadzoneCannotBegin(double deadzone)
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5, .04, deadzone), Is.False);
            Assert.That(_mapping.Active, Is.False);
        }

        [Test]
        public void ZeroOrNonfiniteAxesAndNonfiniteStartCannotBegin()
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(), .5), Is.False);
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, double.NaN, 0), .5), Is.False);
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(0, 0, double.PositiveInfinity), .5), Is.False);
            Assert.That(_mapping.Begin(new ArmPiVector3(double.NegativeInfinity, 0, 0), new ArmPiVector3(1, 0, 0), .5), Is.False);
        }

        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        [TestCase(double.NegativeInfinity)]
        public void InvalidUpdateReturnsLastValidFractionAndLeavesBaselineIntact(double invalid)
        {
            _mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .5, .04, 0);
            _mapping.TryUpdate(new ArmPiVector3(.01, 0, 0), out _);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(0, invalid, 0), out double fraction), Is.False);
            Assert.That(fraction, Is.EqualTo(.25).Within(1e-12));
            Assert.That(_mapping.Active, Is.True, "The caller decides whether tracking loss requires release.");
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(), out fraction), Is.True);
            Assert.That(fraction, Is.EqualTo(.5));
        }

        [Test]
        public void SubtractionOverflowIsRejectedEvenWhenTheComponentsWereFinite()
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(-double.MaxValue, 0, 0), new ArmPiVector3(1, 0, 0), .6), Is.True);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(double.MaxValue, 0, 0), out double fraction), Is.False);
            Assert.That(fraction, Is.EqualTo(.6));
        }

        [Test]
        public void ProjectionAndGainOverflowAreRejectedBeforeClamping()
        {
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 1, 1), .6), Is.True);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(double.MaxValue, double.MaxValue, double.MaxValue), out double fraction), Is.False);
            Assert.That(fraction, Is.EqualTo(.6));
            Assert.That(_mapping.Begin(new ArmPiVector3(), new ArmPiVector3(1, 0, 0), .3, double.Epsilon, 0), Is.True);
            Assert.That(_mapping.TryUpdate(new ArmPiVector3(1, 0, 0), out fraction), Is.False);
            Assert.That(fraction, Is.EqualTo(.3));
        }
    }
}
