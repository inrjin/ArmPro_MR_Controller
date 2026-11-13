using NUnit.Framework;
using System.Reflection;
using UnityEngine;

namespace PuppyPi.Tests
{
    public class BallGripTests
    {
        [TestCase(30, 0)] [TestCase(-30, 0)] [TestCase(0, 30)] [TestCase(0, -30)]
        [TestCase(25, -25)] [TestCase(-25, 25)] [TestCase(40, 40)]
        public void DirectionAndDiagonalRemainInBaseFrame(float forward, float turn)
        {
            Quaternion basis = Quaternion.Euler(0, 137, 0) * Quaternion.Euler(-90, 0, 0);
            Quaternion local = BallGripMath.Rotation(new Vector2(forward, turn));
            Vector2 result = BallGripMath.TiltDegrees(Quaternion.Inverse(basis) * (basis * local));
            Assert.That(result.x, Is.EqualTo(forward).Within(0.001));
            Assert.That(result.y, Is.EqualTo(turn).Within(0.001));
        }

        [Test]
        public void PhysicalWorldSignsAndAxialTwist()
        {
            Quaternion basis = Quaternion.Euler(-90, 0, 0);
            Assert.That((basis * BallGripMath.Rotation(new Vector2(30, 0)) * Vector3.forward).z, Is.GreaterThan(0));
            Assert.That((basis * BallGripMath.Rotation(new Vector2(0, 30)) * Vector3.forward).x, Is.LessThan(0));
            Vector2 twist = BallGripMath.TiltDegrees(Quaternion.AngleAxis(80, Vector3.forward));
            Assert.That(twist.magnitude, Is.LessThan(0.001));
            Quaternion diagonal = BallGripMath.Rotation(new Vector2(20, -30));
            Vector2 twisted = BallGripMath.TiltDegrees(diagonal * Quaternion.AngleAxis(70, Vector3.forward));
            Assert.That(twisted.x, Is.EqualTo(20).Within(0.001));
            Assert.That(twisted.y, Is.EqualTo(-30).Within(0.001));
        }

        [Test]
        public void DeadzoneIsContinuousAndSensitivityAppliedOnce()
        {
            Assert.That(BallGripMath.Normalize(5, 5, 40, 1), Is.Zero);
            Assert.That(BallGripMath.Normalize(5.001f, 5, 40, 1), Is.LessThan(0.001));
            Assert.That(BallGripMath.Normalize(22.5f, 5, 40, 1), Is.EqualTo(0.5f).Within(0.001));
            Assert.That(BallGripMath.Normalize(-22.5f, 5, 40, 2), Is.EqualTo(-1));
            Assert.That(BallGripMath.Normalize(100, 5, 40, 2), Is.EqualTo(1));
        }

        [TestCase(0f)]
        [TestCase(90f)]
        [TestCase(-137f)]
        public void CorrectedModelFacingMapsViewerAwayToForwardAndViewerLeftToTurn(float viewerYaw)
        {
            var root = new GameObject("Correct-facing StickGrip input");
            root.SetActive(false);
            try
            {
                Quaternion yaw = Quaternion.Euler(0, viewerYaw, 0);
                root.transform.rotation = yaw * Quaternion.Euler(0, 180, 0) * Quaternion.Euler(-90, 0, 0);
                root.transform.localScale = Vector3.one * 2;
                var grip = new GameObject("BoxLid");
                grip.transform.SetParent(root.transform, false);
                var input = root.AddComponent<BallGripInput>();
                input.baseFrame = root.transform;
                input.grip = grip.transform;
                input.invertForward = input.invertTurn = true;
                input.editorPreview = input.previewGrabbed = input.previewTracking = true;
                root.SetActive(true);
                typeof(BallGripInput).GetMethod("Awake", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(input, null);
                Assert.That(Quaternion.Angle(input.Neutral, Quaternion.identity), Is.LessThan(.001f));
                foreach (float sign in new[] { -1f, 1f })
                {
                    AssertViewerTilt(input, yaw * Vector3.forward * sign, true, sign);
                    AssertViewerTilt(input, yaw * Vector3.left * sign, false, sign);
                }
            }
            finally { Object.DestroyImmediate(root); }
        }

        private static void AssertViewerTilt(BallGripInput input, Vector3 horizontalDirection, bool forward, float sign)
        {
            Vector3 neutralUp = input.baseFrame.rotation * Vector3.forward;
            input.grip.rotation = Quaternion.FromToRotation(neutralUp,
                (neutralUp + horizontalDirection * .5f).normalized) * input.baseFrame.rotation;
            typeof(BallGripInput).GetMethod("Update", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(input, null);
            Assert.That(input.ControlActive, Is.True);
            float active = forward ? input.Axes.x : input.Axes.y;
            float other = forward ? input.Axes.y : input.Axes.x;
            Assert.That(active * sign, Is.GreaterThan(.3f), forward ? "away/pull must map to forward/reverse" :
                "viewer-left/right must retain the robot turn convention after the visual yaw flip");
            Assert.That(other, Is.EqualTo(0).Within(.0001f));
        }
    }
}
