using System;

namespace PuppyPi
{
    // Relative one-jaw input in a fixed model-local frame. The caller removes
    // display scale once and supplies the selected jaw's outward axis.
    // Travel is input gain, not a calibrated physical jaw opening.
    public sealed class ArmPiGripperGrabMapping
    {
        public bool Active { get; private set; }

        private ArmPiVector3 _start;
        private ArmPiVector3 _outwardAxis;
        private double _initialFraction;
        private double _fullTravel;
        private double _deadzone;
        private double _lastFraction;

        public bool Begin(ArmPiVector3 startLocalPosition, ArmPiVector3 outwardAxisLocal,
            double initialFraction, double fullTravelMetres = 0.04, double deadzoneMetres = 0.001)
        {
            End();
            if (!startLocalPosition.IsFinite || !outwardAxisLocal.IsFinite ||
                !ArmPiV3Constants.Finite(initialFraction) || initialFraction < 0 || initialFraction > 1 ||
                !ArmPiV3Constants.Finite(fullTravelMetres) || fullTravelMetres <= 0 ||
                !ArmPiV3Constants.Finite(deadzoneMetres) || deadzoneMetres < 0) return false;

            // Scale before taking the norm, including very large or tiny axes.
            double scale = Math.Max(Math.Abs(outwardAxisLocal.X),
                Math.Max(Math.Abs(outwardAxisLocal.Y), Math.Abs(outwardAxisLocal.Z)));
            if (scale == 0) return false;
            var scaled = new ArmPiVector3(outwardAxisLocal.X / scale,
                outwardAxisLocal.Y / scale, outwardAxisLocal.Z / scale);
            double length = scaled.Length;
            if (!ArmPiV3Constants.Finite(length) || length <= 0) return false;

            _outwardAxis = scaled * (1 / length);
            _start = startLocalPosition;
            _initialFraction = _lastFraction = initialFraction;
            _fullTravel = fullTravelMetres;
            _deadzone = deadzoneMetres;
            Active = true;
            return true;
        }

        public bool TryUpdate(ArmPiVector3 currentLocalPosition, out double fraction)
        {
            fraction = _lastFraction;
            if (!Active || !currentLocalPosition.IsFinite) return false;
            ArmPiVector3 displacement = currentLocalPosition - _start;
            if (!displacement.IsFinite) return false;
            double projection = displacement.X * _outwardAxis.X +
                displacement.Y * _outwardAxis.Y + displacement.Z * _outwardAxis.Z;
            if (!ArmPiV3Constants.Finite(projection)) return false;

            double effective = projection > _deadzone ? projection - _deadzone :
                projection < -_deadzone ? projection + _deadzone : 0;
            double delta = effective / _fullTravel;
            if (!ArmPiV3Constants.Finite(delta)) return false;
            double candidate = _initialFraction - delta;
            if (!ArmPiV3Constants.Finite(candidate)) return false;
            fraction = _lastFraction = Math.Max(0, Math.Min(1, candidate));
            return true;
        }

        // A failed update leaves the last value and baseline intact. Callers
        // must honor the false result and apply their release/neutral policy.
        public void End() => Active = false;
    }
}
