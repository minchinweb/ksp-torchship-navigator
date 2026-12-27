using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// A circular orbit around a centre point, in an arbitrary plane.
    /// Matches how KSP bodies are placed on rails: position is a closed-form function of time.
    /// </summary>
    public sealed class CircularOrbit : ITrajectory
    {
        private readonly Vec3 _centre;
        private readonly double _radius;
        private readonly double _angularRate;
        private readonly double _phaseAtZero;
        private readonly Vec3 _axisX;
        private readonly Vec3 _axisY;

        /// <param name="centre">Centre of the orbit.</param>
        /// <param name="radius">Orbital radius (m), greater than 0.</param>
        /// <param name="angularRate">Angular rate (rad/s). Negative values orbit the other way.</param>
        /// <param name="phaseAtZero">Angle from <paramref name="axisX"/> at time 0 (rad).</param>
        /// <param name="axisX">Unit vector in the orbital plane, the direction of phase zero.</param>
        /// <param name="axisY">Unit vector in the orbital plane, 90° from <paramref name="axisX"/>.</param>
        public CircularOrbit(Vec3 centre, double radius, double angularRate, double phaseAtZero, Vec3 axisX, Vec3 axisY)
        {
            if (!(radius > 0.0)) throw new ArgumentOutOfRangeException(nameof(radius), "Radius must be positive.");

            _centre = centre;
            _radius = radius;
            _angularRate = angularRate;
            _phaseAtZero = phaseAtZero;
            _axisX = axisX;
            _axisY = axisY;
        }

        public Vec3 PositionAt(double time)
        {
            double theta = _phaseAtZero + _angularRate * time;
            return _centre + _radius * (Math.Cos(theta) * _axisX + Math.Sin(theta) * _axisY);
        }

        public Vec3 VelocityAt(double time)
        {
            double theta = _phaseAtZero + _angularRate * time;
            double speed = _radius * _angularRate;
            return speed * (-Math.Sin(theta) * _axisX + Math.Cos(theta) * _axisY);
        }
    }
}
