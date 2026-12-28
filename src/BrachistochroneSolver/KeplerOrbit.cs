using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// An elliptical orbit around a fixed centre, set by one position and velocity. Holds only its own
    /// numbers, so it is safe to evaluate from any thread.
    /// </summary>
    public sealed class KeplerOrbit : ITrajectory
    {
        private const int MaxIterations = 50;

        private readonly double _eccentricity;
        private readonly double _meanMotion;
        private readonly double _meanAnomalyAtEpoch;
        private readonly double _epoch;
        private readonly Vec3 _majorAxis;
        private readonly Vec3 _minorAxis;

        /// <param name="state">Position and velocity relative to the centre at <paramref name="time"/>.</param>
        /// <param name="mu">Gravitational parameter of the centre (m³/s²).</param>
        /// <param name="time">Time of <paramref name="state"/> (s).</param>
        public KeplerOrbit(State state, double mu, double time)
        {
            if (!(mu > 0.0)) throw new ArgumentOutOfRangeException(nameof(mu), "Gravitational parameter must be positive.");

            Vec3 r = state.Position;
            Vec3 v = state.Velocity;
            double distance = r.Length;
            double inverseA = 2.0 / distance - Vec3.Dot(v, v) / mu;
            Vec3 h = Vec3.Cross(r, v);
            if (!(inverseA > 0.0) || !(h.Length > 0.0))
            {
                throw new ArgumentException("The orbit must be closed and not a straight line.", nameof(state));
            }

            double a = 1.0 / inverseA;
            Vec3 towardPeriapsis = Vec3.Cross(v, h) / mu - r / distance;
            _eccentricity = towardPeriapsis.Length;

            // A circular orbit has no periapsis: count from the given position instead.
            Vec3 p = _eccentricity > 1e-11 ? towardPeriapsis / _eccentricity : r / distance;
            Vec3 q = Vec3.Cross(h, p) / h.Length;
            double minor = a * Math.Sqrt(1.0 - _eccentricity * _eccentricity);
            _majorAxis = a * p;
            _minorAxis = minor * q;

            double anomaly = Math.Atan2(Vec3.Dot(r, q) / minor, Vec3.Dot(r, p) / a + _eccentricity);
            _meanAnomalyAtEpoch = anomaly - _eccentricity * Math.Sin(anomaly);
            _meanMotion = Math.Sqrt(mu / a) / a;
            _epoch = time;
        }

        /// <summary>Time for one revolution (s).</summary>
        public double Period => 2.0 * Math.PI / _meanMotion;

        public Vec3 PositionAt(double time)
        {
            double anomaly = EccentricAnomaly(time);
            return (Math.Cos(anomaly) - _eccentricity) * _majorAxis + Math.Sin(anomaly) * _minorAxis;
        }

        public Vec3 VelocityAt(double time)
        {
            double anomaly = EccentricAnomaly(time);
            double cos = Math.Cos(anomaly);
            double rate = _meanMotion / (1.0 - _eccentricity * cos);
            return (-rate * Math.Sin(anomaly)) * _majorAxis + (rate * cos) * _minorAxis;
        }

        /// <summary>Solves Kepler's equation E − e·sin E = M by Newton iteration.</summary>
        private double EccentricAnomaly(double time)
        {
            double mean = Math.IEEERemainder(_meanAnomalyAtEpoch + _meanMotion * (time - _epoch), 2.0 * Math.PI);
            double anomaly = _eccentricity < 0.8 ? mean + _eccentricity * Math.Sin(mean) : (mean < 0.0 ? -Math.PI : Math.PI);
            for (int i = 0; i < MaxIterations; i++)
            {
                double step = (anomaly - _eccentricity * Math.Sin(anomaly) - mean) / (1.0 - _eccentricity * Math.Cos(anomaly));
                anomaly -= step;
                if (Math.Abs(step) < 1e-9) break; // Newton doubles the digits, so the next error is below 1e-16.
            }

            return anomaly;
        }
    }
}
