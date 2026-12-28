using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Path without thrust around one body, open or closed. Slower than <see cref="KeplerOrbit"/>, but also
    /// good for escapes and near-parabolas.
    /// </summary>
    public sealed class Conic : ITrajectory
    {
        private readonly State _state;
        private readonly double _mu;
        private readonly double _time;
        private readonly double _inverseA;
        private readonly double _distance;
        private readonly double _radialSpeed;

        public Conic(State state, double mu, double time)
        {
            _state = state;
            _mu = mu;
            _time = time;
            _distance = state.Position.Length;
            _inverseA = 2.0 / _distance - Vec3.Dot(state.Velocity, state.Velocity) / mu;
            _radialSpeed = Vec3.Dot(state.Position, state.Velocity) / _distance;

            Vec3 h = Vec3.Cross(state.Position, state.Velocity);
            double p = Vec3.Dot(h, h) / mu;
            Eccentricity = Math.Sqrt(Math.Max(0.0, 1.0 - p * _inverseA));
            Periapsis = p / (1.0 + Eccentricity);
        }

        public double Eccentricity { get; }

        /// <summary>Smallest distance from the centre (m).</summary>
        public double Periapsis { get; }

        /// <summary>Largest distance from the centre (m). Infinite on an escape.</summary>
        public double Apoapsis => _inverseA > 0.0 ? 2.0 / _inverseA - Periapsis : double.PositiveInfinity;

        /// <summary>Time for one revolution (s). Infinite on an escape.</summary>
        public double Period => _inverseA > 0.0 ? 2.0 * Math.PI / Math.Sqrt(_mu * _inverseA * _inverseA * _inverseA) : double.PositiveInfinity;

        /// <summary>
        /// Time of the periapsis (s): the next one on a closed orbit, the only one on an escape, maybe past.
        /// </summary>
        public double PeriapsisTime
        {
            get
            {
                Vec3 r = _state.Position;
                Vec3 v = _state.Velocity;
                double e = Eccentricity;
                if (e < 1e-10) return _time;
                if (_inverseA > 0.0)
                {
                    double anomaly = Math.Atan2(Vec3.Dot(r, v) * Math.Sqrt(_inverseA / _mu), 1.0 - _distance * _inverseA);
                    double since = (anomaly - e * Math.Sin(anomaly)) / (2.0 * Math.PI) * Period;
                    return _time + (since <= 0.0 ? -since : Period - since);
                }

                double a = -1.0 / _inverseA;
                double sinh = Vec3.Dot(r, v) / (e * Math.Sqrt(_mu * a));
                double f = Math.Log(sinh + Math.Sqrt(sinh * sinh + 1.0));
                return _time - (e * sinh - f) * Math.Sqrt(a * a * a / _mu);
            }
        }

        /// <summary>
        /// Next time the path goes out through a distance from the centre (s), or null if it never does.
        /// </summary>
        public double? TimeOutward(double distance)
        {
            if (Apoapsis <= distance) return null;
            double inside = _distance >= distance && _radialSpeed >= 0.0 ? _time : Math.Max(_time, Eccentricity < 1e-10 ? _time : NextLow());
            if (PositionAt(inside).Length >= distance) return inside;

            double step = Math.Max(1.0, 0.05 * Math.Sqrt(distance * distance * distance / _mu));
            double outside = inside + step;
            for (int i = 0; PositionAt(outside).Length < distance; i++)
            {
                if (i > 2000) return null;
                inside = outside;
                outside += step;
                step *= 1.1;
            }

            for (int i = 0; i < 60 && outside - inside > 1e-6; i++)
            {
                double middle = 0.5 * (inside + outside);
                if (PositionAt(middle).Length < distance) inside = middle;
                else outside = middle;
            }

            return outside;
        }

        private double NextLow() => _radialSpeed >= 0.0 ? _time : PeriapsisTime;

        public Vec3 PositionAt(double time) => StateAt(time).Position;

        public Vec3 VelocityAt(double time) => StateAt(time).Velocity;

        /// <summary>Kepler's problem in universal variables.</summary>
        public State StateAt(double time)
        {
            double dt = time - _time;
            if (_inverseA > 0.0) dt = Math.IEEERemainder(dt, Period);
            if (dt == 0.0) return _state;

            double root = Math.Sqrt(_mu);
            double rv = _distance * _radialSpeed / root;

            // The time grows steadily with x, so bracket the answer and use Newton within the bracket.
            double x = _inverseA > 0.0 ? root * dt * _inverseA : Math.Sign(dt) * Math.Min(Math.Abs(root * dt / _distance), 10.0 / Math.Sqrt(Math.Max(-_inverseA, 1e-30)));
            double low = double.NegativeInfinity;
            double high = double.PositiveInfinity;
            double c = 0.0, s = 0.0, r = 0.0;
            double before = double.PositiveInfinity;
            for (int i = 0; i < 200; i++)
            {
                double z = _inverseA * x * x;
                Stumpff(z, out c, out s);
                r = x * x * c + rv * x * (1.0 - z * s) + _distance * (1.0 - z * c);
                double t = x * x * x * s + rv * x * x * c + _distance * x * (1.0 - z * s);
                double miss = root * dt - t;
                if (Math.Abs(miss / r) <= 1e-13 * Math.Max(1.0, Math.Abs(x))) break;
                if (miss > 0.0) low = x;
                else high = x;
                double next = x + miss / r;

                // Halve the bracket when Newton leaves it, or creeps, as far out on an escape.
                bool creeps = !double.IsInfinity(low) && !double.IsInfinity(high) && Math.Abs(next - x) > 0.5 * before;
                if (!(next > low && next < high) || creeps)
                {
                    next = double.IsInfinity(low) ? 2.0 * x - 1.0 : double.IsInfinity(high) ? 2.0 * x + 1.0 : 0.5 * (low + high);
                }

                before = Math.Abs(next - x);
                bool done = before <= 1e-13 * Math.Max(1.0, Math.Abs(x));
                x = next;
                if (done) break;
            }

            double zz = _inverseA * x * x;
            Stumpff(zz, out c, out s);
            r = x * x * c + rv * x * (1.0 - zz * s) + _distance * (1.0 - zz * c);
            double f = 1.0 - x * x * c / _distance;
            double g = dt - x * x * x * s / root;
            double fDot = root * x * (zz * s - 1.0) / (r * _distance);
            double gDot = 1.0 - x * x * c / r;
            return new State(f * _state.Position + g * _state.Velocity, fDot * _state.Position + gDot * _state.Velocity);
        }

        internal static void Stumpff(double z, out double c, out double s)
        {
            if (z > 1e-3)
            {
                double root = Math.Sqrt(z);
                c = (1.0 - Math.Cos(root)) / z;
                s = (root - Math.Sin(root)) / (root * z);
            }
            else if (z < -1e-3)
            {
                double root = Math.Sqrt(-z);
                c = (Math.Cosh(root) - 1.0) / -z;
                s = (Math.Sinh(root) - root) / (root * -z);
            }
            else
            {
                c = 0.5 - z / 24.0 + z * z / 720.0;
                s = 1.0 / 6.0 - z / 120.0 + z * z / 5040.0;
            }
        }
    }

    /// <summary>Finds the path between two places in a given time.</summary>
    internal static class Lambert
    {
        /// <summary>Velocities at both ends, for less than one revolution. False when there is no such path.</summary>
        /// <param name="normal">The path turns right-handed about this.</param>
        public static bool TrySolve(Vec3 from, Vec3 to, double time, double mu, Vec3 normal, out Vec3 leave, out Vec3 arrive)
        {
            leave = arrive = Vec3.Zero;
            double r1 = from.Length;
            double r2 = to.Length;
            double cos = Vec3.Dot(from, to) / (r1 * r2);
            bool shortWay = Vec3.Dot(Vec3.Cross(from, to), normal) >= 0.0;
            double a = (shortWay ? 1.0 : -1.0) * Math.Sqrt(r1 * r2 * (1.0 + cos));
            if (!(Math.Abs(a) > 1e-6 * Math.Sqrt(r1 * r2)) || !(time > 0.0)) return false;

            double low = -4.0 * Math.PI * Math.PI * 4.0;
            double high = 4.0 * Math.PI * Math.PI;
            double y = 0.0;
            double z = 0.0;
            double root = Math.Sqrt(mu);
            for (int i = 0; i < 80; i++)
            {
                z = 0.5 * (low + high);
                double c, s;
                Conic.Stumpff(z, out c, out s);
                y = r1 + r2 + a * (z * s - 1.0) / Math.Sqrt(c);
                if (y < 0.0)
                {
                    low = z;
                    continue;
                }

                double x = Math.Sqrt(y / c);
                double t = (x * x * x * s + a * Math.Sqrt(y)) / root;
                if (Math.Abs(t - time) < 1e-10 * time) break;
                if (t < time) low = z;
                else high = z;
            }

            double g = a * Math.Sqrt(y / mu);
            if (!(Math.Abs(g) > 0.0)) return false;
            leave = (to - (1.0 - y / r1) * from) / g;
            arrive = ((1.0 - y / r2) * to - from) / g;
            return !double.IsNaN(leave.X + arrive.X);
        }
    }
}
