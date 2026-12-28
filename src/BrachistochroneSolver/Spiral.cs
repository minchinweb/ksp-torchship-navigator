using System;
using System.Collections.Generic;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Climb away from a body, or descent to an orbit around it, with an engine too weak to beat its gravity
    /// near the ground. Thrust is along the direction of travel going out, and against it coming in.
    /// </summary>
    public sealed class Spiral
    {
        // The spiral covers the part where thrust is less than this many times gravity.
        private const double ThrustToGravity = 2.0;
        private const double StepShare = 0.01;
        private const int MaxSteps = 200000;

        private readonly List<double> _times = new List<double>();
        private readonly List<State> _states = new List<State>();
        private readonly List<Vec3> _accelerations = new List<Vec3>();

        private Spiral(State orbit, double mu, double accel, bool inward)
        {
            Orbit = orbit;
            Mu = mu;
            Accel = accel;
            IsInward = inward;
        }

        /// <summary>State where it leaves the orbit, or where it joins it when inward.</summary>
        public State Orbit { get; }

        public double Mu { get; }

        /// <summary>Thrust acceleration (m/s²).</summary>
        public double Accel { get; }

        public bool IsInward { get; }

        /// <summary>Length (s).</summary>
        public double Duration => _times[_times.Count - 1];

        /// <summary>Smallest distance from the body's centre (m).</summary>
        public double LowestRadius { get; private set; } = double.PositiveInfinity;

        /// <summary>Null when the engine is strong enough to do without, or too weak to get away.</summary>
        /// <param name="orbit">Where it leaves the orbit, or joins it when <paramref name="inward"/>.</param>
        /// <param name="mu">Gravitational parameter of the body (m³/s²).</param>
        public static Spiral Create(State orbit, double mu, double accel, bool inward)
        {
            // An inward spiral is an outward one run backwards in time.
            var spiral = new Spiral(orbit, mu, accel, inward);
            Vec3 r = orbit.Position;
            Vec3 v = inward ? -orbit.Velocity : orbit.Velocity;
            double time = 0.0;
            for (int i = 0; i < MaxSteps; i++)
            {
                spiral._times.Add(time);
                spiral._states.Add(new State(r, v));
                spiral.LowestRadius = Math.Min(spiral.LowestRadius, r.Length);
                spiral._accelerations.Add(Acceleration(r, v, mu, accel));
                if (accel * Vec3.Dot(r, r) >= ThrustToGravity * mu) return i > 0 ? spiral : null;

                double h = StepShare * OrbitTime(r.Length, mu);
                Vec3 a1 = Acceleration(r, v, mu, accel);
                Vec3 v2 = v + 0.5 * h * a1;
                Vec3 a2 = Acceleration(r + 0.5 * h * v, v2, mu, accel);
                Vec3 v3 = v + 0.5 * h * a2;
                Vec3 a3 = Acceleration(r + 0.5 * h * v2, v3, mu, accel);
                Vec3 v4 = v + h * a3;
                Vec3 a4 = Acceleration(r + h * v3, v4, mu, accel);
                r = r + (h / 6.0) * (v + 2.0 * v2 + 2.0 * v3 + v4);
                v = v + (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
                time += h;
            }

            return null;
        }

        /// <summary>State relative to the body, <paramref name="elapsed"/> seconds after the spiral starts.</summary>
        public State At(double elapsed)
        {
            double t = Math.Max(0.0, Math.Min(Duration, IsInward ? Duration - elapsed : elapsed));
            int after = _times.BinarySearch(t);
            if (after < 0) after = ~after;
            after = Math.Max(1, Math.Min(_times.Count - 1, after));

            double h = _times[after] - _times[after - 1];
            double x = (t - _times[after - 1]) / h;
            State a = _states[after - 1];
            State b = _states[after];
            Vec3 r = Hermite(a.Position, h * a.Velocity, b.Position, h * b.Velocity, x);
            Vec3 v = Hermite(a.Velocity, h * _accelerations[after - 1], b.Velocity, h * _accelerations[after], x);
            return new State(r, IsInward ? -v : v);
        }

        /// <summary>Thrust direction, <paramref name="elapsed"/> seconds after the spiral starts.</summary>
        public Vec3 DirectionAt(double elapsed)
        {
            Vec3 v = At(elapsed).Velocity;
            return (IsInward ? -1.0 : 1.0) / v.Length * v;
        }

        /// <summary>How far ahead to aim when keeping to the spiral (s).</summary>
        internal double LookAhead(double elapsed) => 0.3 * OrbitTime(At(elapsed).Position.Length, Mu);

        private static double OrbitTime(double radius, double mu) => Math.Sqrt(radius * radius * radius / mu);

        private static Vec3 Acceleration(Vec3 r, Vec3 v, double mu, double accel)
        {
            double distance = r.Length;
            return (accel / v.Length) * v - (mu / (distance * distance * distance)) * r;
        }

        private static Vec3 Hermite(Vec3 p0, Vec3 m0, Vec3 p1, Vec3 m1, double x)
        {
            double x2 = x * x;
            double x3 = x2 * x;
            return (2.0 * x3 - 3.0 * x2 + 1.0) * p0 + (x3 - 2.0 * x2 + x) * m0 + (3.0 * x2 - 2.0 * x3) * p1 + (x3 - x2) * m1;
        }
    }
}
