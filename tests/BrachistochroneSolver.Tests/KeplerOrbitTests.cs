using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class KeplerOrbitTests
    {
        private const double Mu = 3.5316e12;

        [Fact]
        public void Circular_MatchesCircularOrbit()
        {
            double radius = 7.0e5;
            double rate = Math.Sqrt(Mu / (radius * radius * radius));
            var circle = new CircularOrbit(Vec3.Zero, radius, rate, 0.7, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
            var orbit = new KeplerOrbit(new State(circle.PositionAt(100.0), circle.VelocityAt(100.0)), Mu, 100.0);

            foreach (double time in new[] { -5000.0, 100.0, 1234.0, 1.0e6 })
            {
                Assert.True((orbit.PositionAt(time) - circle.PositionAt(time)).Length < 0.01);
                Assert.True((orbit.VelocityAt(time) - circle.VelocityAt(time)).Length < 1e-4);
            }
        }

        [Theory]
        [InlineData(0.01)]
        [InlineData(0.26)]
        [InlineData(0.9)]
        public void Eccentric_MatchesNumericalIntegration(double eccentricity)
        {
            // Start partway round an inclined orbit, then follow it with RK4 for most of a revolution.
            double periapsis = 7.0e5;
            double speed = Math.Sqrt(Mu * (1.0 + eccentricity) / periapsis);
            var fromPeriapsis = new KeplerOrbit(new State(new Vec3(periapsis, 0.0, 0.0), new Vec3(0.0, 0.8 * speed, 0.6 * speed)), Mu, 0.0);
            double begin = 0.2 * fromPeriapsis.Period;
            Vec3 r = fromPeriapsis.PositionAt(begin);
            Vec3 v = fromPeriapsis.VelocityAt(begin);
            var orbit = new KeplerOrbit(new State(r, v), Mu, begin);

            int steps = 100000;
            double h = 0.75 * orbit.Period / steps;
            Func<Vec3, Vec3> gravity = p => (-Mu / (p.Length * p.Length * p.Length)) * p;
            for (int i = 0; i < steps; i++)
            {
                Vec3 k1 = gravity(r);
                Vec3 k2 = gravity(r + 0.5 * h * v);
                Vec3 k3 = gravity(r + 0.5 * h * v + 0.25 * h * h * k1);
                Vec3 k4 = gravity(r + h * v + 0.5 * h * h * k2);
                r = r + h * v + (h * h / 6.0) * (k1 + k2 + k3);
                v = v + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }

            double end = begin + 0.75 * orbit.Period;
            Assert.True((orbit.PositionAt(end) - r).Length < 1.0, $"position differs by {(orbit.PositionAt(end) - r).Length} m");
            Assert.True((orbit.VelocityAt(end) - v).Length < 1e-3, $"velocity differs by {(orbit.VelocityAt(end) - v).Length} m/s");
        }

        [Fact]
        public void EscapeOrbit_Throws()
        {
            var state = new State(new Vec3(7.0e5, 0.0, 0.0), new Vec3(0.0, 1.01 * Math.Sqrt(2.0 * Mu / 7.0e5), 0.0));

            Assert.Throws<ArgumentException>(() => new KeplerOrbit(state, Mu, 0.0));
        }
    }
}
