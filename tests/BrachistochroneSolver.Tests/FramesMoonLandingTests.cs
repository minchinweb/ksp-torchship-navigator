using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class FramesMoonLandingTests
    {
        private const double MunGravity = 1.63;

        [Fact]
        public void Frames_RoundTripIsIdentity()
        {
            var body = new CircularOrbit(Vec3.Zero, 12.0e6, 1.0e-4, 0.3, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
            var relative = new State(new Vec3(10.0, -20.0, 30.0), new Vec3(1.0, 2.0, 3.0));

            State parent = Frames.ToParent(relative, body, 1234.5);
            State back = Frames.ToBody(parent, body, 1234.5);

            Assert.Equal(relative.Position.X, back.Position.X, 9);
            Assert.Equal(relative.Position.Y, back.Position.Y, 9);
            Assert.Equal(relative.Velocity.Z, back.Velocity.Z, 9);
        }

        [Fact]
        public void ShipCoMovingWithOrigin_HasTheOriginsParentVelocity()
        {
            var origin = new CircularOrbit(Vec3.Zero, 12.0e6, 1.0e-4, 0.0, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
            double t = 500.0;

            State inParent = Frames.ToParent(new State(Vec3.Zero, Vec3.Zero), origin, t);

            Assert.Equal(origin.VelocityAt(t).X, inParent.Velocity.X, 9);
            Assert.Equal(origin.VelocityAt(t).Y, inParent.Velocity.Y, 9);
        }

        [Fact]
        public void MoonToMoon_ConvergesInTheParentFrame()
        {
            // Two moons on a 12,000 km circle around Kerbin, starting 40° apart.
            // Orbital speed is sqrt(mu / r) with Kerbin's gravitational parameter.
            double mu = 3.5316e12;
            double radius = 12.0e6;
            double rate = Math.Sqrt(mu / (radius * radius * radius));
            var origin = new CircularOrbit(Vec3.Zero, radius, rate, 0.0, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
            var target = new CircularOrbit(Vec3.Zero, radius, rate, 40.0 * Math.PI / 180.0, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));

            // Ship at rest relative to the origin moon, just after leaving its sphere of influence.
            var solution = MoonTransfer.Solve(new State(new Vec3(1.0e5, 0.0, 0.0), Vec3.Zero), origin, target, 0.0, 1.0, 5.0);

            Assert.True(solution.Converged);
            Assert.True(solution.ArrivalTime > 0.0);
            // The moons' relative velocity is not along the line to the target, so the 1-D plan
            // cannot cancel it. LateralSpeed reports how much is left over.
            Assert.True(solution.LateralSpeed > 0.0);
        }

        [Fact]
        public void HoverPoint_SitsAtBodyRadiusPlusAltitude()
        {
            double radius = 200000.0;
            double altitude = 100.0;
            var hover = Landing.HoverPoint(Vec3.Zero, radius, altitude, 0.0, 0.0, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));

            Assert.Equal(radius + altitude, hover.PositionAt(0.0).Length, 6);
            Assert.Equal(radius + altitude, hover.PositionAt(777.0).Length, 6);
        }

        [Fact]
        public void IgnitionAltitude_MatchesTheClosedForm()
        {
            // With a = 2g, ignition happens at half the hover altitude.
            double altitude = 1000.0;
            double z = Landing.IgnitionAltitude(altitude, 2.0 * MunGravity, MunGravity);

            Assert.Equal(500.0, z, 9);
        }

        [Fact]
        public void SuicideBurn_TouchesDownGentlyWhenSimulated()
        {
            // Free-fall from rest at 1000 m, then burn at a = 2g. Simulated with small steps.
            double g = MunGravity;
            double a = 2.0 * g;
            double z = 1000.0;
            double v = 0.0; // downward speed, positive
            double dt = 1e-4;
            double ignitionAltitude = double.NaN;

            for (int step = 0; step < 10000000 && z > 0.0; step++)
            {
                bool burning = v * v / (2.0 * (a - g)) >= z;
                if (burning && double.IsNaN(ignitionAltitude))
                {
                    ignitionAltitude = z;
                }

                // v is downward-positive: thrust opposes the fall (decelerates), gravity speeds it up.
                double accelDown = burning ? -(a - g) : g;
                v += accelDown * dt;
                z -= v * dt;
                if (burning && v <= 0.0)
                {
                    break;
                }
            }

            Assert.InRange(ignitionAltitude, 499.0, 501.0);
            Assert.True(Math.Abs(v) < 0.5, $"touchdown speed {v} m/s");
        }

        [Fact]
        public void IgnitionRequiresThrustAboveGravity()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => Landing.IgnitionAltitude(100.0, 1.0, 2.0));
        }
    }
}
