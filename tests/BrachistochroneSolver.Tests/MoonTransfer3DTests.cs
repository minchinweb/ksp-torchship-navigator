using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class MoonTransfer3DTests
    {
        private const double Mu = 3.5316e12; // Kerbin
        private const double Radius = 12.0e6; // Mun-like orbit
        private const double OneG = 9.80665;

        private static CircularOrbit Moon(double phase)
        {
            double rate = Math.Sqrt(Mu / (Radius * Radius * Radius));
            return new CircularOrbit(Vec3.Zero, Radius, rate, phase, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
        }

        [Fact]
        public void MoonToMoon_3D_ConvergesAndAddsNoLateralSpeedAtArrival()
        {
            // Ship co-moving with the origin moon, target 10° ahead, at 1 G.
            CircularOrbit origin = Moon(0.0);
            CircularOrbit target = Moon(10.0 * Math.PI / 180.0);
            var shipRelative = new State(new Vec3(1.0e5, 0.0, 0.0), Vec3.Zero);

            Arrival3DSolution solution = MoonTransfer.Solve3D(shipRelative, origin, target, 0.0, OneG);

            Assert.True(solution.Converged, $"iterations {solution.Iterations}");
            Assert.True(solution.Burn.PositionError < 10.0, $"position error {solution.Burn.PositionError} m");
            Assert.True(solution.Burn.VelocityError < 0.1, $"velocity error {solution.Burn.VelocityError} m/s");
        }
    }
}
