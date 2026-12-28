using System;
using System.Collections.Generic;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    public class NBodyStageTwoTests
    {
        private const double OneG = 9.80665;

        // KSP 1.12 gravitational parameters (m³/s²) and radii (m).
        private const double MuSun = 1.1723e18;
        private const double MuJool = 2.8253e16;
        private const double MuLaythe = 2.9430e12;
        private const double JoolOrbit = 68.773e9;
        private const double LaytheOrbit = 27.184e6;
        private const double LaytheParkingRadius = 1.1e6; // 500 km body radius plus 600 km altitude.

        private static readonly Vec3 PlaneX = Vec3.UnitX;
        private static readonly Vec3 PlaneY = new Vec3(0.0, 1.0, 0.0);

        private readonly ITestOutputHelper _output;

        public NBodyStageTwoTests(ITestOutputHelper output)
        {
            _output = output;
        }

        private sealed class Stationary : ITrajectory
        {
            public Vec3 PositionAt(double time) => Vec3.Zero;

            public Vec3 VelocityAt(double time) => Vec3.Zero;
        }

        private sealed class Fixed : ITrajectory
        {
            private readonly Vec3 _position;

            public Fixed(Vec3 position)
            {
                _position = position;
            }

            public Vec3 PositionAt(double time) => _position;

            public Vec3 VelocityAt(double time) => Vec3.Zero;
        }

        private static CircularOrbit Circle(double radius, double mu, double phase)
        {
            double rate = Math.Sqrt(mu / (radius * radius * radius));
            return new CircularOrbit(Vec3.Zero, radius, rate, phase, PlaneX, PlaneY);
        }

        [Fact]
        public void JoolToLaytheParkingOrbit_ThreeLegs_EachConverges()
        {
            ITrajectory sun = new Stationary();
            ITrajectory jool = Circle(JoolOrbit, MuSun, 2.0);
            ITrajectory laythe = new ChainedTrajectory(jool, Circle(LaytheOrbit, MuJool, 0.0));
            ITrajectory laytheParking = new ChainedTrajectory(laythe, Circle(LaytheParkingRadius, MuLaythe, 0.0));

            // The real bodies, on their real orbits, throughout.
            var bodies = new List<GravitySource>
            {
                new GravitySource(sun, MuSun),
                new GravitySource(jool, MuJool),
                new GravitySource(laythe, MuLaythe),
            };

            // Each leg is a rest point relative to Jool, except the last, which is the Laythe parking orbit.
            ITrajectory[] targets =
            {
                new ChainedTrajectory(jool, new Fixed(new Vec3(-1.0e8, 0.0, 0.0))),
                new ChainedTrajectory(jool, new Fixed(new Vec3(-3.0e7, 0.0, 0.0))),
                laytheParking,
            };

            ITrajectory stageOneEnd = new ChainedTrajectory(jool, new Fixed(new Vec3(-2.4e9, 0.0, 0.0)));
            var state = new State(stageOneEnd.PositionAt(0.0), stageOneEnd.VelocityAt(0.0));
            double time = 0.0;

            NBodyBurn burn = null;
            for (int leg = 0; leg < targets.Length; leg++)
            {
                burn = NBodyBurnSolver.Solve(state, time, targets[leg], bodies, OneG);
                _output.WriteLine($"leg {leg + 1}: converged {burn.Converged}, time {burn.TotalTime:F1} s, " +
                                  $"position error {burn.PositionError:F3} m, velocity error {burn.VelocityError:F6} m/s");
                if (!burn.Converged)
                {
                    break;
                }

                time += burn.TotalTime;
                state = new State(targets[leg].PositionAt(time), targets[leg].VelocityAt(time));
            }

            Assert.True(burn.Converged, $"last leg residual {burn.PositionError} m, {burn.VelocityError} m/s");
            Assert.True(burn.PositionError < 100.0, $"position error {burn.PositionError} m");
            Assert.True(burn.VelocityError < 0.1, $"velocity error {burn.VelocityError} m/s");
        }
    }
}
