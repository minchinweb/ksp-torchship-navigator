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
        private const double MuJool = 2.8253e14;
        private const double MuLaythe = 1.9620e12;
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

        [Theory]
        [InlineData(0.0, 0.0)]
        [InlineData(0.0, 3.1)]
        [InlineData(1.6, 0.0)]
        [InlineData(3.1, 1.6)]
        public void JoolToLaytheParkingOrbit_OneContinuousBurn_Converges(double laythePhase, double parkingPhase)
        {
            ITrajectory jool = Circle(JoolOrbit, MuSun, 2.0);
            ITrajectory laythe = new ChainedTrajectory(jool, Circle(LaytheOrbit, MuJool, laythePhase));
            ITrajectory laytheParking = new ChainedTrajectory(laythe, Circle(LaytheParkingRadius, MuLaythe, parkingPhase));
            var bodies = new List<GravitySource>
            {
                new GravitySource(new Stationary(), MuSun),
                new GravitySource(jool, MuJool),
                new GravitySource(laythe, MuLaythe),
            };

            ITrajectory stageOneEnd = new ChainedTrajectory(jool, new Fixed(new Vec3(-2.4e9, 0.0, 0.0)));
            var start = new State(stageOneEnd.PositionAt(0.0), stageOneEnd.VelocityAt(0.0));

            NBodyBurn burn = NBodyBurnSolver.Solve(start, 0.0, laytheParking, bodies, OneG);
            Assert.True(burn.Converged, $"residual {burn.PositionError} m, {burn.VelocityError} m/s");

            // The fast solver must agree on the target and lose little time to the optimum.
            NBodyBurn guided = GuidedBurnSolver.Solve(start, 0.0, laytheParking, bodies, OneG);
            Assert.True(guided.Converged, $"guided burn misses by {guided.PositionError} m");
            Assert.InRange(guided.TotalTime, burn.TotalTime - 0.1, 1.005 * burn.TotalTime);
            _output.WriteLine($"leg guided: {guided.TotalTime - burn.TotalTime:F2} s slower than the optimum");

            // Independent check: fly the same costates with eight times the steps.
            NBodyBurnSolver.Propagate(start, 0.0, bodies, OneG, burn.D, burn.C, burn.TotalTime, 16000, 1.0,
                out Vec3 rEnd, out Vec3 vEnd, out _);
            double positionError = (rEnd - laytheParking.PositionAt(burn.TotalTime)).Length;
            double velocityError = (vEnd - laytheParking.VelocityAt(burn.TotalTime)).Length;

            // Closest approach to each body's centre, over the last tenth of the burn.
            double nearestJool = double.PositiveInfinity;
            double nearestLaythe = double.PositiveInfinity;
            for (int k = 0; k <= 200; k++)
            {
                double time = burn.TotalTime * (0.9 + 0.1 * k / 200.0);
                NBodyBurnSolver.Propagate(start, 0.0, bodies, OneG, burn.D, burn.C, time, 2000, 1.0, out Vec3 r, out _, out _);
                nearestJool = Math.Min(nearestJool, (r - jool.PositionAt(time)).Length);
                nearestLaythe = Math.Min(nearestLaythe, (r - laythe.PositionAt(time)).Length);
            }

            _output.WriteLine($"leg direct ({laythePhase}, {parkingPhase}): time {burn.TotalTime:F1} s, iterations {burn.Iterations}, " +
                              $"fine-step error {positionError:F3} m, {velocityError:F6} m/s, " +
                              $"nearest Jool {nearestJool / 1000.0:F0} km, nearest Laythe {nearestLaythe / 1000.0:F0} km");
            Assert.True(nearestJool > 6.0e6, $"path passes {nearestJool} m from Jool's centre");
            Assert.True(nearestLaythe > 5.0e5, $"path passes {nearestLaythe} m from Laythe's centre");
            Assert.True(positionError < 100.0, $"fine-step position error {positionError} m");
            Assert.True(velocityError < 0.1, $"fine-step velocity error {velocityError} m/s");
        }
    }
}
