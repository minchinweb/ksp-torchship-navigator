using System;
using System.Collections.Generic;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    public class NBodyReSolveTests
    {
        private const double OneG = 9.80665;
        private const int Steps = 2000;

        // KSP 1.12 gravitational parameters (m³/s²), orbit radii (m) and Kerbin's sphere of influence (m).
        private const double MuSun = 1.1723e18;
        private const double MuKerbin = 3.5316e12;
        private const double MuMun = 6.5138e10;
        private const double MuJool = 2.8253e16;
        private const double KerbinOrbit = 13.599e9;
        private const double JoolOrbit = 68.773e9;
        private const double MunOrbit = 12.0e6;
        private const double KerbinSoi = 8.4159e7;

        private static readonly Vec3 PlaneX = Vec3.UnitX;
        private static readonly Vec3 PlaneY = new Vec3(0.0, 1.0, 0.0);

        private readonly ITestOutputHelper _output;

        public NBodyReSolveTests(ITestOutputHelper output)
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
            private readonly Vec3 _velocity;

            public Fixed(Vec3 position, Vec3 velocity)
            {
                _position = position;
                _velocity = velocity;
            }

            public Vec3 PositionAt(double time) => _position;

            public Vec3 VelocityAt(double time) => _velocity;
        }

        private static CircularOrbit Circle(double radius, double mu, double phase)
        {
            double rate = Math.Sqrt(mu / (radius * radius * radius));
            return new CircularOrbit(Vec3.Zero, radius, rate, phase, PlaneX, PlaneY);
        }

        private static Vec3 RandomUnit(Random rng)
        {
            var v = new Vec3(rng.NextDouble() * 2.0 - 1.0, rng.NextDouble() * 2.0 - 1.0, rng.NextDouble() * 2.0 - 1.0);
            return v / v.Length;
        }

        /// <summary>
        /// Plans the first integration step outside Kerbin's sphere of influence, scanning the planned
        /// burn in 1/40ths. Returns the time, or -1 if the ship never leaves within the burn.
        /// </summary>
        private static double FirstTimeOutsideSoi(
            State start,
            IReadOnlyList<GravitySource> bodies,
            ITrajectory kerbin,
            NBodyBurn plan)
        {
            for (int k = 1; k <= 40; k++)
            {
                double t = k * plan.TotalTime / 40.0;
                NBodyBurnSolver.Propagate(start, 0.0, bodies, OneG, plan.D, plan.C, t, Steps, 1.0,
                    out Vec3 r, out _, out _);
                if ((r - kerbin.PositionAt(t)).Length > KerbinSoi)
                {
                    return t;
                }
            }

            return -1.0;
        }

        [Theory]
        [InlineData(1.0e3, 0.01)]
        [InlineData(1.0e4, 1.0)]
        public void MunToJool_ReSolveAfterLeavingKerbinSoi_ConvergesFromPerturbedState(
            double positionErrorMetres, double velocityErrorMetresPerSecond)
        {
            ITrajectory kerbin = Circle(KerbinOrbit, MuSun, 0.0);
            ITrajectory jool = Circle(JoolOrbit, MuSun, 2.0);
            ITrajectory mun = new ChainedTrajectory(kerbin, Circle(MunOrbit, MuKerbin, 0.0));
            var bodies = new List<GravitySource>
            {
                new GravitySource(new Stationary(), MuSun),
                new GravitySource(kerbin, MuKerbin),
                new GravitySource(mun, MuMun),
                new GravitySource(jool, MuJool),
            };
            ITrajectory waypoint = new ChainedTrajectory(jool, new Fixed(new Vec3(-2.4e9, 0.0, 0.0), Vec3.Zero));

            var start = new State(mun.PositionAt(0.0) + new Vec3(1.0e6, 0.0, 0.0), mun.VelocityAt(0.0));
            NBodyBurn plan = NBodyBurnSolver.Solve(start, 0.0, waypoint, bodies, OneG);
            Assert.True(plan.Converged, $"plan residual {plan.PositionError} m, {plan.VelocityError} m/s");

            // The real ship starts with an error, and flies the planned costates.
            var rng = new Random(1234);
            var actualStart = new State(
                start.Position + positionErrorMetres * RandomUnit(rng),
                start.Velocity + velocityErrorMetresPerSecond * RandomUnit(rng));

            double tCut = FirstTimeOutsideSoi(actualStart, bodies, kerbin, plan);
            Assert.True(tCut > 0.0, "ship never left Kerbin's sphere of influence on the planned burn");

            NBodyBurnSolver.Propagate(actualStart, 0.0, bodies, OneG, plan.D, plan.C, tCut, Steps, 1.0,
                out Vec3 rCut, out Vec3 vCut, out _);

            NBodyBurn reSolve = NBodyBurnSolver.Solve(new State(rCut, vCut), tCut, waypoint, bodies, OneG);

            _output.WriteLine($"plan total {plan.TotalTime:F1} s, re-solve cut at {tCut:F1} s, re-solve remaining {reSolve.TotalTime:F1} s");
            _output.WriteLine($"re-solve position error {reSolve.PositionError:F3} m, velocity error {reSolve.VelocityError:F6} m/s");

            Assert.True(reSolve.Converged, $"re-solve residual {reSolve.PositionError} m, {reSolve.VelocityError} m/s");
            Assert.True(reSolve.PositionError < 100.0, $"re-solve position error {reSolve.PositionError} m");
        }
    }
}
