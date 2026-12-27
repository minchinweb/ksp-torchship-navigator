using System;
using System.Collections.Generic;
using System.Diagnostics;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class NBodyBurnSolverTests
    {
        private const double OneG = 9.80665;

        // KSP 1.12 gravitational parameters (m³/s²) and orbit radii (m).
        private const double MuSun = 1.1723e18;
        private const double MuKerbin = 3.5316e12;
        private const double MuMun = 6.5138e10;
        private const double MuJool = 2.8253e16;
        private const double KerbinOrbit = 13.599e9;
        private const double JoolOrbit = 68.773e9;
        private const double MunOrbit = 12.0e6;

        private static readonly Vec3 PlaneX = Vec3.UnitX;
        private static readonly Vec3 PlaneY = new Vec3(0.0, 1.0, 0.0);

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

        [Fact]
        public void GravityFree_RestToRest_MatchesTheClosedForm()
        {
            var target = new Fixed(new Vec3(1000.0, 0.0, 0.0), Vec3.Zero);
            var start = new State(Vec3.Zero, Vec3.Zero);

            NBodyBurn burn = NBodyBurnSolver.Solve(start, 0.0, target, new List<GravitySource>(), OneG);

            Assert.True(burn.Converged, $"residual position {burn.PositionError}, velocity {burn.VelocityError}");
            Assert.Equal(2.0 * Math.Sqrt(1000.0 / OneG), burn.TotalTime, 3);
        }

        [Fact]
        public void WithCentralGravity_ConvergesAndHoldsAtFinerSteps()
        {
            // Ship in a 7000 km orbit around a planet, moving to a point on a 7500 km orbit.
            double mu = 3.5316e12;
            var bodies = new List<GravitySource> { new GravitySource(new Stationary(), mu) };
            double radius = 7.0e6;
            Vec3 shipPosition = new Vec3(radius, 0.0, 0.0);
            Vec3 shipVelocity = new Vec3(0.0, Math.Sqrt(mu / radius), 0.0);
            ITrajectory target = Circle(7.5e6, mu, 0.5);

            NBodyBurn burn = NBodyBurnSolver.Solve(new State(shipPosition, shipVelocity), 0.0, target, bodies, OneG);
            Assert.True(burn.Converged, $"residual position {burn.PositionError}, velocity {burn.VelocityError}");

            // Independent check: propagate the same costates with eight times the steps.
            NBodyBurnSolver.Propagate(new State(shipPosition, shipVelocity), 0.0, bodies, OneG, burn.D, burn.C, burn.TotalTime, 16000, 1.0, out Vec3 rEnd, out Vec3 vEnd, out _);
            double positionError = (rEnd - target.PositionAt(burn.TotalTime)).Length;
            double velocityError = (vEnd - target.VelocityAt(burn.TotalTime)).Length;
            Assert.True(positionError < 10.0, $"fine-step position error {positionError} m");
            Assert.True(velocityError < 0.05, $"fine-step velocity error {velocityError} m/s");
        }

        [Fact]
        public void MunToJoolWaypoint_WithSunKerbinJoolAndMunGravity_Converges()
        {
            // Stage one of Mun to Laythe: from the Mun to a point at rest relative to Jool, 2.4e9 m out.
            // Sun-centred frame. Kerbin and Jool orbit the Sun; Mun orbits Kerbin.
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

            var stopwatch = Stopwatch.StartNew();
            NBodyBurn burn = NBodyBurnSolver.Solve(start, 0.0, waypoint, bodies, OneG);
            stopwatch.Stop();

            Assert.True(burn.Converged, $"residual position {burn.PositionError} m, velocity {burn.VelocityError} m/s");
            Assert.True(burn.PositionError < 100.0, $"position error {burn.PositionError} m");
            Assert.True(stopwatch.ElapsedMilliseconds < 10000, $"took {stopwatch.ElapsedMilliseconds} ms");
        }
    }
}
