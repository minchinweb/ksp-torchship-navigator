using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class ArrivalSolverTests
    {
        private const double OneG = 9.80665;

        /// <summary>A target moving at constant velocity along a line: the simplest moving target.</summary>
        private sealed class LinearMotion : ITrajectory
        {
            private readonly Vec3 _start;
            private readonly Vec3 _velocity;

            public LinearMotion(Vec3 start, Vec3 velocity)
            {
                _start = start;
                _velocity = velocity;
            }

            public Vec3 PositionAt(double time) => _start + time * _velocity;

            public Vec3 VelocityAt(double time) => _velocity;
        }

        [Fact]
        public void StationaryTarget_MatchesRestToRestClosedForm()
        {
            var target = new LinearMotion(new Vec3(1000.0, 0.0, 0.0), Vec3.Zero);

            var solution = ArrivalSolver.Solve(Vec3.Zero, Vec3.Zero, 0.0, target, OneG, 0.0);

            Assert.True(solution.Converged);
            Assert.Equal(2.0 * Math.Sqrt(1000.0 / OneG), solution.ArrivalTime - solution.StartTime, 6);
            Assert.Equal(0.0, solution.LateralSpeed, 9);
        }

        [Fact]
        public void TargetMovingAway_ShipCatchesItAtTheCorrectPoint()
        {
            // Ship at rest at the origin, target 1000 km out and moving away at 2 km/s along the same line.
            // In the inertial frame, the ship must reach the target's position at the arrival time.
            double u = 2000.0;
            double startX = 1.0e6;
            var target = new LinearMotion(new Vec3(startX, 0.0, 0.0), new Vec3(u, 0.0, 0.0));

            var solution = ArrivalSolver.Solve(Vec3.Zero, Vec3.Zero, 0.0, target, OneG, 5.0);
            Assert.True(solution.Converged);

            // Replay the plan in the inertial frame. The relative peak speed is the plan's PeakSpeed,
            // so the inertial peak is PeakSpeed + u, and the ship ends at the target's speed u.
            BurnPlan plan = solution.Plan;
            double t1 = plan.FlipStart;
            double v1 = OneG * t1;
            double x1 = 0.5 * OneG * t1 * t1;
            double x2 = x1 + v1 * plan.FlipDuration;
            double t2 = plan.PeakSpeed / OneG;
            double x3 = x2 + v1 * t2 - 0.5 * OneG * t2 * t2;

            double shipX = x3;
            double targetX = startX + u * solution.ArrivalTime;

            Assert.Equal(targetX, shipX, 3);
            Assert.Equal(u, v1 - OneG * t2, 6);
        }

        [Fact]
        public void CircularOrbitTarget_Converges_WithBurnAlongTheStartingLine()
        {
            // A target on a 7000 km circular orbit, completing a revolution in about 2 hours.
            double radius = 7.0e6;
            double rate = 2.0 * Math.PI / 7200.0;
            var target = new CircularOrbit(Vec3.Zero, radius, rate, 0.0, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
            Vec3 shipStart = new Vec3(-1.0e6, 0.0, 0.0);

            var solution = ArrivalSolver.Solve(shipStart, Vec3.Zero, 0.0, target, OneG, 5.0);

            Assert.True(solution.Converged);
            Assert.True(solution.ArrivalTime > solution.StartTime);

            // The burn runs along the line from the ship to the target's position at the start.
            Vec3 expected = (target.PositionAt(0.0) - shipStart) / (target.PositionAt(0.0) - shipStart).Length;
            Assert.InRange(Vec3.Dot(solution.BurnDirection, expected), 1.0 - 1e-9, 1.0 + 1e-9);
        }

        [Fact]
        public void ShipCannotStop_ReturnsInfeasible()
        {
            var target = new LinearMotion(new Vec3(10.0, 0.0, 0.0), Vec3.Zero);

            var solution = ArrivalSolver.Solve(Vec3.Zero, new Vec3(100.0, 0.0, 0.0), 0.0, target, 1.0, 0.0);

            Assert.False(solution.Converged);
            Assert.False(solution.Plan.Feasible);
        }
    }
}
