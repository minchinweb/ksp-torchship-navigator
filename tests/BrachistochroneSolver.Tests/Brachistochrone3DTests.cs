using System;
using System.Diagnostics;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class Brachistochrone3DTests
    {
        private const double OneG = 9.80665;

        [Fact]
        public void Collinear_RestToRest_MatchesTheClosedForm()
        {
            // Ship 1000 m from the target on the x-axis, at rest. Closed form: T = 2·sqrt(D/a).
            var burn = Brachistochrone3D.Solve(new Vec3(1000.0, 0.0, 0.0), Vec3.Zero, OneG);

            Assert.True(burn.Converged);
            Assert.Equal(2.0 * Math.Sqrt(1000.0 / OneG), burn.TotalTime, 4);
        }

        [Fact]
        public void Collinear_MovingTowardTarget_MatchesThe1DSolver()
        {
            double distance = 50000.0;
            double v0 = 300.0;
            var plan = Brachistochrone1D.Solve(distance, v0, OneG, 0.0);
            var burn = Brachistochrone3D.Solve(new Vec3(distance, 0.0, 0.0), new Vec3(-v0, 0.0, 0.0), OneG);

            Assert.True(plan.Feasible);
            Assert.True(burn.Converged);
            Assert.Equal(plan.TotalTime, burn.TotalTime, 3);
        }

        [Fact]
        public void LateralCase_ReachesRestAtTheTarget()
        {
            // Ship offset from the target and moving sideways: the 1-D solver cannot handle this.
            var burn = Brachistochrone3D.Solve(new Vec3(1.0e6, 2.0e5, 0.0), new Vec3(0.0, 300.0, 0.0), OneG);

            Assert.True(burn.Converged, $"position error {burn.PositionError} m, velocity error {burn.VelocityError} m/s");
            Assert.True(burn.PositionError < 1.0, $"position error {burn.PositionError} m");
            Assert.True(burn.VelocityError < 1e-2, $"velocity error {burn.VelocityError} m/s");
            Assert.True(burn.TotalTime > 0.0);
        }

        [Fact]
        public void LateralCase_ThrustDirectionIsAlwaysUnit()
        {
            var burn = Brachistochrone3D.Solve(new Vec3(1.0e6, 2.0e5, 0.0), new Vec3(0.0, 300.0, 0.0), OneG);

            for (int i = 0; i <= 10; i++)
            {
                double t = burn.TotalTime * i / 10.0;
                Assert.InRange(burn.ThrustDirection(t).Length, 1.0 - 1e-9, 1.0 + 1e-9);
            }
        }

        [Fact]
        public void LateralCase_RunsInReasonableTime()
        {
            var stopwatch = Stopwatch.StartNew();
            var burn = Brachistochrone3D.Solve(new Vec3(1.0e6, 2.0e5, 0.0), new Vec3(0.0, 300.0, 0.0), OneG);
            stopwatch.Stop();

            Assert.True(burn.Converged);
            Assert.True(stopwatch.ElapsedMilliseconds < 1000, $"took {stopwatch.ElapsedMilliseconds} ms");
        }

        [Theory]
        [InlineData(0.01)]
        [InlineData(1.0)]
        [InlineData(8.0)]
        public void NearlyCollinear_LongBurn_ReachesRestAtTheTarget(double lateralSpeed)
        {
            // A tiny sideways speed makes the thrust flip almost instant, much faster than one step of
            // a fixed-step integrator. Distances are those of the Jool approach.
            double distance = 2.3e9;
            var burn = Brachistochrone3D.Solve(new Vec3(distance, 0.0, 0.0), new Vec3(0.0, lateralSpeed, 0.0), OneG);

            Assert.True(burn.Converged, $"position error {burn.PositionError} m, velocity error {burn.VelocityError} m/s");
            Assert.True(burn.PositionError < 10.0, $"position error {burn.PositionError} m");
            Assert.True(burn.VelocityError < 1e-2, $"velocity error {burn.VelocityError} m/s");
            Assert.InRange(burn.TotalTime, 2.0 * Math.Sqrt(distance / OneG) - 1e-3, 2.0 * Math.Sqrt(distance / OneG) + 1.0);
        }

        [Fact]
        public void AlreadyAtTarget_ReturnsZeroTime()
        {
            var burn = Brachistochrone3D.Solve(Vec3.Zero, Vec3.Zero, OneG);

            Assert.True(burn.Converged);
            Assert.Equal(0.0, burn.TotalTime, 12);
        }
    }
}
