using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class Brachistochrone1DTests
    {
        private const double OneG = 9.80665;
        private const double Tolerance = 1e-9;

        // Distance covered by the three phases, for checking that the plan reaches the target.
        private static double DistanceCovered(BurnPlan plan, double v0, double accel)
        {
            double peak = plan.PeakSpeed;
            double accelDistance = (peak * peak - v0 * v0) / (2.0 * accel);
            double coastDistance = peak * plan.FlipDuration;
            double brakeDistance = peak * peak / (2.0 * accel);
            return accelDistance + coastDistance + brakeDistance;
        }

        [Fact]
        public void RestToRest_NoFlip_MatchesClosedForm()
        {
            double distance = 1000.0;
            var plan = Brachistochrone1D.Solve(distance, 0.0, OneG, 0.0);

            Assert.True(plan.Feasible);
            Assert.Equal(2.0 * Math.Sqrt(distance / OneG), plan.TotalTime, 9);
            Assert.Equal(plan.TotalTime / 2.0, plan.FlipStart, 9);
            Assert.Equal(Math.Sqrt(OneG * distance), plan.PeakSpeed, 9);
        }

        [Fact]
        public void RestToRest_NoFlip_CoversExactlyTheDistance()
        {
            double distance = 250000.0;
            var plan = Brachistochrone1D.Solve(distance, 0.0, OneG, 0.0);

            Assert.Equal(distance, DistanceCovered(plan, 0.0, OneG), 6);
        }

        [Fact]
        public void WithFlip_CoversExactlyTheDistance()
        {
            double distance = 1000.0;
            double accel = 1.0;
            double flip = 10.0;
            var plan = Brachistochrone1D.Solve(distance, 0.0, accel, flip);

            Assert.True(plan.Feasible);
            Assert.Equal(distance, DistanceCovered(plan, 0.0, accel), 6);
            Assert.Equal(plan.FlipStart + flip + plan.PeakSpeed / accel, plan.TotalTime, 9);
        }

        [Fact]
        public void WithInitialSpeed_CoversExactlyTheDistance()
        {
            double distance = 50000.0;
            double v0 = 300.0;
            double accel = OneG;
            double flip = 5.0;
            var plan = Brachistochrone1D.Solve(distance, v0, accel, flip);

            Assert.True(plan.Feasible);
            Assert.Equal(distance, DistanceCovered(plan, v0, accel), 6);
        }

        [Fact]
        public void TooLittleDistanceToStop_IsInfeasible()
        {
            // Already moving at 100 m/s with 10 m left and 1 m/s² of braking: no way to stop.
            var plan = Brachistochrone1D.Solve(10.0, 100.0, 1.0, 0.0);

            Assert.False(plan.Feasible);
        }

        [Fact]
        public void LatestFlipTime_AtRest_NoFlip_IsTheMidpoint()
        {
            double distance = 1000.0;
            var plan = Brachistochrone1D.Solve(distance, 0.0, OneG, 0.0);
            double? latest = Brachistochrone1D.LatestFlipTime(distance, 0.0, OneG, 0.0);

            Assert.NotNull(latest);
            Assert.Equal(plan.FlipStart, latest.Value, 9);
        }

        [Fact]
        public void LatestFlipTime_IsTheLastMomentThatStillStopsAtTarget()
        {
            double distance = 5000.0;
            double v0 = 200.0;
            double accel = OneG;
            double flip = 8.0;

            double? latest = Brachistochrone1D.LatestFlipTime(distance, v0, accel, flip);
            Assert.NotNull(latest);

            // Accelerate for the latest time, flip, then brake; the ship should land on the target.
            double t = latest.Value;
            double vAtFlip = v0 + accel * t;
            double x = v0 * t + 0.5 * accel * t * t;
            x += vAtFlip * flip;
            x += vAtFlip * vAtFlip / (2.0 * accel);

            Assert.Equal(distance, x, 6);
        }

        [Fact]
        public void LatestFlipTime_ReturnsNull_WhenAlreadyTooLate()
        {
            double? latest = Brachistochrone1D.LatestFlipTime(10.0, 100.0, 1.0, 0.0);

            Assert.Null(latest);
        }

        [Fact]
        public void MovingAway_AccelerationTowardTargetComesFirst()
        {
            // Speed of -100 m/s means moving away from the target: the peak must still be reached.
            double distance = 50000.0;
            double v0 = -100.0;
            double accel = OneG;
            var plan = Brachistochrone1D.Solve(distance, v0, accel, 0.0);

            Assert.True(plan.Feasible);
            Assert.True(plan.FlipStart > 0.0);
            Assert.Equal(distance, DistanceCovered(plan, v0, accel), 6);
        }

        [Fact]
        public void ZeroAcceleration_Throws()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => Brachistochrone1D.Solve(100.0, 0.0, 0.0, 0.0));
        }
    }
}
