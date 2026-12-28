using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class AscentTests
    {
        private static readonly Vec3 Up = new Vec3(0.0, 0.0, 2.0);

        private static double PitchDegrees(Vec3 direction) => Math.Asin(direction.Z / direction.Length) * 180.0 / Math.PI;

        [Theory]
        [InlineData(0.0, 90.0)]
        [InlineData(0.25, 45.0)]
        [InlineData(1.0, -10.0)]
        public void Direction_TipsFromUpToThePlan(double climbed, double expectedPitch)
        {
            double tenDegrees = Math.PI / 18.0;
            var planned = new Vec3(Math.Cos(tenDegrees), 0.0, -Math.Sin(tenDegrees));

            Vec3 direction = Ascent.Direction(Up, planned, climbed);

            Assert.Equal(1.0, direction.Length, 9);
            Assert.Equal(expectedPitch, PitchDegrees(direction), 6);
            Assert.Equal(0.0, direction.Y, 9);
            Assert.True(direction.X > -1e-9);
        }

        [Fact]
        public void Direction_FollowsASteepPlanEarly()
        {
            var planned = new Vec3(0.1, 0.0, 1.0);

            Assert.True((Ascent.Direction(Up, planned, 0.25) - planned / planned.Length).Length < 1e-12);
        }

        [Fact]
        public void Direction_WhenThePlanIsStraightDown_IsUp()
        {
            Assert.True((Ascent.Direction(Up, -Up, 0.5) - Up / Up.Length).Length < 1e-12);
        }

        [Fact]
        public void TurningPoint_TurnsAboutTheAxisAndReturns()
        {
            double rate = 2.0 * Math.PI / 21549.425;
            var site = new Vec3(6.0e5, 0.0, 1.0e5);
            ITrajectory point = Ascent.TurningPoint(site, Up, rate, 50.0);

            Assert.True((point.PositionAt(50.0) - site).Length < 1e-6);
            Assert.True((point.VelocityAt(50.0) - new Vec3(0.0, 6.0e5 * rate, 0.0)).Length < 1e-9);
            Assert.True((point.PositionAt(50.0 + 0.5 * 21549.425) - new Vec3(-6.0e5, 0.0, 1.0e5)).Length < 1e-3);
        }
    }
}
