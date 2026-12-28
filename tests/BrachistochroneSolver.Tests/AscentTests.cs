using System;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    public class AscentTests
    {
        private readonly ITestOutputHelper _output;

        public AscentTests(ITestOutputHelper output)
        {
            _output = output;
        }

        private static readonly Vec3 Up = new Vec3(0.0, 0.0, 2.0);

        private static double PitchDegrees(Vec3 direction) => Math.Asin(direction.Z / direction.Length) * 180.0 / Math.PI;

        [Theory]
        [InlineData(0.0, 90.0)]
        [InlineData(0.25, 55.896)]
        [InlineData(1.0, -10.0)]
        public void Direction_TipsFromUpToThePlan(double climbed, double expectedPitch)
        {
            double tenDegrees = Math.PI / 18.0;
            var planned = new Vec3(Math.Cos(tenDegrees), 0.0, -Math.Sin(tenDegrees));

            Vec3 direction = Ascent.Direction(Up, planned, climbed);

            Assert.Equal(1.0, direction.Length, 9);
            Assert.Equal(expectedPitch, PitchDegrees(direction), 2);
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

        [Theory]
        [InlineData(10.0, 70.0)]
        [InlineData(10.0, 0.0)]
        [InlineData(1.8, 70.0)]
        [InlineData(1.8, 0.0)]
        public void Climb_StaysSlowEnoughAndLeavesTheAirAsPlanned(double gees, double plannedPitch)
        {
            const double mu = 3.5316e12;
            const double radius = 6.0e5;
            const double dt = 0.02;
            double pitch = plannedPitch * Math.PI / 180.0;
            var position = new Vec3(0.0, 0.0, radius + 75.0);
            var velocity = Vec3.Zero;
            double time = 0.0, mostPressure = 0.0, mostHeating = 0.0, worstAngle = 0.0;
            while (position.Length < radius + 7.0e4)
            {
                double height = position.Length - radius;
                Assert.True(height > 0.0 && time < 1000.0, $"at {height:F0} m after {time:F0} s");
                Vec3 up = position / position.Length;
                Vec3 level = Vec3.UnitX - Vec3.Dot(Vec3.UnitX, up) * up;
                Vec3 planned = Math.Sin(pitch) * up + (Math.Cos(pitch) / level.Length) * level;
                double density = 1.225 * Math.Exp(-height / 5600.0);
                double speed = velocity.Length;
                double gravity = mu / Vec3.Dot(position, position);
                Vec3 nose = Ascent.Steady(Ascent.Direction(up, planned, height / 7.0e4), velocity, density);
                double accel = Ascent.Accel(speed, density, gravity, gees * 9.80665);
                double pressure = 0.5 * density * speed * speed;
                mostPressure = Math.Max(mostPressure, pressure);
                mostHeating = Math.Max(mostHeating, Math.Sqrt(density) * speed * speed * speed);
                if (pressure > 1000.0) worstAngle = Math.Max(worstAngle, Math.Acos(Math.Min(1.0, Vec3.Dot(nose, velocity) / speed)) * 180.0 / Math.PI * pressure / 20000.0);
                velocity = velocity + dt * (accel * nose - gravity * up - (5.0e-5 * density * speed) * velocity);
                position = position + dt * velocity;
                time += dt;
            }

            double endPitch = Math.Asin(Vec3.Dot(velocity, position) / (velocity.Length * position.Length)) * 180.0 / Math.PI;
            _output.WriteLine($"climb {gees} G to {plannedPitch}°: {time:F0} s, {velocity.Length:F0} m/s at {endPitch:F0}°, up to {mostPressure / 1000.0:F1} kPa, heating {mostHeating:E1}, side load as {worstAngle:F1}° at 20 kPa");
            Assert.InRange(mostPressure, 0.0, 22000.0);
            Assert.InRange(mostHeating, 0.0, 3.6e8);
            Assert.InRange(worstAngle, 0.0, 5.1);
            Assert.InRange(endPitch, 10.0, 90.0);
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
