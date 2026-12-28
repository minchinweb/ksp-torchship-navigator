using System;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class SpiralTests
    {
        private const double Mu = 3.5316e12;
        private static readonly State Low = StockSystem.Circular(Mu, 7.0e5, 1.0);

        [Fact]
        public void Outward_StartsInTheOrbitAndEndsWhereThrustWins()
        {
            Spiral spiral = Spiral.Create(Low, Mu, 0.98, false);

            Assert.True((spiral.At(0.0).Position - Low.Position).Length < 1e-6);
            double radius = spiral.At(spiral.Duration).Position.Length;
            Assert.InRange(0.98 * radius * radius / Mu, 2.0, 2.2);
        }

        [Fact]
        public void Outward_GainsTheEnergyTheThrustGives()
        {
            Spiral spiral = Spiral.Create(Low, Mu, 0.98, false);

            // Thrust along the travel adds accel × distance travelled.
            double length = 0.0;
            const int steps = 20000;
            for (int i = 0; i < steps; i++) length += spiral.At((i + 0.5) * spiral.Duration / steps).Velocity.Length * spiral.Duration / steps;
            double gained = Energy(spiral.At(spiral.Duration)) - Energy(Low);
            Assert.InRange(gained / (0.98 * length), 0.9999, 1.0001);
        }

        [Fact]
        public void Inward_EndsInTheOrbitAndBrakes()
        {
            Spiral spiral = Spiral.Create(Low, Mu, 0.98, true);

            State end = spiral.At(spiral.Duration);
            Assert.True((end.Position - Low.Position).Length < 1e-6);
            Assert.True((end.Velocity - Low.Velocity).Length < 1e-9);
            Assert.True(Vec3.Dot(spiral.DirectionAt(10.0), spiral.At(10.0).Velocity) < 0.0);
        }

        [Theory]
        [InlineData(50.0)]
        [InlineData(1e-9)]
        public void Create_WhenNotNeededOrHopeless_IsNull(double accel)
        {
            Assert.Null(Spiral.Create(Low, Mu, accel, false));
        }

        private static double Energy(State state) => 0.5 * Vec3.Dot(state.Velocity, state.Velocity) - Mu / state.Position.Length;
    }
}
