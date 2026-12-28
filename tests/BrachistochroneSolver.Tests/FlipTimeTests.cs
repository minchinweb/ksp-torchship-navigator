using System;
using System.Linq;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class FlipTimeTests
    {
        // Thrust along C − D·t, as in a burn without gravity.
        private static NBodyBurn Burn(Vec3 c, Vec3 d, double time, int samples)
        {
            double[] times = Enumerable.Range(0, samples).Select(i => time * i / (samples - 1)).ToArray();
            return new NBodyBurn(true, time, d, c, 1000.0, times, new Vec3[samples], times.Select(t => c - t * d).ToArray(), 1, 0.0, 0.0);
        }

        [Fact]
        public void FlipTime_OfASharpFlipBetweenSamples_IsExact()
        {
            NBodyBurn burn = Burn(new Vec3(1.0, 0.0, 0.0), new Vec3(1.0 / 43.0, 1e-9, 0.0), 100.0, 5);

            Assert.NotNull(burn.FlipTime);
            Assert.Equal(43.0, burn.FlipTime!.Value, 3);
        }

        [Fact]
        public void FlipTime_OfASlowTurn_IsHalfwayBetweenTheEnds()
        {
            NBodyBurn burn = Burn(new Vec3(1.0, 0.2, 0.0), new Vec3(0.03, 0.0, 0.0), 100.0, 201);

            Vec3 middle = burn.ThrustDirectionAt(burn.FlipTime!.Value);
            Assert.Equal(Vec3.Dot(middle, burn.ThrustDirectionAt(0.0)), Vec3.Dot(middle, burn.ThrustDirectionAt(100.0)), 6);
        }

        [Fact]
        public void FlipTime_WhenOnlyBrakingIsLeft_IsNull()
        {
            Assert.Null(Burn(new Vec3(1.0, 0.0, 0.0), new Vec3(0.001, 0.002, 0.0), 100.0, 11).FlipTime);
        }

        [Fact]
        public void FlipTime_WithoutSamples_IsNull()
        {
            Assert.Null(new NBodyBurn(false, double.NaN, Vec3.Zero, Vec3.Zero, 0.0, new double[0], new Vec3[0], new Vec3[0], 0, 0.0, 0.0).FlipTime);
        }
    }
}
