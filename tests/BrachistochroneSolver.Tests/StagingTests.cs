using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class StagingTests
    {
        // Distance 1e7 m: 20 m/s² takes 28.3 km/s, 5 m/s² takes 14.1 km/s.
        [Theory]
        [InlineData(20.0, 30000.0, 5.0, 1000.0, 20.0)] // The first stage does it all.
        [InlineData(20.0, 10000.0, 5.0, 9000.0, 5.0)] // The weak stage has to brake.
        [InlineData(5.0, 1000.0, 20.0, 30000.0, 5.0)] // A stronger later stage does not help the start.
        [InlineData(0.0, 0.0, 5.0, 1000.0, 5.0)] // A stage without engines, such as a decoupler.
        [InlineData(0.0, 0.0, 0.0, 0.0, 0.0)]
        public void WeakestAccel_LooksAtTheStagesReached(double accel1, double deltaV1, double accel2, double deltaV2, double expected)
        {
            Assert.Equal(expected, Staging.WeakestAccel(new[] { new Stage(accel1, deltaV1), new Stage(accel2, deltaV2) }, 1.0e7));
        }

        [Theory]
        [InlineData(0.0, 20.0)]
        [InlineData(999.0, 20.0)]
        [InlineData(1000.0, 5.0)]
        [InlineData(9000.0, 5.0)] // Out of fuel: still the last stage.
        public void AccelAfter_FindsTheStageThatBurns(double used, double expected)
        {
            Assert.Equal(expected, Staging.AccelAfter(new[] { new Stage(20.0, 1000.0), new Stage(5.0, 500.0) }, used));
        }
    }
}
