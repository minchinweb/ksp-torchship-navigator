using System.Collections.Generic;
using BrachistochroneSolver;
using Xunit;

namespace BrachistochroneSolver.Tests
{
    public class BurnProgressTests
    {
        [Fact]
        public void Corrections_DoNotRestartIt()
        {
            var burn = new BurnProgress();
            burn.Follow(100.0, 600.0, 1100.0, 40.0);
            Assert.Equal(BurnProgress.Step.Start, burn.Next(40.0));
            Assert.Equal(100.0, burn.NextTime(40.0));
            Assert.Equal(0.0, burn.ShareAt(40.0));

            burn.Follow(100.0, 600.0, 1100.0, 101.0);
            burn.Follow(350.0, 610.0, 1100.0, 350.5);
            Assert.Equal(100.0, burn.Start);
            Assert.Equal(610.0, burn.NextTime(351.0));
            Assert.Equal(0.25, burn.ShareAt(350.0), 6);

            // After the flip, plans have none, or one that is over.
            burn.Follow(700.0, null, 1110.0, 700.0);
            Assert.Equal(610.0, burn.Flip);
            Assert.Equal(BurnProgress.Step.End, burn.Next(700.0));
            Assert.Equal(1110.0, burn.NextTime(700.0));
            Assert.Equal(BurnProgress.Step.Over, burn.Next(1111.0));
        }

        [Fact]
        public void TheNextBurn_StartsAfresh()
        {
            var burn = new BurnProgress();
            burn.Follow(100.0, null, 200.0, 150.0);

            // Later on the same trip, right after the one before, and after pressing Plan again in the middle.
            burn.Follow(5000.0, null, 5100.0, 201.0);
            Assert.Equal(5000.0, burn.Start);
            burn.Follow(5000.0, null, 5100.0, 5050.0);
            burn.Follow(5102.0, null, 5200.0, 5101.0);
            Assert.Equal(5102.0, burn.Start);
            burn.Follow(5102.0, null, 5200.0, 5150.0);
            burn.Follow(5180.0, 5900.0, 6500.0, 5150.0);
            Assert.Equal(5180.0, burn.Start);
            Assert.Equal(5900.0, burn.Flip);
        }

        [Fact]
        public void DeltaVLeft_FallsToNothing()
        {
            Dictionary<string, SystemBody> bodies = StockSystem.Create();
            SystemBody kerbin = bodies["Kerbin"];
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, 0.0);
            CoastTrip trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, 0.0, bodies["Mun"], 3.0e5, new List<SystemBody>(bodies.Values), 15.0)!;
            TransferPlan plan = trip.Legs[0].Plan;
            double middle = 0.5 * (plan.StartTime + plan.ArrivalTime);
            Assert.Equal(plan.DeltaV, BurnProgress.DeltaVLeft(plan, plan.StartTime - 100.0));
            Assert.InRange(BurnProgress.DeltaVLeft(plan, middle), 0.45 * plan.DeltaV, 0.55 * plan.DeltaV);
            Assert.InRange(BurnProgress.DeltaVLeft(plan, plan.ArrivalTime - 0.01), 0.0, 0.01 * plan.DeltaV);
            Assert.Equal(0.0, BurnProgress.DeltaVLeft(plan, plan.ArrivalTime + 1.0));
        }

        [Theory]
        [InlineData(-1.0, 0)]
        [InlineData(0.0, 0)]
        [InlineData(0.5, 1)]
        [InlineData(1.5, 2)]
        [InlineData(2.5, 3)]
        [InlineData(12.0, 5)]
        [InlineData(1.0e7, 10)]
        public void Dots_GoOutTowardTheStep(double left, int dots) => Assert.Equal(dots, BurnProgress.Dots(left));

        [Theory]
        [InlineData(-3.0, "0s")]
        [InlineData(59.9, "59s")]
        [InlineData(250.0, "4m 10s")]
        [InlineData(7500.0, "2h 05m")]
        [InlineData(21600.0, "1d 0h")]
        [InlineData(100000.0, "4d 3h")]
        [InlineData(double.PositiveInfinity, "n/a")]
        public void Short_ShowsTwoUnits(double seconds, string text) => Assert.Equal(text, BurnProgress.Short(seconds, 21600));
    }
}
