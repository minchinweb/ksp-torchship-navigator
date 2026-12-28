using System;
using System.Collections.Generic;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    [Collection("Arrival phase search")]
    public class FuelBudgetTests
    {
        private const double StartTime = 5.0e6;
        private readonly Dictionary<string, SystemBody> _bodies = StockSystem.Create();
        private readonly ITestOutputHelper _output;

        public FuelBudgetTests(ITestOutputHelper output)
        {
            _output = output;
        }

        [Theory]
        [InlineData(double.PositiveInfinity, 1.0, true)]
        [InlineData(30000.0, 1.0, true)] // More than the 19 km/s that 1 G costs.
        [InlineData(12000.0, 0.3, true)]
        [InlineData(7000.0, 0.05, true)]
        [InlineData(1000.0, 0.0, false)] // No burn is that cheap.
        public void Strongest_UsesTheFuelThereIs(double budget, double leastGees, bool fits)
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var bodies = new List<SystemBody>(_bodies.Values);
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            int solves = 0;
            double accel;
            TransferPlan plan = FuelBudget.Strongest(9.80665, budget, a =>
            {
                solves++;
                return TransferPlanner.ToOrbit(orbit, kerbin, StartTime, orbit.Period, _bodies["Mun"], 2.5e5, bodies, a, Math.Max(1, Environment.ProcessorCount / 2));
            }, p => p.DeltaV, p => p.IsRough, out accel);

            _output.WriteLine($"budget {budget}: {plan.DeltaV:F0} m/s at {accel / 9.80665:F3} G, {(plan.ArrivalTime - StartTime) / 60.0:F0} min, {solves} solves");
            Assert.Equal(fits, plan.DeltaV <= budget);
            Assert.InRange(accel / 9.80665, leastGees, 1.0);
            if (fits && accel < 9.8) Assert.True(plan.DeltaV > 0.9 * budget, "leaves much of the fuel");
        }
    }
}
