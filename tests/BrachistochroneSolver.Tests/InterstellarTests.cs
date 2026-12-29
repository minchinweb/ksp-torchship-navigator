using System;
using System.Collections.Generic;
using System.Diagnostics;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    /// <summary>Trips from low Kerbin orbit to a moon of another star, planned again on the way in high time warp.</summary>
    [Collection("Arrival phase search")]
    public class InterstellarTests
    {
        private const double OneG = 9.80665;
        private const double StartTime = 1.09e7;
        private const double TurnTime = 9.0;
        private const double Orbit = 2.7e5;
        private static readonly int Threads = Math.Max(1, Environment.ProcessorCount / 2);

        // KSP's rates of time warp.
        private static readonly double[] Rates = { 1.0, 5.0, 10.0, 50.0, 100.0, 1000.0, 10000.0, 100000.0 };

        private readonly ITestOutputHelper _output;

        public InterstellarTests(ITestOutputHelper output)
        {
            _output = output;
        }

        // Farther: how many times as far away as in the Grannus Expansion Pack. 5000 is 0.7 light-years, with a top
        // speed of 1.9 times that of light. Lag: real time from one plan to the next, and again until it is flown (s).
        // The weakest engines start from high up, so that they need no spiral.
        [Theory]
        [InlineData(1.0, 0.06, 0.05)]
        [InlineData(1.0, 0.06, 0.3)]
        [InlineData(1.0, 1.0, 0.05)]
        [InlineData(1.0, 2.5, 0.05)]
        [InlineData(1.0, 3.2, 0.05)]
        [InlineData(1.0, 3.2, 0.3)]
        [InlineData(1.0, 4.0, 0.05)]
        [InlineData(1.0, 6.0, 0.05)]
        [InlineData(100.0, 6.0, 0.05)]
        [InlineData(5000.0, 6.0, 0.3)]
        public void CorrectedTripToAnotherStar_EndsInTheRequestedOrbit(double farther, double gees, double lag)
        {
            Dictionary<string, SystemBody> known = StockSystem.CreateWithGrannus(farther);
            var bodies = new List<SystemBody>(known.Values);
            SystemBody kerbin = known["Kerbin"];
            SystemBody moon = known["Belisama"];
            double engines = gees * OneG;
            double accel = TransferPlanner.ThrustShare * engines;
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, gees < 0.2 ? 2.06e7 : 7.0e5, 1.0), kerbin.Mu, StartTime);
            var clock = Stopwatch.StartNew();
            TransferPlan plan = TransferPlanner.ToOrbit(orbit, kerbin, StartTime, orbit.Period, moon, Orbit, bodies, accel, Threads);
            double took = clock.Elapsed.TotalSeconds;

            // The first plan may be rough at 1 G, but only a little: the corrections must then put it right.
            double distance = (known["Grannus"].Orbit.PositionAt(StartTime) - kerbin.Orbit.PositionAt(StartTime)).Length;
            Assert.InRange(plan.Burn.PositionError, 0.0, 1e-6 * distance);
            double firstMiss = plan.Burn.PositionError;
            double start = plan.StartTime;
            double expected = plan.ArrivalTime;
            double top = 0.5 * plan.DeltaV;

            // 30% of the mass is fuel that burns on the way.
            var ship = new FlightSimulation(
                bodies, kerbin, new State(orbit.PositionAt(start), orbit.VelocityAt(start)), start, engines,
                -accel * (expected - start) / Math.Log(0.7), 20.0 * Math.PI / 180.0, plan.DirectionAt(start, 0.0));
            Action<double> fly = until =>
            {
                TransferPlan flown = plan;
                ship.Burn(until, t => flown.DirectionAt(t, TurnTime), (t, pointing) => flown.AccelAt(t, pointing, TurnTime));
            };
            int corrections = 0;
            int failed = 0;
            double solving = 0.0;
            for (double planned = start; ;)
            {
                double left = (plan.IsBraking ? plan.ArrivalTime - 60.0 : plan.FlipTime!.Value - 25.0) - ship.Time;
                double rate = 1.0;
                foreach (double r in Rates) if (left >= 5.0 * r) rate = r;
                double next = Math.Max(ship.Time + lag * rate, plan.NextCorrection(planned));
                if (double.IsPositiveInfinity(next)) break;

                fly(next);
                planned = ship.Time;
                var one = Stopwatch.StartNew();
                TransferPlan? better = TransferPlanner.Correct(plan, ship.State, ship.Body, ship.Time, moon, plan.Arrival, bodies, accel, TurnTime, true);
                solving += one.Elapsed.TotalMilliseconds;
                fly(ship.Time + lag * rate);
                corrections++;
                if (better == null) failed++;
                else plan = better;
            }

            fly(plan.ArrivalTime);
            double radius = ship.State.Position.Length;
            double speed = ship.State.Velocity.Length - Math.Sqrt(moon.Mu / Orbit);
            _output.WriteLine($"star {farther} {gees} G lag {lag}: planned in {took:F2} s, missing by {firstMiss:F0} m, {expected - start:F0} s, top {top:G3} m/s, {corrections} corrections of {solving / corrections:F1} ms, " +
                $"{failed} failed, at {ship.Body.Name}, radius error {radius - Orbit:F1} m, speed error {speed:F3} m/s, late {ship.Time - expected:F0} s, {clock.Elapsed.TotalSeconds:F0} s");
            Assert.False(ship.Crashed);
            Assert.Equal(moon, ship.Body);
            Assert.InRange(radius, Orbit - 10.0, Orbit + 10.0);
            Assert.InRange(speed, -0.2, 0.2);
            Assert.True(failed <= 0.01 * corrections, $"{failed} of {corrections} corrections failed"); // The ship then holds the last plan.
        }

        // As the arrival time slips, the planned point moves around the moon until the moon is in the way.
        [Fact]
        public void Correct_WhenTheMoonIsInTheWay_TakesAnotherPointOfTheOrbit()
        {
            Dictionary<string, SystemBody> known = StockSystem.CreateWithGrannus();
            var bodies = new List<SystemBody>(known.Values);
            SystemBody kerbin = known["Kerbin"];
            SystemBody moon = known["Belisama"];
            double accel = TransferPlanner.ThrustShare * 3.2 * OneG;
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            TransferPlan plan = TransferPlanner.ToOrbit(orbit, kerbin, StartTime, orbit.Period, moon, Orbit, bodies, accel, Threads);
            double start = plan.StartTime;
            var ship = new State(orbit.PositionAt(start), orbit.VelocityAt(start));
            double period = 2.0 * Math.PI * Math.Sqrt(Orbit * Orbit * Orbit / moon.Mu);

            int blocked = 0;
            for (int i = 0; i < 12; i++)
            {
                double at = plan.ArrivalTime + i / 12.0 * period;
                var arrival = new KeplerOrbit(new State(plan.Arrival.PositionAt(at), plan.Arrival.VelocityAt(at)), moon.Mu, plan.ArrivalTime);
                if (TransferPlanner.Correct(plan, ship, kerbin, start, moon, arrival, bodies, accel, TurnTime) == null) blocked++;

                TransferPlan? moved = TransferPlanner.Correct(plan, ship, kerbin, start, moon, arrival, bodies, accel, TurnTime, true);
                Assert.NotNull(moved);
                Assert.True(moved!.Clearance >= 0.0);
                Assert.InRange(moved.Arrival.PositionAt(moved.ArrivalTime).Length, Orbit - 10.0, Orbit + 10.0);
            }

            _output.WriteLine($"star: {blocked} of 12 points blocked");
            Assert.InRange(blocked, 1, 11);
        }
    }
}
