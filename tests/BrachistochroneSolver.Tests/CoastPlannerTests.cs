using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    public class CoastPlannerTests
    {
        private const double OneG = 9.80665;
        private const double StartTime = 5.0e6;
        private readonly Dictionary<string, SystemBody> _bodies = StockSystem.Create();
        private readonly ITestOutputHelper _output;

        public CoastPlannerTests(ITestOutputHelper output)
        {
            _output = output;
        }

        [Theory]
        [InlineData(2300.0, 0.0, 0.0)]
        [InlineData(2800.0, 300.0, 50.0)]
        [InlineData(3500.0, -500.0, 0.0)]
        public void Conic_KeepsEnergyAndComesBack(double along, double outward, double across)
        {
            const double mu = 3.5316e12;
            var state = new State(7.0e5 * Vec3.UnitX, new Vec3(outward, along, across));
            var path = new Conic(state, mu, 100.0);
            Func<State, double> energy = s => 0.5 * Vec3.Dot(s.Velocity, s.Velocity) - mu / s.Position.Length;
            for (double t = -3000.0; t < 9000.0; t += 700.0)
            {
                State there = path.StateAt(t);
                Assert.InRange(energy(there) - energy(state), -1.0, 1.0);
                State back = new Conic(there, mu, t).StateAt(100.0);
                Assert.True((back.Position - state.Position).Length < 0.01);
            }

            double low = path.PeriapsisTime;
            Assert.Equal(path.Periapsis, path.PositionAt(low).Length, 1);
        }

        // Short: what a burn fell short by, as after staging in the middle of it (m/s).
        [Theory]
        [InlineData("Mun", 3.0e5, 5.0)]
        [InlineData("Mun", 3.0e5, 20.0)]
        [InlineData("Mun", 3.0e5, 50.0)]
        [InlineData("Mun", 3.0e5, -30.0)]
        [InlineData("Minmus", 1.6e5, 50.0)]
        public void Continue_RecoversFromAShortBurn(string to, double radius, double shortBy)
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var bodies = new List<SystemBody>(_bodies.Values);
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            CoastTrip trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, StartTime, _bodies[to], radius, bodies, 15.0)!;
            TransferPlan first = trip.Legs[0].Plan;
            double time = first.ArrivalTime + 2.0;
            Vec3 velocity = first.Arrival.VelocityAt(time);
            var ship = new State(first.Arrival.PositionAt(time), velocity - (shortBy / velocity.Length) * velocity);
            CoastTrip? rest = CoastPlanner.Continue(ship, kerbin, time, trip.Goal, 15.0);
            Assert.NotNull(rest);
            _output.WriteLine($"short {shortBy}: {string.Join(", ", rest!.Legs.Select(l => $"{l.Name} {l.Plan.DeltaV:F1}"))}");
            Assert.InRange(rest.Legs[0].Plan.DeltaV, 0.9 * Math.Abs(shortBy), 2.0 * Math.Abs(shortBy) + 5.0);
        }

        // Near the edge of the sphere of influence every new plan failed, for 50 minutes on the way to the Mun.
        // Error: in speed after the first burn (m/s).
        [Theory]
        [InlineData("Mun", 3.0e5, 0.0)]
        [InlineData("Mun", 3.0e5, 0.2)]
        [InlineData("Mun", 2.2e5, 0.1)]
        [InlineData("Minmus", 1.6e5, 0.1)]
        [InlineData("Duna", 4.2e5, 0.02)]
        public void Continue_WorksUpToTheEdge(string to, double radius, double error)
        {
            Dictionary<string, SystemBody> all = StockSystem.CreateWithDuna();
            SystemBody kerbin = all["Kerbin"];
            SystemBody target = all[to];
            var bodies = new List<SystemBody>(all.Values);
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            CoastTrip trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, StartTime, target, radius, bodies, 15.0)!;
            TransferPlan first = trip.Legs[0].Plan;
            double time = first.ArrivalTime;
            var state = new State(first.Arrival.PositionAt(time), first.Arrival.VelocityAt(time) + error * new Vec3(0.6, -0.6, 0.5));
            var ship = new FlightSimulation(bodies, kerbin, state, time, 15.0, double.PositiveInfinity, 1.0, Vec3.UnitX);
            double begun = time;
            int tried = 0;
            var failed = new List<string>();
            double planned = trip.Rest().DeltaV;
            double highest = 0.0;
            while (ship.Body != target)
            {
                // Smaller steps toward the end.
                double left = Math.Max(0.0, (ship.State.Position + (ship.Body == target.Parent ? Vec3.Zero : ship.Body.Orbit.PositionAt(ship.Time)) - target.Orbit.PositionAt(ship.Time)).Length - target.SphereOfInfluence);
                double step = Math.Min(0.02 * (trip.ArrivalTime - begun), 30.0 + 0.1 * left / 500.0);
                ship.Burn(ship.Time + step, t => Vec3.UnitX, (t, p) => 0.0);
                Assert.True(ship.Time < trip.ArrivalTime, "never got there");
                CoastTrip? rest = CoastPlanner.Continue(ship.State, ship.Body, ship.Time, trip.Goal, 15.0);
                tried++;
                if (rest == null) failed.Add($"{trip.ArrivalTime - ship.Time:F0}");
                else if (ship.Body != target) highest = Math.Max(highest, rest.DeltaV);
            }

            _output.WriteLine($"edge {to} {error}: {failed.Count} of {tried} failed, rest {planned:F0}, highest {highest:F0} m/s, at {string.Join(" ", failed.Take(6))} ... {string.Join(" ", failed.Skip(Math.Max(6, failed.Count - 6)))} s before arrival, in the sphere {trip.ArrivalTime - ship.Time:F0} s before");
            Assert.Empty(failed);
            Assert.InRange(highest, 0.0, 1.5 * planned + 150.0);
        }

        // From all round the orbit. The time to leave comes less than once per turn, and arrivals are slow. Often
        // no trip was found.
        [Theory]
        [InlineData(4.0e6, 400.0)]
        [InlineData(5.6e6, 330.0)]
        [InlineData(7.0e6, 290.0)]
        public void Trip_StartsFromHighOrbitsToo(double startRadius, double most)
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var bodies = new List<SystemBody>(_bodies.Values);
            double speed = Math.Sqrt(kerbin.Mu / startRadius);
            for (int i = 0; i < 12; i++)
            {
                var place = new Vec3(Math.Cos(i * Math.PI / 6.0), Math.Sin(i * Math.PI / 6.0), 0.0);
                var state = new State(startRadius * place, speed * new Vec3(-place.Y, place.X, 0.0));
                var orbit = new KeplerOrbit(state, kerbin.Mu, StartTime);
                CoastTrip? trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, StartTime + 60.0, _bodies["Mun"], 3.0e5, bodies, i % 2 == 0 ? 14.4 : 29.67);
                _output.WriteLine($"high {startRadius:E1} {i}: {(trip == null ? "none" : $"{trip.DeltaV:F0} m/s, waits {(trip.Legs[0].Plan.StartTime - StartTime) / 3600.0:F1} h, takes {(trip.ArrivalTime - trip.Legs[0].Plan.StartTime) / 3600.0:F1} h")}");
                Assert.NotNull(trip);
                Assert.InRange(trip!.DeltaV, 100.0, most);
            }
        }

        // The engines stop for a few seconds in the first burn, and come back much weaker.
        [Fact]
        public void Burn_SurvivesStaging()
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var bodies = new List<SystemBody>(_bodies.Values);
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            double weak = 1.59 * OneG;
            CoastTrip trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, StartTime, _bodies["Mun"], 3.0e5, bodies, 0.95 * weak)!;
            TransferPlan plan = trip.Legs[0].Plan;
            double start = plan.StartTime;
            var ship = new FlightSimulation(
                bodies, kerbin, new State(orbit.PositionAt(start), orbit.VelocityAt(start)), start, weak, double.PositiveInfinity, 1.0, plan.DirectionAt(start, 0.0));
            double planned = start;
            for (double next; !double.IsPositiveInfinity(next = plan.NextCorrection(planned));)
            {
                TransferPlan flown = plan;
                ship.Burn(Math.Max(next, ship.Time), t => flown.DirectionAt(t, 1.0), (t, p) => t > start + 40.0 && t < start + 42.5 ? 0.0 : flown.AccelAt(t));
                planned = ship.Time;
                TransferPlan? better = TransferPlanner.Correct(plan, ship.State, ship.Body, ship.Time, kerbin, plan.Arrival, bodies, 0.95 * weak, 1.0);
                if (better != null && ship.Time > start + 43.0) Assert.InRange(better.AccelAt(ship.Time), 0.0, weak);
                _output.WriteLine($"at {ship.Time - start:F1} s of {plan.ArrivalTime - start:F1}: {(better == null ? "failed" : $"{better.AccelAt(ship.Time) / weak:P0}")}, off {(ship.State.Velocity - plan.Arrival.VelocityAt(ship.Time)).Length:F1} m/s");
                plan = better ?? plan;
            }

            TransferPlan last = plan;
            ship.Burn(plan.ArrivalTime, t => last.DirectionAt(t, 1.0), (t, p) => last.AccelAt(t));
            double off = (ship.State.Velocity - plan.Arrival.VelocityAt(ship.Time)).Length;
            _output.WriteLine($"end: off {off:F2} m/s, {(ship.State.Position - plan.Arrival.PositionAt(ship.Time)).Length:F0} m");
            Assert.InRange(off, 0.0, 5.0);
        }

        [Fact]
        public void Legs_SurviveSaving()
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            CoastTrip trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, StartTime, _bodies["Jool"], 1.0e7, new List<SystemBody>(_bodies.Values), 20.0)!;
            foreach (CoastLeg leg in trip.Legs)
            {
                TransferPlan copy = TransferPlan.FromText(leg.Plan.ToText(), leg.Body.Mu);
                Assert.True(copy.KeepsTime);
                double end = leg.Plan.ArrivalTime;
                Assert.Equal(leg.Plan.DeltaV, copy.DeltaV, 3);
                Assert.True((leg.Plan.Arrival.PositionAt(end) - copy.Arrival.PositionAt(end)).Length < 1.0);
                Assert.True((leg.Plan.Arrival.PositionAt(end + 5000.0) - copy.Arrival.PositionAt(end + 5000.0)).Length < 100.0);
                Assert.True((leg.Plan.DirectionAt(end - 10.0, 0.0) - copy.DirectionAt(end - 10.0, 0.0)).Length < 1e-6);
            }
        }

        // Against the usual Δv maps, which leave out losses (m/s).
        [Fact]
        public void Estimate_IsCloseToTheUsualMaps()
        {
            var bodies = new List<SystemBody>(_bodies.Values);
            SystemBody kerbin = _bodies["Kerbin"];
            SystemBody mun = _bodies["Mun"];
            var land = new Surface(6.0e5, 21549.4, r => r < 6.7e5 ? 1.225 * Math.Exp((6.0e5 - r) / 5600.0) : 0.0);
            var rock = new Surface(2.0e5, 138984.0, r => 0.0);
            var parts = new[]
            {
                TripEstimate.Launch(kerbin, land, 6.8e5, StartTime, 1.7 * OneG),
                TripEstimate.Coasting(kerbin, 6.8e5, mun, 2.2e5, StartTime, bodies, 1.0 * OneG),
                TripEstimate.Landing(mun, rock, 2.2e5, 1.0 * OneG),
                TripEstimate.Launch(mun, rock, 2.2e5, StartTime, 1.0 * OneG),
                TripEstimate.Coasting(mun, 2.2e5, kerbin, 6.8e5, StartTime, bodies, 1.0 * OneG),
                TripEstimate.Burning(kerbin, 6.8e5, mun, 2.2e5, StartTime, bodies, 1.0 * OneG, 4),
            };
            foreach (TripPart part in parts) _output.WriteLine($"part {part.Name}: {part.DeltaV:F0} m/s, {part.Time / 3600.0:F1} h after {part.Wait / 3600.0:F1} h");
            Assert.InRange(parts[0].DeltaV, 3000.0, 3800.0);
            Assert.InRange(parts[1].DeltaV, 1100.0, 1250.0);
            Assert.InRange(parts[2].DeltaV, 550.0, 1100.0);
            Assert.InRange(parts[3].DeltaV, 550.0, 750.0);
            Assert.InRange(parts[4].DeltaV, 1100.0, 1250.0);
            Assert.InRange(parts[5].DeltaV, 15000.0, 30000.0);
        }

        // Windows to Duna come every 909 days. The planner once waited for the second to save some 40 m/s.
        [Theory]
        [InlineData(0.25)]
        [InlineData(2.8)]
        [InlineData(3.9)]
        [InlineData(4.7)]
        public void Trip_TakesTheFirstGoodWindow(double part)
        {
            const double day = 21600.0;
            const double round = 909.0 * day;
            Dictionary<string, SystemBody> bodies = StockSystem.CreateWithDuna();
            SystemBody kerbin = bodies["Kerbin"];
            double now = StartTime + part * round;
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 6.8e5, 1.0), kerbin.Mu, now);
            CoastTrip? trip = CoastPlanner.Plan(orbit, orbit.Period, kerbin, now, bodies["Duna"], 4.2e5, new List<SystemBody>(bodies.Values), 1.5 * OneG);
            Assert.NotNull(trip);
            double wait = trip!.Legs[0].Plan.StartTime - now;
            _output.WriteLine($"window: from {part}, {trip.DeltaV:F0} m/s, waits {wait / day:F0} days, takes {(trip.ArrivalTime - now - wait) / day:F0}");
            Assert.InRange(wait, 0.0, 1.02 * round);
            Assert.InRange(trip.DeltaV, 1500.0, 1900.0);
        }

        // Cost: about what the usual Δv maps say, for kicks with no losses (m/s).
        [Theory]
        [InlineData("Kerbin", 7.0e5, "Kerbin", 2.6e6, 1.5, 900.0, 1100.0)]
        [InlineData("Kerbin", 7.0e5, "Mun", 3.0e5, 1.5, 1050.0, 1300.0)]
        [InlineData("Kerbin", 7.0e5, "Mun", 3.0e5, 0.3, 1050.0, 1350.0)]
        [InlineData("Kerbin", 7.0e5, "Minmus", 1.0e5, 1.0, 1000.0, 1350.0)]
        [InlineData("Mun", 3.0e5, "Kerbin", 7.0e5, 1.0, 1000.0, 1300.0)]
        [InlineData("Minmus", 1.0e5, "Kerbin", 7.0e5, 1.0, 1000.0, 1300.0)]
        [InlineData("Mun", 3.0e5, "Minmus", 1.0e5, 1.0, 250.0, 900.0)]
        [InlineData("Kerbin", 7.0e5, "Jool", 1.0e7, 2.0, 1900.0, 5500.0)]
        [InlineData("Kerbin", 6.8e5, "Duna", 4.2e5, 1.6, 1500.0, 1900.0)]
        public void Trip_EndsInTheRequestedOrbit(string from, double startRadius, string to, double endRadius, double gees, double least, double most)
        {
            Dictionary<string, SystemBody> all = to == "Duna" ? StockSystem.CreateWithDuna() : _bodies;
            SystemBody home = all[from];
            SystemBody target = all[to];
            var bodies = new List<SystemBody>(all.Values);
            double accel = gees * OneG;
            var orbit = new KeplerOrbit(StockSystem.Circular(home.Mu, startRadius, 1.0), home.Mu, StartTime);
            var clock = Stopwatch.StartNew();
            CoastTrip? trip = CoastPlanner.Plan(orbit, orbit.Period, home, StartTime + 60.0, target, endRadius, bodies, accel);
            Assert.NotNull(trip);
            double planned = trip!.DeltaV;
            double arrival = trip.ArrivalTime;
            _output.WriteLine($"trip {from}-{to} {gees} G: {string.Join(", ", trip.Legs.Select(l => $"{l.Name} {l.Plan.DeltaV:F1} m/s in {l.Plan.ArrivalTime - l.Plan.StartTime:F0} s"))}, " +
                $"starts in {(trip.Legs[0].Plan.StartTime - StartTime) / 3600.0:F1} h, takes {(arrival - trip.Legs[0].Plan.StartTime) / 3600.0:F1} h, planned in {clock.ElapsedMilliseconds} ms");

            // Fly it as the mod does: burn, coast, plan the rest again, with an error after every burn.
            double start = trip.Legs[0].Plan.StartTime;
            var ship = new FlightSimulation(
                bodies, home, new State(orbit.PositionAt(start), orbit.VelocityAt(start)), start, accel, double.PositiveInfinity, 1.0, trip.Legs[0].Plan.DirectionAt(start, 0.0));
            int burns = 0;
            while (trip != null)
            {
                TransferPlan plan = trip.Legs[0].Plan;
                bool last = trip.Legs.Count == 1;
                SystemBody before = ship.Body;
                CoastGoal goal = trip.Goal;
                Vec3 pointing = plan.DirectionAt(plan.StartTime, 0.0);
                bool moved = false;
                double look = burns > 0 ? trip.NextLook(ship.Time) : double.PositiveInfinity;
                while (ship.Time < plan.StartTime && !moved && ship.Time < look)
                {
                    ship.Burn(Math.Min(Math.Min(look, plan.StartTime), ship.Time + 600.0), t => pointing, (t, p) => 0.0);
                    moved = ship.Body != before;
                }

                Assert.False(ship.Crashed);
                if (moved || ship.Time < plan.StartTime)
                {
                    // In another sphere of influence: look again.
                    trip = CoastPlanner.Continue(ship.State, ship.Body, ship.Time, goal, accel) ?? trip;
                    if (trip.Legs[0].Body != ship.Body) Assert.True(trip.Legs[0].Plan.StartTime > ship.Time, "no plan after the change of body");
                    continue;
                }

                Assert.Equal(trip.Legs[0].Body, ship.Body);
                TransferPlan flown = TransferPlanner.Correct(plan, ship.State, ship.Body, ship.Time, ship.Body, plan.Arrival, bodies, accel, 1.0) ?? plan;
                ship.Burn(flown.ArrivalTime, t => flown.DirectionAt(t, 1.0), (t, p) => flown.AccelAt(t));
                burns++;
                _output.WriteLine($"  leg {trip.Legs[0].Name}: at {ship.Body.Name}, start {plan.StartTime - start:F0}, began {ship.Time - flown.ArrivalTime:F3} s from the end, {plan.DeltaV:F1} m/s, corrected {flown != plan} {flown.DeltaV:F1}, off {(ship.State.Position - plan.Arrival.PositionAt(ship.Time)).Length:F0} m, {(ship.State.Velocity - plan.Arrival.VelocityAt(ship.Time)).Length:F2} m/s, peak {plan.AccelAt(plan.StartTime):F2} {plan.AccelAt(plan.ArrivalTime):F2} of {accel:F2}");
                if (last) break;
                ship.Push((flown.DeltaV > 50.0 ? 1.0 : 0.05) * new Vec3(0.3, -0.4, 0.2));
                Assert.True(burns < 12, "too many burns");
                trip = CoastPlanner.Continue(ship.State, ship.Body, ship.Time, goal, accel) ?? trip.Rest();
            }

            var end = new Conic(ship.State, ship.Body.Mu, ship.Time);
            _output.WriteLine($"  planned {planned:F0}, spent {ship.Spent:F0} m/s in {burns} burns, orbit {end.Periapsis - endRadius:F0} to {end.Apoapsis - endRadius:F0} m off, at {ship.Body.Name}");
            Assert.Equal(target, ship.Body);
            Assert.InRange(end.Periapsis, 0.985 * endRadius, 1.015 * endRadius);
            Assert.InRange(end.Apoapsis, 0.985 * endRadius, 1.015 * endRadius);
            Assert.InRange(planned, least, most);
            Assert.InRange(ship.Spent, 0.0, 1.1 * planned + 30.0);
        }
    }
}
