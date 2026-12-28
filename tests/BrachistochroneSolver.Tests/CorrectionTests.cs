using System;
using System.Collections.Generic;
using System.Diagnostics;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    /// <summary>Flies whole trips, planning again on the way as the planner window does.</summary>
    [Collection("Arrival phase search")]
    public class CorrectionTests
    {
        private const double OneG = 9.80665;
        private const double StartTime = 5.0e6;
        private static readonly int Threads = Math.Max(1, Environment.ProcessorCount / 2);

        private readonly ITestOutputHelper _output;
        private readonly Dictionary<string, SystemBody> _bodies = StockSystem.Create();

        public CorrectionTests(ITestOutputHelper output)
        {
            _output = output;
        }

        // Push: how far off the plan the ship starts, as after a climb (m/s, and 50 m for each).
        // Fuel: share of the ship's mass burned on the way. Turn: degrees per second. Delay: seconds to plan.
        public static readonly TheoryData<string, double, string, double, double, double, double, double, double> Trips = new()
        {
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 1.0, 0.0, 180.0, 0.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 1.0, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 1.0, 0.2, 5.0, 3.0, 0.0 },
            { "Kerbin", 7.0e5, "Laythe", 1.1e6, 0.1, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 0.1, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 0.05, 0.2, 5.0, 3.0, 0.0 },
            { "Mun", 3.0e5, "Minmus", 1.0e5, 0.05, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Laythe", 1.1e6, 0.3, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 1.5, 0.2, 20.0, 1.0, 200.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 10.0, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 50.0, 0.0, 180.0, 0.0, 0.0 },
            { "Kerbin", 7.0e5, "Mun", 2.5e5, 50.0, 0.2, 20.0, 1.0, 0.0 },
            { "Mun", 3.0e5, "Minmus", 1.0e5, 1.0, 0.2, 20.0, 1.0, 0.0 },
            { "Mun", 3.0e5, "Kerbin", 7.0e5, 1.0, 0.2, 20.0, 1.0, 0.0 },
            { "Minmus", 1.6e5, "Kerbin", 7.0e5, 3.0, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Laythe", 1.1e6, 1.0, 0.2, 20.0, 1.0, 0.0 },
            { "Kerbin", 7.0e5, "Laythe", 1.1e6, 150.0, 0.2, 20.0, 1.0, 0.0 },
        };

        [Theory]
        [MemberData(nameof(Trips))]
        public void CorrectedTrip_EndsInTheRequestedOrbit(string from, double startRadius, string to, double endRadius, double gees, double fuel, double turn, double delay, double push) =>
            Fly(from, startRadius, to, endRadius, gees, fuel, turn, delay, push, true);

        [Theory]
        [MemberData(nameof(Trips))]
        public void CorrectedTrip_AtFullThrustInTheFlip_EndsInTheRequestedOrbit(string from, double startRadius, string to, double endRadius, double gees, double fuel, double turn, double delay, double push) =>
            Fly(from, startRadius, to, endRadius, gees, fuel, turn, delay, push, false);

        private void Fly(string from, double startRadius, string to, double endRadius, double gees, double fuel, double turn, double delay, double push, bool ease)
        {
            SystemBody shipBody = _bodies[from];
            SystemBody target = _bodies[to];
            var bodies = new List<SystemBody>(_bodies.Values);
            double engines = gees * OneG;
            double accel = TransferPlanner.ThrustShare * engines;
            double turnTime = 180.0 / turn;
            var orbit = new KeplerOrbit(StockSystem.Circular(shipBody.Mu, startRadius, 1.0), shipBody.Mu, StartTime);
            TransferPlan plan = TransferPlanner.ToOrbit(orbit, shipBody, StartTime, orbit.Period, target, endRadius, bodies, accel, Threads);
            Assert.False(plan.IsRough, $"misses by {plan.Burn.PositionError:F0} m");
            double start = plan.StartTime;
            double expected = plan.ArrivalTime;

            var ship = new FlightSimulation(
                bodies, shipBody, new State((1.0 + 50.0 * push / startRadius) * orbit.PositionAt(start), orbit.VelocityAt(start) + new Vec3(0.0, 0.0, push)), start, engines,
                fuel > 0.0 ? -accel * (plan.ArrivalTime - start) / Math.Log(1.0 - fuel) : double.PositiveInfinity, turn * Math.PI / 180.0, plan.DirectionAt(start, 0.0));

            var clock = Stopwatch.StartNew();
            int corrections = 0, failed = 0;
            double planned = start;
            double most = 0.0;
            var failures = new int[4]; // Spiral out, before the flip, after it, spiral in.
            string lastFailure = "never";
            Action<double> fly = until =>
            {
                TransferPlan flown = plan;
                ship.Burn(until, t => flown.DirectionAt(t, turnTime), (t, pointing) => ease ? flown.AccelAt(t, pointing, turnTime) : flown.AccelAt(t));
            };
            while (true)
            {
                double next = Math.Max(ship.Time, plan.NextCorrection(planned));
                if (double.IsPositiveInfinity(next)) break;

                fly(next);
                planned = ship.Time;
                TransferPlan? better = TransferPlanner.Correct(
                    plan, ship.State, ship.Body, ship.Time, target, plan.Arrival, bodies, accel, turnTime);
                if (delay > 0.0) fly(ship.Time + delay);
                corrections++;
                if (better == null)
                {
                    failed++;
                    int part = planned < plan.Burn.StartTime - 1e-3 ? 0 : planned >= plan.BurnEnd - 1e-3 ? 3 : plan.IsBraking ? 2 : 1;
                    failures[part]++;
                    lastFailure = $"{planned - start:F0} s";
                }
                else if (planned < better.Burn.StartTime || planned >= better.BurnEnd - 1.0) plan = better;
                else plan = TransferPlan.FromText(better.ToText(), target.Mu)!; // As if saved and loaded each time.
                if (plan.IsBraking || plan.Capture != null) most = Math.Max(most, plan.AccelAt(ship.Time) / ship.FullAccel);
            }

            fly(plan.ArrivalTime);
            double radius = ship.State.Position.Length;
            double speed = ship.State.Velocity.Length;
            _output.WriteLine($"trip {from}-{to} {gees} G fuel {fuel} turn {turn} delay {delay} push {push} ease {ease}: spent {ship.Spent:F0} m/s, spirals {plan.Capture?.Duration:F0} s in, at {ship.Body.Name}, crashed {ship.Crashed}, radius error {radius - endRadius:F0} m, " +
                $"speed error {speed - Math.Sqrt(target.Mu / endRadius):F2} m/s, radial {Vec3.Dot(ship.State.Position, ship.State.Velocity) / radius:F2} m/s, " +
                $"late {ship.Time - expected:F1} s of {expected - start:F0}, {corrections} corrections, {failed} failed ({string.Join("/", failures)}, last {lastFailure}), braking up to {most:P0} throttle, {clock.Elapsed.TotalSeconds:F1} s");
            Assert.False(ship.Crashed);
            Assert.True(failed <= 0.1 * corrections, $"{failed} of {corrections} corrections failed"); // The ship then holds the last plan.
            Assert.Equal(target, ship.Body);
            Assert.InRange(radius, endRadius - 10.0, endRadius + 10.0);
            Assert.InRange(speed, Math.Sqrt(target.Mu / endRadius) - 0.2, Math.Sqrt(target.Mu / endRadius) + 0.2);
            Assert.InRange(Vec3.Dot(ship.State.Position, ship.State.Velocity) / radius, -0.2, 0.2);
            Assert.True(ship.Time - expected < 0.02 * (expected - start), "arrives late");
            Assert.True(most <= 1.0, "needs more than full thrust");
        }

        // From rest above the launch site, the orbit is 30 km up and 2.1 km/s away.
        [Theory]
        [InlineData(0.0, 9.0, 3600.0)]
        [InlineData(1.0, 9.0, 3600.0)]
        [InlineData(2.5, 9.0, 3600.0)]
        [InlineData(4.0, 5.0, 3600.0)]
        public void LaunchToLowOrbit_DoesNotGoOutOfItsWay(double siteAngle, double gees, double mostDeltaV)
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var bodies = new List<SystemBody>(_bodies.Values);
            ITrajectory site = Ascent.TurningPoint(
                6.71e5 * new Vec3(Math.Cos(siteAngle), Math.Sin(siteAngle), 0.0), new Vec3(0.0, 0.0, 1.0), 2.0 * Math.PI / 21549.4, StartTime);
            var clock = Stopwatch.StartNew();
            TransferPlan plan = TransferPlanner.ToOrbit(site, kerbin, StartTime, 0.0, kerbin, 7.0e5, bodies, TransferPlanner.ThrustShare * gees * OneG, Threads);
            _output.WriteLine($"launch {siteAngle} {gees} G: {plan.DeltaV:F0} m/s, {plan.ArrivalTime - StartTime:F0} s, rough {plan.IsRough}, planned in {clock.ElapsedMilliseconds} ms");
            Assert.False(plan.IsRough);
            Assert.InRange(plan.DeltaV, 2000.0, mostDeltaV);
        }

        // Longitude: of the site, from the side that faces Kerbin (degrees).
        [Theory]
        [InlineData("Kerbin", 7.0e5, "Mun", 2.0e5, 138984.0, 0.0, 9.0)]
        [InlineData("Kerbin", 7.0e5, "Mun", 2.0e5, 138984.0, 60.0, 9.0)]
        [InlineData("Kerbin", 7.0e5, "Mun", 2.0e5, 138984.0, 0.0, 1.0)]
        [InlineData("Mun", 3.0e5, "Kerbin", 6.0e5, 21549.4, 0.0, 9.0)]
        [InlineData("Mun", 3.0e5, "Kerbin", 6.0e5, 21549.4, 60.0, 9.0)]
        public void TripToALandingSite_EndsAtRestAboveIt(string from, double startRadius, string to, double radius, double day, double longitude, double gees)
        {
            SystemBody shipBody = _bodies[from];
            SystemBody target = _bodies[to];
            var bodies = new List<SystemBody>(_bodies.Values);
            double engines = gees * OneG;
            double accel = TransferPlanner.ThrustShare * engines;
            var orbit = new KeplerOrbit(StockSystem.Circular(shipBody.Mu, startRadius, 1.0), shipBody.Mu, StartTime);
            Vec3 facing = to == "Mun" ? -target.Orbit.PositionAt(StartTime) : shipBody.Orbit.PositionAt(StartTime);
            double angle = Math.Atan2(facing.Y, facing.X) + longitude * Math.PI / 180.0;
            double hover = target.KeepOutRadius + 1000.0;
            ITrajectory site = Ascent.TurningPoint(
                hover * new Vec3(Math.Cos(angle), Math.Sin(angle), 0.0), new Vec3(0.0, 0.0, 1.0), 2.0 * Math.PI / day, StartTime);

            TransferPlan plan = TransferPlanner.ToRendezvous(orbit, shipBody, StartTime, orbit.Period, target, site, bodies, accel, Threads);
            Assert.NotNull(plan);
            Assert.False(plan.IsRough, $"misses by {plan.Burn.PositionError:F0} m");
            var ship = new FlightSimulation(
                bodies, shipBody, new State(orbit.PositionAt(plan.StartTime), orbit.VelocityAt(plan.StartTime)), plan.StartTime, engines,
                double.PositiveInfinity, 20.0 * Math.PI / 180.0, plan.DirectionAt(plan.StartTime, 0.0));
            double planned = ship.Time;
            for (double next; !double.IsPositiveInfinity(next = plan.NextCorrection(planned));)
            {
                TransferPlan flown = plan;
                ship.Burn(Math.Max(next, ship.Time), t => flown.DirectionAt(t, 9.0), (t, pointing) => flown.AccelAt(t, pointing, 9.0));
                planned = ship.Time;
                plan = TransferPlanner.Correct(plan, ship.State, ship.Body, ship.Time, target, site, bodies, accel, 9.0) ?? plan;
            }

            TransferPlan last = plan;
            ship.Burn(plan.ArrivalTime, t => last.DirectionAt(t, 9.0), (t, pointing) => last.AccelAt(t, pointing, 9.0));
            double miss = (ship.State.Position - site.PositionAt(ship.Time)).Length;
            double speed = (ship.State.Velocity - site.VelocityAt(ship.Time)).Length;
            _output.WriteLine($"site {from}-{to} {longitude}° {gees} G: miss {miss:F1} m, speed {speed:F2} m/s, clearance {plan.Clearance:F0} m, crashed {ship.Crashed}");
            Assert.False(ship.Crashed);
            Assert.Equal(target, ship.Body);
            Assert.InRange(miss, 0.0, 10.0);
            Assert.InRange(speed, 0.0, 0.5);
        }

        [Fact]
        public void AccelAt_IsLowOnlyWhileTurningAtTheFlip()
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            TransferPlan plan = TransferPlanner.ToOrbit(
                orbit, kerbin, StartTime, orbit.Period, _bodies["Mun"], 2.5e5, new List<SystemBody>(_bodies.Values), OneG, Threads);
            double flip = plan.FlipTime!.Value;
            Vec3 before = plan.DirectionAt(flip - 6.0, 10.0);
            Vec3 after = plan.DirectionAt(flip, 10.0);
            Vec3 side = Vec3.Cross(after, new Vec3(0.3, 0.5, 0.8));
            side = side / side.Length;
            Func<double, Vec3> off = degrees => Math.Cos(degrees * Math.PI / 180.0) * after + Math.Sin(degrees * Math.PI / 180.0) * side;

            Assert.Equal(OneG, plan.AccelAt(flip - 6.0, before, 10.0), 9);
            Assert.Equal(OneG, plan.AccelAt(flip - 6.0, -before, 10.0), 9); // Not before the flip.
            Assert.Equal(TransferPlan.TurningShare * OneG, plan.AccelAt(flip - 4.0, before, 10.0), 9);
            Assert.Equal(TransferPlan.TurningShare * OneG, plan.AccelAt(flip + 20.0, off(16.0), 10.0), 9); // A slow turn.
            Assert.Equal(OneG, plan.AccelAt(flip, off(14.0), 10.0), 9);
        }

        [Theory]
        [InlineData(null)]
        [InlineData("")]
        [InlineData("True 1 2 3")]
        [InlineData("True 1 2 3 x 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34")]
        public void FromText_WhenDamaged_IsNull(string? text)
        {
            Assert.Null(TransferPlan.FromText(text!, 1.0e12));
        }

        [Fact]
        public void FromText_RestoresThePlan()
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var orbit = new KeplerOrbit(StockSystem.Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            TransferPlan plan = TransferPlanner.ToOrbit(
                orbit, kerbin, StartTime, orbit.Period, _bodies["Mun"], 2.5e5, new List<SystemBody>(_bodies.Values), OneG, Threads);

            TransferPlan copy = TransferPlan.FromText(plan.ToText(), _bodies["Mun"].Mu);

            Assert.Equal(plan.ArrivalTime, copy.ArrivalTime);
            Assert.Equal(plan.DeltaV, copy.DeltaV, 6);
            Assert.Equal(plan.FlipTime!.Value, copy.FlipTime!.Value, 2);
            for (double t = plan.Burn.StartTime; t < plan.ArrivalTime; t += 10.0)
            {
                Assert.True((plan.DirectionAt(t, 5.0) - copy.DirectionAt(t, 5.0)).Length < 1e-6);
                Assert.True((plan.Arrival.PositionAt(t) - copy.Arrival.PositionAt(t)).Length < 1.0);
            }
        }
    }
}
