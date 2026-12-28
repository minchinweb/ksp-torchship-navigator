using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    [Collection("Arrival phase search")]
    public class TransferPlannerTests
    {
        private const double OneG = 9.80665;
        private const double StartTime = 5.0e6;
        private static readonly int Threads = Math.Max(1, Environment.ProcessorCount / 2);

        private readonly ITestOutputHelper _output;
        private readonly Dictionary<string, SystemBody> _bodies = new Dictionary<string, SystemBody>();

        public TransferPlannerTests(ITestOutputHelper output)
        {
            _output = output;

            // KSP 1.12: μ, keep-out radius, semi-major axis, eccentricity, inclination and node (degrees).
            Add("Sun", null, 1.1723328e18, 2.622e8, 0.0, 0.0, 0.0, 0.0);
            Add("Kerbin", "Sun", 3.5316e12, 6.7e5, 13.59984e9, 0.0, 0.0, 0.0);
            Add("Mun", "Kerbin", 6.5138398e10, 2.08e5, 1.2e7, 0.0, 0.0, 0.0);
            Add("Minmus", "Kerbin", 1.7658e9, 6.6e4, 4.7e7, 0.0, 6.0, 78.0);
            Add("Jool", "Sun", 2.82528e14, 6.2e6, 68.77356e9, 0.05, 1.304, 52.0);
            Add("Laythe", "Jool", 1.962e12, 5.5e5, 2.7184e7, 0.0, 0.0, 0.0);
        }

        private void Add(string name, string parentName, double mu, double keepOut, double a, double e, double inclination, double node)
        {
            if (parentName == null)
            {
                _bodies[name] = new SystemBody(name, null, null, mu, keepOut);
                return;
            }

            SystemBody parent = _bodies[parentName];
            double i = inclination * Math.PI / 180.0;
            double n = node * Math.PI / 180.0;
            double r = a * (1.0 - e);
            double speed = Math.Sqrt(parent.Mu * (1.0 + e) / r);
            var position = new Vec3(r * Math.Cos(n), r * Math.Sin(n), 0.0);
            var velocity = new Vec3(-speed * Math.Sin(n) * Math.Cos(i), speed * Math.Cos(n) * Math.Cos(i), speed * Math.Sin(i));
            _bodies[name] = new SystemBody(name, parent, new KeplerOrbit(new State(position, velocity), parent.Mu, 0.0), mu, keepOut);
        }

        private static State Circular(double mu, double radius, double phase)
        {
            double speed = Math.Sqrt(mu / radius);
            return new State(
                new Vec3(radius * Math.Cos(phase), radius * Math.Sin(phase), 0.0),
                new Vec3(-speed * Math.Sin(phase), speed * Math.Cos(phase), 0.0));
        }

        [Theory]
        [InlineData("Mun", 3.0e5, "Minmus", 1.0e5, "Kerbin", 1.0)]
        [InlineData("Kerbin", 7.0e5, "Mun", 2.5e5, "Kerbin", 1.0)]
        [InlineData("Kerbin", 7.0e5, "Mun", 2.5e5, "Kerbin", 50.0)]
        [InlineData("Kerbin", 7.0e5, "Laythe", 1.1e6, "Sun", 1.0)]
        [InlineData("Kerbin", 7.0e5, "Laythe", 1.1e6, "Sun", 150.0)]
        [InlineData("Kerbin", 7.0e5, "Laythe", 1.1e6, "Sun", 0.3)]
        [InlineData("Mun", 3.0e5, "Laythe", 1.1e6, "Sun", 1.0)]
        [InlineData("Laythe", 6.5e5, "Kerbin", 7.5e5, "Sun", 1.0)]
        [InlineData("Kerbin", 7.0e5, "Kerbin", 2.0e6, "Kerbin", 1.0)]
        public void ToOrbit_EndsInTheRequestedOrbit(
            string from, double startRadius, string to, double endRadius, string frameName, double gees)
        {
            SystemBody shipBody = _bodies[from];
            SystemBody target = _bodies[to];
            var ship = new KeplerOrbit(Circular(shipBody.Mu, startRadius, 1.0), shipBody.Mu, StartTime);

            var stopwatch = Stopwatch.StartNew();
            TransferPlan plan = TransferPlanner.ToOrbit(
                ship, shipBody, StartTime, ship.Period, target, endRadius, new List<SystemBody>(_bodies.Values), gees * OneG, Threads);
            stopwatch.Stop();
            Assert.True(plan != null, $"no usable plan after {stopwatch.ElapsedMilliseconds} ms");
            Assert.Equal(frameName, plan.Frame.Name);

            Assert.False(plan.IsRough, $"misses by {plan.Burn.PositionError} m");

            // Independent check: fly the steering with a separate integrator, and look at the final orbit.
            State end = Fly(plan, ship, shipBody, target, gees * OneG);
            double radius = end.Position.Length;
            double speed = end.Velocity.Length;
            double radial = Vec3.Dot(end.Position, end.Velocity) / radius;
            _output.WriteLine($"plan {from}-{to} {gees} G: wait {plan.Burn.StartTime - StartTime:F0} s, burn {plan.Burn.TotalTime:F1} s, clearance {plan.Clearance / 1000.0:F1} km, " +
                              $"end radius error {radius - endRadius:F2} m, speed error {speed - Math.Sqrt(target.Mu / endRadius):F4} m/s, " +
                              $"radial {radial:F4} m/s, took {stopwatch.ElapsedMilliseconds} ms");
            Assert.InRange(radius, endRadius - 100.0, endRadius + 100.0);
            Assert.InRange(speed, Math.Sqrt(target.Mu / endRadius) - 0.1, Math.Sqrt(target.Mu / endRadius) + 0.1);
            Assert.InRange(radial, -0.1, 0.1);
            Assert.True(plan.Clearance >= 0.0);
        }

        [Fact]
        public void ToRendezvous_MeetsAStationInAnotherOrbit()
        {
            SystemBody kerbin = _bodies["Kerbin"];
            var ship = new KeplerOrbit(Circular(kerbin.Mu, 7.5e5, 0.0), kerbin.Mu, StartTime);
            var station = new KeplerOrbit(Circular(kerbin.Mu, 1.2e6, 1.0), kerbin.Mu, StartTime);

            TransferPlan plan = TransferPlanner.ToRendezvous(
                ship, kerbin, StartTime, ship.Period, kerbin, station, new List<SystemBody>(_bodies.Values), OneG, Threads);

            Assert.NotNull(plan);
            State end = Fly(plan, ship, kerbin, kerbin, OneG);
            Assert.True((end.Position - station.PositionAt(plan.ArrivalTime)).Length < 100.0);
            Assert.True((end.Velocity - station.VelocityAt(plan.ArrivalTime)).Length < 0.1);
        }

        [Theory]
        [InlineData("Mun", 2.5e5, 1.5)]
        [InlineData("Mun", 2.5e5, 150.0)]
        [InlineData("Laythe", 1.1e6, 1.5)]
        public void ToOrbit_FromAboveTheLaunchPad_EndsInTheRequestedOrbit(string to, double endRadius, double gees)
        {
            const double day = 21549.425;
            SystemBody kerbin = _bodies["Kerbin"];
            SystemBody target = _bodies[to];
            ITrajectory pad = Ascent.TurningPoint(new Vec3(6.71e5, 0.0, 0.0), new Vec3(0.0, 0.0, 1.0), 2.0 * Math.PI / day, StartTime);

            TransferPlan plan = TransferPlanner.ToOrbit(
                pad, kerbin, StartTime, day, target, endRadius, new List<SystemBody>(_bodies.Values), gees * OneG, Threads);

            Assert.NotNull(plan);
            Assert.InRange((plan.FlipTime!.Value - plan.Burn.StartTime) / plan.Burn.TotalTime, 0.3, 0.7);
            _output.WriteLine($"plan pad-{to} {gees} G: flip at {plan.Burn.FlipTime / plan.Burn.TotalTime:P1}, launch wait {plan.Burn.StartTime - StartTime:F0} s, burn {plan.Burn.TotalTime:F1} s, rough {plan.IsRough}");
            Assert.False(plan.IsRough);
            State end = Fly(plan, pad, kerbin, target, gees * OneG);
            Assert.InRange(end.Position.Length, endRadius - 100.0, endRadius + 100.0);
        }

        [Fact]
        public void ToOrbit_OnASuborbitalPath_StartsBeforeFallingBack()
        {
            // On the far side of Kerbin from the Mun, a quarter turn before a periapsis inside the air.
            // Kerbin blocks an immediate start, and the clear side is only reached through the air.
            SystemBody kerbin = _bodies["Kerbin"];
            Vec3 mun = _bodies["Mun"].Orbit.PositionAt(StartTime);
            Vec3 away = -mun / mun.Length;
            var along = new Vec3(-away.Y, away.X, 0.0);
            double apoapsis = 1.2e6;
            double periapsis = 6.4e5;
            double eccentricity = (apoapsis - periapsis) / (apoapsis + periapsis);
            double radius = periapsis * (1.0 + eccentricity);
            double speed = Math.Sqrt(kerbin.Mu / radius);
            var ship = new KeplerOrbit(new State(radius * away, speed * along - eccentricity * speed * away), kerbin.Mu, StartTime);

            TransferPlan plan = TransferPlanner.ToOrbit(
                ship, kerbin, StartTime, ship.Period, _bodies["Mun"], 2.5e5, new List<SystemBody>(_bodies.Values), 1.5 * OneG, Threads);

            _output.WriteLine(plan == null ? "plan suborbital: none" : $"plan suborbital: wait {plan.Burn.StartTime - StartTime:F0} s");
            for (double t = StartTime; plan != null && t <= plan.Burn.StartTime; t += 1.0)
            {
                Assert.True(ship.PositionAt(t).Length >= kerbin.KeepOutRadius, $"waits {plan.Burn.StartTime - StartTime} s, through the air");
            }
        }

        [Fact]
        public void ToOrbit_StopsWhenCancelled()
        {
            SystemBody mun = _bodies["Mun"];
            var ship = new KeplerOrbit(Circular(mun.Mu, 3.0e5, 1.0), mun.Mu, StartTime);

            Assert.ThrowsAny<OperationCanceledException>(() => TransferPlanner.ToOrbit(
                ship, mun, StartTime, ship.Period, _bodies["Minmus"], 1.0e5,
                new List<SystemBody>(_bodies.Values), OneG, Threads, new CancellationToken(true)));
        }

        [Fact]
        public void ToOrbit_WithWeakThrustFromLowOrbit_GivesARoughPlanThatImprovesOnTheWay()
        {
            // 0.1 G cannot climb straight out of low Kerbin orbit. From high above Kerbin it can.
            SystemBody kerbin = _bodies["Kerbin"];
            var bodies = new List<SystemBody>(_bodies.Values);
            var low = new KeplerOrbit(Circular(kerbin.Mu, 7.0e5, 1.0), kerbin.Mu, StartTime);
            var high = new KeplerOrbit(Circular(kerbin.Mu, 2.0e7, 1.0), kerbin.Mu, StartTime);

            TransferPlan first = TransferPlanner.ToOrbit(
                low, kerbin, StartTime, low.Period, _bodies["Laythe"], 1.1e6, bodies, 0.1 * OneG, Threads);
            TransferPlan later = TransferPlanner.ToOrbit(
                high, kerbin, StartTime, high.Period, _bodies["Laythe"], 1.1e6, bodies, 0.1 * OneG, Threads);

            Assert.NotNull(first);
            Assert.NotNull(later);
            _output.WriteLine($"plan 0.1 G: from low orbit misses by {first.Burn.PositionError:E1} m, from high orbit by {later.Burn.PositionError:E1} m");
            Assert.True(first.Burn.PositionError < 1.0e9, $"rough plan misses by {first.Burn.PositionError} m");
            Assert.True(later.Burn.PositionError < first.Burn.PositionError || !later.IsRough);
        }

        private static Vec3 PositionIn(SystemBody frame, SystemBody body, double time) =>
            body == frame ? Vec3.Zero : PositionIn(frame, body.Parent, time) + body.Orbit.PositionAt(time);

        private static Vec3 VelocityIn(SystemBody frame, SystemBody body, double time) =>
            body == frame ? Vec3.Zero : VelocityIn(frame, body.Parent, time) + body.Orbit.VelocityAt(time);

        /// <summary>
        /// Flies the plan with plain RK4 in equal steps, steering by the directions a ship would be given.
        /// Returns the end state relative to the target body.
        /// </summary>
        private static State Fly(TransferPlan plan, ITrajectory ship, SystemBody shipBody, SystemBody target, double accel)
        {
            var pulling = new HashSet<SystemBody> { plan.Frame };
            foreach (SystemBody end in new[] { shipBody, target })
            {
                for (SystemBody b = end; b != plan.Frame; b = b.Parent) pulling.Add(b);
            }

            double startTime = plan.Burn.StartTime;
            Func<Vec3, double, Vec3> acceleration = (position, elapsed) =>
            {
                Vec3 sum = accel * plan.Burn.ThrustDirectionAt(elapsed);
                foreach (SystemBody b in pulling)
                {
                    Vec3 delta = position - PositionIn(plan.Frame, b, startTime + elapsed);
                    double distance = delta.Length;
                    sum = sum - (b.Mu / (distance * distance * distance)) * delta;
                }

                return sum;
            };

            Vec3 r = ship.PositionAt(startTime) + PositionIn(plan.Frame, shipBody, startTime);
            Vec3 v = ship.VelocityAt(startTime) + VelocityIn(plan.Frame, shipBody, startTime);
            int steps = accel > 100.0 * OneG ? 1000000 : 100000; // Strong thrust flips too fast for the longer steps.
            double h = plan.Burn.TotalTime / steps;
            for (int i = 0; i < steps; i++)
            {
                double t = i * h;
                Vec3 k1 = acceleration(r, t);
                Vec3 k2 = acceleration(r + 0.5 * h * v, t + 0.5 * h);
                Vec3 k3 = acceleration(r + 0.5 * h * v + 0.25 * h * h * k1, t + 0.5 * h);
                Vec3 k4 = acceleration(r + h * v + 0.5 * h * h * k2, t + h);
                r = r + h * v + (h * h / 6.0) * (k1 + k2 + k3);
                v = v + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }

            return new State(
                r - PositionIn(plan.Frame, target, plan.ArrivalTime),
                v - VelocityIn(plan.Frame, target, plan.ArrivalTime));
        }
    }
}
