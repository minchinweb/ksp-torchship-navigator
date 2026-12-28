using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace BrachistochroneSolver
{
    /// <summary>A burn from the ship's orbit to a target orbit.</summary>
    public sealed class TransferPlan
    {
        private readonly double _accel;

        /// <param name="accel">Thrust acceleration (m/s²), or 0 for a braking burn, which sets its own.</param>
        /// <param name="arrival">Path to arrive on, relative to the target body.</param>
        public TransferPlan(NBodyBurn burn, double accel, double clearance, SystemBody frame, ITrajectory arrival)
        {
            _accel = accel;
            Burn = burn;
            Clearance = clearance;
            Frame = frame;
            Arrival = arrival;
            DeltaV = AccelAt(burn.StartTime + 0.5 * burn.TotalTime) * burn.TotalTime;
        }

        public NBodyBurn Burn { get; }

        /// <summary>
        /// True when the burn misses the target by <see cref="NBodyBurn.PositionError"/>. It still points
        /// the right way: start it, and plan again on the way.
        /// </summary>
        public bool IsRough => !Burn.Converged;

        public double ArrivalTime => Burn.StartTime + Burn.TotalTime;

        /// <summary>When the ship should be halfway through its flip, or null when no flip is left.</summary>
        public double? FlipTime => Burn.StartTime + Burn.FlipTime;

        /// <summary>Thrust is on for the whole burn, so this is acceleration times burn time (m/s).</summary>
        public double DeltaV { get; }

        /// <summary>Smallest height of the path above any body's keep-out radius (m).</summary>
        public double Clearance { get; }

        /// <summary>True after the flip, when corrections change the thrust instead of flipping again.</summary>
        public bool IsBraking => _accel == 0.0;

        /// <summary>Path to arrive on, relative to the target body. Corrections keep to it.</summary>
        public ITrajectory Arrival { get; }

        /// <summary>Acceleration the engines should give at <paramref name="time"/> (m/s²).</summary>
        public double AccelAt(double time)
        {
            if (!IsBraking) return _accel;
            double elapsed = Math.Max(0.0, Math.Min(Burn.TotalTime, time - Burn.StartTime));
            return (Burn.C - elapsed * Burn.D).Length;
        }

        /// <summary>
        /// Direction to point at <paramref name="time"/>. Starts the flip half of <paramref name="turnTime"/>
        /// early, so that the ship is halfway round when the plan is.
        /// </summary>
        /// <param name="turnTime">Time the ship takes to turn around (s).</param>
        public Vec3 DirectionAt(double time, double turnTime)
        {
            double elapsed = time - Burn.StartTime;
            double? flip = Burn.FlipTime;
            bool turning = flip.HasValue && elapsed < flip.Value + 0.5 * turnTime && elapsed > flip.Value - 0.5 * turnTime;
            return Burn.ThrustDirectionAt(turning ? flip.Value + 0.5 * turnTime : elapsed);
        }

        /// <summary>Everything needed to steer by the plan and correct it, as one line for a save file.</summary>
        public string ToText()
        {
            var arrival = new State(Arrival.PositionAt(ArrivalTime), Arrival.VelocityAt(ArrivalTime));
            var numbers = new List<double> { _accel, Clearance, Burn.StartTime, Burn.TotalTime, Burn.PositionError, Burn.VelocityError };
            foreach (Vec3 v in new[] { Burn.C, Burn.D, arrival.Position, arrival.Velocity }) numbers.AddRange(new[] { v.X, v.Y, v.Z });
            return Burn.Converged + " " + string.Join(" ", numbers.Select(n => n.ToString("R", CultureInfo.InvariantCulture)));
        }

        /// <summary>
        /// Plan from <see cref="ToText"/>, or null when the text is damaged. It has no path samples and no
        /// <see cref="Frame"/>. Works for burns that steer along C − D·t, as all from <see cref="TransferPlanner"/> do.
        /// </summary>
        /// <param name="targetMu">Gravitational parameter of the body arrived at (m³/s²).</param>
        public static TransferPlan FromText(string text, double targetMu)
        {
            string[] parts = (text ?? string.Empty).Split(' ');
            bool converged;
            if (parts.Length != 19 || !bool.TryParse(parts[0], out converged)) return null;

            var n = new double[18];
            for (int i = 0; i < n.Length; i++)
            {
                if (!double.TryParse(parts[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out n[i])
                    || double.IsNaN(n[i]) || double.IsInfinity(n[i])) return null;
            }

            double total = n[3];
            if (!(total > 0.0)) return null;
            var c = new Vec3(n[6], n[7], n[8]);
            var d = new Vec3(n[9], n[10], n[11]);
            var burn = new NBodyBurn(
                converged, total, d, c, n[2], new[] { 0.0, total }, new Vec3[0], new[] { c, c - total * d }, 0, n[4], n[5]);
            var arrival = new State(new Vec3(n[12], n[13], n[14]), new Vec3(n[15], n[16], n[17]));
            return new TransferPlan(burn, n[0], n[1], null, new KeplerOrbit(arrival, targetMu, n[2] + total));
        }

        /// <summary>Body at the origin of the frame the burn was solved in.</summary>
        public SystemBody Frame { get; }
    }

    /// <summary>
    /// Plans a constant-thrust burn between two orbits anywhere in a star system. Tries departure points
    /// around the ship's orbit and arrival points around the target orbit, and takes the earliest arrival
    /// that stays clear of every body.
    /// </summary>
    /// <remarks>
    /// The frame is centred on the nearest body that both ends orbit, directly or through moons and
    /// planets. Bodies outside it are left out, as KSP does inside a sphere of influence. Within it, the
    /// bodies on the way from each end pull all the time, whereas KSP switches between them.
    /// </remarks>
    public static class TransferPlanner
    {
        /// <summary>
        /// Share of full thrust to plan with. The rest is for corrections after the flip, which may need
        /// to brake harder than planned.
        /// </summary>
        public const double ThrustShare = 0.95;

        private const int Departures = 12;
        private const int Arrivals = 12;
        private const int CoastChecks = 360;

        // The search uses the default number of steps. Only the chosen burn is solved with this many.
        private const int FinalSteps = 4000;

        /// <summary>
        /// Burn into a circular orbit around <paramref name="target"/>, in the plane and direction of the
        /// target's own orbit. Null when every path found hits something.
        /// </summary>
        /// <param name="ship">Ship's orbit relative to <paramref name="shipBody"/>.</param>
        /// <param name="shipBody">Body the ship orbits.</param>
        /// <param name="earliestStart">Earliest burn start time (s).</param>
        /// <param name="maxWait">
        /// Longest coast before the burn (s), usually one revolution. 0 starts at <paramref name="earliestStart"/>.
        /// Cut short where the coast would enter the air or the ground.
        /// </param>
        /// <param name="target">Body to orbit. It must have a parent.</param>
        /// <param name="orbitRadius">Radius of the final orbit, from the target's centre (m).</param>
        /// <param name="system">Every body to stay clear of.</param>
        /// <param name="accel">Thrust acceleration (m/s²).</param>
        /// <param name="maxThreads">Most threads to use.</param>
        /// <param name="cancel">Stops the search with an <see cref="OperationCanceledException"/>.</param>
        public static TransferPlan ToOrbit(
            ITrajectory ship,
            SystemBody shipBody,
            double earliestStart,
            double maxWait,
            SystemBody target,
            double orbitRadius,
            IReadOnlyList<SystemBody> system,
            double accel,
            int maxThreads,
            CancellationToken cancel = default(CancellationToken))
        {
            if (target.Parent == null) throw new ArgumentException("The target must orbit another body.", nameof(target));
            if (!(orbitRadius > target.KeepOutRadius)) throw new ArgumentOutOfRangeException(nameof(orbitRadius), "The orbit is too low.");

            Vec3 axisX = target.Orbit.PositionAt(earliestStart);
            axisX = axisX / axisX.Length;
            Vec3 normal = Vec3.Cross(axisX, target.Orbit.VelocityAt(earliestStart));
            Vec3 axisY = Vec3.Cross(normal / normal.Length, axisX);
            double rate = Math.Sqrt(target.Mu / orbitRadius) / orbitRadius;
            var orbits = new ITrajectory[Arrivals];
            for (int i = 0; i < Arrivals; i++)
            {
                double phase = 2.0 * Math.PI * i / Arrivals - rate * earliestStart;
                orbits[i] = new CircularOrbit(Vec3.Zero, orbitRadius, rate, phase, axisX, axisY);
            }

            return Search(ship, shipBody, earliestStart, maxWait, target, orbits, system, accel, maxThreads, cancel);
        }

        /// <summary>Burn that meets an object on a fixed orbit, matching its position and velocity.</summary>
        /// <param name="targetBody">Body the target orbits.</param>
        /// <param name="targetOrbit">Target's orbit relative to <paramref name="targetBody"/>.</param>
        public static TransferPlan ToRendezvous(
            ITrajectory ship,
            SystemBody shipBody,
            double earliestStart,
            double maxWait,
            SystemBody targetBody,
            ITrajectory targetOrbit,
            IReadOnlyList<SystemBody> system,
            double accel,
            int maxThreads,
            CancellationToken cancel = default(CancellationToken))
        {
            return Search(ship, shipBody, earliestStart, maxWait, targetBody, new[] { targetOrbit }, system, accel, maxThreads, cancel);
        }

        /// <summary>
        /// Plans again from where the ship is, keeping the arrival point of <paramref name="plan"/>. Before
        /// the flip the burn is as fast as possible. After it, only direction and thrust are adjusted.
        /// Null when that fails or would hit something. The old plan is then still the best guide.
        /// </summary>
        /// <param name="ship">Ship relative to <paramref name="shipBody"/> at <paramref name="time"/>.</param>
        /// <param name="target">Body the arrival path belongs to.</param>
        /// <param name="arrival">Fresh path of a moving target, or that of <paramref name="plan"/>.</param>
        /// <param name="turnTime">Time the ship takes to turn around (s).</param>
        public static TransferPlan Correct(
            TransferPlan plan,
            State ship,
            SystemBody shipBody,
            double time,
            SystemBody target,
            ITrajectory arrival,
            IReadOnlyList<SystemBody> system,
            double accel,
            double turnTime)
        {
            var frame = new PlanningFrame(shipBody, target, system);
            ITrajectory body = frame.TrajectoryOf(shipBody);
            var start = new State(ship.Position + body.PositionAt(time), ship.Velocity + body.VelocityAt(time));
            var goal = new ChainedTrajectory(frame.TrajectoryOf(target), arrival);

            bool braking = !plan.FlipTime.HasValue || time >= plan.FlipTime.Value - 0.5 * turnTime;
            NBodyBurn burn = braking
                ? GuidedBurnSolver.SolveBraking(start, time, goal, frame.Gravity, plan.ArrivalTime - time)
                : GuidedBurnSolver.Solve(start, time, goal, frame.Gravity, accel);
            if (burn == null || !burn.Converged) return null;

            double clearance = ArrivalPhaseSearch.Clearance(burn, frame.KeepOuts);
            return clearance >= 0.0 ? new TransferPlan(burn, braking ? 0.0 : accel, clearance, frame.Origin, arrival) : null;
        }

        private static TransferPlan Search(
            ITrajectory ship,
            SystemBody shipBody,
            double earliestStart,
            double maxWait,
            SystemBody targetBody,
            ITrajectory[] targetOrbits,
            IReadOnlyList<SystemBody> system,
            double accel,
            int maxThreads,
            CancellationToken cancel)
        {
            var frame = new PlanningFrame(shipBody, targetBody, system);
            var shipInFrame = new ChainedTrajectory(frame.TrajectoryOf(shipBody), ship);
            maxWait = SafeWait(ship, earliestStart, maxWait, shipBody.KeepOutRadius);
            int departures = maxWait > 0.0 ? Departures : 1;
            var plans = new TransferPlan[departures * targetOrbits.Length];
            var options = new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, maxThreads), CancellationToken = cancel };
            Func<int, int, TransferPlan> solve = (i, steps) =>
            {
                double startTime = earliestStart + maxWait * (i / targetOrbits.Length) / departures;
                var target = new ChainedTrajectory(frame.TrajectoryOf(targetBody), targetOrbits[i % targetOrbits.Length]);
                var start = new State(shipInFrame.PositionAt(startTime), shipInFrame.VelocityAt(startTime));
                NBodyBurn burn = GuidedBurnSolver.Solve(start, startTime, target, frame.Gravity, accel, steps: steps);
                if (burn.PositionSamples.Length == 0) return null;

                double clearance = ArrivalPhaseSearch.Clearance(burn, frame.KeepOuts);
                return clearance >= 0.0 ? new TransferPlan(burn, accel, clearance, frame.Origin, targetOrbits[i % targetOrbits.Length]) : null;
            };
            Parallel.For(0, plans.Length, options, i => plans[i] = solve(i, GuidedBurnSolver.DefaultSteps));

            // Exact plans first, by arrival. With none, the rough one that misses by least.
            int[] ranked = Enumerable.Range(0, plans.Length)
                .Where(i => plans[i] != null)
                .OrderBy(i => plans[i].IsRough)
                .ThenBy(i => plans[i].IsRough ? plans[i].Burn.PositionError : plans[i].ArrivalTime)
                .ToArray();
            if (ranked.Length == 0) return null;

            TransferPlan best = plans[ranked[0]];
            if (best.IsRough) return best;

            TransferPlan final = solve(ranked[0], FinalSteps);
            return final != null && !final.IsRough ? final : best;
        }

        /// <summary>How much of the coast stays above the keep-out radius, checked at even intervals (s).</summary>
        private static double SafeWait(ITrajectory ship, double start, double maxWait, double keepOutRadius)
        {
            for (int i = 1; i <= CoastChecks; i++)
            {
                if (ship.PositionAt(start + maxWait * i / CoastChecks).Length < keepOutRadius)
                {
                    return maxWait * (i - 1) / CoastChecks;
                }
            }

            return maxWait;
        }

        /// <summary>Bodies that matter for a transfer, placed relative to the nearest common parent.</summary>
        private sealed class PlanningFrame
        {
            public PlanningFrame(SystemBody from, SystemBody to, IReadOnlyList<SystemBody> system)
            {
                List<SystemBody> fromChain = Chain(from);
                List<SystemBody> toChain = Chain(to);
                Origin = fromChain.FirstOrDefault(toChain.Contains);
                if (Origin == null) throw new ArgumentException("The two bodies are not in the same system.");

                List<SystemBody> onTheWay = fromChain.TakeWhile(b => b != Origin)
                    .Concat(toChain.TakeWhile(b => b != Origin))
                    .Concat(new[] { Origin })
                    .ToList();
                Gravity = onTheWay.Select(b => new GravitySource(TrajectoryOf(b), b.Mu, b.KeepOutRadius)).ToList();
                KeepOuts = onTheWay
                    .Union(system.Where(b => b.Parent != null && onTheWay.Contains(b.Parent)))
                    .Select(b => new KeepOut(TrajectoryOf(b), b.KeepOutRadius))
                    .ToList();
            }

            public SystemBody Origin { get; }

            public IReadOnlyList<GravitySource> Gravity { get; }

            public IReadOnlyList<KeepOut> KeepOuts { get; }

            public ITrajectory TrajectoryOf(SystemBody body)
            {
                if (body == Origin) return AtOrigin.Instance;
                return body.Parent == Origin ? body.Orbit : new ChainedTrajectory(TrajectoryOf(body.Parent), body.Orbit);
            }

            private static List<SystemBody> Chain(SystemBody body)
            {
                var chain = new List<SystemBody>();
                for (SystemBody b = body; b != null; b = b.Parent) chain.Add(b);
                return chain;
            }
        }

        private sealed class AtOrigin : ITrajectory
        {
            public static readonly AtOrigin Instance = new AtOrigin();

            public Vec3 PositionAt(double time) => Vec3.Zero;

            public Vec3 VelocityAt(double time) => Vec3.Zero;
        }
    }
}
