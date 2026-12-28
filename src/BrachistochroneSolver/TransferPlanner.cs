using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace BrachistochroneSolver
{
    /// <summary>A burn from the ship's orbit to a target orbit.</summary>
    public sealed class TransferPlan
    {
        public TransferPlan(NBodyBurn burn, double accel, double clearance, SystemBody frame)
        {
            Burn = burn;
            DeltaV = accel * burn.TotalTime;
            Clearance = clearance;
            Frame = frame;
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
                return clearance >= 0.0 ? new TransferPlan(burn, accel, clearance, frame.Origin) : null;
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
