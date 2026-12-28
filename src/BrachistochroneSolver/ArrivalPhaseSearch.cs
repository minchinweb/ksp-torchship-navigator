using System;
using System.Collections.Generic;
using System.Threading.Tasks;

namespace BrachistochroneSolver
{
    /// <summary>One arrival phase tried by <see cref="ArrivalPhaseSearch"/>.</summary>
    public sealed class ArrivalPhaseCandidate
    {
        public ArrivalPhaseCandidate(double phase, NBodyBurn burn, double clearance)
        {
            Phase = phase;
            Burn = burn;
            Clearance = clearance;
        }

        /// <summary>Phase passed to the target function (rad).</summary>
        public double Phase { get; }

        public NBodyBurn Burn { get; }

        /// <summary>Smallest distance to any keep-out sphere's surface (m). Negative when the path enters one.</summary>
        public double Clearance { get; }

        /// <summary>True when the burn converged and stays out of every keep-out sphere.</summary>
        public bool Usable => Burn.Converged && Clearance >= 0.0;
    }

    /// <summary>
    /// Finds the fastest burn to an orbit when the arrival point on it is free. Solves the burn at
    /// evenly spaced phases, drops those that enter a keep-out sphere, then refines around the fastest.
    /// </summary>
    /// <remarks>
    /// Each phase is solved on its own, so the result is the fastest among the paths the solver finds,
    /// not a proven global optimum. Phases are solved in parallel: trajectories must be safe to
    /// evaluate from several threads.
    /// </remarks>
    public static class ArrivalPhaseSearch
    {
        private const int DefaultPhases = 24;
        private const int RefineRounds = 2;
        private const int RefinePhases = 8;

        /// <param name="start">Ship position and velocity in the integration frame at <paramref name="startTime"/>.</param>
        /// <param name="startTime">Burn start time (s).</param>
        /// <param name="targetAtPhase">Target trajectory for a phase from 0 to 2π (rad).</param>
        /// <param name="bodies">Gravity sources.</param>
        /// <param name="keepOuts">Spheres the path must stay out of (may be empty).</param>
        /// <param name="accel">Thrust acceleration magnitude (m/s²).</param>
        /// <param name="phases">Number of evenly spaced phases in the first scan.</param>
        /// <returns>The fastest usable candidate, or null when no phase is usable.</returns>
        public static ArrivalPhaseCandidate Solve(
            State start,
            double startTime,
            Func<double, ITrajectory> targetAtPhase,
            IReadOnlyList<GravitySource> bodies,
            IReadOnlyList<KeepOut> keepOuts,
            double accel,
            int phases = DefaultPhases)
        {
            if (targetAtPhase == null) throw new ArgumentNullException(nameof(targetAtPhase));
            if (keepOuts == null) throw new ArgumentNullException(nameof(keepOuts));
            if (phases < 1) throw new ArgumentOutOfRangeException(nameof(phases), "At least one phase is needed.");

            Func<double, ArrivalPhaseCandidate> evaluate = phase =>
            {
                NBodyBurn burn = NBodyBurnSolver.Solve(start, startTime, targetAtPhase(phase), bodies, accel);
                double clearance = burn.Converged ? Clearance(start, burn, bodies, keepOuts, accel) : double.NaN;
                return new ArrivalPhaseCandidate(phase, burn, clearance);
            };

            double spacing = 2.0 * Math.PI / phases;
            var scan = new double[phases];
            for (int i = 0; i < phases; i++) scan[i] = i * spacing;
            ArrivalPhaseCandidate best = Fastest(null, scan, evaluate);

            for (int round = 0; round < RefineRounds && best != null; round++)
            {
                // Evenly spaced points inside the gaps on either side of the best phase so far.
                double fine = spacing / (RefinePhases / 2 + 1);
                var near = new double[RefinePhases];
                for (int i = 0; i < RefinePhases / 2; i++)
                {
                    near[2 * i] = best.Phase - (i + 1) * fine;
                    near[2 * i + 1] = best.Phase + (i + 1) * fine;
                }

                best = Fastest(best, near, evaluate);
                spacing = fine;
            }

            return best;
        }

        /// <summary>
        /// Smallest distance from the burn's path to any keep-out sphere's surface (m), negative inside one.
        /// The path is taken as straight, relative to the body, between integration steps.
        /// </summary>
        public static double Clearance(
            State start,
            NBodyBurn burn,
            IReadOnlyList<GravitySource> bodies,
            IReadOnlyList<KeepOut> keepOuts,
            double accel)
        {
            Vec3[] path = NBodyBurnSolver.Path(start, bodies, accel, burn);
            double clearance = double.PositiveInfinity;
            foreach (KeepOut keepOut in keepOuts)
            {
                Vec3 previous = path[0] - keepOut.Trajectory.PositionAt(burn.StartTime);
                for (int i = 1; i < path.Length; i++)
                {
                    Vec3 current = path[i] - keepOut.Trajectory.PositionAt(burn.StartTime + i * burn.SampleStep);
                    clearance = Math.Min(clearance, DistanceToOrigin(previous, current) - keepOut.Radius);
                    previous = current;
                }
            }

            return clearance;
        }

        private static ArrivalPhaseCandidate Fastest(
            ArrivalPhaseCandidate best, double[] phases, Func<double, ArrivalPhaseCandidate> evaluate)
        {
            // Leave one core free for the game.
            var options = new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 1) };
            var candidates = new ArrivalPhaseCandidate[phases.Length];
            Parallel.For(0, phases.Length, options, i => candidates[i] = evaluate(phases[i]));

            foreach (ArrivalPhaseCandidate candidate in candidates)
            {
                if (candidate.Usable && (best == null || candidate.Burn.TotalTime < best.Burn.TotalTime)) best = candidate;
            }

            return best;
        }

        private static double DistanceToOrigin(Vec3 from, Vec3 to)
        {
            Vec3 along = to - from;
            double length2 = Vec3.Dot(along, along);
            double fraction = length2 > 0.0 ? Math.Max(0.0, Math.Min(1.0, -Vec3.Dot(from, along) / length2)) : 0.0;
            return (from + fraction * along).Length;
        }
    }
}
