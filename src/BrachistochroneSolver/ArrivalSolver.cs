using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Result of an arrival solve.
    /// </summary>
    public sealed class ArrivalSolution
    {
        public ArrivalSolution(BurnPlan plan, double startTime, double arrivalTime, Vec3 burnDirection, double lateralSpeed, int iterations, bool converged)
        {
            Plan = plan;
            StartTime = startTime;
            ArrivalTime = arrivalTime;
            BurnDirection = burnDirection;
            LateralSpeed = lateralSpeed;
            Iterations = iterations;
            Converged = converged;
        }

        /// <summary>The 1-D burn plan along the line to the intercept point.</summary>
        public BurnPlan Plan { get; }

        /// <summary>Time the burn starts.</summary>
        public double StartTime { get; }

        /// <summary>Time the ship reaches the target (start time plus the plan's total time).</summary>
        public double ArrivalTime { get; }

        /// <summary>Unit vector from the ship toward the intercept point at arrival.</summary>
        public Vec3 BurnDirection { get; }

        /// <summary>
        /// Component of the ship's velocity relative to the target that is perpendicular to the burn direction.
        /// The 1-D solver does not remove this, so a non-zero value means the plan is not valid as it stands.
        /// </summary>
        public double LateralSpeed { get; }

        /// <summary>Number of fixed-point iterations used.</summary>
        public int Iterations { get; }

        /// <summary>True when the arrival time stopped changing within the tolerance.</summary>
        public bool Converged { get; }
    }

    /// <summary>
    /// Solves a constant-acceleration burn to a moving target.
    /// In the target's frame the ship's relative displacement is the target's offset at the start,
    /// so the distance is set at the start time. The target's velocity at the arrival-time guess sets
    /// the relative speed, and the arrival time is iterated until it stops changing. The target velocity
    /// is held constant over the burn, which is good for burns short compared with the target's orbital period.
    /// </summary>
    public static class ArrivalSolver
    {
        private const int MaxIterations = 100;

        /// <param name="shipPosition">Ship position at the start time (m).</param>
        /// <param name="shipVelocity">Ship velocity at the start time (m/s).</param>
        /// <param name="startTime">Burn start time (s).</param>
        /// <param name="target">Target trajectory.</param>
        /// <param name="accel">Maximum acceleration (m/s²).</param>
        /// <param name="flipDuration">Flip time (s).</param>
        /// <param name="tolerance">Arrival-time convergence tolerance (s).</param>
        public static ArrivalSolution Solve(
            Vec3 shipPosition,
            Vec3 shipVelocity,
            double startTime,
            ITrajectory target,
            double accel,
            double flipDuration,
            double tolerance = 1e-3)
        {
            if (target == null) throw new ArgumentNullException(nameof(target));

            // The relative distance is fixed by the target's position at the start.
            Vec3 toTargetAtStart = target.PositionAt(startTime) - shipPosition;
            double distance = toTargetAtStart.Length;
            Vec3 direction = distance > 0.0 ? toTargetAtStart / distance : Vec3.UnitX;

            // First guess: the relative distance covered at full acceleration from rest.
            double arrival = startTime + 2.0 * Math.Sqrt(distance / accel);
            BurnPlan plan = null;
            double lateral = 0.0;

            for (int i = 1; i <= MaxIterations; i++)
            {
                Vec3 targetVel = target.VelocityAt(arrival);

                Vec3 relativeVelocity = shipVelocity - targetVel;
                double along = Vec3.Dot(relativeVelocity, direction);
                lateral = (relativeVelocity - along * direction).Length;

                plan = Brachistochrone1D.Solve(distance, along, accel, flipDuration);
                if (!plan.Feasible)
                {
                    return new ArrivalSolution(plan, startTime, double.NaN, direction, lateral, i, false);
                }

                double next = startTime + plan.TotalTime;
                if (Math.Abs(next - arrival) < tolerance)
                {
                    return new ArrivalSolution(plan, startTime, next, direction, lateral, i, true);
                }

                arrival = next;
            }

            return new ArrivalSolution(plan, startTime, arrival, direction, lateral, MaxIterations, false);
        }
    }
}
