using System;

namespace BrachistochroneSolver
{
    /// <summary>Result of a 3-D arrival solve.</summary>
    public sealed class Arrival3DSolution
    {
        public Arrival3DSolution(Burn3D burn, double startTime, double arrivalTime, int iterations, bool converged)
        {
            Burn = burn;
            StartTime = startTime;
            ArrivalTime = arrivalTime;
            Iterations = iterations;
            Converged = converged;
        }

        /// <summary>The 3-D burn, in the target's frame at the start.</summary>
        public Burn3D Burn { get; }

        public double StartTime { get; }

        /// <summary>Start time plus the burn's total time.</summary>
        public double ArrivalTime { get; }

        public int Iterations { get; }

        public bool Converged { get; }
    }

    /// <summary>
    /// 3-D arrival at a moving target. The relative position is fixed at the start, and the target's
    /// velocity at the arrival-time guess sets the relative velocity. The arrival time is iterated to
    /// convergence. The target velocity is held constant over the burn.
    /// </summary>
    public static class ArrivalSolver3D
    {
        private const int MaxIterations = 20;

        public static Arrival3DSolution Solve(State ship, double startTime, ITrajectory target, double accel, double tolerance = 1e-3)
        {
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (!(accel > 0.0)) throw new ArgumentOutOfRangeException(nameof(accel), "Acceleration must be positive.");

            Vec3 relativePosition = ship.Position - target.PositionAt(startTime);
            double arrival = startTime + 2.0 * Math.Sqrt(relativePosition.Length / accel);
            Burn3D burn = null;

            for (int i = 1; i <= MaxIterations; i++)
            {
                Vec3 relativeVelocity = ship.Velocity - target.VelocityAt(arrival);
                burn = Brachistochrone3D.Solve(relativePosition, relativeVelocity, accel);
                if (!burn.Converged)
                {
                    return new Arrival3DSolution(burn, startTime, double.NaN, i, false);
                }

                double next = startTime + burn.TotalTime;
                if (Math.Abs(next - arrival) < tolerance)
                {
                    return new Arrival3DSolution(burn, startTime, next, i, true);
                }

                arrival = next;
            }

            return new Arrival3DSolution(burn, startTime, arrival, MaxIterations, false);
        }
    }
}
