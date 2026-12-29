using System;
using System.Collections.Generic;

namespace BrachistochroneSolver
{
    /// <summary>What one stage of a rocket can do in vacuum.</summary>
    public struct Stage
    {
        /// <param name="accel">Full-throttle acceleration when the stage starts, when it is weakest (m/s²).</param>
        /// <param name="deltaV">Speed change it can give (m/s).</param>
        public Stage(double accel, double deltaV)
        {
            Accel = accel;
            DeltaV = deltaV;
        }

        public double Accel { get; }

        public double DeltaV { get; }
    }

    /// <summary>Chooses the thrust to plan with for a rocket that drops stages on the way.</summary>
    public static class Staging
    {
        /// <summary>
        /// Acceleration of the weakest stage that the trip will reach (m/s²), or 0 without engines. A plan that
        /// counts on more could leave the last stage unable to brake in time.
        /// </summary>
        /// <param name="stages">Stages in the order they burn.</param>
        /// <param name="distance">Straight-line distance of the trip (m).</param>
        public static double WeakestAccel(IEnumerable<Stage> stages, double distance)
        {
            double weakest = 0.0;
            double total = 0.0;
            foreach (Stage stage in stages)
            {
                if (!(stage.Accel > 0.0)) continue;

                // Speeding up half the way and braking the other half takes 2 √(a·d).
                if (weakest > 0.0 && total >= 2.0 * Math.Sqrt(weakest * distance)) break;
                weakest = weakest > 0.0 ? Math.Min(weakest, stage.Accel) : stage.Accel;
                total += stage.DeltaV;
            }

            return weakest;
        }

        /// <summary>Acceleration of the stage that burns after some Δv is used, or of the last one (m/s²).</summary>
        public static double AccelAfter(IReadOnlyList<Stage> stages, double used)
        {
            double sum = 0.0;
            foreach (Stage stage in stages)
            {
                sum += stage.DeltaV;
                if (used < sum) return stage.Accel;
            }

            return stages[stages.Count - 1].Accel;
        }
    }
}
