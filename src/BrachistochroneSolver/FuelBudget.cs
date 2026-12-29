using System;

namespace BrachistochroneSolver
{
    /// <summary>Finds the strongest thrust for a trip that the fuel can pay for.</summary>
    public static class FuelBudget
    {
        private const int Rounds = 8;

        // Aim a little below the budget, so that the search ends.
        private const double Aim = 0.97;

        // Good enough: this share of the budget used.
        private const double Enough = 0.92;

        // Weakest thrust to try next, as a share of the last.
        private const double LongestStep = 0.1;

        // Weaker thrust than this no longer saves fuel worth the time (m/s²).
        private const double LeastAccel = 0.02 * 9.80665;

        /// <summary>
        /// Whether a burn all the way over a distance costs far more than the budget, however weak the thrust.
        /// Then trying is a waste of time.
        /// </summary>
        public static bool IsHopeless(double budget, double distance) => Math.Sqrt(LeastAccel * distance) > budget;

        /// <summary>
        /// Plans with full thrust, and with less for as long as the plan needs more than the budget. Returns
        /// the cheapest plan found when none fits, and null when there is no plan at all.
        /// </summary>
        /// <param name="most">Strongest acceleration to plan with (m/s²).</param>
        /// <param name="budget">Speed change the plan may cost (m/s). Infinite for no limit.</param>
        /// <param name="plan">Plans with an acceleration (m/s²).</param>
        /// <param name="cost">Speed change that a plan costs (m/s).</param>
        /// <param name="isRough">Whether a plan misses the target.</param>
        /// <param name="accel">Acceleration of the plan returned (m/s²).</param>
        public static T Strongest<T>(
            double most, double budget, Func<double, T> plan, Func<T, double> cost, Func<T, bool> isRough, out double accel)
            where T : class
        {
            accel = most;
            T best = plan(most);
            if (best == null || cost(best) <= budget) return best;

            double over = most; // Weakest thrust known to cost too much, and what it costs.
            double overCost = cost(best);
            double under = 0.0; // Strongest known to fit. 0 for none yet.
            double underCost = 0.0;
            for (int round = 0; round < Rounds && over > LeastAccel; round++)
            {
                // Speeding up half the way and braking the other half costs 2 √(a·d). Between two plans, go by
                // what those cost.
                double power = under > 0.0 ? Math.Log(over / under) / Math.Log(overCost / underCost) : 2.0;
                double step = Math.Pow(Aim * Math.Max(0.0, budget) / overCost, power);
                double next = Math.Max(LeastAccel, over * Math.Max(LongestStep, step));
                T found = plan(next);
                if (found == null || (isRough(found) && !isRough(best))) break; // Too weak to get there.

                bool fits = cost(found) <= budget;
                if (fits || cost(found) < cost(best))
                {
                    best = found;
                    accel = next;
                }

                if (fits)
                {
                    under = next;
                    underCost = cost(found);
                    if (underCost >= Enough * budget) break;
                }
                else
                {
                    if (cost(found) >= overCost) break; // Weaker no longer helps.
                    over = next;
                    overCost = cost(found);
                }
            }

            return best;
        }
    }
}
