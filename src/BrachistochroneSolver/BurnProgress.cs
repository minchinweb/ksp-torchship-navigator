using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// How far a burn has come. Each correction is a new plan that starts at once, so this remembers where the burn
    /// began and when the ship flipped.
    /// </summary>
    public sealed class BurnProgress
    {
        // A plan that starts later than this from now is another burn, not a correction (s).
        private const double MostAhead = 10.0;

        private const int Samples = 40;

        // A dot of the countdown goes out at each of these times before the step (s).
        private static readonly double[] DotTimes = { 0.0, 1.0, 2.0, 5.0, 10.0, 15.0, 30.0, 60.0, 120.0, 240.0 };

        private bool _running;

        /// <summary>What comes next.</summary>
        public enum Step
        {
            Start,
            Flip,
            End,
            Over,
        }

        public double Start { get; private set; } = double.NaN;

        /// <summary>Null for a burn without a flip.</summary>
        public double? Flip { get; private set; }

        public double End { get; private set; } = double.NaN;

        /// <summary>Follows the present plan. Call again whenever time or the plan changes.</summary>
        public void Follow(double start, double? flip, double end, double now)
        {
            bool same = _running && start < End && start <= now + MostAhead;
            if (!same)
            {
                Start = start;
                Flip = flip;
            }
            else if (flip.HasValue && !(Flip <= now))
            {
                Flip = flip;
            }

            End = end;
            _running = now >= Start;
        }

        /// <summary>Forgets the burn, when there is no plan any more.</summary>
        public void Clear()
        {
            _running = false;
        }

        public Step Next(double now) => now < Start ? Step.Start : Flip > now ? Step.Flip : now < End ? Step.End : Step.Over;

        /// <summary>Time of the next step (s).</summary>
        public double NextTime(double now)
        {
            Step next = Next(now);
            return next == Step.Start ? Start : next == Step.Flip ? Flip.Value : End;
        }

        /// <summary>Share of the burn's time that is over, from 0 to 1.</summary>
        public double ShareAt(double time) => End > Start ? Math.Max(0.0, Math.Min(1.0, (time - Start) / (End - Start))) : 0.0;

        /// <summary>Δv still to come in a plan (m/s).</summary>
        public static double DeltaVLeft(TransferPlan plan, double now)
        {
            if (now <= plan.StartTime) return plan.DeltaV;
            if (now >= plan.ArrivalTime) return 0.0;
            double whole = Sum(plan, plan.StartTime);
            return whole > 0.0 ? plan.DeltaV * Math.Min(1.0, Sum(plan, now) / whole) : 0.0;
        }

        /// <summary>
        /// Dots of a countdown still lit. The last three go out second by second, and the last one when it is time.
        /// </summary>
        public static int Dots(double left)
        {
            int dots = 0;
            while (dots < DotTimes.Length && left > DotTimes[dots]) dots++;
            return dots;
        }

        /// <summary>A time in its two largest units, such as 2h 05m.</summary>
        /// <param name="day">Length of a day (s).</param>
        public static string Short(double seconds, int day)
        {
            if (double.IsNaN(seconds) || double.IsInfinity(seconds)) return "n/a";
            long total = (long)Math.Max(0.0, seconds);
            long rest = total % day;
            if (total >= day) return string.Format("{0}d {1}h", total / day, rest / 3600);
            if (total >= 3600) return string.Format("{0}h {1:00}m", total / 3600, total % 3600 / 60);
            return total >= 60 ? string.Format("{0}m {1:00}s", total / 60, total % 60) : total + "s";
        }

        private static double Sum(TransferPlan plan, double from)
        {
            double step = (plan.ArrivalTime - from) / Samples;
            double sum = 0.0;
            for (int i = 0; i < Samples; i++) sum += plan.AccelAt(from + (i + 0.5) * step);
            return sum * step;
        }
    }
}
