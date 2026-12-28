using System;

namespace BrachistochroneSolver
{
    /// <summary>When to plan again during a burn, all in game time.</summary>
    public static class CorrectionSchedule
    {
        /// <summary>Shortest time between corrections (s). Also used all the way up from the ground.</summary>
        public const double MinInterval = 5.0;

        /// <summary>Closer to arrival than this, a new plan would not finish in time to help (s).</summary>
        public const double LastCorrection = 15.0;

        private const double Share = 0.005;
        private const double MaxInterval = 600.0;

        /// <summary>Time to wait since the last plan: a share of the time left, within limits (s).</summary>
        public static double Interval(double timeLeft) => Math.Max(MinInterval, Math.Min(MaxInterval, Share * timeLeft));
    }
}
