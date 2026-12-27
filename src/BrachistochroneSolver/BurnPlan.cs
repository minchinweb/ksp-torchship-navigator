namespace BrachistochroneSolver
{
    /// <summary>
    /// A one-dimensional constant-acceleration burn: accelerate toward the target,
    /// coast while flipping, then brake to rest at the target.
    /// All values are SI: metres, seconds, metres per second.
    /// </summary>
    public sealed class BurnPlan
    {
        public BurnPlan(bool feasible, double flipStart, double flipDuration, double totalTime, double peakSpeed)
        {
            Feasible = feasible;
            FlipStart = flipStart;
            FlipDuration = flipDuration;
            TotalTime = totalTime;
            PeakSpeed = peakSpeed;
        }

        /// <summary>False when the distance is too short to stop at the target.</summary>
        public bool Feasible { get; }

        /// <summary>Time from burn start when the flip begins (end of the accelerate phase).</summary>
        public double FlipStart { get; }

        /// <summary>Time spent flipping, with thrust off.</summary>
        public double FlipDuration { get; }

        /// <summary>Time from burn start until the ship is at rest at the target.</summary>
        public double TotalTime { get; }

        /// <summary>Speed at the flip, the highest speed of the burn.</summary>
        public double PeakSpeed { get; }
    }
}
