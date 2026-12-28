using System;

namespace BrachistochroneSolver
{
    /// <summary>A sphere around a moving body that the ship must stay out of.</summary>
    public sealed class KeepOut
    {
        /// <param name="trajectory">Position of the body in the integration frame.</param>
        /// <param name="radius">Body radius plus atmosphere and any margin (m), greater than 0.</param>
        public KeepOut(ITrajectory trajectory, double radius)
        {
            if (trajectory == null) throw new ArgumentNullException(nameof(trajectory));
            if (!(radius > 0.0)) throw new ArgumentOutOfRangeException(nameof(radius), "Radius must be positive.");

            Trajectory = trajectory;
            Radius = radius;
        }

        public ITrajectory Trajectory { get; }

        public double Radius { get; }
    }
}
