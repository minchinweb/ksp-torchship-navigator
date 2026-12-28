using System;

namespace BrachistochroneSolver
{
    /// <summary>A point mass whose position is given by a trajectory, e.g. a body on rails.</summary>
    public sealed class GravitySource
    {
        /// <param name="trajectory">Position of the body in the integration frame.</param>
        /// <param name="mu">Gravitational parameter G·M (m³/s²), greater than 0.</param>
        /// <param name="radius">
        /// Below this distance from the centre (m) gravity falls off as inside a uniform sphere, so that
        /// paths through a body can be solved, and then rejected. 0 for a point mass.
        /// </param>
        public GravitySource(ITrajectory trajectory, double mu, double radius = 0.0)
        {
            if (trajectory == null) throw new ArgumentNullException(nameof(trajectory));
            if (!(mu > 0.0)) throw new ArgumentOutOfRangeException(nameof(mu), "Gravitational parameter must be positive.");

            Trajectory = trajectory;
            Mu = mu;
            Radius = radius;
        }

        public ITrajectory Trajectory { get; }

        public double Mu { get; }

        public double Radius { get; }
    }
}
