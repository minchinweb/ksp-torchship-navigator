using System;

namespace BrachistochroneSolver
{
    /// <summary>A point mass whose position is given by a trajectory, e.g. a body on rails.</summary>
    public sealed class GravitySource
    {
        /// <param name="trajectory">Position of the body in the integration frame.</param>
        /// <param name="mu">Gravitational parameter G·M (m³/s²), greater than 0.</param>
        public GravitySource(ITrajectory trajectory, double mu)
        {
            if (trajectory == null) throw new ArgumentNullException(nameof(trajectory));
            if (!(mu > 0.0)) throw new ArgumentOutOfRangeException(nameof(mu), "Gravitational parameter must be positive.");

            Trajectory = trajectory;
            Mu = mu;
        }

        public ITrajectory Trajectory { get; }

        public double Mu { get; }
    }
}
