using System;

namespace BrachistochroneSolver
{
    /// <summary>A star, planet or moon, with its orbit around its parent.</summary>
    public sealed class SystemBody
    {
        /// <param name="name">Name for display.</param>
        /// <param name="parent">Body it orbits, or null for the star.</param>
        /// <param name="orbit">Orbit relative to the parent, or null for the star.</param>
        /// <param name="mu">Gravitational parameter (m³/s²).</param>
        /// <param name="keepOutRadius">Radius the ship must stay above: surface plus terrain or atmosphere (m).</param>
        /// <param name="sphereOfInfluence">Within this distance, KSP lets only this body pull (m).</param>
        public SystemBody(string name, SystemBody parent, ITrajectory orbit, double mu, double keepOutRadius, double sphereOfInfluence = double.PositiveInfinity)
        {
            if ((parent == null) != (orbit == null)) throw new ArgumentException("Give both a parent and an orbit, or neither.");

            Name = name;
            Parent = parent;
            Orbit = orbit;
            Mu = mu;
            KeepOutRadius = keepOutRadius;
            SphereOfInfluence = sphereOfInfluence;
        }

        public string Name { get; }

        public SystemBody Parent { get; }

        public ITrajectory Orbit { get; }

        public double Mu { get; }

        public double KeepOutRadius { get; }

        public double SphereOfInfluence { get; }
    }
}
