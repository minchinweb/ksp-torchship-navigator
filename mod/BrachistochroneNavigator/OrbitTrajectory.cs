using BrachistochroneSolver;

namespace BrachistochroneNavigator
{
    /// <summary>
    /// Adapts a KSP orbit to the solver's trajectory interface. Positions and velocities are
    /// relative to the orbit's reference body, in metres and metres per second.
    /// </summary>
    public sealed class OrbitTrajectory : ITrajectory
    {
        private readonly Orbit _orbit;

        public OrbitTrajectory(Orbit orbit)
        {
            _orbit = orbit;
        }

        public Vec3 PositionAt(double time)
        {
            Vector3d p = _orbit.getRelativePositionAtUT(time);
            return new Vec3(p.x, p.y, p.z);
        }

        public Vec3 VelocityAt(double time)
        {
            Vector3d v = _orbit.getOrbitalVelocityAtUT(time);
            return new Vec3(v.x, v.y, v.z);
        }
    }
}
