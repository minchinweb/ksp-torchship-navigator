namespace BrachistochroneSolver
{
    /// <summary>
    /// Position and velocity of a body (or vessel) at a given universal time.
    /// Positions in metres, velocities in metres per second, times in seconds.
    /// </summary>
    public interface ITrajectory
    {
        Vec3 PositionAt(double time);

        Vec3 VelocityAt(double time);
    }
}
