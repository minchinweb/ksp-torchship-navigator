namespace BrachistochroneSolver
{
    /// <summary>
    /// A body that orbits another body: its position is the parent's position plus its own offset
    /// from the parent. Lets a moon's orbit be expressed in the Sun's frame.
    /// </summary>
    public sealed class ChainedTrajectory : ITrajectory
    {
        public ChainedTrajectory(ITrajectory parent, ITrajectory child)
        {
            Parent = parent;
            Child = child;
        }

        public ITrajectory Parent { get; }

        public ITrajectory Child { get; }

        public Vec3 PositionAt(double time) => Parent.PositionAt(time) + Child.PositionAt(time);

        public Vec3 VelocityAt(double time) => Parent.VelocityAt(time) + Child.VelocityAt(time);
    }
}
