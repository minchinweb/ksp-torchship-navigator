namespace BrachistochroneSolver
{
    /// <summary>Position and velocity of a vessel in some reference frame.</summary>
    public readonly struct State
    {
        public State(Vec3 position, Vec3 velocity)
        {
            Position = position;
            Velocity = velocity;
        }

        public Vec3 Position { get; }

        public Vec3 Velocity { get; }
    }
}
