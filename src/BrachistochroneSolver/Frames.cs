namespace BrachistochroneSolver
{
    /// <summary>
    /// Converts vessel states between a body's frame and its parent's frame.
    /// Moving between frames is a translation by the body's position and velocity.
    /// </summary>
    public static class Frames
    {
        /// <summary>Converts a state relative to a body into the body's parent frame.</summary>
        public static State ToParent(State relativeToBody, ITrajectory body, double time)
        {
            return new State(
                body.PositionAt(time) + relativeToBody.Position,
                body.VelocityAt(time) + relativeToBody.Velocity);
        }

        /// <summary>Converts a state in the body's parent frame into the body's frame.</summary>
        public static State ToBody(State inParent, ITrajectory body, double time)
        {
            return new State(
                inParent.Position - body.PositionAt(time),
                inParent.Velocity - body.VelocityAt(time));
        }
    }
}
