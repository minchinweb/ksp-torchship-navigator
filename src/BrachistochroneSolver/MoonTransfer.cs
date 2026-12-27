namespace BrachistochroneSolver
{
    /// <summary>
    /// Moon-to-moon transfer within one parent system. The burn is planned in the parent's frame,
    /// where both moons are on rails. The ship's state relative to the origin moon is converted first.
    /// </summary>
    public static class MoonTransfer
    {
        /// <param name="shipRelativeToOrigin">Ship state in the origin moon's frame at the start time.</param>
        /// <param name="origin">Origin moon's trajectory in the parent frame.</param>
        /// <param name="target">Target moon's trajectory in the parent frame.</param>
        /// <param name="startTime">Burn start time (s).</param>
        /// <param name="accel">Maximum acceleration (m/s²).</param>
        /// <param name="flipDuration">Flip time (s).</param>
        public static ArrivalSolution Solve(
            State shipRelativeToOrigin,
            ITrajectory origin,
            ITrajectory target,
            double startTime,
            double accel,
            double flipDuration)
        {
            State shipInParent = Frames.ToParent(shipRelativeToOrigin, origin, startTime);
            return ArrivalSolver.Solve(
                shipInParent.Position,
                shipInParent.Velocity,
                startTime,
                target,
                accel,
                flipDuration);
        }

        /// <summary>
        /// Same transfer, planned in 3-D so the moons' sideways relative velocity is cancelled.
        /// The flip is not modelled: steering is continuous.
        /// </summary>
        public static Arrival3DSolution Solve3D(
            State shipRelativeToOrigin,
            ITrajectory origin,
            ITrajectory target,
            double startTime,
            double accel)
        {
            State shipInParent = Frames.ToParent(shipRelativeToOrigin, origin, startTime);
            return ArrivalSolver3D.Solve(shipInParent, startTime, target, accel);
        }
    }
}
