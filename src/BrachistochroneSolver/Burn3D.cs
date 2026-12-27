namespace BrachistochroneSolver
{
    /// <summary>
    /// Result of a 3-D time-optimal burn.
    /// Thrust is always at full magnitude and its direction is a·unit(C − D·t).
    /// </summary>
    public sealed class Burn3D
    {
        public Burn3D(bool converged, double totalTime, Vec3 c, Vec3 d, int iterations, double positionError, double velocityError)
        {
            Converged = converged;
            TotalTime = totalTime;
            C = c;
            D = d;
            Iterations = iterations;
            PositionError = positionError;
            VelocityError = velocityError;
        }

        /// <summary>True when the terminal position and velocity were matched within tolerance.</summary>
        public bool Converged { get; }

        /// <summary>Time to reach the target at rest (s).</summary>
        public double TotalTime { get; }

        /// <summary>Costate constant C in the thrust law u(t) = a·unit(C − D·t).</summary>
        public Vec3 C { get; }

        /// <summary>Costate rate D in the thrust law u(t) = a·unit(C − D·t).</summary>
        public Vec3 D { get; }

        /// <summary>Newton iterations used.</summary>
        public int Iterations { get; }

        /// <summary>Final position error at the target, in metres.</summary>
        public double PositionError { get; }

        /// <summary>Final velocity error at the target, in metres per second.</summary>
        public double VelocityError { get; }

        /// <summary>Unit thrust direction at time <paramref name="t"/>.</summary>
        public Vec3 ThrustDirection(double t)
        {
            Vec3 w = C - t * D;
            double length = w.Length;
            return length > 0.0 ? w / length : Vec3.Zero;
        }
    }
}
