using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// A time-optimal constant-thrust burn under the gravity of several bodies, found by costate shooting.
    /// Thrust magnitude is fixed. Direction is the unit of the velocity costate λv(t), where
    /// λv(0) = C and λv' = −λr, so λv(t) = C − D·t with D = λr(0) when gravity is absent.
    /// </summary>
    public sealed class NBodyBurn
    {
        public NBodyBurn(
            bool converged,
            double totalTime,
            Vec3 d,
            Vec3 c,
            double startTime,
            double sampleStep,
            Vec3[] thrustSamples,
            int iterations,
            double positionError,
            double velocityError)
        {
            Converged = converged;
            TotalTime = totalTime;
            D = d;
            C = c;
            StartTime = startTime;
            SampleStep = sampleStep;
            ThrustSamples = thrustSamples;
            Iterations = iterations;
            PositionError = positionError;
            VelocityError = velocityError;
        }

        /// <summary>True when the end state matched the target's state within tolerance.</summary>
        public bool Converged { get; }

        /// <summary>Burn duration (s).</summary>
        public double TotalTime { get; }

        /// <summary>Initial costate λr(0).</summary>
        public Vec3 D { get; }

        /// <summary>Initial velocity costate λv(0), a unit vector.</summary>
        public Vec3 C { get; }

        /// <summary>Burn start time (s).</summary>
        public double StartTime { get; }

        /// <summary>Time between thrust samples (s).</summary>
        public double SampleStep { get; }

        /// <summary>Unit thrust direction at each sample, from time 0 to the end of the burn.</summary>
        public Vec3[] ThrustSamples { get; }

        public int Iterations { get; }

        /// <summary>Final position error at the target (m).</summary>
        public double PositionError { get; }

        /// <summary>Final velocity error at the target (m/s).</summary>
        public double VelocityError { get; }

        /// <summary>Unit thrust direction at <paramref name="elapsed"/> seconds after the burn starts.</summary>
        public Vec3 ThrustDirectionAt(double elapsed)
        {
            if (ThrustSamples.Length == 0) return Vec3.Zero;
            int index = (int)Math.Round(elapsed / SampleStep);
            index = Math.Max(0, Math.Min(ThrustSamples.Length - 1, index));
            return ThrustSamples[index];
        }
    }
}
