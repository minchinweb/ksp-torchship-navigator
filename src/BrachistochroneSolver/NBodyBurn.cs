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
        private readonly Vec3[] _costateSamples;

        public NBodyBurn(
            bool converged,
            double totalTime,
            Vec3 d,
            Vec3 c,
            double startTime,
            double[] sampleTimes,
            Vec3[] positionSamples,
            Vec3[] costateSamples,
            int iterations,
            double positionError,
            double velocityError)
        {
            Converged = converged;
            TotalTime = totalTime;
            D = d;
            C = c;
            StartTime = startTime;
            SampleTimes = sampleTimes;
            PositionSamples = positionSamples;
            _costateSamples = costateSamples;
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

        /// <summary>
        /// Time of each path sample, in seconds after the burn starts, both ends included.
        /// </summary>
        public double[] SampleTimes { get; }

        /// <summary>Ship position in the integration frame at each of <see cref="SampleTimes"/>.</summary>
        public Vec3[] PositionSamples { get; }

        public int Iterations { get; }

        /// <summary>Final position error at the target (m).</summary>
        public double PositionError { get; }

        /// <summary>Final velocity error at the target (m/s).</summary>
        public double VelocityError { get; }

        /// <summary>Unit thrust direction at <paramref name="elapsed"/> seconds after the burn starts.</summary>
        public Vec3 ThrustDirectionAt(double elapsed)
        {
            int after = Array.BinarySearch(SampleTimes, elapsed);
            if (after < 0) after = ~after;
            after = Math.Max(1, Math.Min(SampleTimes.Length - 1, after));

            // Interpolate the costate, not the direction, so that a flip between samples is kept.
            double fraction = (elapsed - SampleTimes[after - 1]) / (SampleTimes[after] - SampleTimes[after - 1]);
            fraction = Math.Max(0.0, Math.Min(1.0, fraction));
            Vec3 costate = (1.0 - fraction) * _costateSamples[after - 1] + fraction * _costateSamples[after];
            return costate.Length > 0.0 ? costate / costate.Length : Vec3.Zero;
        }
    }
}
