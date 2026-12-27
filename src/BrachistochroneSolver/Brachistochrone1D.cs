using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Gravity-free, one-dimensional constant-acceleration (brachistochrone) solver.
    /// The ship accelerates at a fixed magnitude toward the target, flips (thrust off)
    /// for a fixed duration, then brakes at the same magnitude to rest at the target.
    /// </summary>
    public static class Brachistochrone1D
    {
        /// <summary>
        /// Solves the burn from the current state to rest at the target.
        /// </summary>
        /// <param name="distance">Remaining distance to the target (m), at least 0.</param>
        /// <param name="v0">Current speed toward the target (m/s), at least 0.</param>
        /// <param name="accel">Maximum acceleration magnitude (m/s²), greater than 0.</param>
        /// <param name="flipDuration">Time needed to turn around (s), at least 0.</param>
        public static BurnPlan Solve(double distance, double v0, double accel, double flipDuration)
        {
            ValidateInputs(distance, v0, accel, flipDuration);

            // Peak speed vs such that vs·τ + (vs² − v0²)/(2a) + vs²/(2a) = D.
            // Rearranged: vs² + a·τ·vs − (v0²/2 + a·D) = 0.
            double a = accel;
            double tau = flipDuration;
            double discriminant = a * a * tau * tau + 2.0 * v0 * v0 + 4.0 * a * distance;
            double peakSpeed = (-a * tau + Math.Sqrt(discriminant)) / 2.0;

            // If the peak speed is below v0 the ship would have to brake before it can
            // accelerate, which means it cannot stop at the target.
            if (peakSpeed < v0)
            {
                return new BurnPlan(false, 0.0, tau, double.NaN, double.NaN);
            }

            double accelerateTime = (peakSpeed - v0) / a;
            double brakeTime = peakSpeed / a;
            double totalTime = accelerateTime + tau + brakeTime;

            return new BurnPlan(true, accelerateTime, tau, totalTime, peakSpeed);
        }

        /// <summary>
        /// Latest time from now at which the flip can begin, assuming the ship keeps
        /// accelerating at full thrust until then, flips for <paramref name="flipDuration"/>,
        /// and brakes at full thrust to rest at the target.
        /// </summary>
        /// <returns>
        /// Seconds from now, or null if the ship can no longer stop at the target even
        /// if it flips immediately (it will overshoot).
        /// </returns>
        public static double? LatestFlipTime(double remainingDistance, double speed, double accel, double flipDuration)
        {
            ValidateInputs(remainingDistance, speed, accel, flipDuration);

            // Slack = distance left after flipping now and braking, minus the distance covered
            // by the coast. Slack must stay ≥ 0. Accelerating for t seconds gives:
            //   slack(t) = C − a·t² − b·t,  with C = D − v·τ − v²/(2a) and b = 2v + a·τ.
            double a = accel;
            double tau = flipDuration;
            double slackNow = remainingDistance - speed * tau - speed * speed / (2.0 * a);
            if (slackNow < 0.0)
            {
                return null;
            }

            double b = 2.0 * speed + a * tau;
            return (-b + Math.Sqrt(b * b + 4.0 * a * slackNow)) / (2.0 * a);
        }

        private static void ValidateInputs(double distance, double speed, double accel, double flipDuration)
        {
            if (distance < 0.0) throw new ArgumentOutOfRangeException(nameof(distance), "Distance must be non-negative.");
            if (speed < 0.0) throw new ArgumentOutOfRangeException(nameof(speed), "Speed toward the target must be non-negative.");
            if (!(accel > 0.0)) throw new ArgumentOutOfRangeException(nameof(accel), "Acceleration must be positive.");
            if (flipDuration < 0.0) throw new ArgumentOutOfRangeException(nameof(flipDuration), "Flip duration must be non-negative.");
        }
    }
}
