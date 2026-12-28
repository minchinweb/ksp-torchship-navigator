using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Closed-form velocity and position change from thrust u(t) = a·unit(C − D·t).
    /// Exact however fast the direction flips, which a fixed-step integrator is not: when the motion is
    /// nearly along one line, the flip takes far less time than an integration step.
    /// </summary>
    internal static class ThrustArc
    {
        // Below this turn (radians, roughly) the closed form loses digits, and Simpson's rule is exact
        // to about 1e-12.
        private const double SmallTurn = 1e-2;

        /// <param name="c">Thrust direction vector at time 0, any length.</param>
        /// <param name="d">Its rate of decrease (1/s).</param>
        /// <param name="accel">Thrust acceleration magnitude (m/s²).</param>
        /// <param name="time">Length of the arc (s).</param>
        /// <param name="deltaR">Position change from thrust alone, starting at rest (m).</param>
        /// <param name="deltaV">Velocity change from thrust alone (m/s).</param>
        public static void Integrate(Vec3 c, Vec3 d, double accel, double time, out Vec3 deltaR, out Vec3 deltaV)
        {
            double rate = d.Length;
            if (rate * time <= SmallTurn * c.Length)
            {
                Vec3 start = Unit(c);
                Vec3 middle = Unit(c - 0.5 * time * d);
                Vec3 end = Unit(c - time * d);
                deltaV = (accel * time / 6.0) * (start + 4.0 * middle + end);
                deltaR = (accel * time * time / 6.0) * (start + 2.0 * middle);
                return;
            }

            // C − D·t = |D|·(offset − x·along), where x is the time since the closest approach to zero
            // and offset is perpendicular to D.
            Vec3 along = d / rate;
            double closest = Vec3.Dot(c, along) / rate;
            Vec3 offset = c / rate - closest * along;
            double q2 = Vec3.Dot(offset, offset);

            double x0 = -closest;
            double x1 = time - closest;
            double s0 = Math.Sqrt(x0 * x0 + q2);
            double s1 = Math.Sqrt(x1 * x1 + q2);
            double sumS = s0 + s1;

            // ∫dx/S, ∫x·dx/S and ∫x²·dx/S with S = sqrt(x² + q²).
            double i0 = q2 > 0.0 ? LogTerm(x0, s0, x1, s1, q2) : 0.0;
            double i1 = sumS > 0.0 ? time * (x1 + x0) / sumS : 0.0;
            double i2 = 0.5 * (x1 * s1 - x0 * s0 - q2 * i0);

            deltaV = accel * (i0 * offset - i1 * along);

            // ∫(time − t)·u dt = ∫(x1 − x)·u dx
            deltaR = accel * ((x1 * i0 - i1) * offset - (x1 * i1 - i2) * along);
        }

        /// <summary>asinh(x1/q) − asinh(x0/q), arranged so that neither end subtracts nearly equal numbers.</summary>
        private static double LogTerm(double x0, double s0, double x1, double s1, double q2)
        {
            if (x0 >= 0.0) return Math.Log((x1 + s1) / (x0 + s0));
            if (x1 <= 0.0) return Math.Log((s0 - x0) / (s1 - x1));
            return Math.Log(x1 + s1) + Math.Log(s0 - x0) - Math.Log(q2);
        }

        private static Vec3 Unit(Vec3 v)
        {
            double length = v.Length;
            return length > 0.0 ? v / length : Vec3.Zero;
        }
    }
}
