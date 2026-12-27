using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Final descent onto an airless body. The ship first reaches rest over a hover point,
    /// then falls freely and ignites at the altitude where it stops at the surface.
    /// </summary>
    public static class Landing
    {
        /// <summary>
        /// A surface point at a hover altitude, rotating with the body.
        /// Reuses the circular-orbit model: the body's rotation is a circular motion around its axis.
        /// </summary>
        /// <param name="bodyCentre">Body centre.</param>
        /// <param name="bodyRadius">Body radius (m).</param>
        /// <param name="hoverAltitude">Altitude above the surface (m).</param>
        /// <param name="rotationRate">Body rotation rate (rad/s), about the axis through <paramref name="axisX"/> × <paramref name="axisY"/>.</param>
        /// <param name="phaseAtZero">Longitude of the point at time 0 (rad).</param>
        /// <param name="axisX">Unit vector from the body centre toward the surface point at phase zero.</param>
        /// <param name="axisY">Unit vector in the equatorial plane, 90° from <paramref name="axisX"/>.</param>
        public static ITrajectory HoverPoint(
            Vec3 bodyCentre,
            double bodyRadius,
            double hoverAltitude,
            double rotationRate,
            double phaseAtZero,
            Vec3 axisX,
            Vec3 axisY)
        {
            return new CircularOrbit(bodyCentre, bodyRadius + hoverAltitude, rotationRate, phaseAtZero, axisX, axisY);
        }

        /// <summary>
        /// Altitude at which the engines must ignite, starting from rest at <paramref name="hoverAltitude"/>
        /// and falling freely until ignition.
        /// </summary>
        /// <remarks>
        /// Free fall from rest at height h has speed v with v² = 2g(h − z). The engines stop the ship
        /// at the surface when v² = 2(a − g)·z. Solving gives z = g·h / a, which depends only on the
        /// ratio of gravity to thrust.
        /// </remarks>
        /// <param name="hoverAltitude">Altitude at which the ship starts from rest (m).</param>
        /// <param name="accel">Maximum thrust acceleration (m/s²).</param>
        /// <param name="gravity">Local gravitational acceleration (m/s²).</param>
        public static double IgnitionAltitude(double hoverAltitude, double accel, double gravity)
        {
            RequireHoverCapable(accel, gravity);
            return gravity * hoverAltitude / accel;
        }

        /// <summary>
        /// Speed at ignition, starting from rest at <paramref name="hoverAltitude"/>.
        /// </summary>
        public static double IgnitionSpeed(double hoverAltitude, double accel, double gravity)
        {
            RequireHoverCapable(accel, gravity);
            return Math.Sqrt(2.0 * gravity * (accel - gravity) * hoverAltitude / accel);
        }

        private static void RequireHoverCapable(double accel, double gravity)
        {
            if (!(gravity > 0.0)) throw new ArgumentOutOfRangeException(nameof(gravity), "Gravity must be positive.");
            if (!(accel > gravity)) throw new ArgumentOutOfRangeException(nameof(accel), "Thrust acceleration must exceed gravity to descend.");
        }
    }
}
