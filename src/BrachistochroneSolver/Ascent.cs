using System;

namespace BrachistochroneSolver
{
    /// <summary>Helps a ship on the ground, or still in the air, start a planned burn.</summary>
    public static class Ascent
    {
        /// <summary>
        /// A point that turns with a body, such as the place above a launch site where the burn will start.
        /// </summary>
        /// <param name="position">Position relative to the body's centre at <paramref name="time"/> (m).</param>
        /// <param name="axis">The body's spin axis, any length.</param>
        /// <param name="rate">Spin rate about the axis, right-handed (rad/s). May be negative or 0.</param>
        public static ITrajectory TurningPoint(Vec3 position, Vec3 axis, double rate, double time)
        {
            axis = axis / axis.Length;
            Vec3 centre = Vec3.Dot(position, axis) * axis;
            Vec3 outward = position - centre;

            // At a pole the point stands still, but a circle needs a radius: a metre is close enough.
            double radius = Math.Max(1.0, outward.Length);
            Vec3 axisX = outward.Length > 1.0 ? outward / outward.Length : Perpendicular(axis);
            return new CircularOrbit(centre, radius, rate, -rate * time, axisX, Vec3.Cross(axis, axisX));
        }

        /// <summary>
        /// Direction to point while climbing: straight up on the ground, then tipping toward the planned
        /// direction, and free to follow it once above the air.
        /// </summary>
        /// <param name="up">Away from the body's centre, any length.</param>
        /// <param name="planned">Planned thrust direction, any length.</param>
        /// <param name="climbed">Share of the climb done, from 0 on the ground to 1 above the air.</param>
        public static Vec3 Direction(Vec3 up, Vec3 planned, double climbed)
        {
            up = up / up.Length;
            planned = planned / planned.Length;
            climbed = Math.Max(0.0, Math.Min(1.0, climbed));

            // Lowest pitch allowed. The square root gives 45° at a quarter of the way up, as in a usual launch.
            double lowest = 0.5 * Math.PI * (1.0 - Math.Sqrt(climbed));
            double pitch = Math.Asin(Math.Max(-1.0, Math.Min(1.0, Vec3.Dot(up, planned))));
            if (climbed >= 1.0 || pitch >= lowest) return planned;

            Vec3 level = planned - Vec3.Dot(up, planned) * up;
            if (level.Length < 1e-9) return up;
            return Math.Sin(lowest) * up + (Math.Cos(lowest) / level.Length) * level;
        }

        private static Vec3 Perpendicular(Vec3 unit)
        {
            Vec3 other = Math.Abs(unit.X) < 0.9 ? Vec3.UnitX : new Vec3(0.0, 1.0, 0.0);
            Vec3 cross = Vec3.Cross(unit, other);
            return cross / cross.Length;
        }
    }
}
