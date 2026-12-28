using System;

namespace BrachistochroneSolver
{
    /// <summary>Helps a ship on the ground, or still in the air, start a planned burn.</summary>
    public static class Ascent
    {
        // Most air pressure from speed to allow (Pa). Rockets start to tumble or break well above this.
        private const double MostPressure = 20000.0;

        // Limit on heating: √density · speed³, in SI units. About 1,500 m/s at 35 km above Kerbin.
        private const double MostHeating = 3.2e8;

        // At the most pressure the nose stays within LeastAngle of the direction of travel, and at half of it
        // within twice that, since the side force is about the same. Below FreePressure it is free.
        private const double FreePressure = 200.0;
        private const double LeastAngle = 5.0 * Math.PI / 180.0;

        // How fast a speed error is removed (s).
        private const double SpeedTime = 1.0;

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

        /// <summary>
        /// Turns <paramref name="wanted"/> toward the direction of travel, as far as the air demands: nose and
        /// path must nearly agree in fast, thick air, or the ship tumbles.
        /// </summary>
        /// <param name="velocity">Velocity relative to the air (m/s).</param>
        /// <param name="density">Air density (kg/m³).</param>
        public static Vec3 Steady(Vec3 wanted, Vec3 velocity, double density)
        {
            wanted = wanted / wanted.Length;
            double pressure = 0.5 * density * Vec3.Dot(velocity, velocity);
            if (pressure <= FreePressure) return wanted;

            double most = LeastAngle * Math.Max(1.0, MostPressure / pressure);
            Vec3 along = velocity / velocity.Length;
            double angle = Math.Atan2(Vec3.Cross(along, wanted).Length, Vec3.Dot(along, wanted));
            if (angle <= most) return wanted;

            Vec3 side = wanted - Vec3.Dot(wanted, along) * along;
            return side.Length < 1e-9 ? along : Math.Cos(most) * along + (Math.Sin(most) / side.Length) * side;
        }

        /// <summary>Fastest speed through the air that neither breaks nor burns the ship (m/s).</summary>
        /// <param name="density">Air density (kg/m³).</param>
        public static double SpeedLimit(double density) =>
            density > 0.0
                ? Math.Min(Math.Sqrt(2.0 * MostPressure / density), Math.Pow(MostHeating / Math.Sqrt(density), 1.0 / 3.0))
                : double.PositiveInfinity;

        /// <summary>Acceleration to climb with, to stay below <see cref="SpeedLimit"/> (m/s²).</summary>
        /// <param name="speed">Speed through the air (m/s).</param>
        /// <param name="gravity">Local gravity (m/s²).</param>
        /// <param name="fullAccel">Full-throttle acceleration (m/s²).</param>
        public static double Accel(double speed, double density, double gravity, double fullAccel)
        {
            double wanted = gravity + (SpeedLimit(density) - speed) / SpeedTime;
            return Math.Max(0.0, Math.Min(fullAccel, wanted));
        }

        private static Vec3 Perpendicular(Vec3 unit)
        {
            Vec3 other = Math.Abs(unit.X) < 0.9 ? Vec3.UnitX : new Vec3(0.0, 1.0, 0.0);
            Vec3 cross = Vec3.Cross(unit, other);
            return cross / cross.Length;
        }
    }
}
