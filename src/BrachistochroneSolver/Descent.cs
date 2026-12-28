using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Steers the last part of a landing: from near rest high above the site down to a soft touchdown. Falls
    /// freely at first, then brakes along a fixed speed for each height, and steers back over the site.
    /// Works from what the ship measures now, so air, turning ground and a changing mass need no model.
    /// </summary>
    public static class Descent
    {
        /// <summary>Speed at which to touch the ground (m/s).</summary>
        public const double TouchdownSpeed = 1.5;

        // Share of full thrust to brake with. The rest is for errors, and for weaker engines in air.
        private const double BrakeShare = 0.6;

        // Height at which the ship should be down to touchdown speed (m).
        private const double FinalHeight = 5.0;

        // How fast errors in vertical and level speed are removed (s).
        private const double VerticalTime = 1.0;
        private const double LevelTime = 2.0;

        // How fast to close the distance to the site (s), and the fastest to do so (m/s).
        private const double ReturnTime = 15.0;
        private const double ReturnSpeed = 30.0;

        // Level speed errors that are left alone while the engine is off (m/s).
        private const double LevelSlack = 1.0;

        // Level share of the thrust, at most: a lean of 22°.
        private const double MostLean = 0.4;

        /// <summary>Thrust acceleration wanted now, as a vector (m/s²). Zero while falling freely.</summary>
        /// <param name="up">Away from the body's centre, length 1.</param>
        /// <param name="velocity">Velocity relative to the ground (m/s).</param>
        /// <param name="height">Height of the ship's lowest point above the ground (m).</param>
        /// <param name="toSite">From the ship to the site (m). Only its level part is used.</param>
        /// <param name="gravity">Local gravity (m/s²).</param>
        /// <param name="fullAccel">Full-throttle acceleration (m/s²).</param>
        public static Vec3 Thrust(Vec3 up, Vec3 velocity, double height, Vec3 toSite, double gravity, double fullAccel)
        {
            double falling = -Vec3.Dot(velocity, up);
            double brake = Math.Max(BrakeShare * fullAccel - gravity, 0.1 * gravity);
            double left = Math.Max(0.0, height - FinalHeight);
            double wanted = Math.Sqrt(TouchdownSpeed * TouchdownSpeed + 2.0 * brake * left);

            // How fast the wanted speed drops at the present rate of fall. The full amount would leave a ship hovering.
            double braking = left > 0.0 ? brake * Math.Max(0.0, falling) / wanted : 0.0;
            double lift = Math.Max(0.0, gravity + braking + (falling - wanted) / VerticalTime);

            // In the last metres, only stop: leaning over to reach the site could tip the ship.
            Vec3 offset = left > 0.0 ? toSite - Vec3.Dot(toSite, up) * up : Vec3.Zero;
            Vec3 back = (1.0 / ReturnTime) * offset;
            if (back.Length > ReturnSpeed) back = (ReturnSpeed / back.Length) * back;
            Vec3 error = back - (velocity + falling * up);
            if (lift == 0.0 && error.Length < LevelSlack) return Vec3.Zero;

            Vec3 level = (1.0 / LevelTime) * error;
            double mostLevel = MostLean * fullAccel * BrakeShare;
            if (level.Length > mostLevel) level = (mostLevel / level.Length) * level;

            Vec3 thrust = Math.Max(lift, level.Length / MostLean) * up + level;
            return thrust.Length > fullAccel ? (fullAccel / thrust.Length) * thrust : thrust;
        }
    }
}
