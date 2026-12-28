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
        /// <summary>The engine should stay off while the ship points further than this from the wanted thrust (rad).</summary>
        public const double MostError = 20.0 * Math.PI / 180.0;

        /// <summary>Speed at which to touch the ground (m/s).</summary>
        public const double TouchdownSpeed = 1.5;

        // Share of full thrust to brake with. The rest is for errors, and for weaker engines in air.
        private const double BrakeShare = 0.6;

        // Height at which the ship should be down to touchdown speed (m).
        private const double FinalHeight = 5.0;

        // How fast to remove errors in speed: falling too slowly, too fast, and level (s).
        private const double SlowTime = 1.0;
        private const double FastTime = 0.25;
        private const double LevelTime = 2.0;

        // How fast to close the distance to the site (s), and the fastest to do so (m/s).
        private const double ReturnTime = 15.0;
        private const double ReturnSpeed = 30.0;

        // Distance from the site that needs no more steering (m).
        private const double CloseEnough = 3.0;

        // Level speed errors that are left alone while the engine is off (m/s).
        private const double LevelSlack = 1.0;

        // Most lift to use just for steering, as a share of gravity.
        private const double SteeringShare = 0.8;

        // Level share of the thrust, at most: a lean of 22°.
        private const double MostLean = 0.4;

        // Share of the fastest safe fall to start the descent with, and the most in air (m/s).
        private const double EntryShare = 0.6;
        private const double MostEntryInAir = 900.0;

        // For estimating the fuel: distance from the site after the main burn (m), and margin.
        private const double UsualMiss = 15.0;
        private const double CostMargin = 1.15;

        // In air a ship also works against its own side force, which the estimate leaves out.
        private const double CostMarginInAir = 1.5;

        /// <summary>
        /// Speed to fall at when the main burn ends (m/s). Starting at rest would take minutes longer.
        /// </summary>
        /// <param name="height">Height above the site (m).</param>
        /// <param name="gravity">Gravity at the ground (m/s²).</param>
        public static double EntrySpeed(double height, double gravity, double fullAccel, bool air)
        {
            double brake = BrakeShare * fullAccel - gravity;
            double safe = brake > 0.0 ? EntryShare * Math.Sqrt(2.0 * brake * Math.Max(0.0, height)) : 0.0;
            return air ? Math.Min(MostEntryInAir, safe) : safe;
        }

        /// <summary>Speed change that a descent takes, with something to spare (m/s).</summary>
        /// <param name="mu">Gravitational parameter of the body (m³/s²).</param>
        /// <param name="ground">Distance of the site from the body's centre (m).</param>
        /// <param name="densityAt">Air density at a distance from the centre (kg/m³).</param>
        public static double Cost(double height, double speed, double mu, double ground, double fullAccel, Func<double, double> densityAt)
        {
            const double step = 0.05;
            double cost = 0.0;
            double miss = UsualMiss;
            for (double time = 0.0; height > 0.0 && time < 2000.0; time += step)
            {
                double distance = ground + height;
                double gravity = mu / (distance * distance);
                Vec3 thrust = Thrust(Vec3.UnitX, -speed * Vec3.UnitX, height, miss * new Vec3(0.0, 1.0, 0.0), gravity, fullAccel, densityAt(distance));
                cost += step * thrust.Length;
                speed += step * (gravity - thrust.X);
                height -= step * speed;
                if (thrust.X > 0.0) miss -= step * miss / ReturnTime;
            }

            return (densityAt(ground) > 0.0 ? CostMarginInAir : CostMargin) * cost;
        }

        /// <summary>A place above a site, reached while falling toward it.</summary>
        public static ITrajectory FallingPast(ITrajectory place, double speed) => new FallingPlace(place, speed);

        private sealed class FallingPlace : ITrajectory
        {
            private readonly ITrajectory _place;
            private readonly double _speed;

            public FallingPlace(ITrajectory place, double speed)
            {
                _place = place;
                _speed = speed;
            }

            public Vec3 PositionAt(double time) => _place.PositionAt(time);

            public Vec3 VelocityAt(double time)
            {
                Vec3 position = _place.PositionAt(time);
                return _place.VelocityAt(time) - (_speed / position.Length) * position;
            }
        }

        /// <summary>Thrust acceleration wanted now, as a vector (m/s²). Zero while falling freely.</summary>
        /// <param name="up">Away from the body's centre, length 1.</param>
        /// <param name="velocity">Velocity relative to the ground (m/s).</param>
        /// <param name="height">Height of the ship's lowest point above the ground (m).</param>
        /// <param name="toSite">From the ship to the site (m). Only its level part is used.</param>
        /// <param name="gravity">Local gravity (m/s²).</param>
        /// <param name="fullAccel">Full-throttle acceleration (m/s²).</param>
        /// <param name="density">Air density (kg/m³). 0 without air.</param>
        public static Vec3 Thrust(Vec3 up, Vec3 velocity, double height, Vec3 toSite, double gravity, double fullAccel, double density)
        {
            double falling = -Vec3.Dot(velocity, up);
            double brake = Math.Max(BrakeShare * fullAccel - gravity, 0.1 * gravity);
            double left = Math.Max(0.0, height - FinalHeight);
            double wanted = Math.Sqrt(TouchdownSpeed * TouchdownSpeed + 2.0 * brake * left);
            double most = Ascent.SpeedLimit(density);

            // Leave time to get over the site before reaching the ground. In air this matters most: falling
            // fast while leaning toward the site, the hull and fins push the ship away from it.
            Vec3 offset = toSite - Vec3.Dot(toSite, up) * up;
            if (left > 0.0 && offset.Length > CloseEnough)
            {
                most = Math.Min(most, Math.Max(TouchdownSpeed, left / (ReturnTime * Math.Log(offset.Length / CloseEnough))));
            }

            // How fast the wanted speed drops at the present rate of fall. The full amount would leave a ship hovering.
            double braking = left > 0.0 && wanted < most ? brake * Math.Max(0.0, falling) / wanted : 0.0;
            double tooFast = falling - Math.Min(wanted, most);
            double lift = Math.Max(0.0, gravity + braking + tooFast / (tooFast > 0.0 ? FastTime : SlowTime));

            // In the last metres, only stop: leaning over to reach the site could tip the ship.
            Vec3 back = left > 0.0 ? (1.0 / ReturnTime) * offset : Vec3.Zero;
            if (back.Length > ReturnSpeed) back = (ReturnSpeed / back.Length) * back;
            Vec3 error = back - (velocity + falling * up);
            if (lift == 0.0 && error.Length < LevelSlack) return Vec3.Zero;

            Vec3 level = (1.0 / LevelTime) * error;

            // Steering needs lift to lean on, but no more than gravity takes back, or the ship would climb.
            double mostLevel = MostLean * Math.Max(lift, SteeringShare * gravity);
            if (level.Length > mostLevel) level = (mostLevel / level.Length) * level;

            Vec3 thrust = Math.Max(lift, level.Length / MostLean) * up + level;
            return thrust.Length > fullAccel ? (fullAccel / thrust.Length) * thrust : thrust;
        }
    }
}
