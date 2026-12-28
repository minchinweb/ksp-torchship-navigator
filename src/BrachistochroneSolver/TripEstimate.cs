using System;
using System.Collections.Generic;
using System.Linq;

namespace BrachistochroneSolver
{
    /// <summary>One part of a trip, with what it costs.</summary>
    public sealed class TripPart
    {
        internal TripPart(string name, double deltaV, double time, double wait)
        {
            Name = name;
            DeltaV = deltaV;
            Time = time;
            Wait = wait;
        }

        public string Name { get; }

        /// <summary>Speed change (m/s). NaN when no way was found.</summary>
        public double DeltaV { get; }

        /// <summary>How long it takes, without the wait before it (s).</summary>
        public double Time { get; }

        /// <summary>Wait for the right moment (s).</summary>
        public double Wait { get; }
    }

    /// <summary>What to know about a body to launch from it or land on it.</summary>
    public sealed class Surface
    {
        /// <param name="ground">Radius of the ground at a usual site (m).</param>
        /// <param name="day">Time for one turn (s), or 0 for none.</param>
        /// <param name="densityAt">Air density by distance from the centre (kg/m³).</param>
        public Surface(double ground, double day, Func<double, double> densityAt)
        {
            Ground = ground;
            Day = day;
            DensityAt = densityAt;
        }

        internal double Ground { get; }

        internal double Day { get; }

        internal Func<double, double> DensityAt { get; }
    }

    /// <summary>Works out what a trip will cost before there is a ship to fly it, for choosing its fuel.</summary>
    public static class TripEstimate
    {
        /// <summary>Launch into a circular orbit.</summary>
        public static TripPart Launch(SystemBody body, Surface surface, double radius, double time, double accel)
        {
            string name = "Launch from " + body.Name;
            Vec3 normal = Vec3.Cross(body.Orbit.PositionAt(time), body.Orbit.VelocityAt(time));
            normal = normal / normal.Length;
            Vec3 spin = (surface.Day != 0.0 ? 2.0 * Math.PI / surface.Day : 0.0) * normal;
            Vec3 place = body.Orbit.PositionAt(time);
            place = ((surface.Ground + 10.0) / place.Length) * place;
            var climb = new Climb(body.Mu, spin, surface.Ground, body.KeepOutRadius, body.KeepOutRadius + 1000.0, surface.DensityAt, accel);
            BrachistochroneSolver.Launch launch = climb.ToOrbit(new State(place, Vec3.Cross(spin, place)), time, body, radius, accel);
            return launch != null ? new TripPart(name, launch.DeltaV, launch.Plan.ArrivalTime - time, 0.0) : new TripPart(name, double.NaN, 0.0, 0.0);
        }

        /// <summary>From one circular orbit to another, with a coast between two burns.</summary>
        public static TripPart Coasting(
            SystemBody from, double startRadius, SystemBody to, double endRadius, double time, IReadOnlyList<SystemBody> system, double accel)
        {
            KeplerOrbit orbit = Parked(from, startRadius, time);
            CoastTrip trip = CoastPlanner.Plan(orbit, orbit.Period, from, time, to, endRadius, system, accel);
            string name = from.Name + " to " + to.Name + ", engines resting";
            if (trip == null) return new TripPart(name, double.NaN, 0.0, 0.0);
            double start = trip.Legs[0].Plan.StartTime;
            return new TripPart(name, trip.DeltaV, trip.ArrivalTime - start, start - time);
        }

        /// <summary>From one circular orbit to another with the engines always on.</summary>
        public static TripPart Burning(
            SystemBody from, double startRadius, SystemBody to, double endRadius, double time, IReadOnlyList<SystemBody> system, double accel, int threads)
        {
            KeplerOrbit orbit = Parked(from, startRadius, time);
            TransferPlan plan = TransferPlanner.ToOrbit(orbit, from, time, orbit.Period, to, endRadius, system, accel, threads);
            string name = from.Name + " to " + to.Name + ", engines always on";
            return plan != null && !plan.IsRough
                ? new TripPart(name, plan.DeltaV, plan.ArrivalTime - plan.StartTime, plan.StartTime - time)
                : new TripPart(name, double.NaN, 0.0, 0.0);
        }

        /// <summary>
        /// From a circular orbit down to the ground: a stop above the site, and the descent. Rough, and with
        /// something to spare.
        /// </summary>
        public static TripPart Landing(SystemBody body, Surface surface, double radius, double accel)
        {
            double height = body.KeepOutRadius + 1000.0 - surface.Ground;
            double gravity = body.Mu / (surface.Ground * surface.Ground);
            string name = "Landing on " + body.Name;
            if (accel < 1.5 * gravity) return new TripPart(name, double.NaN, 0.0, 0.0);
            bool air = surface.DensityAt(surface.Ground) > 0.0;
            double fall = Descent.EntrySpeed(height, gravity, accel, air);
            double stop = Math.Sqrt(body.Mu / radius);
            return new TripPart(name, stop + Descent.Cost(height, fall, body.Mu, surface.Ground, accel, surface.DensityAt), 0.0, 0.0);
        }

        private static KeplerOrbit Parked(SystemBody body, double radius, double time)
        {
            // In the plane of the body's own orbit, turning the same way.
            Vec3 x = body.Orbit.PositionAt(time);
            x = x / x.Length;
            Vec3 normal = Vec3.Cross(x, body.Orbit.VelocityAt(time));
            Vec3 y = Vec3.Cross(normal / normal.Length, x);
            return new KeplerOrbit(new State(radius * x, Math.Sqrt(body.Mu / radius) * y), body.Mu, time);
        }
    }
}
