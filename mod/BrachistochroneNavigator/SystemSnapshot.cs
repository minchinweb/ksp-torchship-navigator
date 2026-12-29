using System;
using System.Collections.Generic;
using System.Linq;
using BrachistochroneSolver;

namespace BrachistochroneNavigator
{
    /// <summary>
    /// Copy of every body's orbit, taken on the main thread. The solver runs on background threads,
    /// where KSP's own orbit objects must not be used.
    /// </summary>
    public sealed class SystemSnapshot
    {
        private readonly Dictionary<CelestialBody, SystemBody> _bodies = new Dictionary<CelestialBody, SystemBody>();

        public SystemSnapshot(double time)
        {
            foreach (CelestialBody body in FlightGlobals.Bodies)
            {
                Add(body, time);
            }
        }

        public IReadOnlyList<SystemBody> Bodies => new List<SystemBody>(_bodies.Values);

        public SystemBody this[CelestialBody body] => _bodies[body];

        /// <summary>The body with a name, or null.</summary>
        public SystemBody Named(string name) => _bodies.Values.FirstOrDefault(b => b.Name == name);

        /// <summary>
        /// Position and velocity relative to the body orbited, in fixed axes. KSP gives them in axes that
        /// turn with the ground while the ship is low, which would make a plan drift as it waits.
        /// </summary>
        public static State StateOf(Orbit orbit, double time)
        {
            Vector3d p = Planetarium.Zup.LocalToWorld(orbit.getRelativePositionAtUT(time));
            Vector3d v = Planetarium.Zup.LocalToWorld(orbit.getOrbitalVelocityAtUT(time));
            return new State(new Vec3(p.x, p.y, p.z), new Vec3(v.x, v.y, v.z));
        }

        /// <summary>Copies a closed orbit. Throws <see cref="ArgumentException"/> for an escape orbit.</summary>
        public static KeplerOrbit Copy(Orbit orbit, double time) =>
            new KeplerOrbit(StateOf(orbit, time), orbit.referenceBody.gravParameter, time);

        /// <summary>World direction now, in fixed axes. World axes also have y and z swapped.</summary>
        public static Vec3 FromWorld(Vector3d world)
        {
            Vector3d v = Planetarium.Zup.LocalToWorld(world.xzy);
            return new Vec3(v.x, v.y, v.z);
        }

        public static Vector3d ToWorld(Vec3 direction) =>
            Planetarium.Zup.WorldToLocal(new Vector3d(direction.X, direction.Y, direction.Z)).xzy;

        private SystemBody Add(CelestialBody body, double time)
        {
            SystemBody known;
            if (_bodies.TryGetValue(body, out known)) return known;

            bool isStar = body.orbit == null || body.referenceBody == null || body.referenceBody == body;
            SystemBody parent = isStar ? null : Add(body.referenceBody, time);
            var added = new SystemBody(
                body.bodyDisplayName.LocalizeRemoveGender(),
                parent,
                isStar ? null : Copy(body.orbit, time),
                body.gravParameter,
                KeepOutRadius(body),
                isStar ? double.PositiveInfinity : body.sphereOfInfluence);
            _bodies[body] = added;
            return added;
        }

        /// <summary>
        /// Air density by distance from the body's centre (kg/m³). A table, because KSP's own curves must not be
        /// used on other threads.
        /// </summary>
        public static Func<double, double> DensityOf(CelestialBody body)
        {
            if (!body.atmosphere) return distance => 0.0;

            const int Steps = 280;
            var table = new double[Steps + 1];
            double step = body.atmosphereDepth / Steps;
            for (int i = 0; i < Steps; i++) table[i] = body.GetDensity(body.GetPressure(i * step), body.GetTemperature(i * step));
            double radius = body.Radius;
            return distance =>
            {
                double place = Math.Max(0.0, (distance - radius) / step);
                int below = (int)place;
                return below >= Steps ? 0.0 : table[below] + (place - below) * (table[below + 1] - table[below]);
            };
        }

        /// <summary>Radius of a low orbit: a round number of km up, clear of the air and the mountains (m).</summary>
        public static double LowOrbit(CelestialBody body) =>
            body.Radius + 1.0e4 * Math.Ceiling((KeepOutRadius(body) - body.Radius + 1.0e4) / 1.0e4);

        /// <summary>Top of the atmosphere or of the highest terrain, whichever is higher.</summary>
        public static double KeepOutRadius(CelestialBody body)
        {
            double radius = body.Radius + (body.atmosphere ? body.atmosphereDepth : 0.0);
            return body.pqsController != null ? Math.Max(radius, body.pqsController.radiusMax) : radius;
        }
    }
}
