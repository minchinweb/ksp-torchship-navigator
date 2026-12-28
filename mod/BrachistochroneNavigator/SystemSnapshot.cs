using System;
using System.Collections.Generic;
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

        /// <summary>Position and velocity relative to the body orbited, in the frame all KSP orbits share.</summary>
        public static State StateOf(Orbit orbit, double time)
        {
            Vector3d p = orbit.getRelativePositionAtUT(time);
            Vector3d v = orbit.getOrbitalVelocityAtUT(time);
            return new State(new Vec3(p.x, p.y, p.z), new Vec3(v.x, v.y, v.z));
        }

        /// <summary>Copies a closed orbit. Throws <see cref="ArgumentException"/> for an escape orbit.</summary>
        public static KeplerOrbit Copy(Orbit orbit, double time) =>
            new KeplerOrbit(StateOf(orbit, time), orbit.referenceBody.gravParameter, time);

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
                KeepOutRadius(body));
            _bodies[body] = added;
            return added;
        }

        /// <summary>Top of the atmosphere or of the highest terrain, whichever is higher.</summary>
        private static double KeepOutRadius(CelestialBody body)
        {
            double radius = body.Radius + (body.atmosphere ? body.atmosphereDepth : 0.0);
            return body.pqsController != null ? Math.Max(radius, body.pqsController.radiusMax) : radius;
        }
    }
}
