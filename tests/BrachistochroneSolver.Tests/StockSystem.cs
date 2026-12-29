using System;
using System.Collections.Generic;
using BrachistochroneSolver;

namespace BrachistochroneSolver.Tests
{
    /// <summary>The stock bodies the tests fly between.</summary>
    internal static class StockSystem
    {
        /// <summary>Sphere-of-influence radii (m). The Sun's has no limit.</summary>
        public static readonly IReadOnlyDictionary<string, double> SphereOfInfluence = new Dictionary<string, double>
        {
            ["Sun"] = double.PositiveInfinity,
            ["Kerbin"] = 84159286.0,
            ["Mun"] = 2429559.1,
            ["Minmus"] = 2247428.4,
            ["Duna"] = 47921949.0,
            ["Jool"] = 2.4559852e9,
            ["Laythe"] = 3723645.8,
            ["Grannus"] = 5.0e11,
            ["Nodens"] = 2.6e7,
            ["Belisama"] = 4.98e6,
        };

        public static Dictionary<string, SystemBody> Create()
        {
            var bodies = new Dictionary<string, SystemBody>();

            // KSP 1.12: μ, keep-out radius, semi-major axis, eccentricity, inclination and node (degrees).
            Add(bodies, "Sun", null, 1.1723328e18, 2.622e8, 0.0, 0.0, 0.0, 0.0);
            Add(bodies, "Kerbin", "Sun", 3.5316e12, 6.7e5, 13.59984e9, 0.0, 0.0, 0.0);
            Add(bodies, "Mun", "Kerbin", 6.5138398e10, 2.08e5, 1.2e7, 0.0, 0.0, 0.0);
            Add(bodies, "Minmus", "Kerbin", 1.7658e9, 6.6e4, 4.7e7, 0.0, 6.0, 78.0);
            Add(bodies, "Jool", "Sun", 2.82528e14, 6.2e6, 68.77356e9, 0.05, 1.304, 52.0);
            Add(bodies, "Laythe", "Jool", 1.962e12, 5.5e5, 2.7184e7, 0.0, 0.0, 0.0);
            return bodies;
        }

        /// <summary>The same with Duna. Apart, because it would change what the other tests measure.</summary>
        public static Dictionary<string, SystemBody> CreateWithDuna()
        {
            Dictionary<string, SystemBody> bodies = Create();
            Add(bodies, "Duna", "Sun", 3.0136321e11, 3.7e5, 20.726155264e9, 0.051, 0.06, 135.5);
            return bodies;
        }

        /// <summary>
        /// The stock bodies, and another star with a planet and its moon: Grannus, Nodens and Belisama of the
        /// Grannus Expansion Pack 1.2.8.
        /// </summary>
        /// <param name="farther">Moves the star this many times as far away. 7600 is a light-year.</param>
        public static Dictionary<string, SystemBody> CreateWithGrannus(double farther = 1.0)
        {
            Dictionary<string, SystemBody> bodies = Create();
            Add(bodies, "Grannus", "Sun", 6.3731e17, 3.047e7, 2.0e12 * farther, 0.4, 7.0, 130.0);
            Add(bodies, "Nodens", "Grannus", 5.2858e12, 7.7e5, 2479975746.7868, 0.02, 10.0, 155.0);
            Add(bodies, "Belisama", "Nodens", 1.6549e11, 2.58e5, 19921441.04, 0.025, 9.5, 135.0);
            return bodies;
        }

        public static State Circular(double mu, double radius, double phase)
        {
            double speed = Math.Sqrt(mu / radius);
            return new State(
                new Vec3(radius * Math.Cos(phase), radius * Math.Sin(phase), 0.0),
                new Vec3(-speed * Math.Sin(phase), speed * Math.Cos(phase), 0.0));
        }

        private static void Add(
            Dictionary<string, SystemBody> bodies, string name, string? parentName,
            double mu, double keepOut, double a, double e, double inclination, double node)
        {
            if (parentName == null)
            {
                bodies[name] = new SystemBody(name, null, null, mu, keepOut);
                return;
            }

            SystemBody parent = bodies[parentName];
            double i = inclination * Math.PI / 180.0;
            double n = node * Math.PI / 180.0;
            double r = a * (1.0 - e);
            double speed = Math.Sqrt(parent.Mu * (1.0 + e) / r);
            var position = new Vec3(r * Math.Cos(n), r * Math.Sin(n), 0.0);
            var velocity = new Vec3(-speed * Math.Sin(n) * Math.Cos(i), speed * Math.Cos(n) * Math.Cos(i), speed * Math.Sin(i));
            bodies[name] = new SystemBody(name, parent, new KeplerOrbit(new State(position, velocity), parent.Mu, 0.0), mu, keepOut, SphereOfInfluence[name]);
        }
    }
}
