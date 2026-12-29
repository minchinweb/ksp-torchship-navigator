using System;
using BrachistochroneSolver;
using FinePrint;
using UnityEngine;

namespace TorchshipNavigator
{
    /// <summary>A place on the ground to land at, and what the ship needs to know to get down to it.</summary>
    public sealed class LandingSite
    {
        private readonly double _latitude;
        private readonly double _longitude;

        public LandingSite(CelestialBody body, double latitude, double longitude, string name)
        {
            Body = body;
            _latitude = latitude;
            _longitude = longitude;
            Name = name;
        }

        public CelestialBody Body { get; }

        public string Name { get; }

        /// <summary>
        /// The waypoint KSP is navigating to, or null. Waypoint Manager adds its waypoints to KSP's own, so
        /// this covers both.
        /// </summary>
        public static LandingSite FromWaypoint()
        {
            NavWaypoint active = NavWaypoint.fetch;
            if (active == null || !active.IsActive || active.Body == null) return null;

            string name = null;
            WaypointManager manager = WaypointManager.Instance();
            if (manager != null)
            {
                foreach (Waypoint waypoint in manager.Waypoints)
                {
                    if (waypoint.celestialName == active.Body.GetName() && active.IsUsing(waypoint)) name = waypoint.FullName;
                }
            }

            return new LandingSite(active.Body, active.Latitude, active.Longitude, name ?? "waypoint");
        }

        /// <summary>From <see cref="Save"/>, or null.</summary>
        public static LandingSite Load(ConfigNode node, CelestialBody body)
        {
            double latitude = 0.0;
            double longitude = 0.0;
            if (node == null || !node.TryGetValue("latitude", ref latitude) || !node.TryGetValue("longitude", ref longitude)) return null;
            var site = new LandingSite(body, latitude, longitude, node.GetValue("name") ?? "waypoint");
            double speed = 0.0;
            node.TryGetValue("fallSpeed", ref speed);
            site.FallSpeed = speed;
            return site;
        }

        public void Save(ConfigNode node)
        {
            node.AddValue("latitude", _latitude);
            node.AddValue("longitude", _longitude);
            node.AddValue("name", Name);
            node.AddValue("fallSpeed", FallSpeed);
        }

        public bool IsSameAs(LandingSite other) =>
            other != null && Body == other.Body && _latitude == other._latitude && _longitude == other._longitude;

        public Vector3d Position => Body.GetWorldSurfacePosition(_latitude, _longitude, 0.0);

        /// <summary>Distance over the ground from the ship (m).</summary>
        public double DistanceFrom(Vessel vessel)
        {
            Vector3d ship = vessel.CoMD - Body.position;
            return Vector3d.Angle(ship, Position - Body.position) * Math.PI / 180.0 * ship.magnitude;
        }

        /// <summary>Distance of the ground, or of the sea, from the body's centre (m).</summary>
        public double GroundRadius => Body.Radius + GroundHeight;

        /// <summary>Air pressure at the ground (kPa). 0 without air.</summary>
        public double GroundPressure => Body.atmosphere ? Body.GetPressure(GroundHeight) : 0.0;

        private double GroundHeight => Math.Max(0.0, Body.TerrainAltitude(_latitude, _longitude));

        /// <summary>
        /// Place above the site where the burn ends and the descent starts, turning with the ground. The ship
        /// passes it falling at <see cref="FallSpeed"/>.
        /// </summary>
        /// <param name="radius">Its distance from the body's centre (m).</param>
        public ITrajectory HoverPoint(double radius, double time) =>
            Descent.FallingPast(TurningPoint(Body, Position, radius, time), FallSpeed);

        /// <summary>See <see cref="HoverPoint"/> (m/s). Set when planning, and kept until the ship has landed.</summary>
        public double FallSpeed { get; set; }

        /// <summary>
        /// Thrust acceleration to descend with now, in world axes (m/s²).
        /// </summary>
        public Vector3d DescentThrust(Vessel vessel, out double height)
        {
            double fullAccel = Rocket.DescentAcceleration(vessel, GroundPressure);
            Vector3d up = (vessel.CoMD - Body.position).normalized;
            height = Height(vessel, up);
            Vector3d toSite = Body.GetWorldSurfacePosition(_latitude, _longitude, vessel.altitude) - vessel.CoMD;
            Vec3 thrust = Descent.Thrust(
                ToVec3(up), ToVec3(vessel.srf_velocity), height, ToVec3(toSite), vessel.graviticAcceleration.magnitude, fullAccel,
                vessel.atmDensity);
            return new Vector3d(thrust.X, thrust.Y, thrust.Z);
        }

        /// <summary>A point that turns with a body.</summary>
        /// <param name="world">World position in the same direction from the body's centre, now.</param>
        /// <param name="radius">Distance from the body's centre (m).</param>
        public static ITrajectory TurningPoint(CelestialBody body, Vector3d world, double radius, double time)
        {
            Vec3 up = SystemSnapshot.FromWorld((world - body.position).normalized);
            return Ascent.TurningPoint(radius * up, SystemSnapshot.FromWorld(body.transform.up), SpinRate(body, world), time);
        }

        /// <summary>Spin rate about the body's north axis, right-handed in the solver's axes (rad/s).</summary>
        public static double SpinRate(CelestialBody body, Vector3d world)
        {
            double rate = body.rotates ? 2.0 * Math.PI / Math.Abs(body.rotationPeriod) : 0.0;
            Vec3 up = SystemSnapshot.FromWorld((world - body.position).normalized);
            Vec3 turning = SystemSnapshot.FromWorld(body.getRFrmVel(world));
            return Vec3.Dot(Vec3.Cross(SystemSnapshot.FromWorld(body.transform.up), up), turning) < 0.0 ? -rate : rate;
        }

        /// <summary>Height of the ship's lowest point above the ground, a building or the sea (m).</summary>
        private static double Height(Vessel vessel, Vector3d up)
        {
            // Measured with a ray, unless the ground is too far away to be loaded. Then KSP's own figure would
            // be the height above the sea.
            double height = vessel.heightFromTerrain >= 0f
                ? vessel.radarAltitude
                : vessel.altitude - Math.Max(0.0, vessel.PQSAltitude());
            Vector3d from = vessel.vesselTransform.position;
            double lowest = 0.0;
            foreach (Part part in vessel.parts)
            {
                foreach (Collider collider in part.GetPartColliders())
                {
                    Bounds bounds = collider.bounds;
                    Vector3 size = bounds.extents;
                    double reach = Math.Abs(size.x * up.x) + Math.Abs(size.y * up.y) + Math.Abs(size.z * up.z);
                    lowest = Math.Min(lowest, Vector3d.Dot((Vector3d)bounds.center - from, up) - reach);
                }
            }

            return height + lowest;
        }

        // The descent only needs right angles and lengths, so world axes will do.
        private static Vec3 ToVec3(Vector3d v) => new Vec3(v.x, v.y, v.z);
    }
}
