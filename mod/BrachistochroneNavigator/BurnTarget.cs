using UnityEngine;

namespace BrachistochroneNavigator
{
    /// <summary>
    /// A stand-in target far away in the direction to burn. KSP's target marker shows it, and SAS and other
    /// autopilots that hold the target follow it.
    /// </summary>
    public sealed class BurnTarget : ITargetable
    {
        // Far enough that the ship's size does not change the direction, near enough for float precision (m).
        private const float Distance = 1.0e6f;

        private readonly Vessel _vessel;
        private readonly GameObject _point = new GameObject("BrachistochroneBurnTarget");

        public BurnTarget(Vessel vessel)
        {
            _vessel = vessel;
        }

        /// <summary>Moves the target. Call often, because KSP shifts its world origin as the ship moves.</summary>
        /// <param name="direction">World direction, length 1.</param>
        public void PointAlong(Vector3d direction)
        {
            _point.transform.position = _vessel.ReferenceTransform.position + (Vector3)direction * Distance;
        }

        public void Destroy() => Object.Destroy(_point);

        public Transform GetTransform() => _point.transform;

        public Vector3 GetObtVelocity() => Vector3.zero;

        public Vector3 GetSrfVelocity() => Vector3.zero;

        public Vector3 GetFwdVector() => Vector3.zero;

        public Vessel GetVessel() => null;

        public string GetName() => "Burn direction";

        public string GetDisplayName() => "Burn direction";

        // The ship's own orbit, not null: around the Sun, which has no orbit driver, KSP drops a target
        // without one. KSP draws no approach markers for the ship's own orbit.
        public Orbit GetOrbit() => _vessel.orbit;

        public OrbitDriver GetOrbitDriver() => _vessel.orbitDriver;

        public VesselTargetModes GetTargetingMode() => VesselTargetModes.Direction;

        public bool GetActiveTargetable() => true;
    }
}
