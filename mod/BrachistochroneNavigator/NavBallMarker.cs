using KSP.UI.Screens.Flight;
using UnityEngine;

namespace BrachistochroneNavigator
{
    /// <summary>An orange copy of the navball's prograde marker, showing where to point for the burn.</summary>
    public sealed class NavBallMarker
    {
        private NavBall _navBall;
        private Transform _marker;

        /// <param name="visible">False hides the marker.</param>
        /// <param name="direction">World direction to show.</param>
        public void Show(bool visible, Vector3d direction)
        {
            if (!visible)
            {
                if (_marker != null) _marker.gameObject.SetActive(false);
                return;
            }

            if (_marker == null && !Create()) return;

            Vector3 position = _navBall.attitudeGymbal * ((Vector3)direction * _navBall.VectorUnitScale);
            _marker.localPosition = position;
            _marker.gameObject.SetActive(position.z >= _navBall.VectorUnitCutoff);
        }

        public void Destroy()
        {
            if (_marker != null) Object.Destroy(_marker.gameObject);
        }

        private bool Create()
        {
            _navBall = Object.FindObjectOfType<NavBall>();
            if (_navBall == null || _navBall.progradeVector == null) return false;

            _marker = Object.Instantiate(_navBall.progradeVector, _navBall.progradeVector.parent);
            _marker.name = "BrachistochroneMarker";
            foreach (Renderer renderer in _marker.GetComponentsInChildren<Renderer>(true))
            {
                renderer.material.SetColor("_TintColor", new Color(1.0f, 0.55f, 0.1f, 1.0f));
            }

            return true;
        }
    }
}
