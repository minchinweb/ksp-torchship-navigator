using UnityEngine;

namespace BrachistochroneNavigator
{
    /// <summary>Draws the burn direction and the real destination over the map view.</summary>
    public static class MapMarkers
    {
        // Length of the burn line, as a share of the camera's distance, so that it stays readable at any zoom.
        private const float LineShare = 0.2f;
        private const float LineWidth = 2f;
        private const float MarkerSize = 8f;

        private static readonly Color MarkerColor = new Color(1.0f, 0.3f, 0.9f, 1.0f);

        /// <summary>Call from OnGUI while the map is open.</summary>
        /// <param name="ship">World position of the ship.</param>
        /// <param name="direction">World direction of the burn, length 1.</param>
        /// <param name="destination">World position of the destination, or null for none.</param>
        public static void Draw(Vector3d ship, Vector3d direction, Vector3d? destination, string destinationName)
        {
            if (Event.current.type != EventType.Repaint || PlanetariumCamera.fetch == null) return;

            Color oldColor = GUI.color;
            GUI.color = MarkerColor;

            Vector3 from = ScaledSpace.LocalToScaledSpace(ship);
            Vector3 to = from + (Vector3)direction * (LineShare * PlanetariumCamera.fetch.Distance);
            Vector2 start;
            Vector2 end;
            if (ToScreen(from, out start) && ToScreen(to, out end))
            {
                DrawLine(start, end);
                DrawMarker(end, "Burn");
            }

            Vector2 place;
            if (destination.HasValue && ToScreen(ScaledSpace.LocalToScaledSpace(destination.Value), out place))
            {
                DrawMarker(place, "Destination: " + destinationName);
            }

            GUI.color = oldColor;
        }

        /// <summary>False when the point is behind the camera.</summary>
        private static bool ToScreen(Vector3 scaled, out Vector2 screen)
        {
            Vector3 point = PlanetariumCamera.Camera.WorldToScreenPoint(scaled);
            screen = new Vector2(point.x, Screen.height - point.y);
            return point.z > 0f;
        }

        private static void DrawLine(Vector2 start, Vector2 end)
        {
            Vector2 along = end - start;
            Matrix4x4 oldMatrix = GUI.matrix;
            GUIUtility.RotateAroundPivot(Mathf.Atan2(along.y, along.x) * Mathf.Rad2Deg, start);
            GUI.DrawTexture(new Rect(start.x, start.y - 0.5f * LineWidth, along.magnitude, LineWidth), Texture2D.whiteTexture);
            GUI.matrix = oldMatrix;
        }

        private static void DrawMarker(Vector2 place, string text)
        {
            GUI.DrawTexture(new Rect(place.x - 0.5f * MarkerSize, place.y - 0.5f * MarkerSize, MarkerSize, MarkerSize), Texture2D.whiteTexture);
            GUI.Label(new Rect(place.x + MarkerSize, place.y - 10f, 250f, 22f), text);
        }
    }
}
