using System.Collections.Generic;
using KSP.UI;
using KSP.UI.Screens.Flight;
using TMPro;
using UnityEngine;

namespace TorchshipNavigator
{
    /// <summary>A small panel beside the navball: what comes next in a burn, and when.</summary>
    public sealed class BurnPanel
    {
        private const float Width = 200f;
        private const float Height = 104f;
        private const float Margin = 8f;

        // From the middle of the navball to the edge of its frame, at a scale of 1 (pixels).
        private const float NavBallHalf = 150f;

        // The green of KSP's own texts there, and orange for what needs attention.
        private static readonly Color Good = new Color(0.6f, 1f, 0.1f);
        private static readonly Color Bad = new Color(1f, 0.6f, 0.15f);
        private static readonly Color Track = new Color(0.45f, 0.5f, 0.45f, 0.7f);
        private static readonly Color Backdrop = new Color(0f, 0f, 0f, 0.45f);

        // Sizes of the countdown's dots, from the last to go out to the first (pixels).
        private static readonly float[] DotSizes = { 9f, 9f, 9f, 6f, 6f, 6f, 6f, 3f, 3f, 3f };

        private readonly List<TMP_Text> _texts = new List<TMP_Text>();
        private NavBall _navBall;
        private NavBallBurnVector _burnTexts;
        private float _nextLook;
        private float _bottom = 4f;
        private GUIStyle _big;
        private GUIStyle _small;
        private GUIStyle _right;

        /// <summary>Where it was last drawn (pixels, from the top left of the screen).</summary>
        public Rect Area { get; private set; }

        /// <summary>What to show.</summary>
        public struct Content
        {
            public string Title;
            public string Detail;

            /// <summary>The detail is a warning.</summary>
            public bool Warning;

            /// <summary>Dots of a countdown to show instead of the bar. 0 for none.</summary>
            public int Dots;

            /// <summary>From 0 to 1, or not a number for no bar.</summary>
            public float Share;

            /// <summary>Where on the bar the flip is, or not a number.</summary>
            public float Flip;

            public string DeltaV;

            /// <summary>The trip needs more fuel than there is.</summary>
            public bool ShortOfFuel;

            /// <summary>Angle between the nose and the burn (degrees), or not a number.</summary>
            public float Off;

            /// <summary>Whether the nose is close enough to burn.</summary>
            public bool Aligned;

            /// <summary>Text of the button, or null for none.</summary>
            public string Button;
        }

        /// <summary>Call from OnGUI. True when its button was clicked.</summary>
        public bool Draw(Content content)
        {
            GUI.skin = HighLogic.Skin;
            MakeStyles();
            float scale = GameSettings.UI_SCALE * GameSettings.UI_SCALE_NAVBALL;
            Matrix4x4 oldMatrix = GUI.matrix;
            Color oldColor = GUI.color;
            float x = Mathf.Clamp(Middle() + NavBallHalf * scale, 0f, Screen.width - Width * scale);
            KeepAboveTexts(scale);
            float y = Screen.height - (Height + _bottom) * scale;
            GUI.matrix = Matrix4x4.TRS(new Vector3(x, y, 0f), Quaternion.identity, new Vector3(scale, scale, 1f));

            float shown = content.Button != null ? Height : Height - 27f;
            Area = new Rect(x, y, Width * scale, shown * scale);
            GUI.color = Backdrop;
            GUI.DrawTexture(new Rect(0f, 0f, Width, shown), Texture2D.whiteTexture);
            GUI.color = Good;
            float inside = Width - 2f * Margin;
            GUI.Label(new Rect(Margin, 4f, inside, 22f), content.Title, _big);
            GUI.color = content.Warning ? Bad : Good;
            GUI.Label(new Rect(Margin, 25f, inside, 18f), content.Detail, _small);
            GUI.color = Good;
            if (content.Dots > 0) DrawDots(new Vector2(Margin, 49.5f), content.Dots);
            else if (!float.IsNaN(content.Share)) DrawBar(new Rect(Margin, 46f, inside, 7f), content);
            GUI.color = content.ShortOfFuel ? Bad : Good;
            GUI.Label(new Rect(Margin, 56f, inside, 18f), content.DeltaV, _small);
            if (!float.IsNaN(content.Off))
            {
                GUI.color = content.Aligned ? Good : Bad;
                GUI.Label(new Rect(Margin, 56f, inside, 18f), string.Format("{0:F0}° off", content.Off), _right);
            }

            GUI.color = oldColor;

            bool clicked = content.Button != null && GUI.Button(new Rect(Margin, 76f, inside, 23f), content.Button);
            GUI.matrix = oldMatrix;
            return clicked;
        }

        /// <summary>
        /// Goes above the texts KSP has there for a maneuver node, which BetterBurnTime also shows without one. It then
        /// stays there, as the texts come and go.
        /// </summary>
        private void KeepAboveTexts(float scale)
        {
            if (Time.realtimeSinceStartup < _nextLook || UIMasterController.Instance == null) return;
            _nextLook = Time.realtimeSinceStartup + 0.5f;
            if (_burnTexts == null) _burnTexts = Object.FindObjectOfType<NavBallBurnVector>();
            if (_burnTexts == null) return;
            _burnTexts.GetComponentsInChildren(_texts);
            foreach (TMP_Text text in _texts)
            {
                if (!text.enabled || string.IsNullOrEmpty(text.text)) continue;
                float top = UIMasterController.Instance.uiCamera.WorldToScreenPoint(text.transform.TransformPoint(text.textBounds.max)).y;
                if (top > 0f && top < 0.5f * Screen.height) _bottom = Mathf.Max(_bottom, top / scale + 4f);
            }
        }

        private static void DrawDots(Vector2 left, int count)
        {
            for (int i = 0; i < count && i < DotSizes.Length; i++)
            {
                float size = DotSizes[i];
                GUI.DrawTexture(new Rect(left.x, left.y - 0.5f * size, size, size), Texture2D.whiteTexture, ScaleMode.StretchToFill, true, 0f, GUI.color, 0f, 0.5f * size);
                left.x += size + 6f;
            }
        }

        private static void DrawBar(Rect bar, Content content)
        {
            if (Event.current.type != EventType.Repaint) return;
            Color old = GUI.color;
            GUI.color = Track;
            GUI.DrawTexture(bar, Texture2D.whiteTexture);
            GUI.color = Good;
            GUI.DrawTexture(new Rect(bar.x, bar.y, bar.width * content.Share, bar.height), Texture2D.whiteTexture);
            GUI.color = Color.white;
            if (!float.IsNaN(content.Flip)) GUI.DrawTexture(new Rect(bar.x + bar.width * content.Flip - 1f, bar.y - 2f, 2f, bar.height + 4f), Texture2D.whiteTexture);
            GUI.color = old;
        }

        /// <summary>Where the middle of the navball is, which the player can move (pixels from the left).</summary>
        private float Middle()
        {
            if (_navBall == null) _navBall = Object.FindObjectOfType<NavBall>();
            Camera camera = UIMasterController.Instance != null ? UIMasterController.Instance.uiCamera : null;
            return _navBall != null && camera != null ? camera.WorldToScreenPoint(_navBall.navBall.position).x : 0.5f * Screen.width;
        }

        private void MakeStyles()
        {
            if (_big != null) return;
            _small = new GUIStyle(GUI.skin.label) { fontSize = 12, wordWrap = false, clipping = TextClipping.Clip, padding = new RectOffset(), margin = new RectOffset() };
            _small.normal.textColor = Color.white;
            _right = new GUIStyle(_small) { alignment = TextAnchor.UpperRight };
            _big = new GUIStyle(_small) { fontSize = 15, fontStyle = FontStyle.Bold };
        }
    }
}
