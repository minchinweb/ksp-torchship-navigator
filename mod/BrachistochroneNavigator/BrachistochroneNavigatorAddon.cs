using KSP.UI.Screens;
using UnityEngine;

namespace BrachistochroneNavigator
{
    /// <summary>
    /// Flight-scene addon. Adds a button to the stock application launcher (toolbar) that opens
    /// the planner window.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class BrachistochroneNavigatorAddon : MonoBehaviour
    {
        private readonly PlannerWindow _window = new PlannerWindow();
        private ApplicationLauncherButton _button;

        private void Start()
        {
            GameEvents.onGUIApplicationLauncherReady.Add(AddButton);
            if (ApplicationLauncher.Ready)
            {
                AddButton();
            }
        }

        private void OnDestroy()
        {
            _window.Cancel();
            _window.ReleaseThrottle();
            _window.DestroyGuidance();
            GameEvents.onGUIApplicationLauncherReady.Remove(AddButton);
            if (_button != null && ApplicationLauncher.Instance != null)
            {
                ApplicationLauncher.Instance.RemoveModApplication(_button);
            }
        }

        private void AddButton()
        {
            if (_button != null || !ApplicationLauncher.Ready) return;

            _button = ApplicationLauncher.Instance.AddModApplication(
                ShowWindow,
                HideWindow,
                null,
                null,
                null,
                null,
                ApplicationLauncher.AppScenes.FLIGHT,
                MakeIcon());
        }

        private void ShowWindow()
        {
            _window.Visible = true;
        }

        private void HideWindow()
        {
            _window.Visible = false;
        }

        private void Update()
        {
            PlanScenario scenario = PlanScenario.Instance;
            if (scenario != null && scenario.Window == null && FlightGlobals.ready)
            {
                _window.Load(scenario.Loaded);
                scenario.Window = _window;
            }

            _window.Update();
        }

        // Also in physics steps, where SAS reads the target.
        private void FixedUpdate()
        {
            _window.UpdateGuidance();
        }

        private void LateUpdate()
        {
            _window.UpdateGuidance();
        }

        private void OnGUI()
        {
            _window.DrawMap();
            _window.Draw();
        }

        private static Texture2D MakeIcon()
        {
            // Placeholder icon: a plain orange square until real art exists.
            var texture = new Texture2D(38, 38, TextureFormat.ARGB32, false);
            Color[] pixels = new Color[38 * 38];
            for (int i = 0; i < pixels.Length; i++) pixels[i] = new Color(1.0f, 0.55f, 0.1f, 1.0f);
            texture.SetPixels(pixels);
            texture.Apply();
            return texture;
        }
    }
}
