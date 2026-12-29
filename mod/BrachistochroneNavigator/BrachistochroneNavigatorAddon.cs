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
            _window.LockKeys(false);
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
                ApplicationLauncher.AppScenes.FLIGHT | ApplicationLauncher.AppScenes.MAPVIEW,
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

            // Not before the ship is unpacked: until then KSP throws when it is given a target.
            Vessel vessel = FlightGlobals.ready ? FlightGlobals.ActiveVessel : null;
            if (scenario != null && scenario.Window == null && vessel != null && !vessel.packed)
            {
                _window.Load(scenario.Loaded);
                if (_window.Visible && _button != null) _button.SetTrue(false);
                scenario.Window = _window;
            }

            _window.Update();
        }

        // Also in physics steps, where SAS reads the target.
        private void FixedUpdate()
        {
            _window.UpdateGuidance();
            _window.HoldInWarp();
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

        internal static Texture2D MakeIcon()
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
