using KSP.UI.Screens;
using UnityEngine;

[assembly: KSPAssembly("TorchshipNavigator", 1, 0, 1)]

namespace TorchshipNavigator
{
    /// <summary>
    /// Flight-scene addon. Adds a button to the stock application launcher (toolbar) that opens
    /// the planner window.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class TorchshipNavigatorAddon : MonoBehaviour
    {
        private readonly PlannerWindow _window = new PlannerWindow();
        private ApplicationLauncherButton _button;

        // The player hid KSP's screen elements (F2).
        private bool _hidden;

        private void Start()
        {
            GameEvents.onGUIApplicationLauncherReady.Add(AddButton);
            GameEvents.onHideUI.Add(HideAll);
            GameEvents.onShowUI.Add(ShowAll);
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
            GameEvents.onHideUI.Remove(HideAll);
            GameEvents.onShowUI.Remove(ShowAll);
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
                Icon);
        }

        private void HideAll()
        {
            _hidden = true;
        }

        private void ShowAll()
        {
            _hidden = false;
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
            TorchshipScenario scenario = TorchshipScenario.Instance;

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
            if (!_hidden) _window.DrawPanel();
            _window.DrawMap();
            _window.Draw();
        }

        internal static Texture Icon => GameDatabase.Instance.GetTexture("TorchshipNavigator/Icons/toolbar", false);
    }
}
