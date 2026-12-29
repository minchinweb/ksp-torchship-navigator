using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using BrachistochroneSolver;
using KSP.UI.Screens;
using UnityEngine;

namespace TorchshipNavigator
{
    /// <summary>
    /// Window in the vehicle and spaceplane editors that shows the Δv a trip needs, next to what the ship being
    /// built has.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.EditorAny, false)]
    public class EditorPlanner : MonoBehaviour
    {
        private const int WindowId = 731105;
        private const string LockName = "TorchshipNavigatorEditor";
        private const double StandardGravity = 9.80665;

        // Kept while KSP runs, because the editor is opened again and again.
        private static CelestialBody _from;
        private static CelestialBody _to;
        private static bool _fromGround = true;
        private static bool _land;
        private static bool _return;
        private static string _typed = "1.5";

        private readonly List<Line> _lines = new List<Line>();
        private Rect _window = new Rect(360f, 90f, 380f, 100f);
        private ApplicationLauncherButton _button;
        private bool _visible;
        private bool _locked;
        private string _status = "Pick where to go, then press Estimate.";
        private Task<List<Line>> _task;

        private sealed class Line
        {
            public string Name;
            public double Resting;
            public double Burning = double.NaN;
            public double Time;
            public double Wait;
            public double BurningTime;
            public bool TooWeak;
        }

        private void Start()
        {
            GameEvents.onGUIApplicationLauncherReady.Add(AddButton);
            if (ApplicationLauncher.Ready) AddButton();
            if (_from == null) _from = FlightGlobals.GetHomeBody();
            if (_to == null) _to = _from != null && _from.orbitingBodies.Count > 0 ? _from.orbitingBodies[0] : _from;
        }

        private void OnDestroy()
        {
            Lock(false);
            GameEvents.onGUIApplicationLauncherReady.Remove(AddButton);
            if (_button != null && ApplicationLauncher.Instance != null) ApplicationLauncher.Instance.RemoveModApplication(_button);
        }

        private void AddButton()
        {
            if (_button != null || !ApplicationLauncher.Ready) return;
            _button = ApplicationLauncher.Instance.AddModApplication(
                () => _visible = true, () => _visible = false, null, null, null, null,
                ApplicationLauncher.AppScenes.VAB | ApplicationLauncher.AppScenes.SPH, TorchshipNavigatorAddon.Icon);
        }

        private void Update()
        {
            if (_task == null || !_task.IsCompleted) return;
            if (_task.IsFaulted)
            {
                Debug.LogException(_task.Exception);
                _status = "The estimate failed. See KSP.log.";
            }
            else
            {
                _lines.Clear();
                _lines.AddRange(_task.Result);
                _status = _lines.Any(l => l.TooWeak)
                    ? "The engines are too weak for a launch or landing marked n/a. Air weakens engines."
                    : _lines.Any(l => double.IsNaN(l.Resting))
                    ? "No way found for a part marked n/a. For a moon of another planet, plan to the planet first."
                    : "Add some 10% to spare.";
            }

            _task = null;
        }

        private void OnGUI()
        {
            if (!_visible)
            {
                Lock(false);
                return;
            }

            GUI.skin = HighLogic.Skin;
            if (Event.current.type == EventType.Layout) _window.height = 0f;
            _window = GUILayout.Window(WindowId, _window, Draw, "Torchship Trip Planner");
            _window.x = Mathf.Clamp(_window.x, 0f, Mathf.Max(0f, Screen.width - _window.width));
            _window.y = Mathf.Clamp(_window.y, 0f, Mathf.Max(0f, Screen.height - _window.height));

            // Clicks in the window must not pick up parts behind it.
            Lock(_window.Contains(Event.current.mousePosition));
        }

        private void Lock(bool wanted)
        {
            if (wanted == _locked) return;
            _locked = wanted;
            if (wanted) InputLockManager.SetControlLock(ControlTypes.EDITOR_LOCK, LockName);
            else InputLockManager.RemoveControlLock(LockName);
        }

        private void Draw(int id)
        {
            _from = Choose("From", _from);
            _fromGround = GUILayout.Toggle(_fromGround, "Launch from the ground there");
            _to = Choose("To", _to);
            _land = GUILayout.Toggle(_land, "Land there");
            _return = GUILayout.Toggle(_return, "And come back to orbit where it started");

            List<Stage> stages = Stages();
            double strongest = stages.Count > 0 ? stages[0].Accel : 0.0;
            double fuel = stages.Sum(s => s.DeltaV);
            if (strongest > 0.0)
            {
                GUILayout.Label(string.Format("This ship: {0:N0} m/s, {1:F2} G at the start", fuel, strongest / StandardGravity));
            }
            else
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label("No engines yet. Suppose thrust of (G)", GUILayout.Width(250f));
                _typed = GUILayout.TextField(_typed, GUILayout.Width(60f));
                GUILayout.EndHorizontal();
            }

            GUI.enabled = _task == null;
            if (GUILayout.Button(_task == null ? "Estimate" : "Working...")) Estimate(stages);
            GUI.enabled = true;

            if (_lines.Count > 0) DrawLines(fuel);
            GUILayout.Label(_status, GUI.skin.box);
            GUI.DragWindow();
        }

        private void DrawLines(double fuel)
        {
            Row("", "Engines rest", "Always on");
            foreach (Line line in _lines)
            {
                Row(line.Name, Speed(line.Resting), Speed(line.Burning));
                if (line.Time > 0.0) Row("   takes", Duration(line.Time), double.IsNaN(line.Burning) ? "" : Duration(line.BurningTime));
                if (line.Wait > 3600.0) Row("   after waiting", Duration(line.Wait), "");
            }

            double resting = _lines.Sum(l => l.Resting);
            double burning = _lines.Sum(l => l.Burning);
            Row("Total", Speed(resting), Speed(burning));
            if (fuel > 0.0) Row("This ship has " + Speed(fuel), Verdict(fuel, resting), Verdict(fuel, burning));
        }

        private static string Verdict(double fuel, double needed) =>
            double.IsNaN(needed) ? "" : fuel >= needed ? string.Format("{0:N0} to spare", fuel - needed) : string.Format("{0:N0} short", needed - fuel);

        private static string Speed(double value) => double.IsNaN(value) ? "n/a" : string.Format("{0:N0} m/s", value);

        private static string Duration(double seconds)
        {
            int day = KSPUtil.dateTimeFormatter.Day;
            long total = (long)seconds;
            return total >= day ? total / day + "d " + total % day / 3600 + "h" : total / 3600 + "h " + total % 3600 / 60 + "m";
        }

        private static void Row(string name, string first, string second)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(name, GUILayout.Width(170f));
            GUILayout.Label(first, GUILayout.Width(95f));
            GUILayout.Label(second, GUILayout.Width(95f));
            GUILayout.EndHorizontal();
        }

        private static CelestialBody Choose(string label, CelestialBody body)
        {
            List<CelestialBody> bodies = FlightGlobals.Bodies.Where(b => b.referenceBody != null && b.referenceBody != b).ToList();
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, GUILayout.Width(50f));
            int at = Math.Max(0, bodies.IndexOf(body));
            if (GUILayout.Button("<", GUILayout.Width(30f))) at = (at + bodies.Count - 1) % bodies.Count;
            GUILayout.Label(NameOf(bodies[at]), GUILayout.Width(150f));
            if (GUILayout.Button(">", GUILayout.Width(30f))) at = (at + 1) % bodies.Count;
            GUILayout.EndHorizontal();
            return bodies[at];
        }

        private static string NameOf(CelestialBody body) => body.bodyDisplayName.LocalizeRemoveGender();

        /// <param name="ground">Gives the thrust in the air on the ground there, instead of in vacuum.</param>
        private static List<Stage> Stages(CelestialBody ground = null)
        {
            ShipConstruct ship = EditorLogic.fetch != null ? EditorLogic.fetch.ship : null;
            return ship != null ? Rocket.Stages(ship.vesselDeltaV, ground != null && ground.atmosphere ? ground.GetPressure(0.0) : 0.0) : new List<Stage>();
        }

        private void Estimate(List<Stage> stages)
        {
            double gees;
            if (stages.Count == 0 && (!double.TryParse(_typed, out gees) || !(gees > 0.0)))
            {
                _status = "Thrust must be a positive number of G.";
                return;
            }

            if (stages.Count == 0)
            {
                double.TryParse(_typed, out gees);
                stages = new List<Stage> { new Stage(gees * StandardGravity, double.PositiveInfinity) };
            }

            // Air can take most of an engine's thrust, so the ground needs its own check.
            List<Stage> fromGround = Stages(_from);
            List<Stage> toGround = Stages(_to);
            if (fromGround.Count == 0) fromGround = stages;
            if (toGround.Count == 0) toGround = stages;

            double now = Planetarium.GetUniversalTime();
            var system = new SystemSnapshot(now);
            SystemBody from = system[_from];
            SystemBody to = system[_to];
            double startRadius = SystemSnapshot.LowOrbit(_from);
            double endRadius = SystemSnapshot.LowOrbit(_to);
            bool ground = _fromGround && _from.hasSolidSurface;
            bool land = _land && _to.hasSolidSurface;
            bool back = _return;
            bool same = _from == _to;
            Surface fromSurface = SurfaceOf(_from);
            Surface toSurface = SurfaceOf(_to);
            IReadOnlyList<SystemBody> bodies = system.Bodies;
            int threads = Math.Max(1, Environment.ProcessorCount / 2);
            _status = "Working...";
            _task = Task.Run(() =>
            {
                var lines = new List<Line>();
                double used = 0.0;

                // Each part with the stage that will be burning by then.
                Func<double> accel = () => TransferPlanner.ThrustShare * Staging.AccelAfter(stages, used);
                Action<TripPart, TripPart> add = (resting, burning) =>
                {
                    lines.Add(new Line
                    {
                        Name = resting.Name,
                        Resting = resting.DeltaV,
                        Time = resting.Time,
                        Wait = resting.Wait,
                        Burning = burning.DeltaV,
                        BurningTime = burning.Time,
                    });
                    if (!double.IsNaN(resting.DeltaV)) used += resting.DeltaV;
                };
                Action<SystemBody, double, SystemBody, double> travel = (a, ra, b, rb) =>
                {
                    double time = now + lines.Sum(l => l.Time + l.Wait);
                    TripPart resting = TripEstimate.Coasting(a, ra, b, rb, time, bodies, accel());
                    TripPart burning = TripEstimate.Burning(a, ra, b, rb, now, bodies, accel(), threads);
                    add(new TripPart(a.Name + " to " + b.Name, resting.DeltaV, resting.Time, resting.Wait), burning);
                };

                if (ground)
                {
                    TripPart launch = CanLift(fromGround, used, from, fromSurface)
                        ? TripEstimate.Launch(from, fromSurface, startRadius, now, accel())
                        : new TripPart("Launch from " + from.Name, double.NaN, 0.0, 0.0);
                    add(launch, launch);
                    lines[lines.Count - 1].TooWeak = double.IsNaN(launch.DeltaV);
                }

                if (!same) travel(from, startRadius, to, endRadius);
                if (land)
                {
                    TripPart landing = TripEstimate.Landing(to, toSurface, endRadius, TransferPlanner.ThrustShare * Staging.AccelAfter(toGround, used));
                    add(landing, landing);
                    lines[lines.Count - 1].TooWeak = double.IsNaN(landing.DeltaV);
                }

                if (back && land)
                {
                    TripPart launch = CanLift(toGround, used, to, toSurface)
                        ? TripEstimate.Launch(to, toSurface, endRadius, now, accel())
                        : new TripPart("Launch from " + to.Name, double.NaN, 0.0, 0.0);
                    add(launch, launch);
                    lines[lines.Count - 1].TooWeak = double.IsNaN(launch.DeltaV);
                }

                if (back && !same) travel(to, endRadius, from, startRadius);
                return lines;
            });
        }

        private static bool CanLift(List<Stage> onGround, double used, SystemBody body, Surface surface) =>
            Staging.AccelAfter(onGround, used) > body.Mu / (surface.Ground * surface.Ground);

        private static Surface SurfaceOf(CelestialBody body) =>
            new Surface(body.Radius, body.rotates ? body.rotationPeriod : 0.0, SystemSnapshot.DensityOf(body));
    }
}
