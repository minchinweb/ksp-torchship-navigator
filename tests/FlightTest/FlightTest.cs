using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using TorchshipNavigator;
using BrachistochroneSolver;
using HarmonyLib;
using UnityEngine;

namespace TorchshipFlightTest
{
    /// <summary>
    /// Loads a save, puts a ship in low Kerbin orbit with full tanks, presses Plan, warps, and logs every frame.
    /// Settings are in PluginData/test.cfg, without which it does nothing. The log is PluginData/&lt;name&gt;.csv.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.MainMenu, true)]
    public class FlightTest : MonoBehaviour
    {
        private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic;

        private static readonly string Folder = KSPUtil.ApplicationRootPath + "GameData/TorchshipFlightTest/PluginData/";

        private ConfigNode _settings;
        private StreamWriter _log;
        private PlannerWindow _window;
        private float _began;
        private bool _logging;
        private readonly HashSet<string> _shots = new HashSet<string>();
        private float _pressAt;
        private float _powerAt;
        private float _overlapAt;
        private int _overlaps;
        private int _shownCount;
        private string _lastShown;
        private Vector3[] _shape;
        private Part[] _parts;
        private double _bent;
        private double _bentMost;
        private double _planBegan;
        private bool _wasPlanning;
        private bool _wasCorrecting;
        private int _corrections;
        private int _failed;
        private double _slowest;
        private string _lastStatus;
        private long _lastFrame;
        private int? _mostWarp;
        private ITargetable _goal;
        private Vector3d _lastSpeed;
        private double _closest = double.PositiveInfinity;

        private void Start()
        {
            DontDestroyOnLoad(this);
            if (!File.Exists(Folder + "test.cfg")) return;
            _settings = ConfigNode.Load(Folder + "test.cfg");
            _log = new StreamWriter(Folder + Text("name", "flight") + ".csv") { AutoFlush = true };
            _log.WriteLine("real,ut,frame_ms,warp,body,distance,speed,ecc,mass,throttle,accel,off_deg,parts,bent_m,corrections,failed,slowest_ms,arrival_ut,flip_ut,dv_left,to_target,packed,pellets,water");
            if (Text("fixAngles", "True") == "True") ClampFix.Install();
            StartCoroutine(Fly());
        }

        private string Text(string key, string fallback) => _settings.GetValue(key) ?? fallback;

        private double Number(string key, double fallback)
        {
            double value;
            return double.TryParse(_settings.GetValue(key), NumberStyles.Float, CultureInfo.InvariantCulture, out value) ? value : fallback;
        }

        private T Get<T>(string field) => (T)typeof(PlannerWindow).GetField(field, Hidden).GetValue(_window);

        private void Set(string field, object value) => typeof(PlannerWindow).GetField(field, Hidden).SetValue(_window, value);

        private object Call(string method, params object[] arguments) => typeof(PlannerWindow).GetMethod(method, Hidden).Invoke(_window, arguments);

        private void Note(string text)
        {
            Debug.Log("[FlightTest] " + text);
            File.AppendAllText(Folder + Text("name", "flight") + ".txt", string.Format(CultureInfo.InvariantCulture, "{0:F1} UT {1:F0}: {2}\n",
                Time.realtimeSinceStartup - _began, HighLogic.LoadedSceneIsFlight ? Planetarium.GetUniversalTime() : 0.0, text));
        }

        private IEnumerator Fly()
        {
            File.Delete(Folder + Text("name", "flight") + ".txt");
            File.Delete(Folder + Text("name", "flight") + "-corrections.txt");
            yield return new WaitForSecondsRealtime(3f);
            _began = Time.realtimeSinceStartup;
            string folder = Text("save", "navtest");
            HighLogic.SaveFolder = folder;
            Game game;
            if (Text("newSandbox", "False") == "True")
            {
                if (Directory.Exists(KSPUtil.ApplicationRootPath + "saves/" + folder))
                {
                    Finish("there is a save called " + folder + " already");
                    yield break;
                }

                game = GamePersistence.CreateNewGame(folder, Game.Modes.SANDBOX, GameParameters.GetDefaultParameters(Game.Modes.SANDBOX, GameParameters.Preset.Normal),
                    "Squad/Flags/default", GameScenes.SPACECENTER, EditorFacility.VAB);
                GamePersistence.SaveGame(game, "persistent", folder, SaveMode.OVERWRITE);
            }
            else game = GamePersistence.LoadGame(Text("file", "quicksave"), folder, true, false);
            GamePersistence.UpdateScenarioModules(game);
            HighLogic.CurrentGame = game;
            if (Text("kspedia", "False") == "True")
            {
                game.startScene = GameScenes.SPACECENTER;
                game.Start();
                while (HighLogic.LoadedScene != GameScenes.SPACECENTER) yield return null;
                yield return new WaitForSecondsRealtime(6f);
                yield return ReadPedia();
                Finish("kspedia done");
                yield break;
            }

            if (_settings.HasValue("editor"))
            {
                game.startScene = GameScenes.SPACECENTER;
                game.Start();
                while (HighLogic.LoadedScene != GameScenes.SPACECENTER) yield return null;
                yield return new WaitForSecondsRealtime(5f);
                foreach (string craft in Text("editor", null).Split(';')) yield return Edit(craft.Trim());
                Finish("editor done");
                yield break;
            }

            if (_settings.HasValue("craft"))
            {
                string craft = Folder + Text("craft", null);
                game.startScene = GameScenes.SPACECENTER; // Without it there is no launch pad.
                game.Start();
                while (HighLogic.LoadedScene != GameScenes.SPACECENTER) yield return null;
                yield return new WaitForSecondsRealtime(5f);
                FlightDriver.StartWithNewLaunch(craft, "Squad/Flags/default", "LaunchPad", Text("crew", "False") == "True"
                    ? HighLogic.CurrentGame.CrewRoster.DefaultCrewForVessel(ConfigNode.Load(craft), null, true)
                    : VesselCrewManifest.FromConfigNode(ConfigNode.Load(craft)));
            }
            else
            {
                int index = game.flightState.protoVessels.FindIndex(v => v.vesselName == Text("ship", "Kettle Test"));
                FlightDriver.StartAndFocusVessel(game, index);
            }

            while (!HighLogic.LoadedSceneIsFlight || !FlightGlobals.ready || FlightGlobals.ActiveVessel == null || FlightGlobals.ActiveVessel.packed) yield return null;
            yield return new WaitForSecondsRealtime(3f);

            Watch();
            CheatOptions.IgnoreMaxTemperature = Text("ignoreHeat", "False") == "True";
            Vessel ship = FlightGlobals.ActiveVessel;
            if (_settings.HasValue("state") && !_settings.HasValue("plan"))
            {
                Place(ship);
                yield return Coast(ship);
                yield break;
            }

            CelestialBody home = FlightGlobals.GetBodyByName(Text("startBody", "Kerbin"));
            FlightGlobals.fetch.SetShipOrbit(home.flightGlobalsIndex, 0.0, home.Radius + 1000.0 * Number("startAltitude", 100.0), 0.0, 0.0, 0.0, 0.0, 0.0);
            foreach (PartResource resource in ship.parts.SelectMany(p => p.Resources)) resource.amount = Number("fuel", 1.0) * resource.maxAmount;
            bool overburn = Text("mode", "Overburn") == "Overburn";
            if (Text("bothModes", "False") == "True")
            {
                yield return new WaitForSecondsRealtime(5f);
                yield return Burn(ship, !overburn);
                yield return Burn(ship, overburn);
            }

            CheatOptions.InfiniteElectricity = Text("infinitePower", "False") == "True";
            foreach (ModuleDeployableRadiator radiator in ship.FindPartModulesImplementing<ModuleDeployableRadiator>()) radiator.Extend();
            Switch(ship, overburn);
            foreach (ModuleEngines engine in ship.FindPartModulesImplementing<ModuleEngines>()) engine.thrustPercentage = (float)Number("thrust", 100.0);
            foreach (ModuleEngines engine in ship.FindPartModulesImplementing<ModuleEngines>()) Note(engine.engineID + " Isp " + engine.atmosphereCurve.Evaluate(0f));
            yield return new WaitForSecondsRealtime(6f);
            while (ship.packed) yield return null;

            for (float until = Time.realtimeSinceStartup + 20f; Rocket.Stages(ship.VesselDeltaV).Count == 0 && Time.realtimeSinceStartup < until;) yield return null;
            VesselDeltaV known = ship.VesselDeltaV;
            Note(known == null ? "KSP has no delta-v figures" : string.Format("KSP's delta-v: ready {0}, {1}", known.IsReady, string.Join("; ", known.OperatingStageInfo.Select(
                i => string.Format("stage {0}: {1:E3} m/s, {2:F1} kN, {3:F1} t", i.stage, i.deltaVinVac, i.thrustVac, i.startMass)).ToArray())));

            var addon = FindObjectOfType<TorchshipNavigatorAddon>();
            _window = (PlannerWindow)typeof(TorchshipNavigatorAddon).GetField("_window", Hidden).GetValue(addon);
            CelestialBody target = FlightGlobals.GetBodyByName(Text("target", "Belisama"));
            _goal = _settings.HasValue("targetShipAt")
                ? FlightGlobals.Vessels.First(v => v != ship && v.vesselType == VesselType.Ship && v.situation == Vessel.Situations.ORBITING && v.mainBody.name == Text("targetShipAt", null))
                : (ITargetable)target;
            Measure(ship);
            Note(string.Format("{0} t, {1:F4} G, target {2} at {3:E3} m", ship.GetTotalMass(), Rocket.FullAcceleration(ship, false) / 9.80665, _goal.GetName(),
                (Place(_goal) - ship.GetWorldPos3D()).magnitude));

            if (_settings.HasValue("uiScale"))
            {
                GameSettings.UI_SCALE = (float)Number("uiScale", 1.0);
                GameSettings.UI_POS_NAVBALL = (float)Number("navBall", 0.0);
                KSP.UI.UIMasterController.Instance.SetScale(GameSettings.UI_SCALE);
                FlightUIModeController.Instance.SetNavBallHPos(GameSettings.UI_POS_NAVBALL);
            }

            // What a player does: pick, press Plan, set SAS to Target, open the throttle.
            _window.Visible = true;
            bool film = _settings.HasValue("film");
            if (film) StartCoroutine(Film(ship, home, target));
            Set("_rest", (int)Number("rest", 1.0));
            Set("_autoThrust", true);
            Set("_turnText", Text("turnTime", "10"));
            Set("_picked", target);
            Set("_pickedSite", _settings.HasValue("latitude") ? new LandingSite(target, Number("latitude", 0.0), Number("longitude", 0.0), "test site") : null);
            FlightGlobals.fetch.SetVesselTarget(_goal as Vessel, true);
            if (film) yield return new WaitForSecondsRealtime(3f);
            _logging = true;
            Set("_engage", true);
            Set("_newPlan", true);
            Type mode = typeof(PlannerWindow).GetNestedType("Mode", BindingFlags.NonPublic);
            float pressed = Time.realtimeSinceStartup;
            object problem = null;
            if (_settings.HasValue("plan")) Restore(ship, target);
            else problem = Call("Start", _goal, Call("TargetSite"), Enum.ToObject(mode, 0));
            if (problem != null) Note("Plan: " + problem);
            while (Get<object>("_task") != null) yield return null;
            var plan = Get<TransferPlan>("_plan");
            Note(string.Format("Plan took {0:F2} s: {1}", Time.realtimeSinceStartup - pressed, Get<string>("_status")));
            if (plan == null)
            {
                Finish("no plan");
                yield break;
            }

            Note(string.Format("steps {0}, burn {1:F0} s, dv {2:E3}, rough {3}, needs {4:E3} of {5:E3}", Get<string>("_steps"), plan.Burn.TotalTime, plan.DeltaV, plan.IsRough,
                Get<double>("_needed"), Get<double>("_available")));
            Picture("plan");
            if (!_settings.HasValue("plan")) yield return new WaitForSecondsRealtime(film ? 5f : 2f);
            ship.ActionGroups.SetGroup(KSPActionGroup.SAS, true);
            yield return null;
            if (Text("sas", "Target") == "Target") Note("SAS target: " + ship.Autopilot.SetMode(VesselAutopilot.AutopilotMode.Target));
            FlightInputHandler.state.mainThrottle = 1f;

            // Physics at these shares of the trip, without warp, to see whether the ship holds together at speed.
            double start = plan.StartTime;
            double length = plan.ArrivalTime - start;
            double[] stops = Text("physicsAt", "0.1 0.3 0.47 0.6 0.8").Split(' ').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            double physics = Number("physicsTime", 15.0);
            int stop = 0;
            double resume = 0.0;
            float limit = Time.realtimeSinceStartup + (float)Number("limit", 900.0);
            float nextStage = 0f;
            string lastBody = ship.mainBody.name;
            while (Time.realtimeSinceStartup < limit)
            {
                yield return null;
                if (ship == null || ship.state == Vessel.State.DEAD || FlightGlobals.ActiveVessel != ship)
                {
                    Finish("ship lost");
                    yield break;
                }

                double now = Planetarium.GetUniversalTime();
                if (ship.mainBody.name != lastBody)
                {
                    lastBody = ship.mainBody.name;
                    Note(string.Format("now at {0}, {1:E4} m, {2:E4} m/s", lastBody, ship.orbit.radius, ship.obt_speed));
                }

                plan = Get<TransferPlan>("_plan");
                if (plan == null)
                {
                    Note(string.Format("last speed over the ground {0:F2} m/s, {1} parts of {2}, closest to target {3:F0} m, now {4:F0} m at {5:F2} m/s", _lastSpeed.magnitude, ship.parts.Count,
                        _parts.Length, _closest, (Place(_goal) - ship.GetWorldPos3D()).magnitude, (_goal.GetObtVelocity() - ship.obt_velocity).magnitude));
                    Note(string.Format("orbit {0}: {1:F2} x {2:F2} km, {3}", ship.mainBody.name, ship.orbit.PeA / 1000.0, ship.orbit.ApA / 1000.0, ship.situation));
                    Picture("end");
                    yield return new WaitForSecondsRealtime(3f);
                    if (Text("saveAtEnd", "False") == "True") GamePersistence.SaveGame("persistent", HighLogic.SaveFolder, SaveMode.OVERWRITE);
                    Finish("trip over");
                    yield break;
                }

                if (stop < stops.Length && now > start + stops[stop] * length)
                {
                    TimeWarp.SetRate(0, true);
                    while (ship.packed) yield return null;
                    _bentMost = 0.0;
                    resume = Time.realtimeSinceStartup + physics;
                    Note(string.Format("physics at {0:P0}: {1:E4} m/s, {2:F1} t, throttle {3:P0}", stops[stop], ship.obt_speed, ship.GetTotalMass(), ship.ctrlState.mainThrottle));
                    stop++;
                    Picture("at" + stop);
                    while (Time.realtimeSinceStartup < resume) yield return null;
                    Note(string.Format("after physics: bent {0:E2} m, {1} parts, off {2:F2} deg, hottest {3}", _bentMost, ship.parts.Count, Off(ship),
                        ship.parts.OrderByDescending(p => p.temperature / p.maxTemp).Select(p => string.Format("{0} {1:F0} of {2:F0} K", p.partInfo.name, p.temperature, p.maxTemp)).First()));
                    NoteHeat();
                    if (stop == (int)Number("endAt", 0.0))
                    {
                        Finish("last stop");
                        yield break;
                    }

                    if (stop == (int)Number("reloadAt", 0.0))
                    {
                        yield return Reload(ship);
                        yield break;
                    }

                    // The most warp until the next stop.
                    string[] warps = Text("warps", string.Empty).Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                    if (stop <= warps.Length) _mostWarp = int.Parse(warps[stop - 1], CultureInfo.InvariantCulture);
                }

                if (Text("stage", "False") == "True" && Time.realtimeSinceStartup > nextStage && !ship.packed && now < plan.ArrivalTime && ship.ctrlState.mainThrottle > 0f
                    && (!ship.FindPartModulesImplementing<ModuleEngines>().Any(e => e.EngineIgnited && !e.flameout) ||
                        ship.FindPartModulesImplementing<ModuleEngines>().Any(e => e.EngineIgnited && e.flameout)))
                {
                    KSP.UI.Screens.StageManager.ActivateNextStage();
                    nextStage = Time.realtimeSinceStartup + 2f;
                    Note("dropped a stage, " + ship.parts.Count + " parts left");
                    Measure(ship);
                }

                if (Text("panel", "False") == "True") yield return WatchPanel(now);
                else Warp(ship, plan, now);
            }

            Finish("out of time");
        }

        /// <summary>
        /// Saves about ten pictures per second in the folder "film" names, for a video, and a list of when each was taken.
        /// The camera looks past the ship to where it came from, then to where it goes, with the map in between.
        /// </summary>
        private IEnumerator Film(Vessel ship, CelestialBody from, CelestialBody to)
        {
            string folder = Text("film", null) + "/";
            Directory.CreateDirectory(folder);
            KSP.UI.UIMasterController.Instance.tooltipCanvas.enabled = false; Set("_shown", to);
            FlightCamera camera = FlightCamera.fetch;
            FlightCamera.SetModeImmediate(FlightCamera.Modes.ORBITAL);
            float toward = 0f;
            float next = 0f;
            int count = 0;
            using (var list = new StreamWriter(folder + "frames.csv") { AutoFlush = true })
            {
                while (ship != null && ship.state != Vessel.State.DEAD)
                {
                    foreach (PopupDialog popup in FindObjectsOfType<PopupDialog>()) popup.Dismiss(); // As the one Kopernicus opens.
                    double now = Planetarium.GetUniversalTime();
                    var burn = Get<BurnProgress>("_burn");
                    var plan = Get<TransferPlan>("_plan");
                    bool burning = plan != null && now >= burn.Start && burn.End > burn.Start;
                    double share = burning ? burn.ShareAt(now) : 0.0;
                    toward = Mathf.MoveTowards(toward, share > 0.0 ? 1f : 0f, Time.unscaledDeltaTime / 6f);

                    bool map = share > 0.15 && share < 0.4;
                    if (map && !MapView.MapIsEnabled)
                    {
                        MapView.EnterMapView();
                        PlanetariumCamera.fetch.SetTarget(to);
                    }
                    else if (!map && MapView.MapIsEnabled) MapView.ExitMapView();

                    if (MapView.MapIsEnabled)
                    {
                        PlanetariumCamera.fetch.SetDistance((float)Number("mapDistance", 4000.0));
                        PlanetariumCamera.fetch.camPitch = 1f;
                    }
                    else
                    {
                        Vector3 place = ship.GetWorldPos3D();
                        Vector3 look = Vector3.Slerp((from.position - ship.GetWorldPos3D()).normalized, (to.position - ship.GetWorldPos3D()).normalized, toward);
                        Vector3 side = Vector3.Cross(camera.transform.up, look).normalized;
                        float angle = Mathf.Lerp(45f, (float)Number("filmAngle", 25.0), toward) * Mathf.Deg2Rad;
                        camera.SetCamCoordsFromPosition(place + (float)Number("filmDistance", 45.0) * (side * Mathf.Sin(angle) - look * Mathf.Cos(angle)));
                    }

                    yield return new WaitForEndOfFrame();
                    if (Time.realtimeSinceStartup < next) continue;
                    next = Time.realtimeSinceStartup + 0.095f;
                    Texture2D picture = ScreenCapture.CaptureScreenshotAsTexture();
                    File.WriteAllBytes(string.Format("{0}{1:D5}.jpg", folder, count), picture.EncodeToJPG(93));
                    Destroy(picture);
                    list.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0},{1:F2},{2:F1},{3:F4},{4},{5:F1},{6}", count++, Time.realtimeSinceStartup - _began, now, share,
                        burning ? burn.Next(now).ToString() : plan != null ? "Planned" : "None", TimeWarp.CurrentRate, map ? "map" : "flight"));
                }
            }
        }

        /// <summary>
        /// Warps by the button of the panel beside the navball, with the planner's window closed, and takes a picture
        /// some seconds before and after each of its steps.
        /// </summary>
        private IEnumerator WatchPanel(double now)
        {
            _window.Visible = _settings.HasValue("film");
            var burn = Get<BurnProgress>("_burn");
            BurnProgress.Step next = burn.Next(now);
            double left = burn.NextTime(now) - now;
            string shot = next + (left < 8.0 ? "-near" : left < 45.0 ? "-soon" : "-far");
            if (next != BurnProgress.Step.Over && _shots.Add(shot + Math.Round(burn.Start / 1000.0)))
            {
                yield return null;
                Note(string.Format("panel: {0} in {1:F1} s, dots {2}, share {3:F4}, from {4:F0} to {5:F0}, flip {6:F0}, warping {7} at {8}", next, left, BurnProgress.Dots(left),
                    burn.ShareAt(now), burn.Start, burn.End, burn.Flip ?? 0.0, Get<bool>("_warping"), TimeWarp.CurrentRate));
                Picture("panel" + _shots.Count + "-" + shot);
            }

            if (Time.realtimeSinceStartup > _powerAt)
            {
                _powerAt = Time.realtimeSinceStartup + 10f;
                Vessel ship = FlightGlobals.ActiveVessel;
                Note(string.Format("power: {0:F1} units, controllable {1}", Amount(ship, "ElectricCharge"), ship.IsControllable));
            }

            yield return CheckOverlap(next.ToString());

            // As a player: some seconds after it can be pressed.
            if (Get<bool>("_warping") || Get<object>("_task") != null || TimeWarp.CurrentRate > 1f) _pressAt = Time.realtimeSinceStartup + 4f;
            if (Time.realtimeSinceStartup < _pressAt) yield break;
            _pressAt = Time.realtimeSinceStartup + 4f;
            Call("WarpOn");
            if (Get<bool>("_warping")) Note(string.Format("pressed the warp button, {0:F0} s before: {1}", left, next));
        }

        /// <summary>Notes where KSP's own burn texts are, which BetterBurnTime also uses, and whether they touch the panel.</summary>
        private IEnumerator CheckOverlap(string step)
        {
            var burn = FindObjectOfType<KSP.UI.Screens.Flight.NavBallBurnVector>();
            if (burn == null || Time.realtimeSinceStartup < _overlapAt) yield break;
            _overlapAt = Time.realtimeSinceStartup + 3f;
            Rect area = Get<BurnPanel>("_panel").Area;
            var mine = new Rect(area.x, Screen.height - area.yMax, area.width, area.height); // From the bottom of the screen.
            Camera camera = KSP.UI.UIMasterController.Instance.uiCamera;
            var found = new List<string>();
            bool touches = false;
            foreach (TMPro.TMP_Text text in burn.GetComponentsInChildren<TMPro.TMP_Text>())
            {
                if (!text.enabled || string.IsNullOrEmpty(text.text)) continue;
                Vector3 low = camera.WorldToScreenPoint(text.transform.TransformPoint(text.textBounds.min));
                Vector3 high = camera.WorldToScreenPoint(text.transform.TransformPoint(text.textBounds.max));
                bool touch = mine.Overlaps(Rect.MinMaxRect(low.x, low.y, high.x, high.y));
                touches |= touch;
                found.Add(string.Format("{0} '{1}' x {2:F0} to {3:F0}, y {4:F0} to {5:F0}{6}", text.name, text.text, low.x, high.x, low.y, high.y, touch ? " TOUCHES" : string.Empty));
            }

            if (found.Count == 0) yield break;
            Note(string.Format("burn texts at {0}, panel x {1:F0} to {2:F0}, y {3:F0} to {4:F0}: {5}", step, mine.xMin, mine.xMax, mine.yMin, mine.yMax, string.Join("; ", found.ToArray())));
            if (_shots.Add("texts" + step + found.Count + (int)(mine.yMin / 20f))) Picture("texts" + ++_overlaps + "-" + step + (touches ? "-touch" : string.Empty));
        }

        /// <summary>Goes on from "state" with "plan", both from a corrections file, as if the game had been saved there.</summary>
        private void Restore(Vessel ship, CelestialBody target)
        {
            Place(ship);
            var scenario = new ConfigNode();
            ConfigNode node = scenario.AddNode(PlannerWindow.NodeName);
            node.AddValue("plan", Text("plan", null));
            node.AddValue("vessel", ship.id);
            node.AddValue("guiding", true);
            new ProtoTargetInfo(target).Save(node.AddNode("DESTINATION"));
            Get<LandingSite>("_pickedSite").Save(node.AddNode("SITE"));
            _window.Load(scenario);
            ship.ActionGroups.SetGroup(KSPActionGroup.SAS, true);
            ship.Autopilot.SetMode(VesselAutopilot.AutopilotMode.Target);
            FlightInputHandler.state.mainThrottle = 1f;
            TimeWarp.SetRate((int)Number("mostWarp", 6.0), true); // Placed ships drift away without warp.
        }

        /// <summary>Puts the ship where "state" says: time, body, position and velocity, as after a C in a corrections file.</summary>
        private void Place(Vessel ship)
        {
            string[] parts = Text("state", null).Split(' ');
            Func<int, double> number = i => double.Parse(parts[i], CultureInfo.InvariantCulture);
            double time = number(0);
            CelestialBody body = FlightGlobals.GetBodyByName(parts[1]);
            OrbitPhysicsManager.HoldVesselUnpack(60);
            ship.GoOnRails();
            Planetarium.SetUniversalTime(time);
            CelestialBody left = ship.mainBody;
            Func<int, Vector3d> vector = i => Planetarium.Zup.WorldToLocal(new Vector3d(number(i), number(i + 1), number(i + 2)));
            ship.orbit.UpdateFromStateVectors(vector(2), vector(5), body, time);
            ship.orbitDriver.UpdateOrbit();
            GameEvents.onVesselSOIChanged.Fire(new GameEvents.HostedFromToAction<Vessel, CelestialBody>(ship, left, body));
            Note("placed at " + ship.mainBody.name);
        }

        /// <summary>Warps on without thrust or the planner, to see whether KSP alone gets past a place where a flight hung.</summary>
        private IEnumerator Coast(Vessel ship)
        {
            TimeWarp.SetRate((int)Number("mostWarp", 4.0), true);
            float end = Time.realtimeSinceStartup + (float)Number("coastTime", 40.0);
            string last = null;
            while (Time.realtimeSinceStartup < end)
            {
                if (ship.mainBody.name != last) Note(string.Format("now at {0}, {1:E4} m, {2:E4} m/s", last = ship.mainBody.name, ship.orbit.radius, ship.obt_speed));
                yield return null;
            }

            Finish("coast over");
        }

        /// <summary>When KSP hangs, breaks into its main thread, so that the log shows where that was.</summary>
        private void Watch()
        {
            Thread main = Thread.CurrentThread;
            Interlocked.Exchange(ref _lastFrame, DateTime.UtcNow.Ticks);
            var watch = new Thread(() =>
            {
                for (int breaks = 0; breaks < 3;)
                {
                    Thread.Sleep(1000);
                    if (DateTime.UtcNow.Ticks - Interlocked.Read(ref _lastFrame) < 20 * TimeSpan.TicksPerSecond) continue;
                    breaks++;
                    File.AppendAllText(Folder + Text("name", "flight") + ".txt", "HUNG for 20 s. Breaking in, see KSP.log for the stack.\n");
                    Interlocked.Exchange(ref _lastFrame, DateTime.UtcNow.Ticks);
                    main.Abort();
                }
            });
            watch.IsBackground = true;
            watch.Start();
        }

        /// <summary>Warps as fast as the mod's own limits allow, as a player would press the key again after each stop.</summary>
        private void Warp(Vessel ship, TransferPlan plan, double now)
        {
            if (TimeWarp.CurrentRateIndex > 0 && TimeWarp.WarpMode != TimeWarp.Modes.HIGH) return;
            double left;
            if (now < plan.StartTime) left = plan.StartTime - 75.0 - now;
            else if (now < plan.ArrivalTime && Off(ship) < 2.0 && ship.ctrlState.mainThrottle > 0f)
            {
                bool flips = plan.FlipTime.HasValue && now < plan.FlipTime.Value + 30.0;
                left = (flips ? plan.FlipTime.Value - 30.0 : plan.ArrivalTime - 60.0) - now;
            }
            else return;

            float[] rates = TimeWarp.fetch.warpRates;
            int most = Math.Min(rates.Length - 1, TimeWarp.fetch.GetMaxRateForAltitude(ship.altitude, ship.mainBody));
            most = Math.Min(most, _mostWarp ?? (int)Number("mostWarp", 7.0));
            int index = 0;
            while (index < most && left > 6.0 * rates[index + 1]) index++;
            if (index > TimeWarp.CurrentRateIndex) TimeWarp.SetRate(index, false);
        }

        private static void Switch(Vessel ship, bool overburn)
        {
            foreach (MultiModeEngine engine in ship.FindPartModulesImplementing<MultiModeEngine>())
            {
                if (engine.runningPrimary == overburn) engine.ModeEvent();
                (engine.runningPrimary ? engine.PrimaryEngine : engine.SecondaryEngine).Activate();
            }
        }

        /// <summary>Ten seconds at full thrust in one mode, for its thrust and fuel use.</summary>
        private IEnumerator Burn(Vessel ship, bool overburn)
        {
            Switch(ship, overburn);
            FlightInputHandler.state.mainThrottle = 1f;
            yield return new WaitForSecondsRealtime(8f);
            double began = Planetarium.GetUniversalTime();
            double mass = ship.GetTotalMass();
            double pellets = Amount(ship, "FusionPellets");
            double water = Amount(ship, "Water");
            yield return new WaitForSecondsRealtime(10f);
            double took = Planetarium.GetUniversalTime() - began;
            string running = string.Join(", ", ship.FindPartModulesImplementing<ModuleEngines>().Where(e => e.finalThrust > 0f)
                .Select(e => string.Format("{0} {1:F1} kN, Isp {2:F0} s", e.engineID, e.finalThrust, e.realIsp)).ToArray());
            Note(string.Format("burn: {0}; per second {1:R} pellets, {2:R} water, {3:E4} t", running, (pellets - Amount(ship, "FusionPellets")) / took,
                (water - Amount(ship, "Water")) / took, (mass - ship.GetTotalMass()) / took));
            FlightInputHandler.state.mainThrottle = 0f;
            yield return new WaitForSecondsRealtime(3f);
        }

        private static double Amount(Vessel ship, string resource) =>
            ship.parts.SelectMany(p => p.Resources).Where(r => r.resourceName == resource).Sum(r => r.amount);

        /// <summary>At speed: coasts in the highest warp, saves, loads, and compares place, speed and ship.</summary>
        private IEnumerator Reload(Vessel ship)
        {
            Set("_holdThrust", false);
            FlightInputHandler.state.mainThrottle = 0f;
            yield return new WaitForSecondsRealtime(2f);
            TimeWarp.SetRate(TimeWarp.fetch.warpRates.Length - 1, true);
            while (!ship.packed) yield return null;
            yield return null;
            Func<Vector3d> place = () => FlightGlobals.ActiveVessel.GetWorldPos3D() - FlightGlobals.ActiveVessel.mainBody.position;
            double began = Planetarium.GetUniversalTime();
            Vector3d from = place();
            Vector3d speed = ship.obt_velocity;
            yield return new WaitForSecondsRealtime(20f);
            double took = Planetarium.GetUniversalTime() - began;
            Note(string.Format("coast: {0:F0} s at {1:R} m/s, went {2:R} m, off a straight line by {3:E3} m", took, speed.magnitude, (place() - from).magnitude, (place() - from - took * speed).magnitude));
            TimeWarp.SetRate(0, true);
            while (ship.packed) yield return null;
            yield return new WaitForSecondsRealtime(2f);

            string folder = HighLogic.SaveFolder;
            double saved = Planetarium.GetUniversalTime();
            from = place();
            speed = ship.obt_velocity;
            double mass = ship.GetTotalMass();
            Guid id = ship.id;
            Note(string.Format("saving: {0:R} m/s, {1} parts, {2:F3} t, {3:R} pellets, clear to save: {4}", speed.magnitude, ship.parts.Count, mass, Amount(ship, "FusionPellets"), FlightGlobals.ClearToSave()));
            Note("saved: " + GamePersistence.SaveGame("flighttest", folder, SaveMode.OVERWRITE));
            _logging = false;
            Game game = GamePersistence.LoadGame("flighttest", folder, true, false);
            FlightDriver.StartAndFocusVessel(game, game.flightState.protoVessels.FindIndex(v => v.vesselID == id));
            while (ship != null) yield return null;
            while (!HighLogic.LoadedSceneIsFlight || !FlightGlobals.ready || FlightGlobals.ActiveVessel == null || FlightGlobals.ActiveVessel.packed) yield return null;
            yield return new WaitForSecondsRealtime(5f);
            ship = FlightGlobals.ActiveVessel;
            double gone = Planetarium.GetUniversalTime() - saved;
            Note(string.Format("loaded: {0:R} m/s, {1} parts, {2:F3} t, {3:R} pellets, {4:F1} s later, speed off by {5:E3} m/s, place off by {6:E3} m", ship.obt_velocity.magnitude,
                ship.parts.Count, ship.GetTotalMass(), Amount(ship, "FusionPellets"), gone, (ship.obt_velocity - speed).magnitude, (place() - from - gone * speed).magnitude));
            _window = (PlannerWindow)typeof(TorchshipNavigatorAddon).GetField("_window", Hidden).GetValue(FindObjectOfType<TorchshipNavigatorAddon>());
            Note("mod after loading: " + Get<string>("_status"));
            Picture("loaded");
            yield return new WaitForSecondsRealtime(3f);
            Finish("reloaded");
        }

        /// <summary>Opens KSPedia as its button does, then turns to pages by the same call as a click in its contents list.</summary>
        private IEnumerator ReadPedia()
        {
            var spawner = FindObjectOfType<KSPAssets.KSPedia.KSPediaSpawner>();
            typeof(KSPAssets.KSPedia.KSPediaSpawner).GetMethod("ShowKSPedia", Hidden).Invoke(spawner, new object[] { null });
            yield return new WaitForSecondsRealtime(8f);
            var pedia = (KSPAssets.KSPedia.KSPedia)KSPAssets.KSPedia.KSPediaController.Instance;
            var slides = (Dictionary<string, GameObject>)typeof(KSPAssets.KSPedia.KSPediaController).GetField("loadedSlides", Hidden).GetValue(pedia);
            var names = slides.Keys.Where(k => k.StartsWith(KSPediaPages.Prefix)).ToList();
            string first = slides.Keys.First(k => !k.StartsWith(KSPediaPages.Prefix));
            names.Insert(0, first);
            names.Add(first);
            for (int i = 0; i < names.Count; i++)
            {
                typeof(KSPAssets.KSPedia.KSPedia).GetMethod("ContentsShowScreen", Hidden).Invoke(pedia, new object[] { names[i] });
                yield return new WaitForSecondsRealtime(1.5f);
                var place = (RectTransform)slides[names[i]].transform;
                Note(string.Format("{0}: title '{1}', size {2}, scale {3}, anchors {4} {5}, active {6}, next {7}", names[i], pedia.textTitle.text, place.sizeDelta, place.localScale.x,
                    place.anchorMin, place.anchorMax, place.gameObject.activeSelf, pedia.buttonNext.interactable));
                Picture("kspedia" + i);
                yield return new WaitForSecondsRealtime(1f);
            }
        }

        private static Vector3d Place(ITargetable target)
        {
            var ship = target as Vessel;
            return ship != null ? ship.GetWorldPos3D() : ((CelestialBody)target).position;
        }

        /// <summary>Opens a craft in the VAB, and compares KSP's figures with the mod's. Leaves a picture of an estimate.</summary>
        private IEnumerator Edit(string craft)
        {
            EditorDriver.StartAndLoadVessel(Folder + craft, EditorFacility.VAB);
            while (!HighLogic.LoadedSceneIsEditor || EditorLogic.fetch == null || EditorLogic.fetch.ship == null || EditorLogic.fetch.ship.Count == 0) yield return null;
            yield return new WaitForSecondsRealtime(8f);
            ShipConstruct ship = EditorLogic.fetch.ship;
            Note(ship.shipName + ", KSP: " + string.Join("; ", ship.vesselDeltaV.OperatingStageInfo.Select(
                i => string.Format("stage {0}: {1:E4} m/s, {2:F1} kN, {3:F1} t", i.stage, i.deltaVinVac, i.thrustVac, i.startMass)).ToArray()));
            Note("mod: " + string.Join("; ", Rocket.Stages(ship.vesselDeltaV).Select(i => string.Format("{0:E4} m/s, {1:F2} m/s2", i.DeltaV, i.Accel)).ToArray()));
            var planner = FindObjectOfType<EditorPlanner>();
            Action<string, object> set = (field, value) => typeof(EditorPlanner).GetField(field, Hidden | BindingFlags.Static).SetValue(planner, value);
            set("_visible", true);
            set("_to", FlightGlobals.GetBodyByName(Text("target", "Duna")));
            set("_land", Text("land", "False") == "True");
            typeof(EditorPlanner).GetMethod("Estimate", Hidden).Invoke(planner, new object[] { Rocket.Stages(ship.vesselDeltaV) });
            while (typeof(EditorPlanner).GetField("_task", Hidden).GetValue(planner) != null) yield return null;
            yield return new WaitForSecondsRealtime(1f);
            Note("estimate: " + typeof(EditorPlanner).GetField("_status", Hidden).GetValue(planner));
            Picture(ship.shipName.Replace(' ', '-'));
            yield return new WaitForSecondsRealtime(2f);
        }

        private double Off(Vessel ship)
        {
            Vector3d wanted;
            return _window.TryGetDirection(out wanted) ? Vector3d.Angle(wanted, ship.ReferenceTransform.up) : 0.0;
        }

        private void Measure(Vessel ship)
        {
            _parts = ship.parts.ToArray();
            _shape = _parts.Select(p => ship.rootPart.transform.InverseTransformPoint(p.transform.position)).ToArray();
        }

        private void Picture(string name) => ScreenCapture.CaptureScreenshot(Folder + Text("name", "flight") + "-" + name + ".png");

        private void Update()
        {
            Interlocked.Exchange(ref _lastFrame, DateTime.UtcNow.Ticks);
            if (!_logging || _window == null) return;
            Vessel ship = FlightGlobals.ActiveVessel;
            if (ship == null || ship.rootPart == null) return;

            if (!ship.LandedOrSplashed) _lastSpeed = ship.srf_velocity;
            _closest = Math.Min(_closest, (Place(_goal) - ship.GetWorldPos3D()).magnitude);

            // Corrections: how long each takes, by the frames in which it starts and ends.
            bool planning = Get<object>("_task") != null;
            if (planning && !_wasPlanning)
            {
                _planBegan = Time.realtimeSinceStartup;
                _wasCorrecting = Get<bool>("_correcting");
                if (_wasCorrecting) Record(ship);
            }

            // What the window says while burning, without its numbers.
            string shown = new string(((string)Call("ShownStatus")).Where(c => !char.IsDigit(c)).ToArray());
            if (shown != _lastShown)
            {
                _lastShown = shown;
                if (++_shownCount <= 60) Note("window: " + Call("ShownStatus"));
            }

            string status = Get<string>("_status");
            if (!planning && _wasPlanning && _wasCorrecting)
            {
                _corrections++;
                if (status != "On course.") _failed++;
                _slowest = Math.Max(_slowest, 1000.0 * (Time.realtimeSinceStartup - _planBegan));
            }

            _wasPlanning = planning;
            if (status != _lastStatus && _corrections + _failed < 100000)
            {
                _lastStatus = status;
                Note("status: " + status);
            }

            _bent = 0.0;
            for (int i = 0; i < _parts.Length; i++)
            {
                if (_parts[i] == null) continue;
                _bent = Math.Max(_bent, (ship.rootPart.transform.InverseTransformPoint(_parts[i].transform.position) - _shape[i]).magnitude);
            }

            _bentMost = Math.Max(_bentMost, _bent);
            Heat(ship);
            var plan = Get<TransferPlan>("_plan");
            _log.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0:F3},{1:R},{2:F1},{3},{4},{5:R},{6:R},{7:E4},{8:F3},{9:F4},{10:F4},{11:F3},{12},{13:E2},{14},{15},{16:F0},{17:R},{18:R},{19:E5},{20:E6},{21},{22:R},{23:R}",
                Time.realtimeSinceStartup - _began, Planetarium.GetUniversalTime(), 1000f * Time.unscaledDeltaTime, TimeWarp.CurrentRate, ship.mainBody.name,
                ship.orbit.radius, ship.obt_speed, ship.orbit.eccentricity, ship.GetTotalMass(), ship.ctrlState.mainThrottle, Rocket.FullAcceleration(ship, false),
                Off(ship), ship.parts.Count, _bent, _corrections, _failed, _slowest, plan != null ? plan.ArrivalTime : 0.0, plan?.FlipTime ?? 0.0,
                plan != null ? plan.DeltaV : 0.0, (Place(_goal) - ship.GetWorldPos3D()).magnitude, ship.packed,
                Amount(ship, "FusionPellets"), Amount(ship, "Water")));
        }

        private readonly Dictionary<uint, string> _heatNames = new Dictionary<uint, string>();
        private readonly Dictionary<uint, double[]> _heat = new Dictionary<uint, double[]>();
        private double _nextHeat;
        private int _heatParts;

        /// <summary>Keeps the highest temperatures of each part, and notes them every 1,000 s and when a part is lost.</summary>
        private void Heat(Vessel ship)
        {
            foreach (Part part in ship.parts)
            {
                double[] most;
                if (!_heat.TryGetValue(part.flightID, out most))
                {
                    _heat[part.flightID] = most = new double[4];
                    _heatNames[part.flightID] = part.partInfo.name;
                }

                most[0] = Math.Max(most[0], part.temperature);
                most[1] = part.maxTemp;
                most[2] = Math.Max(most[2], part.skinTemperature);
                most[3] = part.skinMaxTemp;
            }

            double now = Planetarium.GetUniversalTime();
            if (ship.parts.Count < _heatParts)
            {
                Note(string.Format("PART LOST at {0}x: {1} left of {2}", TimeWarp.CurrentRate, ship.parts.Count, _heatParts));
                NoteHeat();
            }

            _heatParts = ship.parts.Count;
            if (now < _nextHeat || Text("heat", "False") != "True") return;
            _nextHeat = now + 1000.0;
            Note(string.Format("heat at {0}x, throttle {1:P0}: {2}", TimeWarp.CurrentRate, ship.ctrlState.mainThrottle,
                string.Join(", ", ship.parts.Select(p => string.Format("{0} {1:F0}", p.partInfo.name, p.temperature)).ToArray())));
        }

        private void NoteHeat() => Note("hottest so far (part, skin): " + string.Join("; ", _heat.OrderByDescending(h => h.Value[0] / h.Value[1])
            .Select(h => string.Format("{0} {1:F0} of {2:F0}, {3:F0} of {4:F0} K", _heatNames[h.Key], h.Value[0], h.Value[1], h.Value[2], h.Value[3])).ToArray()));

        /// <summary>Writes what a correction starts from, so that it can be done again outside KSP.</summary>
        private void Record(Vessel ship)
        {
            double now = Planetarium.GetUniversalTime();
            State state = SystemSnapshot.StateOf(ship.orbit, now);
            Vec3 place = SystemSnapshot.FromWorld(ship.CoMD - ship.mainBody.position);
            Vec3 speed = SystemSnapshot.FromWorld(ship.obt_velocity);
            Func<Vec3, string> text = v => string.Format(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", v.X, v.Y, v.Z);
            string path = Folder + Text("name", "flight") + "-corrections.txt";
            if (_corrections == 0)
            {
                var lines = new System.Collections.Generic.List<string>();
                foreach (CelestialBody body in FlightGlobals.Bodies)
                {
                    bool star = body.referenceBody == null || body.referenceBody == body;
                    State at = star ? new State(Vec3.Zero, Vec3.Zero) : SystemSnapshot.StateOf(body.orbit, now);
                    lines.Add(string.Format(CultureInfo.InvariantCulture, "B {0} {1} {2:R} {3:R} {4:R} {5:R} {6} {7}", body.name.Replace(' ', '_'),
                        star ? "-" : body.referenceBody.name.Replace(' ', '_'), body.gravParameter, SystemSnapshot.KeepOutRadius(body), body.sphereOfInfluence, now,
                        text(at.Position), text(at.Velocity)));
                }

                File.WriteAllLines(path, lines);
            }

            File.AppendAllText(path, string.Format(CultureInfo.InvariantCulture, "C {0:R} {1} {2} {3} {4} {5} {6:R} | {7}\n", now, ship.mainBody.name.Replace(' ', '_'),
                text(state.Position), text(state.Velocity), text(place), text(speed), Get<double>("_planAccel"), Get<TransferPlan>("_plan").ToText()));
        }

        private void Finish(string why)
        {
            Note(string.Format("FINISHED: {0}. {1} corrections, {2} failed, slowest {3:F0} ms", why, _corrections, _failed, _slowest));
            _logging = false;
            _log.Dispose();
            if (Text("quit", "True") == "True") Application.Quit();
        }
    }

    /// <summary>
    /// KSP brings an angle into one turn by adding or taking off one turn at a time. Its maneuver tool, open or not, does
    /// that at each new sphere of influence, with an angle that grows as (star's orbit / target's orbit)^1.5. With a star
    /// a light-year away the loop never ends, and KSP hangs. This does it in one step.
    /// </summary>
    public static class ClampFix
    {
        public static void Install() => new Harmony("TorchshipFlightTest").Patch(
            AccessTools.Method(typeof(UtilMath), nameof(UtilMath.ClampRadians)), new HarmonyMethod(typeof(ClampFix), nameof(Clamp)));

        public static bool Clamp(double angle, ref double __result)
        {
            if (Math.Abs(angle) < 1000.0) return true;
            __result = angle - 2.0 * Math.PI * Math.Floor(angle / (2.0 * Math.PI));
            return false;
        }
    }
}
