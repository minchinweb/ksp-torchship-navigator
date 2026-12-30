using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using BrachistochroneSolver;
using UnityEngine;

namespace TorchshipNavigator
{
    /// <summary>
    /// IMGUI planner window. Plans a burn from the active vessel to an orbit around the selected body, or
    /// to the selected vessel, and shows burn time, arrival time and Δv. Planning runs in the background.
    /// During a burn it corrects the plan, points the target marker along it and holds the thrust.
    /// </summary>
    public sealed class PlannerWindow
    {
        public const string NodeName = "PLANNER";

        private const int WindowId = 731104;
        private const string LockName = "TorchshipNavigatorTyping";
        private const string FieldPrefix = "TorchshipNavigator.";
        private const double StandardGravity = 9.80665;

        // Game time between pressing Plan and the earliest burn start, to leave time to solve and turn (s).
        private const double StartDelay = 30.0;

        // The same when the fuel limits the thrust, because then it takes several tries (s).
        private const double LongStartDelay = 60.0;

        // When another mod lets engines run in time warp: how long before the flip and the arrival to be out of
        // it (s).
        private const double FlipLead = 20.0;
        private const double LongestFlip = 60.0;
        private const double ArrivalLead = 60.0;

        // Furthest that the ship may point from the burn in time warp (degrees).
        private const double MostOffInWarp = 2.0;

        // Real time that must be left at a rate of time warp, or else a slower one is chosen (s).
        private const double WarpStep = 5.0;

        // Nearest stop worth a warp button (s), and the furthest off that counts as pointing right (degrees).
        private const double LeastWarp = 15.0;
        private const double AlignedWithin = 3.0;

        // Furthest off that a burn still counts as on course (degrees), and how many corrections in a row may fail
        // before the window says so. Near the flip more are normal, and the last plan stays good.
        private const double MostOffCourse = 5.0;
        private const int MostMissed = 5;

        private const string OnCourse = "On course.";
        private const string KeptPlan = "On course by the last plan. Correcting it again soon.";

        // The panel counts down to the flip and the end of a burn for the last part of the way (s).
        private const double CountdownTime = 60.0;

        // Mods that let engines run in time warp. They point the ship as SAS does, so at our stand-in target.
        private static readonly string[] WarpThrustMods = { "BackgroundThrust", "PersistentThrust" };

        // Fastest time warp to plan the rest of a trip in.
        private const float MostWarpToPlan = 5f;

        private const int RestNever = 0;
        private const int RestIfShort = 1;
        private const int RestAlways = 2;

        // Before a burn that follows a coast: end time warp (s), and leave the ship alone (s).
        private const double WarpLead = 75.0;
        private const double QuietTime = 90.0;

        // The rest of a trip may cost this many times what was planned, plus some room for a correction (m/s).
        private const double MostGrowth = 1.5;
        private const double CorrectionRoom = 150.0;

        // Before trying again when the rest of a trip could not be planned (s).
        private const double RetryTime = 60.0;

        // Share of the fuel to plan with. The rest is for corrections.
        private const double FuelShare = 0.95;

        // Height above the air where a burn planned from the ground takes over (m).
        private const double HandoverMargin = 1000.0;

        // A throttle opened this long before the planned start already gets the planned thrust (s).
        private const double EarlyStart = 30.0;

        // Least thrust to land with, as a multiple of the gravity on the ground.
        private const double LandingThrust = 1.5;

        // How long after arrival the throttle is held shut, so that a late frame still cuts it (s).
        private const double CutTime = 2.0;

        private Rect _windowRect = new Rect(120f, 120f, 340f, 260f);
        private bool _typing;
        private bool _stopTyping;
        private bool _keysLocked;
        private bool _autoThrust = true;
        private string _gText = "1.0";
        private string _altitudeText = "100";
        private string _status = "Pick a target, then press Plan.";
        private string _turnText = "10";
        private bool _keepCorrecting = true;
        private bool _holdThrust = true;
        private bool _easeFlip = true;
        private bool _showOptions;
        private bool _guide = true;
        private bool _showPanel = true;
        private readonly BurnPanel _panel = new BurnPanel();
        private readonly BurnProgress _burn = new BurnProgress();

        // The panel's button started time warp, and planning on the way interrupted it.
        private bool _warping;
        private bool _resumeWarp;

        // Made on first use, once KSP has loaded all mods.
        private StockAlarmClock _stockClock;
        private KerbalAlarmClock _kerbalClock;
        private bool _stockAlarm;
        private bool _kerbalAlarm;
        private string _leadText = "60";
        private bool _newPlan;

        private TransferPlan _plan;
        private string _planTarget;
        private Guid _planVessel;
        private double _plannedAt;
        private bool _planFromBelow;
        private bool _taskFromBelow;

        // While guiding, _burnTarget is KSP's target, and these remember the real one.
        private ITargetable _destination;
        private Vessel _destinationVessel;
        private BurnTarget _burnTarget;

        // Destination picked in the window. KSP drops a target that the ship orbits, directly or through
        // moons and planets, so these cannot be KSP's target.
        private CelestialBody _picked;

        // The body that the chooser shows.
        private CelestialBody _shown;

        // Where to land on the picked body, and where the plan lands. Null to stay in orbit.
        private LandingSite _pickedSite;
        private LandingSite _site;
        private bool _engage;
        private Vessel _throttled;

        // The running task corrects _plan, instead of searching for a new one.
        private bool _correcting;

        // How to climb, while _planFromBelow. Null after loading a save, until the next plan.
        private Launch _launch;

        // What the plan was made with: acceleration (m/s²), what decided it, and fuel needed and there (m/s).
        private double _planAccel;
        private string _thrustReason;
        private double _needed;
        private double _available = double.PositiveInfinity;

        // Trip with coasts, or null. _plan is its next burn. Its bodies belong to _tripSystem.
        private CoastTrip _trip;
        private SystemSnapshot _tripSystem;
        private bool _tripStarted;
        private CelestialBody _coastBody;
        private double _nextLook;

        // A trip in steps: launch into orbit, coast to the destination's orbit, land. _plan is the step being
        // flown. _stepBody is the body it ends at while more steps follow, and null on the last one. _site is
        // set on the landing step only, and _wantedSite all along.
        private bool _joined;
        private CelestialBody _stepBody;
        private LandingSite _wantedSite;
        private string _steps;
        private double _later;
        private double _nextStepAt;
        private Mode _taskMode;

        // The player opened the throttle on this trip. KSP closes it for time warp, so it is opened again for each
        // burn. Cutting the throttle by key ends that.
        private bool _armed;
        private int _missed;

        // Whether engines may rest: never, when the fuel is short, or always.
        private int _rest = RestIfShort;

        private Task<Result> _task;
        private CancellationTokenSource _cancel;

        /// <summary>Why <see cref="Start"/> is called.</summary>
        private enum Mode
        {
            /// <summary>The user pressed Plan.</summary>
            New,

            /// <summary>The same trip again, from where the ship is.</summary>
            Again,

            /// <summary>The step of a joined trip that the ship is at.</summary>
            Step,
        }

        /// <summary>What the background work gives back.</summary>
        private sealed class Result
        {
            public TransferPlan Plan;
            public Launch Launch;
            public CoastTrip Trip;
            public SystemSnapshot System;
            public bool Continued;
            public bool Failed;
            public double Accel;
            public string Reason;
            public double Needed;
            public double Available = double.PositiveInfinity;
            public bool Joined;
            public CelestialBody StepBody;
            public LandingSite Site;
            public string Steps;
            public double Later;
        }

        public bool Visible { get; set; }

        private static bool IsBurning(Vessel vessel) => vessel.ctrlState.mainThrottle > 0f && !vessel.LandedOrSplashed;

        public void Draw()
        {
            if (!Visible)
            {
                LockKeys(false);
                return;
            }

            GUI.skin = HighLogic.Skin;

            // As tall as its contents, and on the screen.
            if (Event.current.type == EventType.Layout) _windowRect.height = 0f;
            _windowRect = GUILayout.Window(WindowId, _windowRect, DrawContents, "Torchship Navigator");
            if (Event.current.type == EventType.Repaint)
            {
                _windowRect.x = Mathf.Clamp(_windowRect.x, 0f, Mathf.Max(0f, Screen.width - _windowRect.width));
                _windowRect.y = Mathf.Clamp(_windowRect.y, 0f, Mathf.Max(0f, Screen.height - _windowRect.height));
            }

            if (Event.current.type == EventType.Repaint) LockKeys(_typing);
        }

        /// <summary>Keeps what is typed in the window from also working KSP's controls.</summary>
        public void LockKeys(bool locked)
        {
            if (locked == _keysLocked) return;
            _keysLocked = locked;
            if (locked) InputLockManager.SetControlLock(ControlTypes.KEYBOARDINPUT, LockName);
            else InputLockManager.RemoveControlLock(LockName);
        }

        /// <summary>Collects a finished plan and starts corrections. Call once per frame, outside OnGUI.</summary>
        public void Update()
        {
            // Return, or a click outside the window, leaves the text field.
            if (_typing)
            {
                var mouse = new Vector2(Input.mousePosition.x, Screen.height - Input.mousePosition.y);
                bool outside = Input.GetMouseButtonDown(0) && !_windowRect.Contains(mouse);
                if (outside || Input.GetKeyDown(KeyCode.Return) || Input.GetKeyDown(KeyCode.KeypadEnter)) _stopTyping = true;
            }

            // A target picked in KSP replaces the one picked here.
            ITargetable current = KspTarget();
            if (current != null && !IsGuiding() && !ReferenceEquals(current, _picked))
            {
                _picked = null;
                _pickedSite = null;
            }

            if (_task != null)
            {
                if (!_task.IsCompleted) return;
                Finish();
                if (_resumeWarp && _task == null) WarpOn();
                _resumeWarp = false;
                return;
            }

            Vessel vessel = FlightGlobals.ActiveVessel;
            HookThrottle(vessel);
            if (!HasPlanFor(vessel)) return;

            double now = Planetarium.GetUniversalTime();
            if (_armed && GameSettings.THROTTLE_CUTOFF.GetKeyDown())
            {
                _armed = false;
                if (vessel.packed) vessel.ctrlState.mainThrottle = 0f;
            }

            if (_warping && !TimeWarp.fetch.setAutoWarp && TimeWarp.CurrentRate <= 1f) _warping = false;
            if (Waits) SlowWarp(now);
            if (_trip != null && FollowTrip(vessel, now)) return;

            if (_stepBody != null && now > _plan.ArrivalTime + CutTime && PlanStands())
            {
                // Keep this plan until the next is there, so that SAS keeps its target.
                if (now < _nextStepAt) return;
                _nextStepAt = now + RetryTime;
                _engage = _engage || IsGuiding();
                Plan(() => Start(Destination(), _wantedSite, Mode.Step));
                return;
            }

            bool landed = IsDescending(now) && vessel.LandedOrSplashed;
            if (landed || (_site == null && now > _plan.ArrivalTime + CutTime))
            {
                if ((landed || Waits) && _holdThrust) FlightInputHandler.state.mainThrottle = 0f;
                if (IsGuiding()) StopGuiding();
                _status = landed
                    ? string.Format("Landed {0:F0} m from {1}.", _site.DistanceFrom(vessel), _site.Name)
                    : "The planned trip is over. Pick the next target, then press Plan.";
                _plan = null;
                _picked = null;
                _pickedSite = null;
                _site = null;
                _wantedSite = null;
                _trip = null;
                _joined = false;
                _stepBody = null;
                return;
            }

            // Time warp on the way up closes the throttle, but the burn into orbit must still be planned.
            bool rising = _joined && _armed && _planFromBelow && !vessel.LandedOrSplashed;
            if (!_keepCorrecting || !(IsBurning(vessel) || rising)) return;

            double next = _planFromBelow
                ? _plannedAt + CorrectionSchedule.MinInterval
                : _plan.NextCorrection(Math.Max(_plannedAt, _plan.StartTime));
            if (now >= next && now < _plan.ArrivalTime - CorrectionSchedule.LastCorrection && PlanStands())
            {
                _plannedAt = now; // Also when it cannot start, so that it does not retry every frame.
                bool search = _planFromBelow || (_plan.IsRough && !(_joined && _trip != null));
                if (search) Plan(() => Start(Destination(), _wantedSite, _joined ? Mode.Step : Mode.Again));
                else Plan(StartCorrection);
            }
        }

        /// <summary>The engines wait for each burn, and start by themselves once the throttle was opened.</summary>
        private bool Waits => _trip != null || _joined || ThrustsInWarp;

        /// <summary>Whether another mod lets engines run in time warp.</summary>
        private static bool ThrustsInWarp { get; } = AssemblyLoader.loadedAssemblies.Any(a => WarpThrustMods.Contains(a.name));

        /// <summary>When time warp must be over: before a burn, and before the flip and the end of a burn in time warp.</summary>
        private double? WarpStop(double now)
        {
            if (now < _plan.StartTime) return _plan.StartTime - WarpLead;
            if (!ThrustsInWarp || !_armed || now >= _plan.ArrivalTime) return null;

            // The ship turns only outside of time warp.
            double half = 0.5 * TurnTime();
            bool flips = _plan.FlipTime.HasValue && now < _plan.FlipTime.Value + half + FlipLead;
            return flips ? _plan.FlipTime.Value - half - FlipLead : _plan.ArrivalTime - ArrivalLead;
        }

        /// <summary>Warps to the next stop. Planning on the way stops it for a moment.</summary>
        private void WarpOn()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            double now = Planetarium.GetUniversalTime();
            double? stop = HasPlanFor(vessel) ? WarpStop(now) : null;

            // Not in the middle of the flip.
            Vector3d direction;
            if (stop.HasValue && now >= _plan.StartTime && TryGetDirection(out direction)
                && Vector3d.Angle(direction, vessel.ReferenceTransform.up) > AlignedWithin) stop = null;
            _warping = stop.HasValue && stop.Value - now > LeastWarp;
            if (_warping) TimeWarp.fetch.WarpTo(stop.Value);
        }

        /// <summary>Draws the panel beside the navball while there is a plan. Call from OnGUI.</summary>
        public void DrawPanel()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (!HasPlanFor(vessel))
            {
                _burn.Clear();
                return;
            }

            double now = Planetarium.GetUniversalTime();
            _burn.Follow(_plan.StartTime, _plan.FlipTime, _plan.ArrivalTime, now);

            // KSP's own burn indicator is in the same place.
            bool node = vessel.patchedConicSolver != null && vessel.patchedConicSolver.maneuverNodes.Count > 0;
            bool inside = CameraManager.Instance != null && CameraManager.Instance.currentCameraMode != CameraManager.CameraMode.Flight
                && CameraManager.Instance.currentCameraMode != CameraManager.CameraMode.Map;
            if (!_showPanel || node || inside) return;

            Vector3d direction;
            double off = TryGetDirection(out direction) ? Vector3d.Angle(direction, vessel.ReferenceTransform.up) : double.NaN;
            var content = new BurnPanel.Content
            {
                Detail = _trip != null ? _trip.Legs[0].Name : "To " + Label(_planTarget, _wantedSite),
                Share = float.NaN, Flip = float.NaN, Off = (float)off, Aligned = off < AlignedWithin, DeltaV = string.Empty,
            };
            if (IsDescending(now))
            {
                double height;
                _site.DescentThrust(vessel, out height);
                content.Title = "Landing";
                content.DeltaV = string.Format("{0:N0} m up", height);
            }
            else if (_planFromBelow)
            {
                bool waiting = _launch != null && vessel.LandedOrSplashed && _launch.LiftOff > now + 1.0;
                content.Title = waiting ? "Lift off in " + ShortTime(_launch.LiftOff - now) : vessel.LandedOrSplashed ? "Lift off now" : "Climbing";
            }
            else
            {
                BurnProgress.Step next = _burn.Next(now);
                string name = next == BurnProgress.Step.Start ? "Burn in " : next == BurnProgress.Step.Flip ? "Flip in " : "Engines off in ";
                content.Title = next == BurnProgress.Step.Over ? "Burn over" : name + ShortTime(_burn.NextTime(now) - now);
                content.Share = (float)_burn.ShareAt(now);
                if (_burn.Flip.HasValue) content.Flip = (float)_burn.ShareAt(_burn.Flip.Value);
                double until = _burn.NextTime(now) - now;
                if (next == BurnProgress.Step.Start) content.Detail = "For " + ShortTime(_burn.End - _burn.Start) + ". " + content.Detail;
                if (next == BurnProgress.Step.Start || until <= CountdownTime) content.Dots = BurnProgress.Dots(until);
                content.ShortOfFuel = _needed > _available;
                content.DeltaV = string.Format(content.ShortOfFuel ? "{0:N0} m/s, short of fuel" : "{0:N0} m/s left", BurnProgress.DeltaVLeft(_plan, now));

                // Not while turning: in time warp the ship would burn in the wrong direction.
                bool ready = next == BurnProgress.Step.Start || content.Aligned;
                double? stop = WarpStop(now);
                if (_warping) content.Button = "Stop time warp";
                else if (ready && _task == null && TimeWarp.CurrentRate <= 1f && stop.HasValue && stop.Value - now > LeastWarp)
                {
                    content.Button = next == BurnProgress.Step.Start ? "Warp to the burn" : next == BurnProgress.Step.Flip ? "Warp to the flip" : "Warp to the end";
                }
            }

            // As with a flat battery after a long coast. The engines would not start.
            if (!vessel.IsControllable)
            {
                content.Detail = "No control. Check power and signal.";
                content.Warning = true;
            }

            if (!_panel.Draw(content)) return;
            if (_warping)
            {
                _warping = false;
                _resumeWarp = false;
                TimeWarp.fetch.CancelAutoWarp(0, false);
                TimeWarp.SetRate(0, false);
            }
            else
            {
                WarpOn();
            }
        }

        private static string ShortTime(double seconds) => BurnProgress.Short(seconds, KSPUtil.dateTimeFormatter.Day);

        /// <summary>Slows time warp before a burn, and before the flip and the end of a burn in time warp.</summary>
        private void SlowWarp(double now)
        {
            if (TimeWarp.WarpMode != TimeWarp.Modes.HIGH || TimeWarp.CurrentRateIndex == 0) return;
            double? stop = WarpStop(now);
            if (!stop.HasValue) return;
            double left = stop.Value - now;

            // By the rate chosen, not the present one, which takes a while to follow.
            int index = TimeWarp.CurrentRateIndex;
            while (index > 0 && left < WarpStep * TimeWarp.fetch.warpRates[index]) index--;
            if (index < TimeWarp.CurrentRateIndex) TimeWarp.SetRate(index, false);
        }

        /// <summary>
        /// Holds the thrust in time warp, where KSP does not ask <see cref="HoldThrust"/>. Call once per physics step.
        /// </summary>
        public void HoldInWarp()
        {
            if (!ThrustsInWarp || _throttled == null || !_throttled.packed || !HasPlanFor(_throttled) || _planFromBelow) return;

            // By the present rate. The rate chosen is back to 1 while time warp still slows down for some seconds.
            if (TimeWarp.WarpMode != TimeWarp.Modes.HIGH || TimeWarp.CurrentRate <= 1f) return;
            HoldThrust(_throttled.ctrlState);

            Vector3d direction;
            bool off = TryGetDirection(out direction) && Vector3d.Angle(direction, _throttled.ReferenceTransform.up) > MostOffInWarp;
            if (off && _throttled.ctrlState.mainThrottle > 0f) ReadSasAgain(_throttled);
        }

        /// <summary>
        /// Background Thrust keeps the heading that SAS had when the game was last saved outside of time warp, also
        /// when SAS has been set to Target since.
        /// </summary>
        private static void ReadSasAgain(Vessel vessel)
        {
            VesselModule module = vessel.vesselModules.FirstOrDefault(m => m != null && m.GetType().Name == "BackgroundThrustVessel");
            module?.GetType().GetMethod("RefreshTargetHeading", Type.EmptyTypes)?.Invoke(module, null);
        }

        /// <summary>
        /// Between the burns of a trip with coasts: plans the rest again after a burn, on entering another sphere
        /// of influence and during a long coast. True when it did.
        /// </summary>
        private bool FollowTrip(Vessel vessel, double now)
        {
            bool over = now > _plan.ArrivalTime + CutTime;
            if (over && _trip.Legs.Count == 1) return false;
            if (!over && now >= _plan.StartTime) _tripStarted = true;
            bool look = _tripStarted && now < _plan.StartTime - QuietTime && (vessel.mainBody != _coastBody || now >= _nextLook);
            if (!over && !look) return false;

            // In high warp a correction would be over before it is planned.
            if (TimeWarp.WarpMode == TimeWarp.Modes.HIGH && TimeWarp.CurrentRate > MostWarpToPlan)
            {
                _resumeWarp = _warping;
                TimeWarp.SetRate(0, true);
                return true;
            }

            // Once for each reason, also if it fails.
            _coastBody = vessel.mainBody;
            _nextLook = double.PositiveInfinity;
            CoastTrip rest = over ? _trip.Rest() : _trip;
            CoastGoal goal = _trip.Goal;
            SystemSnapshot system = _tripSystem;
            State ship = SystemSnapshot.StateOf(vessel.orbit, now);
            SystemBody body = system[vessel.mainBody];
            double strongest = TransferPlanner.ThrustShare * Rocket.FullAcceleration(vessel, false);
            double accel = strongest > 0.0 ? strongest : _planAccel;
            _engage = _engage || IsGuiding();
            _cancel = new CancellationTokenSource();
            _taskFromBelow = false;
            _correcting = false;
            _status = "Planning the rest of the trip...";
            _task = Task.Run(
                () =>
                {
                    CoastTrip found = CoastPlanner.Continue(ship, body, now, goal, accel);

                    // Right at the edge of a sphere of influence the aim can go astray. Better keep the old plan.
                    if (found != null && found.DeltaV > MostGrowth * rest.DeltaV + CorrectionRoom) found = null;
                    CoastTrip next = found ?? rest;
                    return new Result { Plan = next.Legs[0].Plan, Trip = next, System = system, Continued = true, Failed = found == null, Accel = accel };
                },
                _cancel.Token);
            return true;
        }

        /// <summary>
        /// Direction to point the ship now, in world space. False without a plan for this vessel. While
        /// climbing it starts straight up and tips over toward the plan.
        /// </summary>
        public bool TryGetDirection(out Vector3d direction)
        {
            direction = Vector3d.zero;
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (!HasPlanFor(vessel)) return false;

            if (IsDescending(Planetarium.GetUniversalTime()))
            {
                double above;
                Vector3d thrust = _site.DescentThrust(vessel, out above);
                direction = thrust.magnitude > 0.0 ? thrust.normalized : (vessel.CoMD - vessel.mainBody.position).normalized;
                return true;
            }

            Vec3 planned = _plan.DirectionAt(Planetarium.GetUniversalTime(), TurnTime());
            CelestialBody body = vessel.mainBody;
            Vector3d up = vessel.GetWorldPos3D() - body.position;
            double top = SystemSnapshot.KeepOutRadius(body) - body.Radius;
            double height = up.magnitude - body.Radius;
            if (_planFromBelow)
            {
                Vec3 lean = _launch != null ? _launch.Lean : planned;
                double floor = body.Radius + Math.Max(0.0, vessel.PQSAltitude());
                direction = SystemSnapshot.ToWorld(Ascent.Nose(
                    ShipState(vessel), SystemSnapshot.FromWorld(vessel.srf_velocity), lean, Math.Min(floor, body.Radius + top - 1.0), body.Radius + top,
                    vessel.atmDensity, vessel.graviticAcceleration.magnitude, Rocket.FullAcceleration(vessel, true)));
                return true;
            }

            if (height < top)
            {
                // From the ground up, not from the sea: on high ground the ship must also start straight up.
                double ground = Math.Min(top - 1.0, Math.Max(0.0, vessel.PQSAltitude()));
                planned = Ascent.Direction(SystemSnapshot.FromWorld(up), planned, (height - ground) / (top - ground));
                planned = Ascent.Steady(planned, SystemSnapshot.FromWorld(vessel.srf_velocity), vessel.atmDensity);
            }

            direction = SystemSnapshot.ToWorld(planned);
            return true;
        }

        /// <summary>
        /// Makes the burn direction KSP's target and moves it, or gives the real target back. If the user
        /// picks another target meanwhile, that one is left alone until the next plan.
        /// </summary>
        public void UpdateGuidance()
        {
            if (FlightGlobals.fetch == null) return;
            bool active = IsGuiding();
            if (_burnTarget != null && !active) DestroyGuidance();

            Vector3d direction;
            double now = Planetarium.GetUniversalTime();
            bool wanted = _guide && TryGetDirection(out direction) && (now < _plan.ArrivalTime || IsDescending(now) || Waits);
            if (!wanted)
            {
                if (active) StopGuiding();
                return;
            }

            if (!active)
            {
                if (!_engage || !PlanStands()) return;
                _burnTarget = new BurnTarget(FlightGlobals.ActiveVessel);
            }

            TryGetDirection(out direction);
            _burnTarget.PointAlong(direction);
            if (!active) FlightGlobals.fetch.SetVesselTarget(_burnTarget, true);
            _engage = false;
        }

        /// <summary>Shows the burn and the real target on the map while guiding. Call from OnGUI.</summary>
        public void DrawMap()
        {
            Vector3d direction;
            if (!MapView.MapIsEnabled || !IsGuiding() || !TryGetDirection(out direction)) return;

            Vector3d? place = null;
            var body = Destination() as CelestialBody;
            if (_wantedSite != null) place = _wantedSite.Position;
            else if (body != null) place = body.position;
            else if (_destinationVessel != null) place = _destinationVessel.GetWorldPos3D();
            MapMarkers.Draw(FlightGlobals.ActiveVessel.GetWorldPos3D(), direction, place, Label(_planTarget, _wantedSite));
        }

        /// <summary>Gives the throttle back.</summary>
        public void ReleaseThrottle() => HookThrottle(null);

        /// <summary>Writes the settings, and the plan if there is one.</summary>
        public void Save(ConfigNode scenario)
        {
            ConfigNode node = scenario.AddNode(NodeName);
            node.AddValue("visible", Visible);
            node.AddValue("autoThrust", _autoThrust);
            node.AddValue("acceleration", _gText);
            node.AddValue("altitude", _altitudeText);
            node.AddValue("turnTime", _turnText);
            node.AddValue("alarmLead", _leadText);
            node.AddValue("keepCorrecting", _keepCorrecting);
            node.AddValue("holdThrust", _holdThrust);
            node.AddValue("easeFlip", _easeFlip);
            node.AddValue("rest", _rest);
            node.AddValue("armed", _armed);
            node.AddValue("guide", _guide);
            node.AddValue("panel", _showPanel);
            node.AddValue("stockAlarm", _stockAlarm);
            node.AddValue("kerbalAlarm", _kerbalAlarm);
            ITargetable destination = Destination();
            if (_plan == null || destination == null) return;

            node.AddValue("plan", _plan.ToText());
            node.AddValue("vessel", _planVessel);
            node.AddValue("fromBelow", _planFromBelow);
            node.AddValue("guiding", IsGuiding() || _engage);
            new ProtoTargetInfo(destination).Save(node.AddNode("DESTINATION"));
            if (_site != null) _site.Save(node.AddNode("SITE"));
            if (_trip != null) TripStore.Save(node, _trip, _tripStarted);
            if (!_joined) return;
            node.AddValue("steps", _steps);
            node.AddValue("later", _later.ToString("R"));
            if (_stepBody != null) node.AddValue("stepBody", _stepBody.bodyName);
            if (_wantedSite != null) _wantedSite.Save(node.AddNode("WANTED"));
        }

        /// <summary>Reads what <see cref="Save"/> wrote. Call once the ships are loaded.</summary>
        public void Load(ConfigNode scenario)
        {
            ConfigNode node = scenario != null ? scenario.GetNode(NodeName) : null;
            if (node == null) return;

            bool visible = false;
            if (node.TryGetValue("visible", ref visible) && visible) Visible = true;
            node.TryGetValue("autoThrust", ref _autoThrust);
            node.TryGetValue("acceleration", ref _gText);
            node.TryGetValue("altitude", ref _altitudeText);
            node.TryGetValue("turnTime", ref _turnText);
            node.TryGetValue("alarmLead", ref _leadText);
            node.TryGetValue("keepCorrecting", ref _keepCorrecting);
            node.TryGetValue("holdThrust", ref _holdThrust);
            node.TryGetValue("easeFlip", ref _easeFlip);
            node.TryGetValue("rest", ref _rest);
            node.TryGetValue("armed", ref _armed);
            node.TryGetValue("guide", ref _guide);
            node.TryGetValue("panel", ref _showPanel);
            node.TryGetValue("stockAlarm", ref _stockAlarm);
            node.TryGetValue("kerbalAlarm", ref _kerbalAlarm);
            if (!node.HasValue("plan") || !node.HasNode("DESTINATION")) return;

            try
            {
                ITargetable destination = new ProtoTargetInfo(node.GetNode("DESTINATION")).FindTarget();
                CelestialBody body = TargetBody(destination);
                string stepName = node.GetValue("stepBody");
                CelestialBody step = stepName != null ? FlightGlobals.Bodies.FirstOrDefault(b => b.bodyName == stepName) : null;
                TransferPlan plan = body != null ? TransferPlan.FromText(node.GetValue("plan"), (step ?? body).gravParameter) : null;
                if (plan == null)
                {
                    _status = "Could not restore the saved plan. Press Plan again.";
                    return;
                }

                _plan = plan;
                _planAccel = plan.AccelAt(plan.Burn.StartTime);
                _planVessel = new Guid(node.GetValue("vessel"));
                node.TryGetValue("fromBelow", ref _planFromBelow);
                _destination = destination;
                _destinationVessel = destination.GetVessel();
                _planTarget = NameOf(destination);
                _tripSystem = new SystemSnapshot(Planetarium.GetUniversalTime());
                _trip = TripStore.Load(node, _tripSystem, out _tripStarted);
                if (_trip != null) _plan = _trip.Legs[0].Plan;
                _site = LandingSite.Load(node.GetNode("SITE"), body);
                _joined = node.HasValue("steps");
                _steps = node.GetValue("steps");
                node.TryGetValue("later", ref _later);
                _stepBody = step;
                _wantedSite = _site ?? LandingSite.Load(node.GetNode("WANTED"), body);
                _pickedSite = _wantedSite;
                Vessel ship = FlightGlobals.ActiveVessel;
                if (destination is CelestialBody && ship != null && (_wantedSite != null || IsAround(ship, body))) _picked = body;
                _status = "Restored the saved plan.";

                // The saved target was the stand-in, which KSP cannot restore.
                bool guiding = false;
                node.TryGetValue("guiding", ref guiding);
                if (guiding && HasPlanFor(FlightGlobals.ActiveVessel))
                {
                    FlightGlobals.fetch.SetVesselTarget(destination, true);
                    _engage = true;
                }
            }
            catch (Exception e)
            {
                Debug.LogException(e);
                _plan = null;
                _status = "Could not restore the saved plan. See KSP.log.";
            }
        }

        /// <summary>Removes the stand-in target. KSP drops it as its target by itself.</summary>
        public void DestroyGuidance()
        {
            if (_burnTarget != null) _burnTarget.Destroy();
            _burnTarget = null;
        }

        /// <summary>Stops any planning still running.</summary>
        public void Cancel()
        {
            if (_cancel != null) _cancel.Cancel();
        }

        /// <summary>The main burn is over, and the ship is on its way down to the landing site.</summary>
        private bool IsDescending(double now) => _site != null && _plan != null && now >= _plan.ArrivalTime;

        private bool HasPlanFor(Vessel vessel) => _plan != null && vessel != null && vessel.id == _planVessel;

        private double TurnTime()
        {
            double time;
            return double.TryParse(_turnText, out time) && time >= 0.0 && time < 3600.0 ? time : 0.0;
        }

        private void HookThrottle(Vessel vessel)
        {
            if (ReferenceEquals(vessel, _throttled)) return;
            if (_throttled != null) _throttled.OnFlyByWire -= HoldThrust;
            _throttled = vessel;
            if (vessel != null) vessel.OnFlyByWire += HoldThrust;
        }

        /// <summary>
        /// Throttles a running burn to the planned thrust, and cuts it on arrival. Never starts one: with the
        /// user's throttle at zero it does nothing.
        /// </summary>
        private void HoldThrust(FlightCtrlState state)
        {
            if (!_holdThrust || !HasPlanFor(_throttled)) return;
            if (Waits)
            {
                if (state.mainThrottle > 0f) _armed = true;
                double time = Planetarium.GetUniversalTime();
                bool due = !_planFromBelow && time >= _plan.StartTime && (time < _plan.ArrivalTime || IsDescending(time));
                if (_armed && state.mainThrottle <= 0f && due && !_throttled.LandedOrSplashed)
                {
                    state.mainThrottle = 1f;
                    FlightInputHandler.state.mainThrottle = 1f;
                }
            }

            if (state.mainThrottle <= 0f) return;

            if (_planFromBelow)
            {
                // Climbing. The user's own throttle counts too, as the most to use.
                state.mainThrottle = Mathf.Min(state.mainThrottle, Mathf.Max(0.01f, (float)ClimbThrottle(_throttled)));
                return;
            }

            double now = Planetarium.GetUniversalTime();
            if (IsDescending(now))
            {
                state.mainThrottle = _throttled.LandedOrSplashed ? 0f : (float)DescentThrottle(_throttled);
                return;
            }

            // Here the throttle can stay open: the engines wait for each burn.
            bool more = _stepBody != null || (_trip != null && _trip.Legs.Count > 1);
            if (Waits && (now < _plan.StartTime || (now >= _plan.ArrivalTime && more)))
            {
                state.mainThrottle = 0f;
                return;
            }

            if (now < _plan.StartTime - EarlyStart || now > _plan.ArrivalTime + CutTime) return;
            if (now >= _plan.ArrivalTime)
            {
                state.mainThrottle = 0f;
                FlightInputHandler.state.mainThrottle = 0f;
                return;
            }

            state.mainThrottle = Mathf.Max(Waits ? 0.0001f : 0.01f, (float)PlannedThrottle(_throttled, now));
        }

        /// <summary>Position and velocity relative to the body orbited, in fixed axes, also on the ground.</summary>
        private static State ShipState(Vessel vessel)
        {
            CelestialBody body = vessel.mainBody;
            Vector3d position = vessel.GetWorldPos3D();
            if (!vessel.LandedOrSplashed) return SystemSnapshot.StateOf(vessel.orbit, Planetarium.GetUniversalTime());
            Vec3 place = SystemSnapshot.FromWorld(position - body.position);
            return new State(place, Vec3.Cross(LandingSite.SpinRate(body, position) * SystemSnapshot.FromWorld(body.transform.up), place));
        }

        private double ClimbThrottle(Vessel vessel)
        {
            if (_launch != null && Ascent.Apoapsis(ShipState(vessel), vessel.mainBody.gravParameter) >= _launch.CoastAt) return 0.0;
            double full = Rocket.FullAcceleration(vessel, true);
            double wanted = Ascent.Accel(vessel.srfSpeed, vessel.atmDensity, vessel.graviticAcceleration.magnitude, full);
            return full > 0.0 ? wanted / full : 1.0;
        }

        /// <summary>None while the ship is still turning toward the thrust wanted.</summary>
        private double DescentThrottle(Vessel vessel)
        {
            double height;
            double full = Rocket.FullAcceleration(vessel, true);
            Vector3d thrust = _site.DescentThrust(vessel, out height);
            bool aligned = Vector3d.Angle(thrust, vessel.ReferenceTransform.up) < Descent.MostError * 180.0 / Math.PI;
            return full > 0.0 && aligned ? Math.Min(1.0, thrust.magnitude / full) : 0.0;
        }

        private double PlannedThrottle(Vessel vessel, double time)
        {
            if (IsDescending(time)) return DescentThrottle(vessel);
            if (_planFromBelow && _holdThrust) return ClimbThrottle(vessel);
            double full = Rocket.FullAcceleration(vessel, false);
            double wanted = _holdThrust && _easeFlip
                ? _plan.AccelAt(time, SystemSnapshot.FromWorld(vessel.ReferenceTransform.up), TurnTime())
                : _plan.AccelAt(time);
            return full > 0.0 ? Math.Min(1.0, wanted / full) : 1.0;
        }

        private bool IsGuiding() =>
            _burnTarget != null && FlightGlobals.fetch != null && ReferenceEquals(FlightGlobals.fetch.VesselTarget, _burnTarget);

        private void StopGuiding()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            bool sameShip = vessel != null && vessel.id == _planVessel;
            FlightGlobals.fetch.SetVesselTarget(sameShip ? Destination() : null, true);
            DestroyGuidance();
        }

        private void DrawContents(int id)
        {
            // Only works from inside the window.
            if (_stopTyping)
            {
                GUI.FocusControl(null);
                GUIUtility.keyboardControl = 0;
                _stopTyping = false;
            }

            GUILayout.BeginVertical();

            DrawEngines();
            _altitudeText = Field("Orbit altitude (km)", _altitudeText);
            GUILayout.Label("Target: " + TargetName());
            DrawBodies();
            DrawSite();
            _showOptions = GUILayout.Toggle(_showOptions, "Show options");
            if (_showOptions) DrawOptions();

            if (_task == null)
            {
                if (GUILayout.Button("Plan"))
                {
                    _engage = true;
                    _newPlan = true;
                    Plan(() => Start(Target(), TargetSite(), Mode.New));
                }
            }
            else if (GUILayout.Button("Cancel"))
            {
                Cancel();
            }

            if (HasPlanFor(FlightGlobals.ActiveVessel))
            {
                double now = Planetarium.GetUniversalTime();
                GUILayout.Label("Plan for: " + Label(_planTarget, _wantedSite));
                DrawPointer();
                GUILayout.Label(IsGuiding()
                    ? "Set SAS to Target to follow the burn."
                    : "The target marker is not showing the burn.");
                if (!Waits || _planFromBelow || now >= _plan.StartTime) GUILayout.Label(string.Format("Throttle: {0:P0}", PlannedThrottle(FlightGlobals.ActiveVessel, now)));

                if (IsDescending(now))
                {
                    DrawDescent();
                }
                else
                {
                    DrawTrip(now);
                }
            }

            GUILayout.Label(ShownStatus(), GUI.skin.box);

            GUILayout.EndVertical();
            if (Event.current.type == EventType.Repaint) _typing = GUI.GetNameOfFocusedControl().StartsWith(FieldPrefix);
            GUI.DragWindow();
        }

        /// <summary>Within a tenth of the time left.</summary>
        private bool IsNearFlip()
        {
            double now = Planetarium.GetUniversalTime();
            return _plan.FlipTime.HasValue && Math.Abs(now - _plan.FlipTime.Value) < 0.1 * (_plan.ArrivalTime - now);
        }

        /// <summary>
        /// The status, but not "On course" while the ship burns in another direction. The plan is right then, as each
        /// correction starts from where the ship is, but the ship does not follow it.
        /// </summary>
        private string ShownStatus()
        {
            if (_status != OnCourse && _status != KeptPlan) return _status;
            Vessel vessel = FlightGlobals.ActiveVessel;
            double now = Planetarium.GetUniversalTime();
            Vector3d direction;
            if (!HasPlanFor(vessel) || _planFromBelow || now < _plan.StartTime || now >= _plan.ArrivalTime || !IsBurning(vessel) || !TryGetDirection(out direction)) return _status;

            double off = Vector3d.Angle(direction, vessel.ReferenceTransform.up);
            if (off <= MostOffCourse) return _status;
            if (!vessel.ActionGroups[KSPActionGroup.SAS] || vessel.Autopilot.Mode != VesselAutopilot.AutopilotMode.Target)
            {
                return string.Format("Burning {0:F0}° off course. Set SAS to Target.", off);
            }

            // The plan itself forgets the flip as soon as a correction starts after it. A large ship takes half a minute.
            double half = 0.5 * TurnTime();
            bool flipping = _burn.Flip.HasValue && now > _burn.Flip.Value - half - FlipLead && now < _burn.Flip.Value + half + LongestFlip;
            return flipping ? "Flipping." : string.Format("Burning {0:F0}° off course. The ship turns too slowly. Start from a higher orbit, or add reaction wheels.", off);
        }

        private void DrawOptions()
        {
            GUILayout.Label("Engines may rest on the way:");
            _rest = GUILayout.SelectionGrid(_rest, new[] { "Never", "If short of fuel", "Always" }, 3);
            _turnText = Field("Time to turn around (s)", _turnText);
            _keepCorrecting = GUILayout.Toggle(_keepCorrecting, "Keep correcting the plan while burning");
            _holdThrust = GUILayout.Toggle(_holdThrust, "Hold the planned thrust while burning");
            if (_holdThrust) _easeFlip = GUILayout.Toggle(_easeFlip, "Throttle down while flipping");
            bool guide = GUILayout.Toggle(_guide, "Point the target marker along the burn");
            if (guide && !_guide) _engage = true;
            _guide = guide;
            _showPanel = GUILayout.Toggle(_showPanel, "Show the burn beside the navball");
            DrawAlarms();
        }

        private void DrawTrip(double now)
        {
            if (_joined) GUILayout.Label("Steps: " + _steps);
            if (_trip != null)
            {
                GUILayout.Label("Next burn: " + _trip.Legs[0].Name + (_trip.Legs.Count > 1 ? ", then " + _trip.Legs[1].Name.ToLower() : ", the last"));
            }

            if (Waits && !_planFromBelow && now < _plan.StartTime)
            {
                GUILayout.Label(_armed
                    ? "Ready: the engines will start by themselves. Cut the throttle to stop that."
                    : "Open the throttle once to let the engines start by themselves.");
            }

            // Not once burning: each correction is a new plan, which starts from there.
            if (now < _plan.StartTime)
            {
                if (_planFromBelow && _launch != null && FlightGlobals.ActiveVessel.LandedOrSplashed)
                {
                    GUILayout.Label(_launch.LiftOff > now + 1.0 ? "Lift off in: " + FormatDuration(_launch.LiftOff - now) : "Lift off now.");
                }

                GUILayout.Label("Burn starts in: " + FormatDuration(_plan.StartTime - now));
                GUILayout.Label("Burn time: " + FormatDuration(_plan.ArrivalTime - _plan.StartTime));
            }

            if (_plan.Departure != null && now < _plan.Burn.StartTime)
            {
                GUILayout.Label("Spiral out for: " + FormatDuration(_plan.Departure.Duration));
            }

            if (_plan.Capture != null)
            {
                GUILayout.Label("Spiral in for the last: " + FormatDuration(_plan.Capture.Duration));
            }

            if (_plan.FlipTime.HasValue && _plan.FlipTime.Value > now)
            {
                GUILayout.Label("Flip in: " + FormatDuration(_plan.FlipTime.Value - now));
            }

            GUILayout.Label("Arrival in: " + FormatDuration((_trip != null ? _trip.ArrivalTime : _plan.ArrivalTime) - now));
            GUILayout.Label(string.Format(_trip != null ? "Δv of this burn: {0:N1} m/s" : "Δv: {0:N0} m/s", _plan.DeltaV));
            if (_thrustReason != null) GUILayout.Label(string.Format("Planned with {0:F2} G: {1}", _planAccel / StandardGravity, _thrustReason));
            if (!double.IsInfinity(_available)) GUILayout.Label(string.Format("Fuel for {0:N0} m/s, needs {1:N0}", _available, _needed));
            GUILayout.Label(string.Format("Closest pass: {0:F0} km above the danger zone", _plan.Clearance / 1000.0));
            if (_plan.IsRough)
            {
                GUILayout.Label(string.Format("Rough plan: misses by {0:N0} km. Correct on the way.", _plan.Burn.PositionError / 1000.0));
            }
        }

        private void DrawDescent()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            double height;
            _site.DescentThrust(vessel, out height);
            GUILayout.Label(string.Format("Height: {0:N0} m", height));
            GUILayout.Label(string.Format("Falling at: {0:F1} m/s", -vessel.verticalSpeed));
            GUILayout.Label(string.Format("Site: {0:N0} m away", _site.DistanceFrom(vessel)));
        }

        /// <summary>
        /// Picks any body without the map. KSP does not accept the one orbited or its parents as a target, so
        /// this does not go through KSP's target.
        /// </summary>
        private void DrawBodies()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (vessel == null) return;

            List<CelestialBody> bodies = FlightGlobals.Bodies.Where(HasParent).ToList();
            if (_shown == null) _shown = vessel.mainBody.orbitingBodies.FirstOrDefault() ?? vessel.mainBody;
            int at = Math.Max(0, bodies.IndexOf(_shown));
            GUILayout.BeginHorizontal();
            GUILayout.Label("Or orbit:", GUILayout.Width(70f));
            if (GUILayout.Button("<", GUILayout.Width(28f))) at = (at + bodies.Count - 1) % bodies.Count;
            bool pick = GUILayout.Button(NameOf(bodies[at]));
            if (GUILayout.Button(">", GUILayout.Width(28f))) at = (at + 1) % bodies.Count;
            GUILayout.EndHorizontal();
            _shown = bodies[at];
            if (!pick || (IsGuiding() && _wantedSite == null && ReferenceEquals(Destination(), _shown))) return;
            _picked = _shown;
            _pickedSite = null;
            FlightGlobals.fetch.SetVesselTarget(null, true);
        }

        /// <summary>Tick box to land at the waypoint KSP is navigating to, or at the place already picked.</summary>
        private void DrawSite()
        {
            LandingSite picked = TargetSite();
            LandingSite site = LandingSite.FromWaypoint() ?? picked;
            if (site == null)
            {
                GUILayout.Label("To land, activate navigation to a waypoint.");
                return;
            }

            bool on = site.IsSameAs(picked);
            if (GUILayout.Toggle(on, "Land at " + site.Name + " (" + NameOf(site.Body) + ")") == on) return;
            _pickedSite = on ? null : site;
            _picked = site.Body;
            FlightGlobals.fetch.SetVesselTarget(null, true);
        }

        private static bool HasParent(CelestialBody body) => body.referenceBody != null && body.referenceBody != body;

        private static bool IsAround(Vessel vessel, CelestialBody body) => vessel.mainBody == body || vessel.mainBody.HasParent(body);

        private void DrawAlarms()
        {
            FindClocks();
            string lead = Field("Flip alarm, s before", _leadText);
            bool leadChanged = lead != _leadText;
            _leadText = lead;
            DrawAlarm(_stockClock, ref _stockAlarm, leadChanged);
            if (_kerbalClock.Installed) DrawAlarm(_kerbalClock, ref _kerbalAlarm, leadChanged);
        }

        private void FindClocks()
        {
            if (_stockClock != null) return;
            _stockClock = new StockAlarmClock();
            _kerbalClock = new KerbalAlarmClock();
        }

        private void DrawAlarm(IFlipAlarmClock clock, ref bool on, bool leadChanged)
        {
            bool wasOn = on;
            on = GUILayout.Toggle(on, "Flip alarm: " + clock.Name);
            if (on != wasOn || (on && leadChanged)) UpdateAlarm(clock, on, on);
        }

        /// <summary>Sets, moves or removes the flip alarms to match the plan.</summary>
        private void UpdateAlarms(bool create)
        {
            FindClocks();
            if (_stockAlarm) UpdateAlarm(_stockClock, true, create);
            if (_kerbalAlarm) UpdateAlarm(_kerbalClock, true, create);
        }

        private void UpdateAlarm(IFlipAlarmClock clock, bool wanted, bool create)
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            double lead;
            if (vessel == null || vessel.id != _planVessel) return;
            if (!double.TryParse(_leadText, out lead) || !(lead >= 0.0) || double.IsInfinity(lead)) return;

            try
            {
                FlipAlarms.Update(clock, vessel, wanted && _plan != null ? AlarmTime() : null, lead, create);
            }
            catch (Exception e)
            {
                Debug.LogException(e);
                _status = "Could not set the alarm in " + clock.Name + ". See KSP.log.";
            }
        }

        /// <summary>The flip, or the next burn of a trip with coasts.</summary>
        private double? AlarmTime()
        {
            if (_trip == null) return _plan.FlipTime;
            return _plan.StartTime > Planetarium.GetUniversalTime() ? _plan.StartTime : (double?)null;
        }

        private void DrawEngines()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            double gees = vessel != null ? Rocket.FullAcceleration(vessel, false) / StandardGravity : 0.0;
            GUILayout.Label(string.Format("Engines in vacuum: {0:F2} G", gees));
            _autoThrust = GUILayout.Toggle(_autoThrust, "Use all the thrust the fuel allows");
            if (!_autoThrust) _gText = Field("Thrust to plan with (G)", _gText);
        }

        private void DrawPointer()
        {
            Vector3d direction;
            if (!TryGetDirection(out direction)) return;

            Vessel vessel = FlightGlobals.ActiveVessel;
            Vector3d up = (vessel.GetWorldPos3D() - vessel.mainBody.position).normalized;
            Vector3d north = Vector3d.Exclude(up, vessel.mainBody.transform.up).normalized;
            Vector3d east = Vector3d.Cross(up, north);
            double pitch = Math.Asin(Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(direction, up)))) * 180.0 / Math.PI;
            double heading = (Math.Atan2(Vector3d.Dot(direction, east), Vector3d.Dot(direction, north)) * 180.0 / Math.PI + 360.0) % 360.0;
            double off = Vector3d.Angle(direction, vessel.ReferenceTransform.up);
            GUILayout.Label(string.Format("Point at: pitch {0:F0}°, heading {1:F0}° ({2:F0}° off)", pitch, heading, off));
        }

        private static string Field(string label, string value)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, GUILayout.Width(180f));
            GUI.SetNextControlName(FieldPrefix + label);
            string result = GUILayout.TextField(value, GUILayout.Width(80f));
            GUILayout.EndHorizontal();
            return result;
        }

        private static ITargetable KspTarget() => FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;

        /// <summary>What the user wants to go to: the plan's target while guiding, or else what is picked now.</summary>
        private ITargetable Target() => IsGuiding() ? Destination() : KspTarget() ?? _picked;

        /// <summary>Where to land on <see cref="Target"/>, or null.</summary>
        private LandingSite TargetSite()
        {
            if (IsGuiding()) return _wantedSite;
            return _pickedSite != null && ReferenceEquals(Target(), _pickedSite.Body) ? _pickedSite : null;
        }

        /// <summary>
        /// True unless the user has picked something else since planning. No target at all counts as true,
        /// because KSP drops the target when the ship starts to orbit it.
        /// </summary>
        private bool PlanStands()
        {
            ITargetable target = Target();
            return target == null || NameOf(target) == _planTarget;
        }

        /// <summary>The target of the plan, or its vessel if KSP has unloaded the targeted docking port.</summary>
        private ITargetable Destination()
        {
            var destination = _destination as UnityEngine.Object;
            if (destination != null) return _destination;
            return _destinationVessel != null ? _destinationVessel : null;
        }

        private string TargetName()
        {
            ITargetable target = Target();
            return target != null ? Label(NameOf(target), TargetSite()) : "none";
        }

        private static bool SameSite(LandingSite a, LandingSite b) => a == null ? b == null : a.IsSameAs(b);

        private static string Label(string target, LandingSite site) => site != null ? target + ", landing at " + site.Name : target;

        private static string NameOf(ITargetable target) => target.GetDisplayName().LocalizeRemoveGender();

        /// <summary>The target itself if it is a body, or the body it orbits. Null for none.</summary>
        private static CelestialBody TargetBody(ITargetable target)
        {
            var body = target as CelestialBody;
            if (body != null) return body;
            Vessel vessel = target != null ? target.GetVessel() : null;
            return vessel != null ? vessel.orbit.referenceBody : null;
        }

        private void Plan(Func<string> start)
        {
            try
            {
                string problem = start();
                if (problem != null) _status = problem;
            }
            catch (Exception e)
            {
                Debug.LogException(e);
                _status = "Planning failed. See KSP.log.";
            }
        }

        /// <summary>
        /// Copies what the solver needs from KSP and starts it in the background. Returns what is wrong, or
        /// null when it started.
        /// </summary>
        private string Start(ITargetable target, LandingSite site, Mode mode)
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (vessel == null || target == null) return "Need an active vessel and a target.";

            double now = Planetarium.GetUniversalTime();
            var system = new SystemSnapshot(now);
            SystemBody shipBody = system[vessel.orbit.referenceBody];
            CelestialBody home = vessel.orbit.referenceBody;
            Vector3d fromCentre = vessel.GetWorldPos3D() - home.position;
            bool below = vessel.LandedOrSplashed || fromCentre.magnitude < shipBody.KeepOutRadius;
            bool same = HasPlanFor(vessel) && _planTarget == NameOf(target) && SameSite(site, _wantedSite);

            // Above the air on the first step of a joined trip, the burn into orbit is still to come.
            bool climbing = _joined && same && _stepBody == home && !(target is Vessel) && _trip == null && now < _plan.ArrivalTime;
            if (climbing) mode = Mode.Step;
            climbing = climbing || below;

            List<Stage> stages = Rocket.Stages(vessel);
            double strongest = stages.Count > 0 ? stages[0].Accel : 0.0;
            double typed = 0.0;
            if (!_autoThrust && (!double.TryParse(_gText, out typed) || !(typed > 0.0) || double.IsInfinity(typed)))
            {
                return "Thrust must be a positive number of G.";
            }

            if (_autoThrust && !(strongest > 0.0)) return "No engine is running or next to be staged.";

            // Staging on the way: count on the weakest stage that the trip will reach.
            var body = target as CelestialBody;
            CelestialBody around = body ?? target.GetVessel().orbit.referenceBody;
            Vector3d place = body != null ? body.position : target.GetVessel().GetWorldPos3D();
            double distance = around == home ? home.Radius : (place - vessel.GetWorldPos3D()).magnitude;
            double weakest = Staging.WeakestAccel(stages, distance);
            double most = TransferPlanner.ThrustShare * (_autoThrust ? weakest : typed * StandardGravity);
            string reason = !_autoThrust ? "as typed" : weakest < strongest ? "the weakest stage" : "all the engines give";
            double fuel = double.IsInfinity(stages.Sum(s => s.DeltaV)) || stages.Count == 0 ? double.PositiveInfinity : stages.Sum(s => s.DeltaV);
            double landing = 0.0;
            int threads = Math.Max(1, Environment.ProcessorCount / 2);
            var cancel = new CancellationTokenSource();

            // Plans a burn from a path, with a given acceleration.
            Func<ITrajectory, double, double, double, TransferPlan> burn;
            Func<ITrajectory, double, double, double, TransferPlan> burnToOrbit = null;
            bool insert = false;
            double radius = 0.0;
            if (site != null)
            {
                if (!body.hasSolidSurface) return "There is no ground to land on.";
                double ground = body.GeeASL * StandardGravity;
                double inAir = Rocket.LastStageShareAt(vessel, site.GroundPressure);
                double full = inAir * (weakest > 0.0 ? weakest : typed * StandardGravity);
                if (full < LandingThrust * ground)
                {
                    return inAir < 0.8
                        ? string.Format("The engines are too weak to land there. The air leaves them {0:P0} of their thrust.", inAir)
                        : "The engines are too weak to land there.";
                }

                SystemBody targetBody = system[body];
                double above = targetBody.KeepOutRadius + HandoverMargin;
                site.FallSpeed = Descent.EntrySpeed(above - site.GroundRadius, ground, full, body.atmosphere);

                // The fuel is counted by what it does in vacuum. In air it does less.
                landing = Descent.Cost(
                    above - site.GroundRadius, site.FallSpeed, body.gravParameter, site.GroundRadius, full, SystemSnapshot.DensityOf(body)) / inAir;
                ITrajectory hover = site.HoverPoint(above, now);
                burn = (from, at, longest, accel) => TransferPlanner.ToRendezvous(
                    from, shipBody, at, longest, targetBody, hover, system.Bodies, accel, threads, cancel.Token);
                double park = SystemSnapshot.LowOrbit(body);
                if (body != home)
                {
                    burnToOrbit = (from, at, longest, accel) => TransferPlanner.ToOrbit(
                        from, shipBody, at, longest, targetBody, park, system.Bodies, accel, threads, cancel.Token);
                }
            }
            else if (body != null)
            {
                SystemBody targetBody = system[body];
                if (targetBody.Parent == null) return "Pick a planet, a moon or a vessel.";

                double altitude;
                if (!double.TryParse(_altitudeText, out altitude)) return "Orbit altitude must be a number of km.";
                radius = body.Radius + 1000.0 * altitude;
                if (!(radius > targetBody.KeepOutRadius + HandoverMargin))
                {
                    return string.Format("Orbit altitude must be above {0:F0} km.", (targetBody.KeepOutRadius + HandoverMargin - body.Radius) / 1000.0);
                }

                if (!(radius < body.sphereOfInfluence))
                {
                    return string.Format("Orbit altitude must be below {0:F0} km.", (body.sphereOfInfluence - body.Radius) / 1000.0);
                }

                // Into orbit from the ground is a usual launch, up to and including its last burn.
                insert = body == home && (below || (_planFromBelow && HasPlanFor(vessel)));
                double end = radius;
                burn = (from, at, longest, accel) => TransferPlanner.ToOrbit(
                    from, shipBody, at, longest, targetBody, end, system.Bodies, accel, threads, cancel.Token);
            }
            else
            {
                Vessel targetVessel = target.GetVessel();
                if (targetVessel == null || targetVessel.LandedOrSplashed) return "The target must be in orbit.";
                if (!(targetVessel.orbit.eccentricity < 1.0)) return "The target is on an escape path.";

                SystemBody targetBody = system[targetVessel.orbit.referenceBody];
                KeplerOrbit targetOrbit = SystemSnapshot.Copy(targetVessel.orbit, now);
                burn = (from, at, longest, accel) => TransferPlanner.ToRendezvous(
                    from, shipBody, at, longest, targetBody, targetOrbit, system.Bodies, accel, threads, cancel.Token);
            }

            double budget = _autoThrust ? FuelShare * fuel - landing : double.PositiveInfinity;
            State state = ShipState(vessel);
            Func<double, Result> plan;
            Func<double, Result> orbitFirst = null;
            Func<Result> coast = null;
            if (below)
            {
                // Climb first. On the ground, up to one day of waiting finds the best launch time.
                Vector3d position = vessel.GetWorldPos3D();
                double rate = LandingSite.SpinRate(home, position);
                Vec3 spin = rate * SystemSnapshot.FromWorld(home.transform.up);
                double wait = vessel.LandedOrSplashed && rate != 0.0 ? 2.0 * Math.PI / Math.Abs(rate) : 0.0;
                double floor = Math.Min(shipBody.KeepOutRadius - 1.0, home.Radius + Math.Max(0.0, vessel.PQSAltitude()));
                double lift = Rocket.FullAcceleration(vessel, true);
                if (vessel.LandedOrSplashed && lift < vessel.graviticAcceleration.magnitude) return "The engines are too weak to lift off.";
                var climb = new Climb(
                    home.gravParameter, spin, floor, shipBody.KeepOutRadius, shipBody.KeepOutRadius + HandoverMargin, SystemSnapshot.DensityOf(home), lift);
                Vec3? lean = !vessel.LandedOrSplashed && _launch != null && _planFromBelow ? _launch.Lean : (Vec3?)null;
                plan = accel =>
                {
                    Launch launch = insert
                        ? climb.ToOrbit(state, now, shipBody, radius, accel)
                        : climb.Away(state, now, wait, lean, (from, at, longest) => burn(from, at, longest, accel));
                    return launch != null ? new Result { Plan = launch.Plan, Launch = launch, Needed = launch.DeltaV } : null;
                };
            }
            else if (insert)
            {
                plan = accel => Wrap(TransferPlanner.Insert(state, now, shipBody, radius, accel));
            }
            else
            {
                // During a burn, plan from here. Otherwise coast up to one revolution to a better start.
                double start = IsBurning(vessel) ? now : now + (double.IsInfinity(budget) ? StartDelay : LongStartDelay);
                double wait = 0.0;
                ITrajectory ship;
                if (vessel.orbit.eccentricity < 1.0)
                {
                    KeplerOrbit orbit = SystemSnapshot.Copy(vessel.orbit, now);
                    ship = orbit;
                    if (!IsBurning(vessel)) wait = orbit.Period;
                    bool leaves = vessel.orbit.patchEndTransition != Orbit.PatchTransitionType.FINAL
                        && vessel.orbit.patchEndTransition != Orbit.PatchTransitionType.INITIAL;
                    if (leaves) wait = Math.Max(0.0, Math.Min(wait, vessel.orbit.EndUT - start));
                }
                else
                {
                    ship = new FixedState(SystemSnapshot.StateOf(vessel.orbit, start));
                }

                plan = accel => Wrap(burn(ship, start, wait, accel));
                if (burnToOrbit != null) orbitFirst = accel => Wrap(burnToOrbit(ship, start, wait, accel));
                if (body != null && site == null && !IsBurning(vessel) && ship is KeplerOrbit && vessel.orbit.PeR > shipBody.KeepOutRadius)
                {
                    double period = vessel.orbit.period;
                    SystemBody there = system[body];
                    double end = radius;
                    coast = () =>
                    {
                        CoastTrip trip = CoastPlanner.Plan(ship, period, shipBody, now + LongStartDelay, there, end, system.Bodies, most);
                        return trip != null ? new Result { Plan = trip.Legs[0].Plan, Trip = trip, System = system, Needed = trip.DeltaV } : null;
                    };
                }
            }

            Func<Result> step = null;
            if (_rest != RestNever && mode != Mode.Again && body != null && body != home && (climbing || site != null))
            {
                step = StepTo(vessel, state, now, system, body, site, stages, typed, climbing, below, mode == Mode.Step);
            }

            int rest = mode == Mode.Step ? RestAlways : _rest;

            // Between planets, a burn all the way takes about a minute to rule out.
            if (rest == RestIfShort && (coast != null || step != null) && FuelBudget.IsHopeless(budget, distance)) rest = RestAlways;
            Func<Result> direct = () =>
            {
                double accel;
                if (coast != null && rest == RestAlways)
                {
                    Result only = coast();
                    if (only != null)
                    {
                        only.Accel = most;
                        only.Reason = reason;
                        only.Available = fuel;
                    }

                    return only;
                }

                Result found = FuelBudget.Strongest(most, budget, plan, r => r.Needed, r => r.Plan.IsRough, out accel);
                Result resting = coast != null && rest == RestIfShort && (found == null || found.Needed > budget) ? coast() : null;
                if (resting != null && (found == null || resting.Needed < found.Needed))
                {
                    found = resting;
                    accel = most;
                }

                if (found == null) return null;
                found.Accel = accel;
                found.Reason = !(accel < most) ? reason : found.Needed <= budget ? "what the fuel allows" : "the cheapest found";
                found.Needed += landing;
                found.Available = fuel;
                return found;
            };

            Func<Result> solve = () =>
            {
                Result joined = null;
                if (step != null && rest == RestAlways)
                {
                    joined = step();
                    if (joined != null || mode == Mode.Step) return joined;
                }

                Result found = direct();
                if (found == null && orbitFirst != null)
                {
                    // The site is on the far side at arrival. On a long trip that is as likely as not. Land from orbit.
                    double accel;
                    found = FuelBudget.Strongest(most, budget, orbitFirst, r => r.Needed, r => r.Plan.IsRough, out accel);
                    if (found != null)
                    {
                        found.Accel = accel;
                        found.Reason = !(accel < most) ? reason : found.Needed <= budget ? "what the fuel allows" : "the cheapest found";
                        found.Needed += landing;
                        found.Later = landing;
                        found.Available = fuel;
                        found.Joined = true;
                        found.StepBody = body;
                        found.Steps = "fly into orbit around " + NameOf(target) + ", land";
                    }
                }
                else if (found != null)
                {
                    found.Site = site;
                    found.Joined = mode == Mode.Step;
                    found.Steps = site != null ? "land" : (found.Trip != null ? "coast to " : "burn to ") + NameOf(target);
                }

                if (step != null && rest == RestIfShort && (found == null || found.Needed > budget + landing)) joined = step();
                return joined != null && (found == null || joined.Needed < found.Needed) ? joined : found;
            };

            if (_plan != null && !same)
            {
                // Nothing would hold an open throttle back any more.
                if (Waits && _holdThrust) FlightInputHandler.state.mainThrottle = 0f;
                _plan = null;
                _trip = null;
                _joined = false;
                _stepBody = null;
                _site = null;
                UpdateAlarms(false);
            }

            _planTarget = NameOf(target);
            _wantedSite = site;
            _taskMode = mode;
            _destination = target;
            _destinationVessel = target.GetVessel();
            _planVessel = vessel.id;
            _plannedAt = now;
            _taskFromBelow = below;
            _cancel = cancel;
            _correcting = false;
            _task = Task.Run(solve, cancel.Token);
            _status = "Planning...";
            return null;
        }

        /// <summary>
        /// The next step of a trip that stops in orbit on the way: a launch, or a coast to where the landing
        /// starts. The work to do in the background, which gives the cost of all the steps left.
        /// </summary>
        private Func<Result> StepTo(
            Vessel vessel, State state, double now, SystemSnapshot system, CelestialBody body, LandingSite site, List<Stage> stages, double typed,
            bool climbing, bool below, bool started)
        {
            CelestialBody home = vessel.mainBody;
            SystemBody from = system[home];
            SystemBody to = system[body];
            double altitude;
            double end = double.TryParse(_altitudeText, out altitude) ? body.Radius + 1000.0 * altitude : 0.0;
            if (!(end > to.KeepOutRadius + HandoverMargin && end < body.sphereOfInfluence)) end = SystemSnapshot.LowOrbit(body);
            double park = SystemSnapshot.LowOrbit(home);
            double fuel = stages.Count > 0 ? stages.Sum(s => s.DeltaV) : double.PositiveInfinity;
            double fixedAccel = _autoThrust ? 0.0 : typed * StandardGravity;
            Func<double, double> accelAfter = used => TransferPlanner.ThrustShare * (fixedAccel > 0.0 ? fixedAccel : Staging.AccelAfter(stages, used));
            Surface ground = site != null ? new Surface(site.GroundRadius, 0.0, SystemSnapshot.DensityOf(body)) : null;
            Func<double, double> landing = used => ground != null ? TripEstimate.Landing(to, ground, end, accelAfter(used)).DeltaV : 0.0;
            string arrive = "coast to " + to.Name + (site != null ? ", land" : string.Empty);
            string reason = _autoThrust ? "all the engines give" : "as typed";

            if (climbing)
            {
                double most = TransferPlanner.ThrustShare * (fixedAccel > 0.0 ? fixedAccel : Staging.WeakestAccel(stages, home.Radius));
                double known = started ? _later : double.NaN;
                Climb climb = null;
                if (below)
                {
                    Vector3d position = vessel.GetWorldPos3D();
                    Vec3 spin = LandingSite.SpinRate(home, position) * SystemSnapshot.FromWorld(home.transform.up);
                    double floor = Math.Min(from.KeepOutRadius - 1.0, home.Radius + Math.Max(0.0, vessel.PQSAltitude()));
                    climb = new Climb(
                        home.gravParameter, spin, floor, from.KeepOutRadius, from.KeepOutRadius + HandoverMargin, SystemSnapshot.DensityOf(home),
                        Rocket.FullAcceleration(vessel, true));
                }

                return () =>
                {
                    Launch launch = climb != null ? climb.ToOrbit(state, now, from, park, most) : null;
                    TransferPlan plan = climb != null ? launch?.Plan : TransferPlanner.Insert(state, now, from, park, most);
                    if (plan == null) return null;
                    double cost = launch != null ? launch.DeltaV : plan.DeltaV;
                    double later = known;
                    if (double.IsNaN(later))
                    {
                        later = TripEstimate.Coasting(from, park, to, end, plan.ArrivalTime, system.Bodies, accelAfter(cost)).DeltaV;
                        later += landing(cost + later);
                        if (double.IsNaN(later)) return null;
                    }

                    return new Result
                    {
                        Plan = plan, Launch = launch, Needed = cost + later, Later = later, Available = fuel, Accel = most, Reason = reason,
                        Joined = true, StepBody = home, Steps = "launch into orbit, " + arrive,
                    };
                };
            }

            if (!(vessel.orbit.eccentricity < 1.0) || !(vessel.orbit.PeR > from.KeepOutRadius) || IsBurning(vessel)) return () => null;
            KeplerOrbit orbit = SystemSnapshot.Copy(vessel.orbit, now);
            double period = vessel.orbit.period;
            double accel = TransferPlanner.ThrustShare * (fixedAccel > 0.0 ? fixedAccel : Staging.WeakestAccel(stages, (body.position - home.position).magnitude));
            return () =>
            {
                CoastTrip trip = CoastPlanner.Plan(orbit, period, from, now + LongStartDelay, to, end, system.Bodies, accel);
                if (trip == null) return null;
                double later = landing(trip.DeltaV);
                if (double.IsNaN(later)) return null;
                return new Result
                {
                    Plan = trip.Legs[0].Plan, Trip = trip, System = system, Needed = trip.DeltaV + later, Later = later, Available = fuel, Accel = accel,
                    Reason = reason, Joined = true, StepBody = site != null ? body : null, Steps = arrive,
                };
            };
        }

        private static Result Wrap(TransferPlan plan) => plan != null ? new Result { Plan = plan, Needed = plan.DeltaV } : null;

        /// <summary>Starts correcting the current plan from where the ship is. Same results as <see cref="Start"/>.</summary>
        private string StartCorrection()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            ITargetable target = Destination();
            CelestialBody body = _stepBody ?? TargetBody(target);
            if (body == null) return "The target is gone.";

            // Not more than planned, to keep to the fuel, nor than the engines give since the last staging.
            double strongest = TransferPlanner.ThrustShare * Rocket.FullAcceleration(vessel, false);
            double accel = strongest > 0.0 ? Math.Min(_planAccel, strongest) : _planAccel;

            double now = Planetarium.GetUniversalTime();
            var system = new SystemSnapshot(now);
            TransferPlan plan = _plan;
            ITrajectory arrival = plan.Arrival;
            bool anywhere = target is CelestialBody && _site == null && _trip == null;
            if (!(target is CelestialBody))
            {
                Orbit orbit = target.GetVessel().orbit;
                if (!(orbit.eccentricity < 1.0)) return "The target is on an escape path.";
                arrival = SystemSnapshot.Copy(orbit, now);
            }
            else if (_site != null)
            {
                arrival = _site.HoverPoint(system[body].KeepOutRadius + HandoverMargin, now);
            }

            SystemBody targetBody = system[body];
            if (_trip != null)
            {
                // The burn belongs to the body it takes place at.
                system = _tripSystem;
                targetBody = _trip.Legs[0].Body;
                arrival = plan.Arrival;
            }

            State ship = SystemSnapshot.StateOf(vessel.orbit, now);
            SystemBody shipBody = system[vessel.orbit.referenceBody];
            double turnTime = TurnTime();
            _cancel = new CancellationTokenSource();
            _taskFromBelow = false;
            _correcting = true;
            _task = Task.Run(
                () => Wrap(TransferPlanner.Correct(plan, ship, shipBody, now, targetBody, arrival, system.Bodies, accel, turnTime, anywhere)),
                _cancel.Token);
            return null;
        }

        private void Finish()
        {
            Task<Result> task = _task;
            _task = null;
            _cancel.Dispose();
            _cancel = null;

            if (task.IsCanceled)
            {
                _status = "Planning cancelled.";
            }
            else if (task.IsFaulted)
            {
                Debug.LogException(task.Exception);
                _status = "Planning failed. See KSP.log.";
            }
            else if (task.Result == null)
            {
                // Keep the last plan: during a burn it is still the best guide there is.
                if (_correcting) _missed++;
                _status = _correcting ? _missed <= MostMissed || IsNearFlip() ? KeptPlan : string.Format("Could not correct the plan {0} times in a row. Holding the last one.", _missed)
                    : _taskMode == Mode.Step ? "Could not plan the next step. Trying again soon."
                    : "Every path found hits a body. Try another orbit or more thrust.";
            }
            else
            {
                Result result = task.Result;
                _plan = result.Plan;
                _missed = 0;
                _planFromBelow = _taskFromBelow;
                if (!_correcting)
                {
                    if (!result.Continued)
                    {
                        _tripStarted = false;
                        _armed = _armed && _taskMode == Mode.Step;
                        _joined = result.Joined;
                        _stepBody = result.StepBody;
                        _site = result.Site;
                        _steps = result.Steps;
                        _later = result.Later;
                    }

                    _trip = result.Trip;
                    _tripSystem = result.System;
                    _coastBody = FlightGlobals.ActiveVessel.mainBody;
                    _nextLook = _trip != null && _tripStarted ? _trip.NextLook(Planetarium.GetUniversalTime()) : double.PositiveInfinity;
                    if (result.Failed) _nextLook = Planetarium.GetUniversalTime() + RetryTime;
                }

                if (result.Continued)
                {
                    _planAccel = result.Accel;
                }
                else if (!_correcting)
                {
                    _launch = result.Launch;
                    _planAccel = result.Accel;
                    _thrustReason = result.Reason;
                    _needed = result.Needed;
                    _available = result.Available;
                }

                _status = _correcting ? OnCourse
                    : _needed > _available ? string.Format("Not enough fuel: needs {0:N0} m/s and has {1:N0}.", _needed, _available)
                    : result.Failed ? "Could not work out the rest of the trip from here. Trying again soon. Do not warp far."
                    : _trip != null && _tripStarted ? "Coasting to the next burn."
                    : "Plan ready. Point at the target marker on the navball.";
                if (!_correcting && _needed > _available && result.Launch != null && !_joined && !ReferenceEquals(Destination(), FlightGlobals.ActiveVessel.mainBody))
                {
                    _status += " Launch into orbit first: from there the engines can rest on the way.";
                }

                UpdateAlarms(_newPlan || result.Continued || (_joined && !_correcting));
                _newPlan = false;
            }
        }

        private static string FormatDuration(double seconds)
        {
            if (double.IsNaN(seconds) || double.IsInfinity(seconds)) return "n/a";

            // KSP's own day, which is 6 hours unless the player chose Earth time.
            int day = KSPUtil.dateTimeFormatter.Day;
            long total = (long)Math.Max(0.0, seconds);
            long rest = total % day;
            return total / day + "d " + rest / 3600 + "h " + rest % 3600 / 60 + "m " + rest % 60 + "s";
        }
    }
}
