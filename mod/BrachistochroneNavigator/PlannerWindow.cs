using System;
using System.Threading;
using System.Threading.Tasks;
using BrachistochroneSolver;
using UnityEngine;

namespace BrachistochroneNavigator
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
        private const string LockName = "BrachistochroneNavigatorTyping";
        private const string FieldPrefix = "BrachistochroneNavigator.";
        private const double StandardGravity = 9.80665;

        // Game time between pressing Plan and the earliest burn start, to leave time to solve and turn (s).
        private const double StartDelay = 30.0;

        // Height above the air where a burn planned from the ground takes over (m).
        private const double HandoverMargin = 1000.0;

        // Guess at the average climb speed until then (m/s). Corrections on the way up replace it.
        private const double ClimbSpeed = 300.0;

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
        private string _gText = "1.0";
        private string _altitudeText = "100";
        private string _status = "Pick a target, then press Plan.";
        private string _turnText = "10";
        private bool _keepCorrecting = true;
        private bool _holdThrust = true;
        private bool _easeFlip = true;
        private bool _showOptions;
        private bool _guide = true;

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

        // Where to land on the picked body, and where the plan lands. Null to stay in orbit.
        private LandingSite _pickedSite;
        private LandingSite _site;
        private bool _engage;
        private Vessel _throttled;

        // The running task corrects _plan, instead of searching for a new one.
        private bool _correcting;

        private Task<TransferPlan> _task;
        private CancellationTokenSource _cancel;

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
            _windowRect = GUILayout.Window(WindowId, _windowRect, DrawContents, "Brachistochrone Planner");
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
                if (_task.IsCompleted) Finish();
                return;
            }

            Vessel vessel = FlightGlobals.ActiveVessel;
            HookThrottle(vessel);
            if (!HasPlanFor(vessel)) return;

            double now = Planetarium.GetUniversalTime();
            bool landed = IsDescending(now) && vessel.LandedOrSplashed;
            if (landed || (_site == null && now > _plan.ArrivalTime + CutTime))
            {
                if (landed && _holdThrust) FlightInputHandler.state.mainThrottle = 0f;
                if (IsGuiding()) StopGuiding();
                _status = landed
                    ? string.Format("Landed {0:F0} m from {1}.", _site.DistanceFrom(vessel), _site.Name)
                    : "The planned trip is over. Pick the next target, then press Plan.";
                _plan = null;
                _picked = null;
                _pickedSite = null;
                _site = null;
                return;
            }

            if (!_keepCorrecting || !IsBurning(vessel)) return;

            double next = _planFromBelow
                ? _plannedAt + CorrectionSchedule.MinInterval
                : _plan.NextCorrection(Math.Max(_plannedAt, _plan.StartTime));
            if (now >= next && now < _plan.ArrivalTime - CorrectionSchedule.LastCorrection && PlanStands())
            {
                _plannedAt = now; // Also when it cannot start, so that it does not retry every frame.
                if (_planFromBelow || _plan.IsRough) Plan(() => Start(Destination(), _site));
                else Plan(StartCorrection);
            }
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
                Vector3d thrust = _site.DescentThrust(vessel, FullAcceleration(vessel, true), out above);
                direction = thrust.magnitude > 0.0 ? thrust.normalized : (vessel.CoMD - vessel.mainBody.position).normalized;
                return true;
            }

            Vec3 planned = _plan.DirectionAt(Planetarium.GetUniversalTime(), TurnTime());
            CelestialBody body = vessel.mainBody;
            Vector3d up = vessel.GetWorldPos3D() - body.position;
            double top = SystemSnapshot.KeepOutRadius(body) - body.Radius;
            double height = up.magnitude - body.Radius;
            if (_planFromBelow || height < top)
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
            bool wanted = _guide && TryGetDirection(out direction) && (now < _plan.ArrivalTime || IsDescending(now));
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
            if (_site != null) place = _site.Position;
            else if (body != null) place = body.position;
            else if (_destinationVessel != null) place = _destinationVessel.GetWorldPos3D();
            MapMarkers.Draw(FlightGlobals.ActiveVessel.GetWorldPos3D(), direction, place, Label(_planTarget, _site));
        }

        /// <summary>Gives the throttle back.</summary>
        public void ReleaseThrottle() => HookThrottle(null);

        /// <summary>Writes the settings, and the plan if there is one.</summary>
        public void Save(ConfigNode scenario)
        {
            ConfigNode node = scenario.AddNode(NodeName);
            node.AddValue("acceleration", _gText);
            node.AddValue("altitude", _altitudeText);
            node.AddValue("turnTime", _turnText);
            node.AddValue("alarmLead", _leadText);
            node.AddValue("keepCorrecting", _keepCorrecting);
            node.AddValue("holdThrust", _holdThrust);
            node.AddValue("easeFlip", _easeFlip);
            node.AddValue("guide", _guide);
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
        }

        /// <summary>Reads what <see cref="Save"/> wrote. Call once the ships are loaded.</summary>
        public void Load(ConfigNode scenario)
        {
            ConfigNode node = scenario != null ? scenario.GetNode(NodeName) : null;
            if (node == null) return;

            node.TryGetValue("acceleration", ref _gText);
            node.TryGetValue("altitude", ref _altitudeText);
            node.TryGetValue("turnTime", ref _turnText);
            node.TryGetValue("alarmLead", ref _leadText);
            node.TryGetValue("keepCorrecting", ref _keepCorrecting);
            node.TryGetValue("holdThrust", ref _holdThrust);
            node.TryGetValue("easeFlip", ref _easeFlip);
            node.TryGetValue("guide", ref _guide);
            node.TryGetValue("stockAlarm", ref _stockAlarm);
            node.TryGetValue("kerbalAlarm", ref _kerbalAlarm);
            if (!node.HasValue("plan") || !node.HasNode("DESTINATION")) return;

            try
            {
                ITargetable destination = new ProtoTargetInfo(node.GetNode("DESTINATION")).FindTarget();
                CelestialBody body = TargetBody(destination);
                TransferPlan plan = body != null ? TransferPlan.FromText(node.GetValue("plan"), body.gravParameter) : null;
                if (plan == null)
                {
                    _status = "Could not restore the saved plan. Press Plan again.";
                    return;
                }

                _plan = plan;
                _planVessel = new Guid(node.GetValue("vessel"));
                node.TryGetValue("fromBelow", ref _planFromBelow);
                _destination = destination;
                _destinationVessel = destination.GetVessel();
                _planTarget = NameOf(destination);
                _site = LandingSite.Load(node.GetNode("SITE"), body);
                _pickedSite = _site;
                Vessel ship = FlightGlobals.ActiveVessel;
                if (destination is CelestialBody && ship != null && (_site != null || IsAround(ship, body))) _picked = body;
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
            if (!_holdThrust || state.mainThrottle <= 0f || !HasPlanFor(_throttled)) return;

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

            if (now < _plan.StartTime - EarlyStart || now > _plan.ArrivalTime + CutTime) return;
            if (now >= _plan.ArrivalTime)
            {
                state.mainThrottle = 0f;
                FlightInputHandler.state.mainThrottle = 0f;
                return;
            }

            state.mainThrottle = Mathf.Max(0.01f, (float)PlannedThrottle(_throttled, now));
        }

        private static double ClimbThrottle(Vessel vessel)
        {
            double full = FullAcceleration(vessel, true);
            double wanted = Ascent.Accel(vessel.srfSpeed, vessel.atmDensity, vessel.graviticAcceleration.magnitude, full);
            return full > 0.0 ? wanted / full : 1.0;
        }

        /// <summary>None while the ship is still turning toward the thrust wanted.</summary>
        private double DescentThrottle(Vessel vessel)
        {
            double height;
            double full = FullAcceleration(vessel, true);
            Vector3d thrust = _site.DescentThrust(vessel, full, out height);
            bool aligned = Vector3d.Angle(thrust, vessel.ReferenceTransform.up) < Descent.MostError * 180.0 / Math.PI;
            return full > 0.0 && aligned ? Math.Min(1.0, thrust.magnitude / full) : 0.0;
        }

        private double PlannedThrottle(Vessel vessel, double time)
        {
            if (IsDescending(time)) return DescentThrottle(vessel);
            if (_planFromBelow && _holdThrust) return ClimbThrottle(vessel);
            double full = FullAcceleration(vessel, false);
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

            _gText = Field("Full thrust in space (G)", _gText);
            DrawEngines();
            _altitudeText = Field("Orbit altitude (km)", _altitudeText);
            GUILayout.Label("Target: " + TargetName());
            DrawBodiesAround();
            DrawSite();
            _showOptions = GUILayout.Toggle(_showOptions, "Show options");
            if (_showOptions) DrawOptions();

            if (_task == null)
            {
                if (GUILayout.Button("Plan"))
                {
                    _engage = true;
                    _newPlan = true;
                    Plan(() => Start(Target(), TargetSite()));
                }
            }
            else if (GUILayout.Button("Cancel"))
            {
                Cancel();
            }

            if (HasPlanFor(FlightGlobals.ActiveVessel))
            {
                double now = Planetarium.GetUniversalTime();
                GUILayout.Label("Plan for: " + Label(_planTarget, _site));
                DrawPointer();
                GUILayout.Label(IsGuiding()
                    ? "Set SAS to Target to follow the burn."
                    : "The target marker is not showing the burn.");
                GUILayout.Label(string.Format("Throttle: {0:P0}", PlannedThrottle(FlightGlobals.ActiveVessel, now)));

                if (IsDescending(now))
                {
                    DrawDescent();
                }
                else
                {
                    DrawTrip(now);
                }
            }

            GUILayout.Label(_status, GUI.skin.box);

            GUILayout.EndVertical();
            if (Event.current.type == EventType.Repaint) _typing = GUI.GetNameOfFocusedControl().StartsWith(FieldPrefix);
            GUI.DragWindow();
        }

        private void DrawOptions()
        {
            _turnText = Field("Time to turn around (s)", _turnText);
            _keepCorrecting = GUILayout.Toggle(_keepCorrecting, "Keep correcting the plan while burning");
            _holdThrust = GUILayout.Toggle(_holdThrust, "Hold the planned thrust while burning");
            if (_holdThrust) _easeFlip = GUILayout.Toggle(_easeFlip, "Throttle down while flipping");
            bool guide = GUILayout.Toggle(_guide, "Point the target marker along the burn");
            if (guide && !_guide) _engage = true;
            _guide = guide;
            DrawAlarms();
        }

        private void DrawTrip(double now)
        {
            // Not once burning: each correction is a new plan, which starts from there.
            if (now < _plan.StartTime)
            {
                GUILayout.Label((_planFromBelow ? "Climb for: " : "Burn starts in: ") + FormatDuration(_plan.StartTime - now));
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

            GUILayout.Label("Arrival in: " + FormatDuration(_plan.ArrivalTime - now));
            GUILayout.Label(string.Format("Δv: {0:F1} m/s", _plan.DeltaV));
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
            _site.DescentThrust(vessel, FullAcceleration(vessel, true), out height);
            GUILayout.Label(string.Format("Height: {0:N0} m", height));
            GUILayout.Label(string.Format("Falling at: {0:F1} m/s", -vessel.verticalSpeed));
            GUILayout.Label(string.Format("Site: {0:N0} m away", _site.DistanceFrom(vessel)));
        }

        /// <summary>Buttons for the bodies that KSP does not accept as a target: the one orbited and its parents.</summary>
        private void DrawBodiesAround()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (vessel == null) return;

            GUILayout.BeginHorizontal();
            GUILayout.Label("Or orbit:", GUILayout.Width(70f));
            for (CelestialBody body = vessel.mainBody; HasParent(body); body = body.referenceBody)
            {
                if (GUILayout.Button(NameOf(body)) && !(IsGuiding() && _site == null && ReferenceEquals(Destination(), body)))
                {
                    _picked = body;
                    _pickedSite = null;
                    FlightGlobals.fetch.SetVesselTarget(null, true);
                }
            }

            GUILayout.EndHorizontal();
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
                FlipAlarms.Update(clock, vessel, wanted && _plan != null ? _plan.FlipTime : null, lead, create);
            }
            catch (Exception e)
            {
                Debug.LogException(e);
                _status = "Could not set the alarm in " + clock.Name + ". See KSP.log.";
            }
        }

        private void DrawEngines()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            double gees = vessel != null ? FullAcceleration(vessel, false) / StandardGravity : 0.0;
            GUILayout.BeginHorizontal();
            GUILayout.Label(string.Format("Engines in vacuum: {0:F2} G", gees), GUILayout.Width(220f));
            if (GUILayout.Button("Use") && gees > 0.0) _gText = gees.ToString("F2");
            GUILayout.EndHorizontal();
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

        /// <summary>
        /// Full-throttle acceleration from the running engines, or from the next stage when none is running,
        /// as on the pad (m/s²).
        /// </summary>
        /// <param name="here">In the air around the ship, instead of in vacuum.</param>
        private static double FullAcceleration(Vessel vessel, bool here)
        {
            double running = 0.0;
            double next = 0.0;
            foreach (Part part in vessel.parts)
            {
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    double thrust = engine.maxThrust * engine.thrustPercentage / 100.0;
                    if (here) thrust *= engine.atmosphereCurve.Evaluate((float)vessel.staticPressurekPa / 101.325f) / engine.atmosphereCurve.Evaluate(0f);
                    if (engine.EngineIgnited && !engine.flameout) running += thrust;
                    else if (part.inverseStage == vessel.currentStage - 1) next += thrust;
                }
            }

            // Thrust is in kN and mass in tonnes, which gives m/s².
            double mass = vessel.GetTotalMass();
            return mass > 0.0 ? (running > 0.0 ? running : next) / mass : 0.0;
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
            if (IsGuiding()) return _site;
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
        private string Start(ITargetable target, LandingSite site)
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            if (vessel == null || target == null) return "Need an active vessel and a target.";

            double gees;
            if (!double.TryParse(_gText, out gees) || !(gees > 0.0) || double.IsInfinity(gees)) return "Acceleration must be a positive number of G.";

            double now = Planetarium.GetUniversalTime();
            var system = new SystemSnapshot(now);
            SystemBody shipBody = system[vessel.orbit.referenceBody];
            CelestialBody home = vessel.orbit.referenceBody;
            Vector3d fromCentre = vessel.GetWorldPos3D() - home.position;
            bool below = vessel.LandedOrSplashed || fromCentre.magnitude < shipBody.KeepOutRadius;

            double start;
            double wait = 0.0;
            ITrajectory ship;
            if (below)
            {
                // Plan from the point above, once the ship has climbed out of the air. On the ground, that
                // point turns with the body, and up to one day of waiting finds the best launch time.
                double height = fromCentre.magnitude;
                double handover = shipBody.KeepOutRadius + HandoverMargin;
                double climbSpeed = vessel.LandedOrSplashed ? ClimbSpeed : Math.Max(ClimbSpeed, vessel.verticalSpeed);
                start = now + (handover - height) / climbSpeed;
                if (vessel.LandedOrSplashed)
                {
                    double rate = LandingSite.SpinRate(home, vessel.GetWorldPos3D());
                    ship = LandingSite.TurningPoint(home, vessel.GetWorldPos3D(), handover, now);
                    wait = rate != 0.0 ? 2.0 * Math.PI / Math.Abs(rate) : 0.0;
                }
                else
                {
                    ship = new FixedState(new State(handover * SystemSnapshot.FromWorld(fromCentre.normalized), SystemSnapshot.StateOf(vessel.orbit, now).Velocity));
                }
            }
            else
            {
                // During a burn, plan from here. Otherwise coast up to one revolution to a better start.
                start = IsBurning(vessel) ? now : now + StartDelay;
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
            }

            double accel = PlannedAccel(gees);
            int threads = Math.Max(1, Environment.ProcessorCount / 2);
            var cancel = new CancellationTokenSource();
            Func<TransferPlan> solve;

            var body = target as CelestialBody;
            if (site != null)
            {
                if (!body.hasSolidSurface) return "There is no ground to land on.";
                if (accel < LandingThrust * body.GeeASL * StandardGravity) return "The engines are too weak to land there.";

                SystemBody targetBody = system[body];
                ITrajectory hover = site.HoverPoint(targetBody.KeepOutRadius + HandoverMargin, now);
                solve = () => TransferPlanner.ToRendezvous(
                    ship, shipBody, start, wait, targetBody, hover, system.Bodies, accel, threads, cancel.Token);
            }
            else if (body != null)
            {
                SystemBody targetBody = system[body];
                if (targetBody.Parent == null) return "Pick a planet, a moon or a vessel.";

                double altitude;
                if (!double.TryParse(_altitudeText, out altitude)) return "Orbit altitude must be a number of km.";
                double radius = body.Radius + 1000.0 * altitude;
                if (!(radius > targetBody.KeepOutRadius))
                {
                    return string.Format("Orbit altitude must be above {0:F0} km.", (targetBody.KeepOutRadius - body.Radius) / 1000.0);
                }

                if (!(radius < body.sphereOfInfluence))
                {
                    return string.Format("Orbit altitude must be below {0:F0} km.", (body.sphereOfInfluence - body.Radius) / 1000.0);
                }

                solve = () => TransferPlanner.ToOrbit(
                    ship, shipBody, start, wait, targetBody, radius, system.Bodies, accel, threads, cancel.Token);
            }
            else
            {
                Vessel targetVessel = target.GetVessel();
                if (targetVessel == null || targetVessel.LandedOrSplashed) return "The target must be in orbit.";
                if (!(targetVessel.orbit.eccentricity < 1.0)) return "The target is on an escape path.";

                SystemBody targetBody = system[targetVessel.orbit.referenceBody];
                KeplerOrbit targetOrbit = SystemSnapshot.Copy(targetVessel.orbit, now);
                solve = () => TransferPlanner.ToRendezvous(
                    ship, shipBody, start, wait, targetBody, targetOrbit, system.Bodies, accel, threads, cancel.Token);
            }

            if (_plan != null && (_planVessel != vessel.id || _planTarget != NameOf(target) || !SameSite(site, _site)))
            {
                _plan = null;
                UpdateAlarms(false);
            }

            _planTarget = NameOf(target);
            _site = site;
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

        private static double PlannedAccel(double gees) => TransferPlanner.ThrustShare * gees * StandardGravity;

        /// <summary>Starts correcting the current plan from where the ship is. Same results as <see cref="Start"/>.</summary>
        private string StartCorrection()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            ITargetable target = Destination();
            CelestialBody body = TargetBody(target);
            if (body == null) return "The target is gone.";

            double gees;
            if (!double.TryParse(_gText, out gees) || !(gees > 0.0) || double.IsInfinity(gees)) return "Acceleration must be a positive number of G.";

            double now = Planetarium.GetUniversalTime();
            var system = new SystemSnapshot(now);
            TransferPlan plan = _plan;
            ITrajectory arrival = plan.Arrival;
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

            State ship = SystemSnapshot.StateOf(vessel.orbit, now);
            SystemBody shipBody = system[vessel.orbit.referenceBody];
            SystemBody targetBody = system[body];
            double turnTime = TurnTime();
            _cancel = new CancellationTokenSource();
            _taskFromBelow = false;
            _correcting = true;
            _task = Task.Run(
                () => TransferPlanner.Correct(plan, ship, shipBody, now, targetBody, arrival, system.Bodies, PlannedAccel(gees), turnTime),
                _cancel.Token);
            return null;
        }

        private void Finish()
        {
            Task<TransferPlan> task = _task;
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
                _status = _correcting ? "Could not correct the plan. Holding the last one." : "Every path found hits a body. Try another orbit or more thrust.";
            }
            else
            {
                _plan = task.Result;
                _planFromBelow = _taskFromBelow;
                _status = _correcting ? "On course." : "Plan ready. Point at the target marker on the navball.";
                UpdateAlarms(_newPlan);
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
