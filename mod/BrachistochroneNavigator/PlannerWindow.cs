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
    /// Execution and node creation are not implemented yet.
    /// </summary>
    public sealed class PlannerWindow
    {
        private const int WindowId = 731104;
        private const double StandardGravity = 9.80665;

        // Game time between pressing Plan and the earliest burn start, to leave time to solve and turn (s).
        private const double StartDelay = 30.0;

        // Game time between corrections during a burn: a share of the time left, within limits (s).
        private const double CorrectionShare = 0.005;
        private const double MinCorrectionInterval = 5.0;
        private const double MaxCorrectionInterval = 600.0;

        // Closer to arrival than this, a new plan would not finish in time to help (s).
        private const double LastCorrection = 15.0;

        private Rect _windowRect = new Rect(120f, 120f, 340f, 260f);
        private string _gText = "1.0";
        private string _altitudeText = "100";
        private string _status = "Pick a target, then press Plan.";
        private bool _keepCorrecting = true;

        private TransferPlan _plan;
        private string _planTarget;
        private Guid _planVessel;
        private double _plannedAt;
        private Task<TransferPlan> _task;
        private CancellationTokenSource _cancel;

        public bool Visible { get; set; }

        private static bool IsBurning(Vessel vessel) => vessel.ctrlState.mainThrottle > 0f && !vessel.LandedOrSplashed;

        public void Draw()
        {
            if (!Visible) return;
            _windowRect = GUILayout.Window(WindowId, _windowRect, DrawContents, "Brachistochrone Planner");
        }

        /// <summary>Collects a finished plan and starts corrections. Call once per frame, outside OnGUI.</summary>
        public void Update()
        {
            if (_task != null)
            {
                if (_task.IsCompleted) Finish();
                return;
            }

            Vessel vessel = FlightGlobals.ActiveVessel;
            if (!_keepCorrecting || _plan == null || vessel == null || vessel.id != _planVessel || !IsBurning(vessel)) return;

            double now = Planetarium.GetUniversalTime();
            double left = _plan.ArrivalTime - now;
            double interval = Math.Max(MinCorrectionInterval, Math.Min(MaxCorrectionInterval, CorrectionShare * left));
            if (now >= _plan.Burn.StartTime && left > LastCorrection && now - _plannedAt >= interval && TargetName() == _planTarget)
            {
                _plannedAt = now; // Also when it cannot start, so that it does not retry every frame.
                Plan();
            }
        }

        /// <summary>Stops any planning still running.</summary>
        public void Cancel()
        {
            if (_cancel != null) _cancel.Cancel();
        }

        private void DrawContents(int id)
        {
            GUILayout.BeginVertical();

            _gText = Field("Acceleration (G)", _gText);
            _altitudeText = Field("Orbit altitude (km)", _altitudeText);
            GUILayout.Label("Target: " + TargetName());
            _keepCorrecting = GUILayout.Toggle(_keepCorrecting, "Keep correcting the plan while burning");

            if (_task == null)
            {
                if (GUILayout.Button("Plan")) Plan();
            }
            else if (GUILayout.Button("Cancel"))
            {
                Cancel();
            }

            if (_plan != null)
            {
                double now = Planetarium.GetUniversalTime();
                GUILayout.Label("Plan for: " + _planTarget);
                GUILayout.Label(now < _plan.Burn.StartTime
                    ? "Burn starts in: " + FormatDuration(_plan.Burn.StartTime - now)
                    : "Burn started: " + FormatDuration(now - _plan.Burn.StartTime) + " ago");
                GUILayout.Label("Burn time: " + FormatDuration(_plan.Burn.TotalTime));
                GUILayout.Label("Arrival in: " + FormatDuration(_plan.ArrivalTime - now));
                GUILayout.Label(string.Format("Δv: {0:F1} m/s", _plan.DeltaV));
                GUILayout.Label(string.Format("Closest pass: {0:F0} km above the danger zone", _plan.Clearance / 1000.0));
                if (_plan.IsRough)
                {
                    GUILayout.Label(string.Format("Rough plan: misses by {0:N0} km. Correct on the way.", _plan.Burn.PositionError / 1000.0));
                }
            }

            GUILayout.Label(_status, GUI.skin.box);

            GUI.enabled = false;
            GUILayout.Button("Create nodes (not yet)");
            GUILayout.Button("Execute (not yet)");
            GUI.enabled = true;

            GUILayout.EndVertical();
            GUI.DragWindow();
        }

        private static string Field(string label, string value)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, GUILayout.Width(140f));
            string result = GUILayout.TextField(value, GUILayout.Width(80f));
            GUILayout.EndHorizontal();
            return result;
        }

        private static ITargetable Target() => FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;

        private static string TargetName()
        {
            ITargetable target = Target();
            return target != null ? target.GetDisplayName().LocalizeRemoveGender() : "none";
        }

        private void Plan()
        {
            try
            {
                string problem = Start();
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
        private string Start()
        {
            Vessel vessel = FlightGlobals.ActiveVessel;
            ITargetable target = Target();
            if (vessel == null || target == null) return "Need an active vessel and a target.";
            if (vessel.LandedOrSplashed) return "Take off and reach space first.";

            double gees;
            if (!double.TryParse(_gText, out gees) || !(gees > 0.0) || double.IsInfinity(gees)) return "Acceleration must be a positive number of G.";

            double now = Planetarium.GetUniversalTime();
            var system = new SystemSnapshot(now);
            SystemBody shipBody = system[vessel.orbit.referenceBody];
            if (vessel.orbit.getRelativePositionAtUT(now).magnitude < shipBody.KeepOutRadius)
            {
                return string.Format("Climb above {0:F0} km first.", (shipBody.KeepOutRadius - vessel.orbit.referenceBody.Radius) / 1000.0);
            }

            // During a burn, plan from here. Otherwise coast up to one revolution to a better start.
            double start = IsBurning(vessel) ? now : now + StartDelay;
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

            double accel = gees * StandardGravity;
            int threads = Math.Max(1, Environment.ProcessorCount / 2);
            var cancel = new CancellationTokenSource();
            Func<TransferPlan> solve;

            var body = target as CelestialBody;
            if (body != null)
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

            if (_plan != null && (_planVessel != vessel.id || _planTarget != TargetName())) _plan = null;
            _planTarget = TargetName();
            _planVessel = vessel.id;
            _plannedAt = now;
            _cancel = cancel;
            _task = Task.Run(solve, cancel.Token);
            _status = "Planning...";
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
                _status = "Every path found hits a body. Try another orbit or more thrust.";
            }
            else
            {
                _plan = task.Result;
                _status = "Plan ready. Creating nodes and executing are next.";
            }
        }

        private static string FormatDuration(double seconds)
        {
            if (double.IsNaN(seconds) || double.IsInfinity(seconds)) return "n/a";
            var span = TimeSpan.FromSeconds(Math.Max(0.0, seconds));
            return span.Days + "d " + span.Hours + "h " + span.Minutes + "m " + span.Seconds + "s";
        }

        /// <summary>A ship on an escape path, which only starts from one point.</summary>
        private sealed class FixedState : ITrajectory
        {
            private readonly State _state;

            public FixedState(State state)
            {
                _state = state;
            }

            public Vec3 PositionAt(double time) => _state.Position;

            public Vec3 VelocityAt(double time) => _state.Velocity;
        }
    }
}
