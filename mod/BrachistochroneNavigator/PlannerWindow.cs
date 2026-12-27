using System;
using BrachistochroneSolver;
using UnityEngine;

namespace BrachistochroneNavigator
{
    /// <summary>
    /// IMGUI planner window. Plans a burn from the active vessel to the selected target
    /// (in the same parent system) and shows burn time, arrival time, and Δv.
    /// Execution and node creation are not implemented yet.
    /// </summary>
    public sealed class PlannerWindow
    {
        private const int WindowId = 731104;
        private const double StandardGravity = 9.80665;

        private Rect _windowRect = new Rect(120f, 120f, 340f, 230f);
        private string _gText = "1.0";
        private string _status = "Pick a target, then press Plan.";

        private bool _hasPlan;
        private double _burnTime;
        private double _arrivalTime;
        private double _deltaV;
        private bool _converged;

        public bool Visible { get; set; }

        public void Draw()
        {
            if (!Visible) return;
            _windowRect = GUILayout.Window(WindowId, _windowRect, DrawContents, "Brachistochrone Planner");
        }

        private void DrawContents(int id)
        {
            GUILayout.BeginVertical();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Max accel (G)", GUILayout.Width(110f));
            _gText = GUILayout.TextField(_gText, GUILayout.Width(80f));
            GUILayout.EndHorizontal();

            GUILayout.Label("Target: " + TargetName());

            if (GUILayout.Button("Plan"))
            {
                Plan();
            }

            if (_hasPlan)
            {
                GUILayout.Label("Burn time: " + FormatDuration(_burnTime));
                GUILayout.Label("Arrival in: " + FormatDuration(_arrivalTime - Planetarium.GetUniversalTime()));
                GUILayout.Label(string.Format("Δv: {0:F1} m/s", _deltaV));
                if (!_converged)
                {
                    GUILayout.Label("Plan did not converge.");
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

        private static string TargetName()
        {
            ITargetable target = FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;
            return target != null ? target.GetName() : "none";
        }

        private void Plan()
        {
            _hasPlan = false;

            Vessel vessel = FlightGlobals.ActiveVessel;
            ITargetable target = FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;
            if (vessel == null || target == null)
            {
                _status = "Need an active vessel and a target.";
                return;
            }

            Orbit targetOrbit = target.GetOrbit();
            if (targetOrbit == null || targetOrbit.referenceBody != vessel.orbit.referenceBody)
            {
                _status = "Target must orbit the same body as the vessel.";
                return;
            }

            double gees;
            if (!double.TryParse(_gText, out gees) || gees <= 0.0)
            {
                _status = "Acceleration must be a positive number of G.";
                return;
            }

            double now = Planetarium.GetUniversalTime();
            Vector3d p = vessel.orbit.getRelativePositionAtUT(now);
            Vector3d v = vessel.orbit.getOrbitalVelocityAtUT(now);
            var ship = new State(new Vec3(p.x, p.y, p.z), new Vec3(v.x, v.y, v.z));

            Arrival3DSolution solution = ArrivalSolver3D.Solve(
                ship,
                now,
                new OrbitTrajectory(targetOrbit),
                gees * StandardGravity);

            _converged = solution.Converged;
            if (!solution.Converged)
            {
                _status = "No solution found for this target and acceleration.";
                return;
            }

            _hasPlan = true;
            _burnTime = solution.Burn.TotalTime;
            _arrivalTime = solution.ArrivalTime;
            // At full thrust the burn spends a·T of Δv in total (no coast during the flip).
            _deltaV = gees * StandardGravity * _burnTime;
            _status = "Plan ready. Creating nodes and executing are next.";
        }

        private static string FormatDuration(double seconds)
        {
            if (double.IsNaN(seconds) || double.IsInfinity(seconds)) return "n/a";
            var span = TimeSpan.FromSeconds(Math.Max(0.0, seconds));
            return span.Days + "d " + span.Hours + "h " + span.Minutes + "m " + span.Seconds + "s";
        }
    }
}
