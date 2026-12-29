using System;
using System.Collections.Generic;
using System.Linq;
using BrachistochroneSolver;

namespace BrachistochroneNavigator
{
    /// <summary>What the ship's engines, stages and fuel can do.</summary>
    public static class Rocket
    {
        /// <summary>
        /// Full-throttle acceleration from the running engines, or from the next stage when none is running,
        /// as on the pad (m/s²).
        /// </summary>
        /// <param name="here">In the air around the ship, instead of in vacuum.</param>
        public static double FullAcceleration(Vessel vessel, bool here)
        {
            double running = 0.0;
            double next = 0.0;
            foreach (Part part in vessel.parts)
            {
                // An engine with two modes has a module for each, of which one counts.
                MultiModeEngine modes = part.FindModuleImplementing<MultiModeEngine>();
                string mode = modes == null ? null : modes.runningPrimary ? modes.primaryEngineID : modes.secondaryEngineID;
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    if (mode != null && engine.engineID != mode) continue;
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

        /// <summary>
        /// Stages in the order they burn, from KSP's own Δv figures. The first is as strong as the engines are
        /// now. Without those figures, the present engines with no end of fuel.
        /// </summary>
        public static List<Stage> Stages(Vessel vessel)
        {
            double now = FullAcceleration(vessel, false);
            List<Stage> stages = CheatOptions.InfinitePropellant ? new List<Stage>() : Stages(vessel.VesselDeltaV);
            if (stages.Count > 0 && now > 0.0) stages[0] = new Stage(now, stages[0].DeltaV);
            if (stages.Count == 0 && now > 0.0) stages.Add(new Stage(now, double.PositiveInfinity));
            return stages;
        }

        /// <summary>Stages that can burn, first to last, from KSP's figures. Also for a ship in the editor.</summary>
        public static List<Stage> Stages(VesselDeltaV known)
        {
            var stages = new List<Stage>();
            if (known != null && known.IsReady)
            {
                foreach (DeltaVStageInfo stage in known.OperatingStageInfo.OrderByDescending(s => s.stage))
                {
                    if (!(stage.deltaVinVac > 0f) || !(stage.startMass > 0f)) continue;
                    stages.Add(new Stage(stage.thrustVac / (double)stage.startMass, stage.deltaVinVac));
                }
            }

            return stages;
        }
    }
}
