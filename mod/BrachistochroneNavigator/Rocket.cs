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
            double thrust = 0.0;
            foreach (ModuleEngines engine in Engines(vessel))
            {
                double share = here ? engine.atmosphereCurve.Evaluate((float)vessel.staticPressurekPa / 101.325f) / engine.atmosphereCurve.Evaluate(0f) : 1.0;
                thrust += share * Thrust(engine);
            }

            // Thrust is in kN and mass in tonnes, which gives m/s².
            double mass = vessel.GetTotalMass();
            return mass > 0.0 ? thrust / mass : 0.0;
        }

        private static double Thrust(ModuleEngines engine) => engine.maxThrust * engine.thrustPercentage / 100.0;

        /// <summary>The running engines, or those of the next stage when none is running.</summary>
        private static List<ModuleEngines> Engines(Vessel vessel)
        {
            var running = new List<ModuleEngines>();
            var next = new List<ModuleEngines>();
            foreach (Part part in vessel.parts)
            {
                // An engine with two modes has a module for each, of which one counts.
                MultiModeEngine modes = part.FindModuleImplementing<MultiModeEngine>();
                string mode = modes == null ? null : modes.runningPrimary ? modes.primaryEngineID : modes.secondaryEngineID;
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    if (mode != null && engine.engineID != mode) continue;
                    if (engine.EngineIgnited && !engine.flameout) running.Add(engine);
                    else if (part.inverseStage == vessel.currentStage - 1) next.Add(engine);
                }
            }

            return running.Any(e => Thrust(e) > 0.0) ? running : next;
        }

        /// <summary>What the present engines can still do with the fuel they reach, in vacuum (m/s). 0 when unknown.</summary>
        private static double DeltaV(Vessel vessel)
        {
            double thrust = 0.0;
            double flow = 0.0;
            var use = new Dictionary<int, double>(); // Units per second.
            var left = new Dictionary<int, double>();
            foreach (ModuleEngines engine in Engines(vessel))
            {
                double burned = Thrust(engine) / (engine.atmosphereCurve.Evaluate(0f) * engine.g); // Tonnes per second.
                double mixture = engine.propellants.Sum(p => (double)p.ratio * PartResourceLibrary.Instance.GetDefinition(p.id).density);
                if (!(burned > 0.0) || !(mixture > 0.0)) continue;
                thrust += Thrust(engine);
                flow += burned;
                foreach (Propellant p in engine.propellants.Where(p => PartResourceLibrary.Instance.GetDefinition(p.id).density > 0f))
                {
                    double before;
                    double amount;
                    double most;
                    use.TryGetValue(p.id, out before);
                    use[p.id] = before + burned * p.ratio / mixture;
                    engine.part.GetConnectedResourceTotals(p.id, p.GetFlowMode(), out amount, out most);
                    left[p.id] = Math.Max(amount, left.ContainsKey(p.id) ? left[p.id] : 0.0);
                }
            }

            if (!(flow > 0.0)) return 0.0;
            double time = use.Where(u => u.Value > 0.0).Min(u => left[u.Key] / u.Value);
            double mass = vessel.GetTotalMass();
            return thrust / flow * Math.Log(mass / (mass - time * flow));
        }

        /// <summary>
        /// Stages in the order they burn, from KSP's own Δv figures. The first is as strong as the engines are
        /// now. KSP's figures are 0 for engines that need very little fuel. Then the present engines with the fuel that
        /// they reach, or without end when that is not known.
        /// </summary>
        public static List<Stage> Stages(Vessel vessel)
        {
            double now = FullAcceleration(vessel, false);
            List<Stage> stages = CheatOptions.InfinitePropellant ? new List<Stage>() : Stages(vessel.VesselDeltaV);
            if (stages.Count > 0 && now > 0.0) stages[0] = new Stage(now, stages[0].DeltaV);
            if (stages.Count == 0 && now > 0.0)
            {
                double known = CheatOptions.InfinitePropellant ? 0.0 : DeltaV(vessel);
                stages.Add(new Stage(now, known > 0.0 ? known : double.PositiveInfinity));
            }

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
