using System;
using System.Collections.Generic;
using System.Linq;
using BrachistochroneSolver;

namespace TorchshipNavigator
{
    /// <summary>What the ship's engines, stages and fuel can do.</summary>
    public static class Rocket
    {
        /// <summary>
        /// Full-throttle acceleration from the running engines, or from the next stage when none is running,
        /// as on the pad (m/s²).
        /// </summary>
        /// <param name="here">In the air around the ship, instead of in vacuum.</param>
        public static double FullAcceleration(Vessel vessel, bool here) => AccelerationAt(vessel, here ? vessel.staticPressurekPa : 0.0);

        /// <summary>
        /// Full-throttle acceleration to count on for the rest of a descent (m/s²): what the engines give here, or on the
        /// ground when that is less. Air weakens engines, so braking planned with today's thrust would start too late.
        /// </summary>
        public static double DescentAcceleration(Vessel vessel, double groundPressure) =>
            AccelerationAt(vessel, Math.Max(groundPressure, vessel.staticPressurekPa));

        private static double AccelerationAt(Vessel vessel, double pressure)
        {
            double thrust = Engines(vessel).Sum(e => ShareAt(e, pressure) * Thrust(e));

            // Thrust is in kN and mass in tonnes, which gives m/s².
            double mass = vessel.GetTotalMass();
            return mass > 0.0 ? thrust / mass : 0.0;
        }

        private static double Thrust(ModuleEngines engine) => engine.maxThrust * engine.thrustPercentage / 100.0;

        /// <summary>Share of its vacuum thrust that an engine has in air.</summary>
        /// <param name="pressure">In kPa.</param>
        private static double ShareAt(ModuleEngines engine, double pressure) =>
            pressure > 0.0 ? engine.atmosphereCurve.Evaluate((float)(pressure / 101.325)) / engine.atmosphereCurve.Evaluate(0f) : 1.0;

        private static double ShareAt(IEnumerable<ModuleEngines> engines, double pressure)
        {
            List<ModuleEngines> all = engines.ToList();
            double vacuum = all.Sum(e => Thrust(e));
            return vacuum > 0.0 ? all.Sum(e => ShareAt(e, pressure) * Thrust(e)) / vacuum : 1.0;
        }

        /// <summary>
        /// Share of their vacuum thrust that the engines of the last stage have in air. The ship lands on those. Solid
        /// boosters do not count, because they cannot be throttled.
        /// </summary>
        /// <param name="pressure">In kPa.</param>
        public static double LastStageShareAt(Vessel vessel, double pressure)
        {
            List<ModuleEngines> engines = vessel.FindPartModulesImplementing<ModuleEngines>().Where(e => IsSelected(e) && !e.throttleLocked).ToList();
            if (engines.Count == 0) return 1.0;
            int last = engines.Min(e => e.part.inverseStage);
            return ShareAt(engines.Where(e => e.part.inverseStage == last), pressure);
        }

        /// <summary>The running engines, or those of the next stage when none is running.</summary>
        private static List<ModuleEngines> Engines(Vessel vessel)
        {
            var running = new List<ModuleEngines>();
            var next = new List<ModuleEngines>();
            foreach (Part part in vessel.parts)
            {
                foreach (ModuleEngines engine in part.FindModulesImplementing<ModuleEngines>())
                {
                    if (!IsSelected(engine)) continue;
                    if (engine.EngineIgnited && !engine.flameout) running.Add(engine);
                    else if (part.inverseStage == vessel.currentStage - 1) next.Add(engine);
                }
            }

            return running.Any(e => Thrust(e) > 0.0) ? running : next;
        }

        /// <summary>Whether this is the mode in use. An engine with two modes has a module for each, of which one counts.</summary>
        private static bool IsSelected(ModuleEngines engine)
        {
            MultiModeEngine modes = engine.part.FindModuleImplementing<MultiModeEngine>();
            return modes == null || engine.engineID == (modes.runningPrimary ? modes.primaryEngineID : modes.secondaryEngineID);
        }

        /// <summary>What engines can do with the fuel they reach, in vacuum (m/s). 0 when unknown.</summary>
        /// <param name="mass">Of the ship with that fuel (t).</param>
        /// <param name="reach">Units of a propellant that an engine reaches.</param>
        private static double DeltaV(IEnumerable<ModuleEngines> engines, double mass, Func<ModuleEngines, Propellant, double> reach)
        {
            double thrust = 0.0;
            double flow = 0.0;
            var use = new Dictionary<int, double>(); // Units per second.
            var left = new Dictionary<int, double>();
            foreach (ModuleEngines engine in engines)
            {
                double burned = Thrust(engine) / (engine.atmosphereCurve.Evaluate(0f) * engine.g); // Tonnes per second.
                double mixture = engine.propellants.Sum(p => (double)p.ratio * PartResourceLibrary.Instance.GetDefinition(p.id).density);
                if (!(burned > 0.0) || !(mixture > 0.0)) continue;
                thrust += Thrust(engine);
                flow += burned;
                foreach (Propellant p in engine.propellants.Where(p => PartResourceLibrary.Instance.GetDefinition(p.id).density > 0f))
                {
                    double before;
                    use.TryGetValue(p.id, out before);
                    use[p.id] = before + burned * p.ratio / mixture;
                    left[p.id] = Math.Max(reach(engine, p), left.ContainsKey(p.id) ? left[p.id] : 0.0);
                }
            }

            if (!(flow > 0.0)) return 0.0;
            double time = use.Where(u => u.Value > 0.0).Min(u => left[u.Key] / u.Value);
            return thrust / flow * Math.Log(mass / (mass - time * flow));
        }

        private static double Reach(ModuleEngines engine, Propellant propellant)
        {
            double amount;
            double most;
            engine.part.GetConnectedResourceTotals(propellant.id, propellant.GetFlowMode(), out amount, out most);
            return amount;
        }

        private static IEnumerable<ModuleEngines> Engines(DeltaVStageInfo stage)
        {
            List<DeltaVEngineInfo> known = stage.enginesActiveInStage.Count > 0 ? stage.enginesActiveInStage : stage.enginesInStage;
            return known.Select(e => e.engine).Where(IsSelected);
        }

        /// <summary>
        /// Δv of a stage for which KSP gives 0, as it does for engines that need very little fuel (m/s). Takes all the
        /// fuel on board during the stage, also from tanks that the engines may not reach.
        /// </summary>
        private static double DeltaV(DeltaVStageInfo stage)
        {
            return DeltaV(Engines(stage), stage.startMass, (engine, propellant) =>
                stage.parts.SelectMany(p => p.part.Resources).Where(r => r.info.id == propellant.id && r.flowState).Sum(r => r.amount));
        }

        /// <summary>
        /// Stages in the order they burn, from KSP's own Δv figures. The first is as strong as the engines are
        /// now. Without figures, the present engines with the fuel that they reach, or without end when that is not known.
        /// </summary>
        public static List<Stage> Stages(Vessel vessel)
        {
            double now = FullAcceleration(vessel, false);
            List<Stage> stages = CheatOptions.InfinitePropellant ? new List<Stage>() : Stages(vessel.VesselDeltaV);
            if (stages.Count > 0 && now > 0.0) stages[0] = new Stage(now, stages[0].DeltaV);
            if (stages.Count == 0 && now > 0.0)
            {
                double known = CheatOptions.InfinitePropellant ? 0.0 : DeltaV(Engines(vessel), vessel.GetTotalMass(), Reach);
                stages.Add(new Stage(now, known > 0.0 ? known : double.PositiveInfinity));
            }

            return stages;
        }

        /// <summary>Stages that can burn, first to last, from KSP's figures. Also for a ship in the editor.</summary>
        /// <param name="pressure">Of the air to give the thrust in (kPa). The Δv is always that in vacuum.</param>
        public static List<Stage> Stages(VesselDeltaV known, double pressure = 0.0)
        {
            var stages = new List<Stage>();
            if (known != null && known.IsReady)
            {
                foreach (DeltaVStageInfo stage in known.OperatingStageInfo.OrderByDescending(s => s.stage))
                {
                    if (!(stage.startMass > 0f) || !(stage.thrustVac > 0f)) continue;
                    double deltaV = stage.deltaVinVac > 0f ? stage.deltaVinVac : DeltaV(stage);
                    if (deltaV > 0.0) stages.Add(new Stage(ShareAt(Engines(stage), pressure) * stage.thrustVac / stage.startMass, deltaV));
                }
            }

            return stages;
        }
    }
}
