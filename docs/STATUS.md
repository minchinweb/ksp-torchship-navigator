# Status: brachistochrone burns in KSP

Last updated: with trips to another star ([INTERSTELLAR.md](INTERSTELLAR.md)), on `master`. New here? Start with [HANDOFF.md](HANDOFF.md).

## Summary

- The solver can plan constant-thrust, time-optimal burns: 1-D, 3-D gravity-free, moving targets, and N-body with the Sun, planets and moons on their real orbits.
- Mun to the Jool sphere-of-influence edge converges, and re-solving that leg from a perturbed state converges too.
- Jool to Laythe's 600 km parking orbit converges as one continuous burn, about 8.6 to 8.8 hours, for the four orbit phases tested.
- `ArrivalPhaseSearch` picks the fastest arrival point on the orbit whose path stays out of Jool, Laythe and their atmospheres. It takes about 4 s in a Release build on 12 threads.
- `TransferPlanner` plans between any two orbits in a star system, from 0.05 to 150 G in the tests, in about 0.1 to 3 s on 6 threads. It uses `GuidedBurnSolver`, not the exact solver.
- The KSP mod uses `TransferPlanner` in the background and can keep correcting during a burn. It has flown in game; see [HANDOFF.md](HANDOFF.md) for what has been checked.

## What works (tests in `tests/BrachistochroneSolver.Tests`)

| Area | Status |
|---|---|
| 1-D brachistochrone with flip window | Done, tested |
| 3-D gravity-free rest-to-rest solver | Done, tested (collinear case uses the 1-D closed form) |
| Moving-target arrival (1-D and 3-D) | Done, tested |
| Frame conversion, moon-to-moon 3-D plan | Done, tested |
| Landing ignition profile, hover point | Done, tested, not used by the mod |
| Descent to a landing site (`Descent`) | Done, tested with air, side force and turning ground; flown in game |
| Climb through the air (`Ascent`) | Done, tested with drag; flown in game |
| N-body costate shooting (`NBodyBurnSolver`) | Done for the cases below |
| Mun to Jool sphere-of-influence edge (stage one) | Converges, about 2.04 days, under 100 m error |
| Re-solve of stage one from a perturbed state, after leaving Kerbin's sphere of influence | Converges, errors about 5 m (1 km and 10 km start errors) |
| Jool sphere-of-influence edge to Laythe parking orbit (stage two) | Converges, under 1 m and 0.001 m/s when re-flown at 8 times the steps |

Last full run: all 216 tests passed, with `-c Release`. A Debug build is about ten times slower.

## Stage two: what was wrong

Target: a point on Laythe's 600 km circular orbit (radius 1.1×10⁶ m), matched in position and velocity at arrival, with the burn running through it.

An earlier version of this note blamed the seed. There were four problems, and the seed was the smallest:

1. **The flip was not resolved.** The approach is nearly along one line, so the thrust flips in seconds, less than one 15 s RK4 step. This alone gave a 1,500 km miss with no gravity. `ThrustArc` now integrates the thrust in closed form.
2. **The Jacobian was too crude.** The error of one-sided differences was larger than the problem's smallest singular value, so Newton stalled. `NewtonSolver` now uses central differences.
3. **The gravity ramp went on after failed steps.** It now only continues from a converged step, and halves the step on failure.
4. **The seed ignored the target's turning.** It now uses the target's position and velocity at arrival.

The tests also had wrong constants: Jool's μ was 100 times too big (now 2.8253×10¹⁴), and Laythe's was 2.943×10¹² (now 1.962×10¹²). Both new values match the bodies' surface gravity (0.8 g).

### Limits

- **`NBodyBurnSolver` alone does not check for collisions.** At some arrival phases its path goes through Laythe. Use `ArrivalPhaseSearch` with a `KeepOut` per body.
- The search tries 24 phases and refines around the fastest. Only the arrival phase is free: the start time and state are fixed.
- Phases are solved in parallel, so trajectories must be safe to call from several threads. The mod copies KSP's orbits into `KeplerOrbit` for this.
- Solutions are not proven to be the global fastest.

## The fast planner

A ship that is always thrusting can correct on the way, so a good direction now beats an exact answer later.

- **Method.** `GuidedBurnSolver` works like the Shuttle's Powered Explicit Guidance (PEG): solve the burn without gravity, fly that through gravity, move the aim point by the miss, repeat. Broyden's method makes it settle in about 10 rounds, 20 to 30 ms.
- **Cost.** In the four stage-two cases it is 0 to 8 s slower than the optimum over 31,000 s.
- **Why not the exact solver.** `NBodyBurnSolver` fails when both ends are close to a planet, such as low Kerbin orbit to Laythe, after about 20 s. Meeting in the middle from both ends did not fix that and was dropped. It is kept as the reference for how good the fast plans are.
- **Search.** 12 departure points in one revolution times 12 arrival points. The earliest arrival that stays clear of every body wins. For orbits, on burns shorter than one turn of the target orbit, two more rounds then look closer around that arrival point, to less than 1°: 12 points are 370 km apart in low Kerbin orbit, which made a launch there fly west first and cost 4.4 to 6.2 km/s. It now takes 3.5.
- **Tables.** Precalculated tables for the stock system are possible, but not needed at this speed, and would not cover modded planets. They may suit a search for the best departure day.

Background: [Shuttle PEG at NASA](https://ntrs.nasa.gov/citations/19740024190), [survey of low-thrust methods](https://www.mdpi.com/2226-4310/8/3/88).

## Corrections during the burn

`CorrectionTests` flies whole trips in `FlightSimulation`, with things the planner does not know: gravity from one body at a time as in KSP, 20% of the mass burned, a limited turn rate, and a delay while planning. All 17 trips, 0.05 to 150 G, end within about 1 m and 0.1 m/s, with the thrust down or up during the flip.

The first version failed badly. Each correction searched again, so the arrival point kept jumping and the ship hovered near the Mun for hours. What works:

- **Keep the arrival point.** `TransferPlanner.Correct` solves one burn to `TransferPlan.Arrival`, in a few ms. Only when a body is in the way there, and any point of the orbit will do, it takes the nearest free point.
- **Vary the thrust after the flip.** `GuidedBurnSolver.SolveBraking` makes direction and strength both free. At fixed strength, the only way to fix a braking distance is to flip again.
- **Keep thrust in reserve.** Plans use 95% of full thrust (`TransferPlanner.ThrustShare`), which costs about 2.5% in time.
- **Follow the planned thrust.** At full throttle all the way, the simulated ship crashed. The mod's "Hold the planned thrust" does this. It never starts a burn, and cuts the engines on arrival.
- **Start the flip early**, by half the time the ship takes to turn.
- **Throttle down while flipping**, to 5% until within 15° of the new direction. It costs no time, because thrust during a turn adds nothing along the path, and saves up to 2.7% of the fuel (50 G, slow turn). Not to zero: a ship that steers by its engine could then never finish the turn.
- **Start from the last plan's path.** It says roughly what gravity will do. Without it, weak engines often found no solution.
- **When a correction fails, hold the last plan.** Up to 7% fail before the flip at 0.05 G, without harm: those trips still end on target.

## Landing

The burn ends over the site, 1 km above the highest terrain or the air (`LandingSite.HoverPoint`), already falling at `Descent.EntrySpeed`. Ending at rest took minutes longer. The planner treats that point like a vessel to meet. Then `Descent.Thrust` steers from what the ship measures, with no plan:

- **Fall, then brake.** There is a wanted speed for each height, using 60% of full thrust. The braking term must scale with the actual speed over the wanted one: with the full amount, a 10 G ship hovers at 30 m for ever.
- **Fall slower while off to the side.** In air, a ship that leans toward the site is pushed away from it by its hull and fins. The first landing at the launch pad stood off by 81 m for that reason. The simulated side force was fitted to that flight and gave 79.9 m. With the rule, 3 m.
- **Steering must not lift more than gravity takes back**, or a ship leaves Minmus.
- **The site** is KSP's active navigation waypoint. Waypoint Manager uses that too, so no reference to it is needed.
- **Limits.** Arrivals come nearly straight in, so a site on the far side has no path until the body turns. The search waits at most one turn of the ship's orbit or launch site. Slopes are not checked.

## Thrust, stages and fuel

- **Thrust** comes from the engines (`Rocket`). A typed figure is optional.
- **Stages.** `Staging.WeakestAccel` plans with the weakest stage the trip will reach, from KSP's own Δv figures, or the last one could not brake in time. The player stages. Corrections use what the engines give at that moment.
- **Fuel.** `FuelBudget.Strongest` lowers the thrust until the plan fits 95% of the fuel, less the estimated landing (`Descent.Cost`). Cost goes roughly as the square root of thrust: 1 G to the Mun takes 25.7 km/s in the test, 0.12 G takes 6.7. It takes 1 to 8 searches, up to about 15 s in KSP.

## Coasting

When the fuel does not cover a burn that never rests, or when the player asks, `CoastPlanner` plans a burn, a coast and a burn.

- **Search.** Sudden kicks between the bodies' centres first (`Lambert`), over departure time, travel time and arrival place. The best few are then aimed exactly, with KSP's rule that one body pulls at a time.
- **Burns.** Each kick becomes a burn that joins the coasting path at a set time, with `SolveBraking`. If it cannot catch up, as after staging, it only matches the speed (`SolveVelocity`).
- **On the way** (`CoastPlanner.Continue`) the rest is planned again after each burn, on entering another sphere of influence, and after two thirds of each coast. Corrections under 0.15 m/s wait. Close to the sphere of influence it coasts in first and corrects inside, when that is cheaper or nothing else works (`Drift`).
- **In the mod**, `PlannerWindow.FollowTrip` does that, slows time warp before burns, and opens the throttle for them once the player has opened it.
- **Departure.** The search prefers an earlier window that costs up to 5% more per round of windows. It leaves out burns all the way when the distance alone rules them out (`FuelBudget.IsHopeless`).
- **Trips in steps** (`PlannerWindow.StepTo`): launch into a low orbit, coast to an orbit around the destination, land. Each step is planned when the one before it is over. The cost shown is that of all the steps left, with the landing at its cheapest.
- **Burns in time warp**, with the mod Background Thrust: `PlannerWindow.HoldInWarp` sets the throttle, and `SlowWarp` stops time warp before the start, the flip and the arrival.
- **Before launch**, `TripEstimate` and the window in the VAB and SPH (`EditorPlanner`) add up a trip's parts.

## Climbing

- **Into orbit around the same body** (`Climb.ToOrbit`) it is a usual launch: climb along the orbit, idle once the ship will coast up to it, then `TransferPlanner.Insert`, the cheapest single burn with thrust and direction free. A burn that never rests had to fly the wrong way round to use itself up.
- **To anywhere else** (`Climb.Away`) the climb is simulated first, and the burn planned from where it ends.
- **Turn.** `Ascent.Direction` goes from straight up toward the plan, 56° at a quarter of the way, measured from the ground and not from the sea. Turning sooner tipped ships of 1.3 to 1.5 G over. `Ascent.Nose` also holds the nose up while the ship is too slow to coast to the top.
- **Speed.** `Ascent.Accel` keeps the air pressure below 20 kPa, and heating (√density · speed³) below a limit. At full throttle, the first launch tumbled at 5 km.
- **Nose.** `Ascent.Steady` keeps it within 5° of the path at 20 kPa, more at less pressure.

## Saving

`TorchshipScenario` puts the settings, the plan and the real target in the save file. Only one plan is kept, for one ship. Plans are in KSP's fixed axes (`Planetarium.Zup`), because its working axes turn with the ground when the ship is low.

## Known shortcuts in the shipped path

- **Weak engines spiral.** When no direct burn works, `TransferPlanner` adds a `Spiral`: out along the direction of travel until thrust is twice gravity, and the same in reverse on arrival. Corrections keep the ship on it. Tested at 0.05 and 0.1 G. Weaker engines may need a spiral wider than the body's sphere of influence, which is not checked.
- **Trips with a launch or a landing stop in orbit in between.** One plan covers all the steps. A moon of another planet still needs two plans.
- **No spirals to a vessel.** Meeting a ship in low orbit with a weak engine still gives a rough plan.
- **Gravity differs a little from KSP.** The planner lets the bodies on the way pull all the time. KSP switches between them at spheres of influence. Corrections should absorb this.
- **Arrival orbits** are circular, in the plane and direction of the target's own orbit.
- **Vessel targets** are met exactly, at zero relative speed. There is no stand-off distance.
- **The planned climb is rough.** It has a guess at the drag, and the thrust at the start of it. New plans every 5 s on the way up make up for that.
- There is no Execute button yet. The user steers by the pitch and heading in the window, or lets SAS do it (next point).
- **The burn direction is KSP's target.** `BurnTarget` is a stand-in target 1,000 km away along the burn, so the pink target marker shows it and SAS in Target mode follows it. The window remembers the real target and puts it back on arrival or when the box is unticked. Meanwhile KSP shows no approach markers for the real target. `MapMarkers` draws the burn direction and the real target on the map instead.
- `BurnTarget` must report the ship's own orbit. KSP drops a target without an orbit driver while the ship orbits the Sun.
- **Flip alarms.** `FlipAlarms` sets one alarm per ship, a chosen time before the middle of the flip, in the stock alarm clock, Kerbal Alarm Clock, or both. Corrections move it. An alarm the user deletes stays deleted until the next press of Plan. Kerbal Alarm Clock is reached by reflection.
- **No maneuver node for the flip.** A node is a sudden change of speed followed by coasting. The engines never stop here, so a node would draw a wrong orbit and count the wrong Δv.
- Still to check in KSP: `pqsController.radiusMax` as the terrain height, and that SAS follows `BurnTarget` around the Sun. [HANDOFF.md](HANDOFF.md) lists what has been checked.

## Milestones

| Milestone | State |
|---|---|
| 1-D solver with flip window | Done |
| Moving-target arrival | Done |
| 3-D gravity-free solver | Done |
| Frames, moon-to-moon, landing profile | Done |
| KSP glue and raw UI | Done, flown in game |
| Re-planning during burn | Done, flown in game |
| N-body solver: stage one (Mun to Jool) | Done |
| N-body solver: stage two (Jool to Laythe orbit) | Done |
| Choose the arrival phase, avoiding collisions | Done |
| Landing at a waypoint | Done, flown in game: launch pad to the Mun and back |
| Pass-through to a moon | Not started |
| Inter-system planner in the mod | Built; flown only between moons and low Kerbin orbit |

## Decisions so far

- Development uses the clean copy `KSP-dev-stock\` in this repository (not tracked by git), not the live modded install.
- Double precision (`Vec3`). `System.Numerics.Vector3` is single precision and loses kilometres at KSP distances.
- The stock toolbar is the default.
- Staging is left to the player.
- Stage two ends in orbit or continues to landing or a moon. The burn is constant-thrust throughout; no coast or stop at intermediate points.

## Open questions

- Acceptable accuracy for the final orbit match (current test: 100 m, 0.1 m/s).
- How much re-planning is needed in flight, given the recalculation approach.

## Commits

| Commit | Content |
|---|---|
| `90372c3` | 1-D brachistochrone solver with flip window |
| `24b94b7` | Moving-target arrival solver |
| `822dde9` | Frame transforms, moon-to-moon solve, landing profile |
| `4e7524c` | 3-D time-optimal burn solver |
| `ca8025b` | Mod scaffold built against the clean 1.12.5 copy |
| `ffeff23` | 3-D moon-to-moon planning |
| `013675a` | Raw planner window and toolbar button |
| `daed2a2` | N-body costate solver; stage one converges |
| `2a2d521` | Re-solve test for stage one from a perturbed state |
| `24a3e70` | Stage-two three-leg test, failing |
| `c26d009` | Stage two solved as one continuous burn |
| `b18dd0d` | Arrival-phase search with keep-out spheres |
| `864c909` | Fast planner, used by the mod |
| `a6991a5` | Pointer, planning from the ground, suborbital fix |
| `e75f1b9` | Burn direction as KSP's target, for SAS |
| `0203d33` | Burn direction and destination on the map |
| `2c661e5` | Handoff note |
| `bf88e1a` | Flip time and flip alarms |
| `b019ea8` | Corrections that work, flight simulation, saved plans |
| (this commit) | Spirals for weak engines |

The first three commits do not carry the model attribution line; the user has not asked for them to be amended.
