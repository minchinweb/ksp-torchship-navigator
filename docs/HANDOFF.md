# Handoff: picking this up without KSP

Written 2026-12-27, for a new session that has only this repository. Read this first, then [STATUS.md](STATUS.md) for detail. [DESIGN.md](DESIGN.md) is the original plan and is out of date in places.

## Where things stand

The goal is a KSP 1.12.5 mod that plans and flies constant-acceleration ("brachistochrone") burns: thrust all the way, flip near the middle, arrive at matching speed.

- **Solver** (`src/`, plain C#): works. All 91 tests passed in the last full run.
- **Mod** (`mod/`): builds with no warnings. **It has never been loaded in KSP.** Treat everything in `mod/` as unproven.
- **Autopilot**: partly. SAS in Target mode should follow the burn, and the mod holds the planned thrust. The user starts the burn.

## Getting the code

The repository had no remote when this was written, so it existed only at `D:\Code\ksp-brachistochrone-nav`. To move it, make a single file that holds all history:

```powershell
git -C D:\Code\ksp-brachistochrone-nav bundle create D:\Code\ksp-brachistochrone-nav.bundle --all
```

On the other computer, `git clone -b master ksp-brachistochrone-nav.bundle`.

## What runs without KSP

| Part | Needs |
|---|---|
| Solver and tests | .NET 8 SDK only |
| Building the mod | The DLLs in KSP's `KSP_x64_Data\Managed` |
| Running the mod | KSP 1.12.5 |

```powershell
dotnet test tests/BrachistochroneSolver.Tests -c Release
```

Always use `-c Release`. Debug is about ten times slower. The planner and arrival-search tests take about 20 s each and use many threads, so run those two groups one after the other for steady timings.

To build the mod against a KSP copy somewhere else (this also copies the DLL into that copy's `GameData`):

```powershell
dotnet build mod/BrachistochroneNavigator -c Release -p:KspDevCopy=D:\KSP-dev-stock
```

Without KSP's DLLs the mod cannot be compiled, so avoid editing `mod/` there. The mod compiles `src/BrachistochroneSolver/*.cs` directly, as C# 7.3 for .NET Framework 4.7.2. Keep solver code to that, or the mod will break unnoticed.

## Finding your way around

| File | Role |
|---|---|
| `src/.../TransferPlanner.cs` | Entry point: `ToOrbit` and `ToRendezvous`. Searches departures and arrivals |
| `src/.../GuidedBurnSolver.cs` | The fast solver, 20 to 30 ms a burn. Used by the planner |
| `src/.../NBodyBurnSolver.cs` | The slow, exact solver. Kept as the reference for quality |
| `src/.../ThrustArc.cs` | Closed-form thrust. Needed because the flip can take less than one step |
| `src/.../Ascent.cs` | Pointing during the climb, and a launch site that turns with its planet |
| `src/.../KeplerOrbit.cs`, `SystemBody.cs` | Thread-safe copies of KSP's orbits and bodies |
| `mod/.../PlannerWindow.cs` | The window, background planning, corrections, guidance |
| `mod/.../SystemSnapshot.cs` | Copies KSP's state. The y and z axes are swapped between world and orbit coordinates |
| `mod/.../BurnTarget.cs` | Stand-in target along the burn, so SAS can follow it |
| `mod/.../MapMarkers.cs` | Burn line and destination on the map |
| `mod/.../FlipAlarms.cs` | Flip alarms in the stock clock and Kerbal Alarm Clock |

`TransferPlannerTests.cs` has the stock bodies' data and `Fly`, which re-flies a plan independently. Start there for any simulation.

## What to do next without KSP

In this order. Each ends in a test.

1. **Low thrust from low orbit.** At 0.1 G the plan misses by hundreds of km, because the ship must spiral out. Proposed: thrust along the direction of travel until nearly free of the planet, then use the planner, and the reverse on arrival. *Check:* 0.1 G from low Kerbin orbit reaches Laythe orbit in `FlightSimulation`.
2. **Simulate the climb.** `FlightSimulation` starts above the air. Add drag and weak sea-level thrust, and follow `Ascent.Direction`. *Check:* a trip from the pad reaches the Mun.
3. **Stand-off distance** for vessel targets, which plans now meet exactly. *Check:* never closer than the chosen distance.

Later, or with KSP: autopilot, planned path on the map, landing (`Landing.cs` exists, but the mod does not use it), search for the best departure day.

## Suspected bugs, not confirmed

- **`pqsController.radiusMax`** is assumed to be the highest terrain. If it is far higher, low orbits are refused.

## First test in KSP

Use a clean copy, never the user's modded install. Ask before launching KSP. Look for exceptions in `KSP.log` after each step.

1. The toolbar button opens the window, on the pad and in orbit.
2. In low Kerbin orbit, target the Mun and plan. Note the time taken: KSP's older runtime may be slower than the 0.1 to 3 s in the tests.
3. The pink target marker matches the pitch and heading in the window. SAS in Target mode turns to it.
4. The map's burn line and destination marker line up with the ship and the Mun.
5. Fly the burn with corrections and thrust holding on. The throttle follows the window, and closes on arrival. The arrival time stays steady and the ship ends in the requested orbit.
6. On the pad: the pointer starts straight up. Wait 10 minutes without pressing Plan: the direction must stay fixed against the stars. It drifted until plans were put in fixed axes.
7. In orbit around the Sun: "Burn direction" stays the target. KSP drops targets there unless they report an orbit driver, which `BurnTarget` works around.
8. Tick each flip alarm. It appears in that clock, moves when a correction moves the flip, stops time warp when due, and stays gone if deleted. Kerbal Alarm Clock has to be added to the clean copy for this.
9. Save before and during a burn, then load. The plan, the target and the marker come back.
10. Unticking the box, arriving, and switching ships each give the right target back.

## Lessons already paid for

- **Never correct with a new search.** Keep the arrival point. See "Corrections during the burn" in STATUS.md.
- **Do not retry the exact solver from low orbit.** Shooting from both ends and gentler gravity ramps failed, and the rewrite made other cases worse.
- **Check body constants.** Jool's μ was once 100 times too big and cost a lot of time.
- **Prove that a test for a bug fails on the old code.** The first two tests for the suborbital bug passed with the bug still there.
- **Lookup tables** were considered and are not needed at the present speed.

## How the user likes to work

- Commit directly on `master`. Subjects start with 🤖.
- Notes go in `docs/`, not the root.
- Touch only what the task needs. State a short plan with a check for each step.
- A good direction now, corrected later, beats an exact answer that arrives late.
