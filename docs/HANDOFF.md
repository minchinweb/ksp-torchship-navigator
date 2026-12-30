# Handoff

Written 2026-12-27, updated 2026-12-29 for the first release. Read this first, then [STATUS.md](STATUS.md) for detail. [DESIGN.md](DESIGN.md) is the original plan and is out of date in places.

## Where things stand

The goal is a KSP 1.12.5 mod that plans and flies constant-acceleration ("brachistochrone") burns: thrust all the way, flip near the middle, arrive at matching speed.

- **Solver** (`src/`, plain C#): works. All 216 tests passed in the last full run.
- **Mod** (`mod/`): builds with no warnings and flies in KSP. See "Tested in KSP" below for what has and has not been checked there.
- **Autopilot**: partly. SAS in Target mode follows the burn, and the mod sets the thrust, also in the climb, the flip and the landing. The user sets SAS to Target, and opens the throttle to start.

## Getting the code

The branch is `master`.

```powershell
gh repo clone MinchinWeb/ksp-torchship-navigator
```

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
dotnet build mod/TorchshipNavigator -c Release -p:KspDevCopy=D:\some-other-copy
```

Without KSP's DLLs the mod cannot be compiled, so avoid editing `mod/` there. The mod compiles `src/BrachistochroneSolver/*.cs` directly, as C# 7.3 for .NET Framework 4.7.2. Keep solver code to that, or the mod will break unnoticed.

## Finding your way around

| File | Role |
|---|---|
| `src/.../TransferPlanner.cs` | Entry point: `ToOrbit` and `ToRendezvous`. Searches departures and arrivals |
| `src/.../GuidedBurnSolver.cs` | The fast solver, 20 to 30 ms a burn. Used by the planner |
| `src/.../NBodyBurnSolver.cs` | The slow, exact solver. Kept as the reference for quality |
| `src/.../ThrustArc.cs` | Closed-form thrust. Needed because the flip can take less than one step |
| `src/.../Spiral.cs` | Spirals out of and into orbit, for weak engines |
| `src/.../Ascent.cs` | Pointing and speed during the climb, and a launch site that turns with its planet |
| `src/.../Climb.cs` | Simulates a climb and plans launches |
| `src/.../Staging.cs`, `FuelBudget.cs` | Thrust to plan with, from stages and fuel |
| `src/.../Descent.cs` | Steers a landing, from rest above the site to touchdown |
| `src/.../KeplerOrbit.cs`, `SystemBody.cs` | Thread-safe copies of KSP's orbits and bodies |
| `mod/.../PlannerWindow.cs` | The window, background planning, corrections, guidance |
| `mod/.../Rocket.cs` | Reads engines, stages and fuel from KSP |
| `mod/.../LandingSite.cs` | The waypoint to land at, and the ship's height above the ground |
| `mod/.../SystemSnapshot.cs` | Copies KSP's state. The y and z axes are swapped between world and orbit coordinates |
| `mod/.../BurnTarget.cs` | Stand-in target along the burn, so SAS can follow it |
| `mod/.../MapMarkers.cs` | Burn line and destination on the map |
| `mod/.../FlipAlarms.cs` | Flip alarms in the stock clock and Kerbal Alarm Clock |
| `tests/FlightTest/` | Plugin that flies a trip in KSP by itself and logs it. See [INTERSTELLAR.md](INTERSTELLAR.md) |

`TransferPlannerTests.cs` has the stock bodies' data and `Fly`, which re-flies a plan independently. Start there for any simulation.

## What to do next without KSP

In this order. Each ends in a test.

1. Done: launch, coast and landing are now one plan, flown in KSP. Trips to moons of other planets still take two plans.
2. **A curved entry** (a "reverse J-turn") for landings with air, now that arriving while falling has been flown. The planner would need air.
3. **Stand-off distance** for vessel targets, which plans now meet exactly. *Check:* never closer than the chosen distance.
4. **Spirals to a vessel**, for weak engines. The spiral must end where the vessel is at that time. *Check:* a 0.1 G rendezvous in low Kerbin orbit from the Mun.

Later, or with KSP: autopilot, planned path on the map, search for the best departure day.

## Suspected bugs, not confirmed

- **`pqsController.radiusMax`** is assumed to be the highest terrain. If it is far higher, low orbits are refused.

## Tested in KSP

2026-12-28, stock 1.12.5 plus Kerbal Alarm Clock, the stock "Kerbal 2" ship (10 G) with infinite fuel, burns at 4x physics warp.

| Trip | Asked for | Reached |
|---|---|---|
| Low Kerbin orbit to the Mun, 1 G, 35 min | 100 km | 99.99 x 101.45 km |
| Mun orbit to Minmus, 3 G, 41 min | 100 km | 99.97 x 101.69 km |
| Minmus orbit to Kerbin, 9 G, 25 min | 100 km | 99.61 x 109.47 km (about 7 m/s off) |
| Launch pad to the Mun's surface, 9 G, 16 min | waypoint | 11 m away, then 1 m with the fixes since |
| The Mun's surface to the launch pad, 9 G, 16 min | waypoint | 81 m away, then 3 m with the fixes since |
| Launch pad to low Kerbin orbit, 9 G, 4 min, no warp | 100 km | 99.22 x 100.07 km, by a long detour west |
| Launch pad to low Kerbin orbit, stock Kerbal X, no cheats, staged by hand | 100 km | 99.87 x 100.00 km, with 3.1 km/s left |
| From there to the Mun with a coast, 7.5 h, no cheats | 100 km | 99.14 x 99.84 km, with 2.0 km/s left |
| From there to the Mun's surface, no cheats | waypoint | 3 m away, with 0.2 km/s left |
| Launch pad to the Mun's surface from one plan, Kerbal X, no cheats, 8.3 h | waypoint | 1 m away, with 0.24 km/s left |
| Launch pad to Duna orbit, Kerbal X, no cheats, 227 days of waiting and 270 of coasting | 100 km | 99.61 x 100.81 km, with 1.37 km/s left |
| Low Kerbin orbit to the Mun, 1 G, 35 min, burning in 10x to 50x time warp | 100 km | 100.00 x 100.45 km |
| Low Kerbin orbit to Duna, one burn of 28.7 h at 0.67 G, up to 332 km/s, no fuel cheat, up to 1,000x | 100 km | 100.00 x 100.14 km |
| From there to Ike, 6 G, 7.5 min, in 10x | 100 km | 99.71 x 100.92 km |
| Kettle Test, 5,000 km up, to a ship in low Kerbin orbit, 1.5 G, 22 min | meet it | 5 m away at 0.7 m/s |
| Kettle Test, low Kerbin orbit to the Mun at 0.03 G | 100 km | 100.00 x 100.01 km |
| Kettle Test, 300 km up, to the ground at KSC, falling at 700 m/s on arrival above it | waypoint | 1 m away, at 1.5 m/s |

- Works: planning (under 5 s), SAS following the burn and the flip, throttling down in the flip, holding thrust, corrections, cutting the engine, map markers, both alarm clocks, a plan surviving a restart of KSP, the "Or orbit" buttons, corrections with the target marker unticked, picking a landing site in Waypoint Manager 2.8.1, climbing and landing.
- The trips to and from the ground had the heat cheat on, because the engine overheats when it burns for 15 minutes. The climb alone was also flown without it, on a flat path, and nothing was lost. Landing on Kerbin was not.
- The final orbit is less exact with strong engines at 4x warp, where one physics step is 7 m/s at 9 G. Without warp it was fine. Drop to 1x before arriving.
- The "Or orbit" button did nothing while a landing on the same body was planned. Fixed, but the fix has not been tried in KSP.
- Not tested: step 7 and the rest of step 10 below, waiting on the pad for 10 minutes, deleting an alarm by hand, sloping ground.
- **Trips to another star: flown in KSP**, up to one light-year and 1.8 times the speed of light, landing on a moon there. See [INTERSTELLAR.md](INTERSTELLAR.md), also for a bug that hangs KSP on such trips, and for a plugin that flies a test trip by itself.
- The Kerbal X launch dropped three pairs of boosters. The planner read the engines again each time and stayed on target. It needed 3.5 km/s in all.
- Not flown since they were built: launches to the Mun planned from a simulated climb.
- KSP refuses to save while the ship accelerates, so only saving before the burn can be tested.
- KSP drops a target that the ship orbits, directly or through moons and planets (`FlightGlobals`, decompiled). So "Target" says none after arrival, and Kerbin cannot be KSP's target from Mun orbit. The planner remembers its own destination, and has "Or orbit" buttons for those bodies.

The launch button in the pad dialog only took clicks near its upper left corner (1020, 188 in a 1456-wide screenshot). Driving KSP by mouse: the first click after switching to its window is lost, and toolbar buttons need the button held about 0.4 s, as does everything on the launch pad, where frames are slow. Closing Waypoint Manager with its X leaves its toolbar button pressed, so opening it again takes two presses. The fuel cheat is off again after each restart.

## Release work (2026-12-29)

- The mod is now **Torchship Navigator**. Its folder, assembly and save data changed name. The solver is still `BrachistochroneSolver`.
- **Air weakens engines.** A landing used to be accepted by the thrust in vacuum. The Kettle keeps 1% of its thrust at Kerbin's sea level, was accepted, and could not have stopped. Now the last stage's thrust in the air at the site counts (`Rocket.LastStageShareAt`), also while descending (`Rocket.DescentAcceleration`). For the Kerbin landing in the table, the engine was patched to keep 90%.
- **A heavy ship with weak reaction wheels lands badly.** The 1,500 t ark with six large wheels hung 20° off the wanted heading, where the engine stays off (`Descent.MostError`), and hit the ground at 8 m/s, 66 m off. Without the engine it has no gimbal to turn with. Not fixed.
- **Weak engines:** 66 of 873 corrections failed around the flip on the 0.03 G trip. The old plan held, and the arrival was exact. Not looked into.
- **VAB planner:** works out the fuel of very efficient engines, for which KSP gives 0. For the ark 17,523 km/s, as the rocket equation gives.
- **KSPedia:** `KSPediaPages` adds the chapter, `packaging/kspedia/draw.ps1` draws the pages.

- **The normal, modded KSP:** tested from the release zip, with 38 other entries in GameData, among them Kopernicus, Outer Planets, RemoteTech, Kerbal Engineer and Trajectories. New sandbox, crewed Kerbal X from low Kerbin orbit to the Mun, stages dropped during the burns: 100.06 x 100.51 km. The mod threw no exceptions.
- **"Could not work out the rest of the trip" near the Mun: fixed.** For the last 50 minutes before its sphere of influence every new plan failed, because it had to be in a set place at a set second. Now the present path is followed to where it really enters (`CoastPlanner.Drift`). Test: `Continue_WorksUpToTheEdge`, with 31 to 39 failures per trip before in the cases logged, and none now. Flown in KSP with the release zip, Kerbal X to the Mun: 99.83 x 100.07 km, and the message never showed.
- **To another star with the release zip:** the drives project flew a 1,392 t Cauldron ship from 10,000 km above Kerbin to Gurdamma at Debdeb, 2.55e14 m in 569.5 days: 99.98 x 100.02 km. 4 of 15,668 corrections failed, all at the flip. No hang.
- **Fixed after 1.0.0, throttle:** it froze while time warp slowed down, because KSP's `CurrentRateIndex` is 0 again at once. Kettle Test, 5,000 km up, to the Mun at 3.2 G in 100x: 98 x 129 km before, 99.99 x 100.22 km after.
- **Fixed after 1.0.0, high orbits:** from 5,000 km above Kerbin, `CoastPlanner` often found no trip to the Mun. It searched one turn of the ship, not until both stand the same way again, and `TryAim` swung back and forth for slow arrivals, or gave up when a step overshot. Flown in KSP: crewed Kerbal X from 5,000 km up to the Mun, 99.10 x 99.44 km. From 8,400 km up, close to the Mun's sphere of influence, it still often finds none.
- **The burn panel (1.1):** `BurnPanel` draws it, `PlannerWindow.DrawPanel` fills it, and `BurnProgress` in the solver remembers where the burn began, as each correction is a new plan that starts at the ship. Hidden with a maneuver node, inside the ship and with F2. BetterBurnTime writes where KSP has its own burn texts, so the panel goes above any text there and stays there. Flown with it to a landing on the Mun, at interface scales 1 and 0.8: 102 checks, no overlap.
- **A flat battery:** a probe with one battery ran flat on a 23 h coast and missed its last burn. The panel now warns, but nothing does before the coast.
- **The window's messages (1.1):** `ShownStatus` replaces "On course." while the ship burns more than 5 degrees off. It says "Flipping." for up to a minute after the flip: a 1,500 t ship took about 30 s. Flown: Kettle Test from the Mun to Kerbin, 100.00 x 100.33 km, and the 1,500 t ark to the Mun, 100.00 x 100.20 km. What it does not change: from a 100 km orbit the same ship (0.06 G, slow to turn) burned 15 to 41 degrees off, as each correction moved the wanted heading on.

### Making a release

1. Set the version in `TorchshipNavigator.csproj`, `TorchshipNavigator.version`, the `KSPAssembly` line in `TorchshipNavigatorAddon.cs` and `CHANGELOG.md`.
2. `dotnet build mod/TorchshipNavigator -c Release -t:ReleaseZip`
3. Make a GitHub release tagged `v1.0.0` with the zip. CKAN finds later releases by itself. `packaging/TorchshipNavigator.netkan` is the draft for the first submission.

## Earlier work (2026-12-28)

Burn, coast, burn (`CoastPlanner`, `Conic`) and the trip planner in the VAB (`EditorPlanner`, `TripEstimate`) are built, tested (205 tests pass) and committed.

- **VAB window: checked in KSP.** For a stock Kerbal X, a Mun landing and return: needs 7,325 m/s with the engines resting, has 6,757.
- **Trips with coasts: flown in KSP.** Kerbal X, low Kerbin orbit to the Mun on its own fuel, with staging in the middle of the first burn: 99.14 x 99.84 km for 100 asked. The first attempt failed: KSP closed the throttle in time warp, staging left the burn 50 m/s short, and the correction after it failed without a word. All fixed, with tests.
- At the edge of the Mun's sphere of influence the plan once jumped to 2,740 m/s and then recovered. It now keeps the old plan in such a case. Seen working in KSP: the plan held, and a good one came back inside the sphere.
- **Landing while already falling: flown in KSP.** The same Kerbal X, from Mun orbit, with the thrust limited to 0.23 G by its fuel: 3 m from the waypoint, planned at 1,859 m/s and used 1,803, with 224 left. The last 5 km took about 35 s.
- **One plan from the pad to the Mun's surface: flown in KSP.** Plan pressed once, SAS set to Target once, throttle opened once, stages dropped by hand. Each step planned the next. The first estimate was 5,295 m/s, with the landing at its cheapest (about 760). The landing itself was planned at 1,876, because it uses what fuel is left to be quicker.
- Saved in mid-coast, KSP restarted, loaded: the steps, the site and the opened throttle came back, and the landing step was planned as before. SAS must be set to Target again.
- **Coasts between planets: flown in KSP.** The Kerbal X to Duna. Pressing Plan took a minute, now about 15 s. The planner waited 1,153 days to save some 40 m/s, now it takes the first good window. At 100,000x the mid-course correction was skipped each time, so the mod now leaves high warp before it plans one (that last fix has not been flown). Outside Duna's sphere of influence the rest of the trip could not be planned for the last days. Inside it could.
- **Burning in time warp: flown in KSP** with [Background Thrust](https://github.com/Phantomical/BackgroundThrust) 0.6.12 (needs Module Manager and HarmonyKSP, all now in the test copy). Kerbal 2 with infinite fuel, low Kerbin orbit to the Mun at 1 G: 100.00 x 100.45 km for 100 asked, burning at 10x to 50x. The mod points the ship at KSP's target when SAS is on Target, which is our stand-in. It reads the throttle straight from the ship, because KSP does not call `OnFlyByWire` in time warp, so `HoldInWarp` sets it. Time warp stops before the start, the flip and the arrival. It must be off for the flip: if the target swings more than 90° in one step, Background Thrust locks the heading. Background Thrust also stores the heading of the moment when the game is saved outside of time warp, and uses it in the next warp even if SAS has been changed. The ship then burned 42° off. `ReadSasAgain` asks for a fresh one, and the same save then flew right. Persistent Thrust is recognised by name but was not tried: its latest version is for KSP 1.11.
- **A whole brachistochrone to another planet: flown in KSP** with the "Kettle" fusion torch from the drives project (`C:\Code\ksp-brachistochrone-drive`), two water tanks and six large reaction wheels, put in orbit by cheat. Planned 678 km/s, used 678. Craft: `Kettle Test` in the test save. Engines with two modes are read by the mode selected. Overburn also worked in warp, but that flight had the wrong heading for a while and ended at 45 x 147 km around Ike, so it is not yet shown to arrive well.
- A probe needs a core with SAS level 3 to hold Target, such as the RC-L01. After typing in KSP's debug window, click outside it, or it keeps the keyboard.
- Small things seen: a burn that never rests starts as soon as the throttle opens, up to 30 s early, and time warp is only slowed before burns of trips with coasts.
- Test save: `navtest`. Its quicksave is the Kettle ship around Ike with 32 km/s. Copy `quicksave.sfs` over `persistent.sfs` to start there.
- Driving KSP: mod toolbar buttons sometimes need a double-click, and buttons in the VAB a press of over a second.

## Checklist for KSP

Use the clean copy `KSP-dev-stock\`, never the user's modded install. The user has allowed launching it, and adding mods to it. Look for exceptions in `KSP.log` after each step.

1. The toolbar button opens the window, on the pad and in orbit.
2. In low Kerbin orbit, target the Mun and plan. Note the time taken: KSP's older runtime may be slower than the 0.1 to 3 s in the tests.
3. The pink target marker matches the pitch and heading in the window. SAS in Target mode turns to it.
4. The map's burn line and destination marker line up with the ship and the Mun.
5. Fly the burn with corrections and thrust holding on. The throttle follows the window, and closes on arrival. The arrival time stays steady and the ship ends in the requested orbit.
6. On the pad: the pointer starts straight up. Wait 10 minutes without pressing Plan: the direction must stay fixed against the stars. It drifted until plans were put in fixed axes.
7. In orbit around the Sun: "Burn direction" stays the target. KSP drops targets there unless they report an orbit driver, which `BurnTarget` works around.
8. Tick each flip alarm. It appears in that clock, moves when a correction moves the flip, stops time warp when due, and stays gone if deleted. Kerbal Alarm Clock 3.14 is in the clean copy for this.
9. Save before a burn, then load. The plan, the target and the marker come back.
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
