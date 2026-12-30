# Trips to another star

Tested 2026-12-29 in KSP 1.12.5 with the Grannus Expansion Pack 1.2.8. The target is a landing site on Belisama, a moon of Nodens, a planet of the star Grannus.

## Results

| | Near star | Far star |
|---|---|---|
| Distance | 1.28×10¹² m (as in the pack) | 9.6×10¹⁵ m (1 light-year) |
| Pressing Plan took | 1.5 s | 0.3 s |
| Trip in game time | 4.8 days | 416 days |
| Top speed | 5,800 km/s | 533,000 km/s (1.8 times light) |
| Fuel use | 1/100 of normal | 1/10,000 of normal |
| Mass, and acceleration at full thrust | 186 to 112 t, 3.2 to 5.3 G | 186 to 120 t, 3.2 to 4.9 G |
| Corrections | 1,381, none failed | 9,432, 3 failed |
| Landed | 6 m from the site | 1 m from the site |

Days are of 24 hours.

- **The first plan is quick, and the rest follows on the way.** The ship leaves on a plan made in a second or two. After that it plans again all the time, each in some milliseconds, for a moon that moves on meanwhile.
- **The ship held together.** Physics ran without time warp for 15 s at each of five points of the trip. All 12 parts stayed on, and no part moved more than 0.13 m. KSP keeps the ship at the centre of its world and takes its speed off everything else, so speed alone does not shake it.
- **KSP itself did hang**, on entering the far star's sphere of influence. See below.

### With the Ark engine, at 0.06 G

The engine is a placeholder part from the `ksp-brachistochrone-drive` project: 865 kN, Isp 1,060,000 s. The fuel use is the engine's own. The target is an orbit of Belisama 100 km up.

| | Near star | As far as Debdeb |
|---|---|---|
| Distance | 1.28×10¹² m | 1.63×10¹⁴ m |
| Pressing Plan took | 10 to 20 s | 26 s |
| Trip in game time | 36 days | 470 days |
| Top speed | 830 km/s | about 7,600 km/s |
| Mass | 1,515 to 1,290 t | 1,515 to 320 t |
| Corrections | 3,724, 33 failed | 10,534, 19 failed |
| End | orbit of 100.00 × 100.02 km | cut off by the test's time limit, 21 s and 10 m/s before the end |

- **Overheating** broke up the first flight: at 100x, the reaction wheel beside the engine went over its limit of 2,000 K. The flights in the table had damage from overheating switched off. The placeholder made about five times the heat meant for it (`heatProduction` 60, now 11). At 11 the wheel still fails, after some 18,600 s of burning at 100x. With four large stock radiators it levels off at 1,469 K and the engine at 2,006 K of 2,600.
- **The Kettle** burned 13,700 s at 100x with that damage on: the engine reached 982 K of 2,600, the tank beside it 743 K of 2,000, both still rising slowly. The Kettle trips above had the damage on as well.
- **Coasting** 2,000,000 s in warp at 2,419 km/s ended 30 km off a straight line of 4.8×10¹² m.
- **Saving and loading** at that speed changed it by less than 0.000001 m/s, and the plan was still there.
- **Pressing Plan is slower** for so weak an engine. Corrections still take some milliseconds each.

Not tested: speeds above 1.8 times light in KSP (the solver was, to about 7 light-years), larger ships, ships held together by docking ports, other planet packs, and Principia.

## KSP hangs when it enters a far star's sphere of influence

A bug in KSP, not in this mod. `UtilMath.ClampRadians` brings an angle into one turn by adding or taking off one turn at a time. KSP's maneuver tool calls it (`TransferMath.AlignmentTime`) at a new sphere of influence, also when the tool is closed. The angle grows with (star's orbit / target's orbit)^1.5. One light-year away it takes so many turns that KSP stops for good: it was still going after 8 minutes.

It happened in the same place twice, and not with the fix. Ways around it:

- [KSPCommunityFixes](https://github.com/KSPModdingLibs/KSPCommunityFixes) can switch the maneuver tool off, in KSP's settings menu. It leaves the tool on unless told otherwise, and does not mend the loop. That switch was not tried here.
- A patch for KSPCommunityFixes that mends the loop, `ClampRadiansFreeze`, is ready on a branch of the same name in a local clone, not yet offered to them. With it off KSP hung at the border, and with it on the ship flew through.
- [ProceduralGalaxies](https://github.com/KSPRehber/KSP-ProceduralGalaxies) mends the loop, but only as a part of that mod, which had no release on 2026-12-29.
- `ClampFix` in `tests/FlightTest/FlightTest.cs` mends it for these tests. The mod does not have it.

## What was wrong in the planner

- **Trial paths that end beside the moon.** Its pull threw them about by 1,000 km from one round to the next, so the solver did not settle. When the two ends are far apart, `GuidedBurnSolver` now flies one half forward from the ship and the other half backward from the target, and compares them in the middle.
- **A moon in the way.** On a long trip the arrival time slips by a minute or so, and the arrival point moves on around the moon. After a while the way there went through the moon, and each correction was refused. `TransferPlanner.Correct` now takes the nearest free point of the same orbit. Before: 129 of 1,392 corrections failed, and the ship arrived 26 to 34 minutes late.
- **Too much slack.** The miss a correction may leave grew with the distance, to millions of kilometres. It now also depends on the size of the target.
- **A landing site on the far side at arrival** had no plan. The mod now flies into orbit first and lands from there.
- **An arrival point that would not keep still.** Each round of the solver has another arrival time, and with it another point of the orbit around the moon. For weak engines it then did not settle: 3 of 4 corrections failed. Far out, `TransferPlanner.Correct` now keeps the point still beside the moon.
- **Weak engines near a star.** The star's pull matters nearly all the way, so the solver flew the path from the ship only, and corrections failed from 6.6×10¹⁰ m out. The ship then could not stop in time. When that does not settle, a correction is now tried again from both ends.
- **"Infinity" of fuel.** KSP reports 0 m/s for engines this efficient. `Rocket.Stages` then works out the Δv from the engines and tanks. The planner in the editor does not do that yet (`EditorPlanner.cs`).

## Doing it again

`tests/FlightTest` is a plugin that flies the trip by itself: it loads a save, puts the ship in low Kerbin orbit with full tanks, presses Plan, sets SAS to Target, opens the throttle and warps. It then closes KSP.

1. Copy `KSP-dev-stock` to `KSP-dev-interstellar`. Never use the modded Steam install.
2. Add to it, with CKAN or by hand: Kopernicus (release 244 here), ModularFlightIntegrator, KSPTextureLoader and Grannus Expansion Pack. Background Thrust, Module Manager and HarmonyKSP were there already.
3. `dotnet build tests/FlightTest -c Release` with KSP closed. This puts the mod, the plugin and `FuelPatch.cfg` (fuel use 1/100) in the copy.
4. Write `GameData/BrachistochroneFlightTest/PluginData/test.cfg`. Without it the plugin does nothing.
5. Start `KSP_x64.exe`. A trip takes 15 to 25 minutes.

```
name = near
save = navtest
file = quicksave
ship = Kettle Test
target = Belisama
latitude = 0
longitude = 45
mode = Overburn
physicsTime = 15
limit = 1700
```

- **Far star:** make an empty folder `GameData/FarStar`. It moves Grannus out, and cuts fuel use by another 100. Delete `GameData/ModuleManager.ConfigCache` each time you add or remove the folder.
- **Output**, beside `test.cfg`: `<name>.txt` (what happened), `<name>.csv` (every frame), `<name>-corrections.txt` (what each correction started from) and pictures.
- **From the middle of a trip:** `state = ` with what follows a `C` in the corrections file up to the second vector, and `plan = ` with what follows the `|`. Set `fuel` (0 to 1) to match the mass. Without `plan` the ship only coasts.
- **Another ship:** `craft = Ark Test.craft` launches a craft file from beside `test.cfg`, and `startAltitude` (km) puts it in orbit. The launch takes the clock from `persistent.sfs`, so copy `quicksave.sfs` over that first.
- **`physicsAt`** lists the points of the trip (0 to 1) to leave warp at, and `warps` the highest warp to use after each. `reloadAt = 2` coasts in warp at the second one, saves, loads, compares, and ends there.
- **`bothModes = True`** burns 10 s in each engine mode first, for thrust and fuel use. `ignoreHeat = True` switches off damage from overheating.
- **`heat = True`** notes the temperature of each part every 1,000 s. `endAt = 2` ends at the second point of `physicsAt`, and `infinitePower = True` keeps radiators running. Radiators open by themselves.
- **Other tests:** `targetShipAt = Kerbin` meets a ship in orbit there. `thrust = 2` limits the engines (%). `editor = A.craft; B.craft` opens craft in the VAB and makes an estimate. `kspedia = True` turns the KSPedia pages. `newSandbox = True` with a new name for `save` starts a new game, `crew = True` puts a crew aboard, `stage = True` drops empty stages, and `saveAtEnd = True` saves.
- **The burn panel:** `panel = True` warps with the panel's own button and takes a picture at each step. It also notes where KSP's burn texts are, which BetterBurnTime uses too, and writes `TOUCHES` where they cross the panel. `uiScale = 0.8` and `navBall = 0.5` change the interface size and move the navball.
- **A video:** `film = C:/some/folder` saves ten pictures a second there. `python tests/FlightTest/cut-film.py C:/some` then makes `trip.gif` and `trip.mp4` from `C:/some/film`, with ffmpeg. `startBody = Mun` starts in orbit there. `sas = Off` leaves SAS alone.
- **`fixAngles = False`** leaves KSP's hang in. When KSP hangs, the plugin breaks into it, so the player log (`Player.log`) shows where it was.
