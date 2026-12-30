# Torchship Navigator

Plan and fly brachistochrone trips in Kerbal Space Program: speed up for the first half, flip, and brake for the second. No transfer windows, just a very good engine.

![A trip from Mun orbit to Kerbin orbit in 26 seconds: plan, speed up, flip, brake, arrive](docs/video/mun-to-kerbin.gif)

From the Mun to Kerbin, about 20 minutes of burning in 26 seconds. [Sharper, as MP4](docs/video/mun-to-kerbin.mp4).

## What it does

- **Plans a trip while you wait.** Pick a planet, a moon or a ship in orbit, and press **Plan**. Most plans take a few seconds, for weak engines up to half a minute.
- **Corrects it on the way.** It plans again all the time during the burn, each time in some milliseconds, so the ship ends up where the target will be.
- **Aims and throttles.** SAS in Target mode follows the burn, through the flip too, and the mod sets the thrust.
- **Shows the burn beside the navball**, as KSP does for a maneuver node: a countdown to the burn, the flip and the end, the Δv left, how far off the nose is, and a button that warps to the next of these.
- **Lands.** Activate navigation to a waypoint, and it plans down to that place.
- **Also flies ordinary rockets.** Let the engines rest on the way, and it plans burn, coast, burn, from the launch pad on if you like.
- **Checks your fuel**, in flight and in the VAB, before you go.
- **Goes to other stars**, with a planet pack that has them.

## Installing

Needs KSP 1.12.5. Unzip a [release](https://github.com/MinchinWeb/ksp-torchship-navigator/releases), and copy its `GameData/TorchshipNavigator` folder into KSP's `GameData`.

| Mod | Why |
|---|---|
| [Background Thrust](https://github.com/Phantomical/BackgroundThrust) (needs Module Manager and HarmonyKSP) | **Recommended.** Without it KSP shuts engines down in high time warp, and a trip of days takes days |
| [Waypoint Manager](https://github.com/linuxgurugamer/WaypointManager) | Optional. Set waypoints to land at |
| Kerbal Alarm Clock | Optional. An alarm before the flip. The stock alarm clock works too |

You also need an engine that can burn for hours: a torch drive from a parts mod. With stock engines, let them rest on the way.

## Your first trip

1. Get into orbit with a ship that has plenty of Δv, and SAS of level 3 (a pilot with three stars, or a probe core such as the RC-L01). Large reaction wheels help with the flip.
2. Open the window with the toolbar button ![Toolbar icon](GameData/TorchshipNavigator/Icons/toolbar.png): two orbits joined by an orange line.
3. Under **Or orbit**, step to the body you want and click its name. Or set a ship as KSP's target. Set the orbit altitude.
4. Tick **Show options**, and choose when the engines may rest on the way: *Never* for a torch drive, *Always* for an ordinary rocket.
5. Press **Plan**. Check the arrival time, and that the fuel is enough.
6. Turn SAS on and set it to **Target**. The target marker now shows where to point.
7. When the nose is on the marker and it is time to start, open the throttle fully. The mod turns it down to what the plan needs.
8. Use time warp, or press the warp button beside the navball. The mod cuts the engines on arrival.

These steps are in the game too: open KSPedia, and find **Torchship Navigator** in its contents.

In the VAB and SPH, the same button opens a planner that compares what a trip needs with what your ship has.

## Good to know

- **There is no autopilot button yet.** You set SAS to Target and open the throttle yourself, and drop stages by hand.
- **Set SAS to Target again after loading** a save in the middle of a trip. The plan itself comes back.
- **While a plan runs, KSP's target is the burn direction.** Your own target comes back on arrival.
- **Arrival orbits are circular**, in the plane of the target's own orbit.
- **A ship is met exactly**, at no distance and no speed. Take over in time.
- **For a moon of another planet, starting from the ground**, plan to its planet first.
- **Landing a heavy ship** needs strong reaction wheels. A 1,500 t ship with six large ones turned too slowly, and hit the ground at 8 m/s.
- **Start a heavy ship with weak engines from a high orbit**, such as 10,000 km. In low orbit the right heading changes faster than such a ship can turn. Seen with 1,400 t at 0.06 G.
- **Keep the power on during long coasts.** A probe with a flat battery cannot start its engines, and flies past. The panel beside the navball then says "No control".
- **The panel beside the navball** hides while you have a maneuver node, and moves up for the texts of BetterBurnTime. Switch it off under **Show options**.
- **Watch the heat.** A strong engine in time warp can overheat the part next to it. Add radiators.
- **Very far stars can freeze KSP.** A bug in KSP itself stops the game on arrival at a star about a light-year away. It happened at 1.5×10¹⁶ m and not at 2.6×10¹⁴ m or less. Details in [docs/INTERSTELLAR.md](docs/INTERSTELLAR.md).
- **Not tested** with Principia.

## Building

- Solver tests: `dotnet test tests/BrachistochroneSolver.Tests -c Release`
- Mod: `dotnet build mod/TorchshipNavigator -c Release -p:KspDevCopy=<your KSP folder>`. This also copies the mod into that KSP. Without `KspDevCopy` it uses `KSP-dev-stock` in this folder.
- Release zip, in `releases/`: add `-t:ReleaseZip`
- KSPedia pages: `packaging/kspedia/draw.ps1`

How it works, and what has been tested: [docs/HANDOFF.md](docs/HANDOFF.md).

## Licence

[MIT](LICENSE). Made by MinchinWeb, with much of the code written by Claude.
