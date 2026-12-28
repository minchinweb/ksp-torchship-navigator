# Status: brachistochrone burns in KSP

Last updated: after commit `2a2d521` plus the stage-two test (uncommitted at the time of writing; see "Commits" below).

## Summary

- The solver can plan constant-thrust, time-optimal burns: 1-D, 3-D gravity-free, moving targets, and N-body with the Sun, planets and moons on their real orbits.
- Mun to the Jool sphere-of-influence edge converges, and re-solving that leg from a perturbed state converges too.
- Jool to Laythe's 600 km parking orbit does **not** converge. Every formulation I've tried fails, including a gravity-free one. This is the open problem.
- The KSP mod builds and has a raw planner window, but it still uses the gravity-free 3-D solver and has not been run in game.

## What works (tests in `tests/BrachistochroneSolver.Tests`)

| Area | Status |
|---|---|
| 1-D brachistochrone with flip window | Done, tested |
| 3-D gravity-free rest-to-rest solver | Done, tested (collinear case uses the 1-D closed form) |
| Moving-target arrival (1-D and 3-D) | Done, tested |
| Frame conversion, moon-to-moon 3-D plan | Done, tested |
| Landing ignition profile, hover point | Done, tested |
| N-body costate shooting (`NBodyBurnSolver`) | Done for the cases below |
| Mun to Jool sphere-of-influence edge (stage one) | Converges, about 2.04 days, about 9 m error |
| Re-solve of stage one from a perturbed state, after leaving Kerbin's sphere of influence | Converges, errors under 0.1 m (1 km and 10 km start errors) |

Last full run: all N-body tests passed except the stage-two test below.

## What does not work

### Stage two: Jool to Laythe's 600 km parking orbit

Target: a point on Laythe's 600 km circular orbit (radius 1.1×10⁶ m about Laythe, Laythe at 2.7×10⁷ m from Jool), matched in position and velocity at arrival, with the burn running through it. The first version ended in orbit. A pass-through to landing or a moon is a later extension.

Failures so far:

1. **Parking-orbit rate continuation** (scale Laythe's orbital rates from 0 to real, warm-starting each step). Fails at the first step, `s = 0`: position error 64,000 km.
2. **Stationary-target probe** (no Laythe, no Sun, just Jool, or no bodies at all). Fails even with no gravity: 594 km position error, 55 m/s velocity error. So Laythe's gravity is not the cause.
3. **Arrival-time seed** (`ArrivalSolver3D` seed in place of the constant-velocity seed). Gave identical numbers to the old seed, so it fell back. Reverted.
4. **Three-leg split** (Jool SOI to 1×10⁸ m rest point, then 3×10⁷ m rest point, then parking orbit). Leg 1 fails: position error 1.2×10⁶ m, velocity error 26.5 m/s, burn time 31,595 s. Legs 2 and 3 never ran.

### Why these fail

The gravity-free seed assumes the target moves at constant velocity over the burn. Over a stage-two burn of about 31,000 s, Jool moves about 4×10⁸ m and changes direction, and Laythe moves about 32 km/s around Jool. Newton on the 7-unknown costate problem (3 for λr(0), 3 for λv(0), and T) cannot recover from a seed that far off. The leg split did not help because the first leg is already long. This is a seed problem, not a gravity problem.

### Options I have not tried yet

1. **Target-velocity homotopy.** Scale the target's velocity from zero to its real value, warm-starting each step. Direct fix for the seed. May hit folds.
2. **Jool-centred frame.** Subtract Jool's drift from the frame and add the Sun's pull back as a pseudo-acceleration. Makes the seed closer to the truth.
3. **Frequent re-solve.** Re-solve every few hours from the real state, as in the recalculation plan. Needs a flight-sim loop that does not exist yet.

My recommendation is option 1.

## Known shortcuts in the shipped path

- The KSP mod's planner (`PlannerWindow`, `ArrivalSolver3D`) uses the gravity-free 3-D solver. Moon-to-moon planning ignores the parent body's gravity. The error for a 30-minute Mun-to-Minmus transfer is about 40 km.
- Create nodes and Execute are placeholders.
- Re-planning during the burn (milestone 6) is not started.
- The mod has not been run in KSP. Launching KSP needs the user's go-ahead.

## Milestones

| Milestone | State |
|---|---|
| 1-D solver with flip window | Done |
| Moving-target arrival | Done |
| 3-D gravity-free solver | Done |
| Frames, moon-to-moon, landing profile | Done |
| KSP glue and raw UI | Built, not run in game |
| Re-planning during burn | Not started |
| N-body solver: stage one (Mun to Jool) | Done |
| N-body solver: stage two (Jool to Laythe orbit) | **Blocked, see above** |
| Pass-through to landing or a moon | Not started |
| Inter-system planner in the mod | Not started |

## Decisions so far

- Development uses the clean copy `D:\KSP-dev-stock`, not the live modded install.
- Double precision (`Vec3`). `System.Numerics.Vector3` is single precision and loses kilometres at KSP distances.
- The stock toolbar is the default.
- Max acceleration is entered in G. Constant thrust for now; variable thrust (altitude, shrinking mass) is deferred.
- Stage two ends in orbit or continues to landing or a moon. The burn is constant-thrust throughout; no coast or stop at intermediate points.

## Open questions

- Acceptable accuracy for the final orbit match (current test: 100 m, 0.1 m/s).
- Whether the mod should use the N-body solver for all transfers, or only the inter-system ones.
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
| (this commit) | Stage-two three-leg test, failing |

The first three commits do not carry the model attribution line; the user has not asked for them to be amended.
