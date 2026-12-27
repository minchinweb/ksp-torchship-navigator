# KSP Brachistochrone Navigator: Design

## Goal

An in-game planner for constant-acceleration (brachistochrone) burns. The user sets a maximum acceleration (e.g. 1 G), picks a target, and the planner computes a time-optimal burn with a midpoint flip, then executes it.

## Scope: Phase One

1. **Landing** on airless bodies (Mun, Minmus, Gilly, Bop, Pol, etc.). Each body's atmosphere flag is checked at runtime; atmospheric bodies are rejected with a message.
2. **Moon-to-moon transfers** within one parent system (e.g. Mun to Minmus, both around Kerbin). Moons are on rails, so the transfer is a two-body problem with the parent plus SOI handoffs.
3. **Orbit insertion** into a circular orbit around the target, as a stepping stone to landing.

### Out of scope for phase one

- Atmospheric landing and aerobraking (planner ends at the entry interface, if the target is atmospheric).
- Moon-to-moon transfers across different parent systems (needs a heliocentric leg).
- Variable thrust profiles (sails, throttle tables). The solver takes a thrust-profile interface so these can be added later.
- Non-circular or inclined target orbits.

## Decisions

| Topic | Decision |
|---|---|
| Input | Max acceleration (G). Thrust is derived from vessel mass. |
| Toolbar | Stock toolbar by default. Blizzy's Toolbar when installed and enabled. |
| Execution | Model-predictive: re-solve the remaining trajectory every few seconds of game time from the real vessel state. |
| Flip | Midpoint flip, with an earliest/latest flip-time window shown on a timeline. |
| Moving target | Bodies are on rails. Solve for arrival time by iterating: guess T, get target position at T, solve, update T. |
| Orbit target | Circular, chosen altitude. |
| Landing | Brachistochrone to a ~100 m hover point above the target, then a suicide-burn descent. Ignition altitude: h = v² / (2·(a_max − g)), plus margin. |
| Moon transfers | Planning frame is the parent body. SOI handoffs preserve position and velocity. |

## Landing phase details

- Target is a body-fixed surface point (lat, lon, altitude). It rotates with the body, so arrival-time iteration uses the rotating point.
- Terrain height comes from the body's terrain data, with a raycast check near the target.
- Final descent: feedback controller holding descent rate and horizontal velocity to zero at touchdown.

## Architecture (proposed)

- `Solver/` — pure C# (no KSP references): brachistochrone solver, flip-window calculator, arrival-time iteration, suicide-burn calculator. Unit-tested with xUnit.
- `Frames/` — body-centered and parent-centered frame transforms, SOI handoff.
- `Control/` — model-predictive re-planner and throttle/attitude controller (KSP-facing).
- `UI/` — stock toolbar window; Blizzy's Toolbar adapter.
- `Mod/` — KSP glue (vessel state, orbit queries, timewarp handling).

## Milestones (each has a check)

1. **Solver core.** Constant-acceleration straight-line brachistochrone with midpoint flip, flip window included. Check: unit tests match closed-form results for zero gravity.
2. **Arrival-time iteration.** Solve to a target on a circular orbit around a moving body. Check: the arrival position matches the body's position at the computed arrival time within tolerance.
3. **Moon-to-moon frames.** Parent-centered planning with SOI handoff. Check: a Mun-to-Minmus plan in the test harness matches a hand-computed reference.
4. **Landing phase.** Brachistochrone to hover point, then suicide-burn descent. Check: simulated touchdown speed under a set threshold on a test body.
5. **KSP glue and UI.** Live preview, node creation, execute/abort. Check: in-game test on a Mun transfer, with the plan's predicted arrival time within a set tolerance.
6. **Model-predictive re-planning.** Check: the plan adjusts to an injected mass change in simulation.

## Open questions

- KSP version and whether other mods (Persistent Thrust, MechJeb) are installed. This determines which APIs are available.
- Whether the solver should be a standalone library (testable outside the game) or lives inside the mod.
- Tolerances: acceptable arrival-time error, touchdown speed threshold.
