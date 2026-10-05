# Slice 07 — Event Detection

## Scope
`Trajectory[]` (over `[0, delta_t]`) -> read-only `FlightEvent[]`. Per
`flight_dynamics_implementation_plan.md`'s Slice 7 goal, V1 implements
exactly one event kind: `CollisionEvent`.

## Decision
`Trajectory` deliberately stores only interval endpoints, not
acceleration (`flight_dynamics_flow_architecture.md`: "do not
over-generalize... before the event requirements demand it"). Checking
only the endpoints would miss two aircraft that cross paths and separate
again within the interval, violating the taxonomy's requirement that a
trajectory be "sufficient for... supported event detection." V1 therefore
computes the **closest point of approach (CPA)** under a **linear
interpolation** of position between each trajectory's endpoints (not the
true constant-acceleration parabola of Eq. 1): relative position is
`dp(s) = dp0 + s*(dp1 - dp0)`, so `||dp(s)||^2` is a single quadratic in
`s ∈ [0,1]`, minimized in closed form — a standard, well-documented
technique, no root-finding or iteration, and deterministic
(invariant I7). This is a deliberate simplification (`not_to_do.md`:
`Trajectory` need not become "a general-purpose continuous-geometry
framework in V1"): for the small `delta_t` a step uses, and given
`control.py`'s car-following law already maintains a longitudinal safety
margin (Eq. 12-13's collision guard), linear CPA is a reasonable,
much-simpler cross-lane secondary check. The true quadratic-path CPA is
recorded below as future work if Slice 9's end-to-end scenario needs the
extra precision. Aircraft are point particles throughout Loom (no radius
field anywhere in `loom.models`), so "collision" means CPA distance
within `COLLISION_TOLERANCE = 1e-6` of zero.

Read-only (invariant I5): `detect_events` only reads `Trajectory` fields,
never constructs or touches an `AircraftState`, and never influences the
pilot decision or final-state stages (invariant I3/I10). Each unordered
pair of trajectories is checked exactly once (outer/inner loop with
`trajectories[i+1:]`), so no duplicate event is ever produced for the
same pair.

The self-expiring stub test `test_event_detection_stub_fails_loudly`
(covering both `CarFollowingPilot.act` and `detect_events` since Slice 0)
correctly started failing the moment `detect_events` was implemented —
exactly as its own docstring predicted. It is removed from
`tests/test_domain_artifacts.py` along with its now-unused import; the
module docstring is updated to reflect that both stubs it used to guard
are now fully implemented and tested elsewhere
(`tests/test_control.py`, `tests/test_event_detection.py`).

## Files
`event_detection.py` (new: `FlightEvent` Protocol, `CollisionEvent`,
`_closest_approach`, `detect_events`); `tests/test_event_detection.py`
(new, 8 tests, all independently hand-computed); `tests/test_domain_artifacts.py`
(obsolete stub test + import removed, docstring updated).

## Acceptance criteria
1. Detects a genuine mid-interval crossing missed by endpoint-only
   checks — `test_endpoints_far_but_paths_cross_still_detected`,
   `test_head_on_crossing_detected_at_midpoint`.
2. No false positive for constant or diverging separation —
   `test_parallel_constant_separation_no_collision`,
   `test_no_relative_motion_uses_constant_separation` (zero-relative-motion
   guard, denominator == 0 branch).
3. Exactly one event per colliding pair, none for non-colliding pairs, in
   a multi-aircraft snapshot — `test_no_duplicate_events_for_same_pair`,
   `test_three_aircraft_only_colliding_pair_reported`.
4. Degenerate inputs handled — `test_empty_trajectories_no_events`,
   `test_single_trajectory_no_events`.
5. Read-only: no `AircraftState` import or construction anywhere in
   `event_detection.py` — verified by inspection (only imports
   `AircraftId`, `Trajectory`, `numpy`).

## Verdict
**PASS.** `pytest` 75 passed; `ruff check`/`ruff format` clean on all new
and touched files; `mypy` unchanged (1 pre-existing, out-of-scope
`loom.legacy.droneport` error).

## Non-blocking future work
If Slice 9's end-to-end multi-aircraft scenario reveals cases where
linear-interpolation CPA is too coarse relative to the true
constant-acceleration path, the true quadratic-path CPA (closed-form
root of a quartic, or a bounded numerical minimization over
`Eq. 1`'s parabola) can replace `_closest_approach`'s body without
changing `detect_events`'s signature or the `FlightEvent`/`CollisionEvent`
contract.
