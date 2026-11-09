# Slice 06 — Final State

## Scope
Materialize `AircraftState(t)` + `Trajectory` -> `AircraftState(t+delta_t)`.

## Decision
`apply_trajectory`'s body is unchanged from the pre-decomposition sketch
(`git show f20d1d5:.../kinematics/trajectory.py`) — it was already
correct, only unimportable for lacking two imports (`AircraftState`,
`replace`), per Slice 0's validator finding. Reused verbatim
(not_to_do.md: "prefer... reuse existing correct implementation"). One
addition: a defensive check that `trajectory.aircraft_id` matches
`state.aircraft_id`, which the original sketch had no way to express.
`AircraftState` has exactly the fields kinematics owns (`position`,
`velocity`) plus identity (`aircraft_id`), so field preservation is
automatic via `dataclasses.replace` — no field this stage must protect
exists beyond identity.

## Files
`final_state.py` (new); `tests/test_final_state.py` (3 tests).

## Acceptance criteria
1. Fields not owned by kinematics preserved — trivially true (only
   `aircraft_id`, preserved by `replace`).
2. Original snapshot not mutated — `test_apply_trajectory_does_not_mutate_the_snapshot`.
3. IDs remain stable — `test_apply_trajectory_rejects_mismatched_aircraft_id`
   plus the passing case asserting `next_state.aircraft_id == "a1"`.
4. Tests demonstrate correct state transition — direct value assertions.

## Verdict
**PASS.** `pytest` 71 passed; `ruff check` clean; `mypy` unchanged (1
pre-existing, out-of-scope error).

## Non-blocking future work
None.
