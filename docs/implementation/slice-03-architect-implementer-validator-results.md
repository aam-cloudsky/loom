# Slice 03 — Perception

Combined architect/implementer/validator record (mechanical slice, no
design alternatives with real trade-offs beyond the four boundary
questions the plan itself poses).

## Scope
Implement `perceive`/`perceive_all`: `AircraftStates` snapshot -> one
`Observation` per aircraft, per `flight_dynamics_flow_architecture.md`
step 1 and `flight_dynamics_taxonomy.md`'s `Perception`/`Observation`/
`Neighbor` entries.

## Decisions (answering the plan's Slice 3 question list)
- **Metric:** Euclidean distance on the (planar) position vector.
- **Self-exclusion:** by `aircraft_id` identity, not by distance —
  coincident aircraft must never appear as their own neighbor.
- **Radius boundary:** inclusive (`<=`) — the more conservative reading
  for a safety-relevant radius.
- **Ordering:** neighbors follow `AircraftStates.states`' fixed tuple
  order, never `dict` iteration order, so perception is deterministic.
- **Leader selection is explicitly not perception's job** — confirms
  Slice 1 decision D1.8. Perception reveals; the pilot (Slice 4) decides
  which neighbor is the leader.

## Files
Created: `src/loom/nodes/flight_dynamics/perception.py`,
`tests/test_perception.py` (7 tests).

## Acceptance criteria
1. All observations derive from exactly the same snapshot — verified by
   `test_all_observations_derive_from_the_same_snapshot`, which asserts
   `is`-identity (not equality) between each observed state and the
   shared snapshot's entry.
2. Own state unambiguous — `test_own_state_is_unambiguous`.
3. Neighbor selection has boundary tests — `test_radius_boundary_is_inclusive`,
   `test_zero_radius_excludes_all_neighbors`.
4. No sensor/noise/FOV framework introduced — confirmed by inspection;
   `perceive` is two small pure functions.

## Verdict
**PASS.** `pytest` 40 passed; `ruff check` clean; `mypy` 3 pre-existing
errors, unchanged from Slice 2 (same 2 files, same lines).

## Non-blocking future work
None identified.
