# Slice 08 — Flow Composition (Reed)

## Scope
Wire Slices 3-7's stages together with Reed per
`flight_dynamics_implementation_plan.md`'s required graph:

```text
AircraftStates -> Perception -> Control -> Kinematics
AircraftStates ---------------------------> Final State
Kinematics/Trajectories ------------------> Final State
Kinematics/Trajectories ------------------> Event Detection
```

## Decisions
Reed's actual source (`reed.composition.flow.flow_composition.Flow`,
`reed.composition.flow.artifact_dependency_graph.ArtifactDependencyGraph`,
`reed.execution.run.Run`) was inspected directly — not guessed at — to
resolve two real constraints:

1. **Self-flow is a hard `TypeError` at `Flow.add(...)` time**
   (`DomainNodeSignatureParser._validate_self_flow`, architectural
   invariant #11), raised when a node's produced type is also one of its
   consumed types. Final State must consume the common `AircraftStates`
   snapshot while producing the next one — reusing `AircraftStates` for
   both is literally rejected by Reed. Added `NextAircraftStates`
   (`final_state.py`): a field-free subclass of `AircraftStates`, so it
   inherits `by_id`/`__iter__`/`__len__` unchanged but is a distinct
   runtime type. It is also the correct fix for a second problem: nothing
   inside this Flow consumes `NextAircraftStates`, so `Run.publish(...)`'s
   automatic cascade cannot loop the simulation forward on its own (this
   flow does not own multi-step orchestration,
   flight_dynamics_flow_architecture.md, "Ownership boundary").

2. **Reed routes every artifact by `type(value)`.** `Observations` and
   `Trajectories` were bare `Mapping[...]` type aliases — at runtime,
   indistinguishable `dict` instances. Converted both to their own frozen
   dataclasses (`by_aircraft: Mapping[AircraftId, T]`, `__getitem__`/
   `__iter__`/`__len__`, preserving existing indexing usage); added the
   same pattern for a new `ControlCommands` (`control.py`) and
   `FlightEvents` (`event_detection.py`, wrapping the bare-`tuple`
   `detect_events` result for consistency, though nothing else in this
   flow happens to collide with plain `tuple` today).

Per-aircraft static configuration — `Aircraft` limits, `Pilot` assignment,
`OperatingConditions`, perception `radius`, `delta_t` — is closed over by
`build_flow`'s node closures, not modeled as Reed artifacts: V1 does not
change any of it mid-step, and flight_dynamics_flow_architecture.md's own
diagram already treats `Pilot(s)`/`delta_t` as external stage inputs, not
values that flow node-to-node (not_to_do.md: prefer "the smallest
complete transition").

Each existing per-aircraft function (`perceive`/`CarFollowingPilot.act`/
`propagate`/`apply_trajectory`/`detect_events`) already had, or now gets,
a fleet-wide counterpart (`perceive_all` existed since Slice 3;
`decide_all`, `propagate_all`, `apply_trajectories_all`,
`detect_events_from_trajectories` added here) that `build_flow`'s node
closures call — no decision logic is duplicated in `flow.py` itself.

`flow.run(observability="silent")`: Reed's own default preset prints a
line per node firing (its "nodes" preset), appropriate for a
human-watched script but not for a step function called once per
simulation tick. `"silent"` is Reed's own documented preset for exactly
this case ("Reed embedded inside another application"); forwarded as an
optional parameter for a caller who wants the visibility.

`flight_dynamics_step` builds a fresh `Flow`/`Run` per call (cheap,
no I/O) and reads results back via `run.repository.get_artifact_record(...)`
rather than `publish(...)`'s own return value, which is only the first
iteration's direct result (`Observations`, from Perception), not the
step's overall output.

## Files
`observation.py` (`Observations` -> dataclass), `control.py`
(`ControlCommands`, `decide_all`), `trajectory.py` (`Trajectories` ->
dataclass), `kinematics.py` (`propagate_all`), `final_state.py`
(`NextAircraftStates`, `apply_trajectories_all`), `event_detection.py`
(`FlightEvents`, `detect_events_from_trajectories`), `flow.py` (rewritten:
`build_flow`, `flight_dynamics_step`); `pyproject.toml` (removed the
`flow.py` ruff/mypy transitional exclusions now that it is complete;
added a standard `[[tool.mypy.overrides]]` for the untyped `reed`
dependency); `tests/test_package_import.py` (`SKETCH_MODULES` now empty);
new `tests/test_flow.py` (3 tests) plus one new test each in
`test_control.py`, `test_kinematics.py`, `test_final_state.py` (2),
`test_event_detection.py`.

## Acceptance criteria
1. End-to-end step works —
   `test_single_aircraft_step_matches_direct_composition`,
   `test_two_aircraft_step_matches_direct_composition_and_shares_snapshot`.
2. All pilots perceive the same X_t / no hidden sequential update —
   the same two tests: `AircraftStates` has no producer inside this Flow
   (`test_flow_topology_matches_the_architecture_diagram` asserts
   `producer_of(AircraftStates) is None`), so Perception can only ever
   see the externally published snapshot; both aircraft's commands are
   cross-checked against a direct, one-shot `perceive_all` call.
3. Output contains next states and events — both tests assert on
   `next_states`/`events` together; `NextAircraftStates`/`FlightEvents`
   type checks confirm the flow's own terminal types.
4. Node/artifact ownership follows Reed conventions —
   `test_flow_topology_matches_the_architecture_diagram` asserts the
   exact producer/consumer graph the architecture diagram calls for,
   including that the two terminal artifacts have zero consumers.
5. No hidden sequential update changes same-step observations — covered
   by (2); structurally guaranteed by `AircraftStates` having no producer
   in this Flow (nothing can republish an updated snapshot mid-cascade).

## Verdict
**PASS.** `pytest` 84 passed, 1 skipped (the now-empty `SKETCH_MODULES`
parametrize, expected); `ruff check`/`ruff format` clean; `mypy` unchanged
(1 pre-existing, out-of-scope `loom.legacy.droneport` error) after adding
the standard `ignore_missing_imports` override for the untyped `reed`
dependency.

## Non-blocking future work
`FlightEvents` wraps a bare tuple for consistency even though no other
node in this V1 flow produces a bare tuple today; if a future event kind
or stage introduces a second tuple-shaped artifact, this wrapper is
already in place. If a caller needs multi-step simulation, it composes
repeated `flight_dynamics_step` calls itself (feeding each step's
`NextAircraftStates` back in as the next step's `AircraftStates`) — this
flow deliberately does not own that orchestration.
