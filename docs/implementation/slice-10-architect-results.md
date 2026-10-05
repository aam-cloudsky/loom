# Slice 10 — Architect Results

## Scope

Restore an end-to-end-runnable `FlightDynamicsFlow` against the
`artifacts/`/`stages/`/`pilots/` layout the project owner's own manual
refactor introduced after Slice 9 shipped (see
`docs/flight_dynamics_docs/implementation_state.md`, "Regression found
after V1"). Not a redesign: every decision below either ports existing,
previously-validated behavior into its new home, or fixes something the
refactor's mechanical move genuinely dropped.

## Repository evidence

- `src/loom/pilots/car_following.py`: `CarFollowingPilot._compute_acceleration`
  was `raise NotImplementedError(...)`.
- `git show 2ee5eb7:src/loom/nodes/flight_dynamics/control.py`: the last
  committed, fully tested (87 passed) car-following implementation,
  before the refactor deleted this file.
- `git status`: the refactor's deletions (`control.py`,
  `event_detection.py`, `final_state.py`, `kinematics.py`,
  `observation.py`, `operating_conditions.py`, `perception.py`,
  `trajectory.py`, `legacy/*`) are uncommitted working-tree changes, not
  yet a commit -- so this slice's own changes land on top of that same
  uncommitted state, not a separate branch.
- `src/loom/nodes/flight_dynamics/artifacts/control.py`: `ControlCommand`
  had no `__post_init__` planarity check, unlike its pre-refactor
  ancestor -- `tests/test_domain_artifacts.py`'s
  `test_control_command_enforces_planarity` would fail against it.
- `src/loom/nodes/flight_dynamics/artifacts/observation.py`: no longer
  carries a `lane_direction` derived property the pre-refactor
  `Observation` had.
- `src/loom/nodes/flight_dynamics/flow.py`: only exposed `build_flow()`
  (no-arg, scenario-independent); the pre-refactor `flight_dynamics_step`
  single-step facade did not survive the refactor.
- 8 of 9 files under `tests/` imported the pre-refactor flat module
  layout, the deleted `flight_dynamics_step`, and the old
  `CarFollowingPilot(aircraft=...)` constructor (confirmed via `grep`,
  itemized in `implementation_state.md`'s regression note).
- Installed Reed source (`.venv/.../site-packages/reed/`, read directly
  per AGENTS.md's research protocol, not assumed): `execution/session.py`,
  `composition/node/sampled.py`, `composition/flow/trigger_policy.py`,
  `execution/snapshot.py`. Confirms `Flow.add(...)`'s default
  `trigger_policy` is `ALL_INPUTS_CHANGED`; confirms `Sampled`'s exact
  eligibility semantics (`_is_eligible_to_fire`,
  `_triggering_types`, `_record_input`); confirms `Session.feed`/`.push`/
  `.snapshot`/`.invoke`'s exact behavior, including that a `push()` with
  no intervening `feed()` is a genuine no-op.

## Existing implementation inventory

- Correct and reusable, unchanged: `stages/perception.py`,
  `stages/kinematics.py` (physics), `stages/final_state.py` (once its
  `NextAircraftStates` duplicate is fixed -- already done in this
  session, prior to this slice), `stages/event_detection.py` (once its
  `FlightEvent`/`CollisionEvent` duplicate is fixed -- also already
  done), `stages/control.py` (`decide_all`, already restored),
  `pilots/base.py` (`Pilot` Protocol), `artifacts/*.py` (data shapes).
- Correct but requires porting: the car-following equations
  (Eq. 3-13) themselves -- unchanged math, new home.
- Missing: `CarFollowingPilot._compute_acceleration`'s body;
  `ControlCommand.__post_init__`; a `stages/__init__.py`
  (every sibling subpackage has one, this one didn't); `flow.py`'s
  `Sampled` annotations; `flight_dynamics_step`.
- Obsolete: nothing new to remove -- the flat pre-refactor modules are
  already gone from the working tree.

## Applicable invariants

I1 (common snapshot), I2/I6 (non-mutation), I3 (pilot decides, does not
propagate), I4 (pilots consume `Observation`), invariant #8
(`FlightDynamicsFlow` does not own the global simulation clock --
`flight_dynamics_step` owns exactly one step, multi-step orchestration
stays the caller's), invariant #11 (follow the authoritative equations,
not inferred improvements -- the ported math is verbatim, not
"improved").

## Decisions

1. **Car-following math lives in `pilots/car_following.py`, not a
   separate module.** One-policy-one-module granularity, matching
   `pilots/base.py`/`pilots/car_following.py`'s existing split; nothing
   else in the current layout needs these functions.
2. **`CarFollowingPilot` gains `max_velocity: float` (Eq. 9 needs
   `v_max`, which the refactor's `max_acceleration`/`max_deceleration`
   fields don't cover) and `reaction_time: float = 1.0` (Eq. 3's
   `t_react`, previously a `CarFollowingPilot` field, defaulted the same
   way).** The two fields the refactor already declared
   (`max_acceleration`, `max_deceleration`) are treated as an accepted
   prior decision and kept as-is (source precedence #1); only the
   missing piece is added, in the same `max_X` naming style. Rejected
   alternative: reverting to `CarFollowingPilot(aircraft: Aircraft)`
   (the pre-refactor shape) -- rejected because it undoes an explicit,
   already-made decision without new evidence that it was wrong; the
   refactor's narrower shape (three floats the policy actually uses,
   not a whole `Aircraft` identity) is arguably better factored, not
   worse.
3. **`ControlCommand` gets `__post_init__` calling `require_planar`,
   ported verbatim from the pre-refactor class.** A correctness gap
   independent of the `CarFollowingPilot` stub; caught by the existing
   (about to be restored) `test_control_command_enforces_planarity`.
4. **`Observation.lane_direction` is not restored.** The current
   `Observation` (`artifacts/observation.py`) does not carry it; per
   source precedence, the current shape is the project owner's own
   recent explicit edit, so it is treated as accepted rather than
   reverted. The one test that exercised it
   (`test_observation_lane_direction_is_derived`) is replaced by
   `test_operating_conditions_priority_defaults_to_normal`, keeping the
   part of that test unrelated to the removed property.
5. **`flow.py`'s five run-scoped consumed types
   (`AircraftFleet`, `Pilots`, `OperatingConditionsSet`,
   `PerceptionConfig`, `DeltaT`) are marked `Annotated[T, Sampled]`.**
   Verified against Reed's actual `Session._is_eligible_to_fire`/
   `_record_input` (not assumed): under the default
   `ALL_INPUTS_CHANGED`, a `Sampled` type must still be fed once
   (coverage) but never needs to be fresh again for the node to
   re-fire, which is exactly what lets a long-lived `Session` (this
   slice's `flight_dynamics_step`, and `examples/flight_dynamics_viewer`'s
   driver) feed these once and then call `session.invoke(states)`
   repeatedly. `AircraftStates` and every artifact the flow itself
   produces each cascade are left unmarked (TRIGGERING) on purpose.
6. **`flight_dynamics_step` is restored in `flow.py`, reimplemented
   against `Session`/`Sampled` (not the old `Run.publish`).** Same
   public signature the existing tests already validate
   (`states`, `*, aircraft, pilots, operating_conditions, radius,
   delta_t`) so `tests/test_flow.py`/`tests/test_end_to_end.py` need
   only import-path and constructor-shape fixes, not a rewrite. Builds
   one fresh `Flow`+`Session` per call (matching this project's own
   earlier-validated "Run-per-step" analysis: cheap, no unbounded
   growth, no cross-call staleness) and rewraps the internal
   `NextAircraftStates` into a plain `AircraftStates` before returning,
   exactly as the pre-refactor facade did (`test_returned_states_can_be
   _fed_back_in_directly` is the regression test for this).
7. **`build_flow()` stays no-argument.** The refactor's move away from
   per-scenario closures (the pre-refactor `build_flow(aircraft=...,
   pilots=..., ...)`) toward a scenario-independent graph fed via
   `Session` is a genuine improvement (one `Flow` reusable across many
   scenarios/sessions), consistent with this project's own earlier
   "Run-per-step, Flow reused" design conclusion. Not reverted.
8. **`nodes/flight_dynamics/stages/__init__.py` added.** Consistency
   with every sibling subpackage (`artifacts/`, `pilots/`,
   `nodes/flight_dynamics/`) already having one; `stages/` was an
   implicit namespace package by omission, not by design.
9. **Test rewrite scope: 8 files get import-path and constructor-shape
   fixes; `test_control.py` is renamed to `test_car_following.py`
   (mirrors the module it tests, matching every other test file's
   naming); `test_package_boundary.py` is untouched** (its checks are
   AST-based and generic, reference no deleted module by name).

## Alternatives considered

- Keeping `CarFollowingPilot(aircraft: Aircraft)` instead of adding
  `max_velocity`/`reaction_time` -- rejected (decision 2).
- Restoring `Observation.lane_direction` instead of dropping the one
  test that used it -- rejected (decision 4): the property was removed
  by the project owner's own edit, re-adding it without being asked
  would be scope creep beyond "fix the regression."
- Marking `AircraftStates` `Sampled` at `kinematics`/`final_state` too
  (it is consumed there directly, not only via the cascade) -- rejected:
  it is exactly the artifact each `session.invoke(states)` call should
  make fresh; marking it `Sampled` anywhere would silently stop that
  node from re-firing on a new step.

## External evidence, if used

Reed's installed source, read directly (see "Repository evidence"
above) -- not the pasted API example alone, per AGENTS.md's research
protocol ("official Reed documentation/source when applicable").

## Exact files/interfaces affected

`src/loom/pilots/car_following.py` (rewrite),
`src/loom/nodes/flight_dynamics/artifacts/control.py` (`ControlCommand`
`__post_init__`), `src/loom/nodes/flight_dynamics/stages/__init__.py`
(new), `src/loom/nodes/flight_dynamics/flow.py` (`Sampled` annotations,
`flight_dynamics_step`), `tests/test_car_following.py` (renamed from
`test_control.py`), `tests/test_perception.py`,
`tests/test_kinematics.py`, `tests/test_final_state.py`,
`tests/test_event_detection.py`, `tests/test_domain_artifacts.py`,
`tests/test_flow.py`, `tests/test_end_to_end.py`,
`tests/test_package_import.py` (all import-path/constructor fixes).

## Acceptance criteria

1. `CarFollowingPilot._compute_acceleration` implements Eq. 3-13
   exactly (no behavior change from the pre-refactor `act()`).
2. `ControlCommand` rejects a non-planar acceleration vector.
3. `flight_dynamics_step` exists, has the same public signature as
   before the refactor, and rewraps `NextAircraftStates` before
   returning.
4. `flow.py`'s five run-scoped types are `Sampled`; `AircraftStates` and
   every flow-produced type are not.
5. No test file imports a module that no longer exists.
6. `tests/test_package_import.py::test_every_module_imports` would
   succeed against every module under the new layout (verified by
   `grep`-confirming no stale import remains, since dynamic execution
   is not available in this environment -- see Validator results).

## Required tests

Every test enumerated in "Exact files/interfaces affected" above must
be run (owed to the project owner -- see Validator results for why this
slice could not run them itself).

## Risks

- Cannot execute `pytest`/`ruff`/`mypy` in this environment (the
  `.venv` this repository resolves against is native macOS; this work
  was done through a Linux sandbox that cannot execute those binaries).
  Mitigated by: `py_compile` on every touched file, a `grep` sweep for
  every stale reference pattern, and an independent pure-Python
  re-derivation of every hand-computed equation value in
  `test_car_following.py`, matching exactly. Not a substitute for
  actually running the suite -- see Validator results.

## Handoff to Implementer

Proceed with decisions 1-9 above; no open questions escalated to the
project owner.
