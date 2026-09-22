# Step 01 — Architect results (driver)

## Scope

`scenario.py` (deterministic scenario definitions) and the driver half
of `run_simulation.py` (`run()`: open one `Session`, feed the five
`Sampled` run-scoped inputs once, loop `session.invoke(states)` per
step, rewrap `NextAircraftStates` before re-feeding). Does not include
the viewer/HTML half — that is Step 2's scope, though both ended up
implemented in the same file (see Decision 4 below).

## Repository evidence

-   `docs/flight_dynamics_docs/implementation_state.md`'s Status section
    confirms Slice 10 is COMPLETE — the hard prerequisite this
    directory's `AGENTS.md` requires before Step 1 can start.
-   `flow.py`'s own "Sampled inputs (Slice 10)" docstring section
    already documents the exact calling pattern a long-lived `Session`
    driver should use: feed the five `Sampled` artifacts once, then
    `session.invoke(states)` per step.
-   `tests/test_end_to_end.py` has an already-hand-verified,
    collision-free three-aircraft convoy scenario; `tests/test_flow.py::
    test_flow_detects_a_genuine_collision_end_to_end` has an
    already-hand-verified genuine-collision scenario. `PLAN.md`'s Phase
    1/2 explicitly directs reusing both rather than inventing new
    numbers.
-   `reed/execution/session.py` (read directly, Slice 10's own
    discipline continued here): `Session.invoke(value)` =
    `feed(value); push(); return snapshot()`. `Session.snapshot()`
    returns an immutable `Snapshot`; `Snapshot.__getitem__` raises
    `KeyError` if the type was never produced — safe to index directly
    here since `build_flow()`'s graph always produces
    `NextAircraftStates` and `Events` once `AircraftStates` fires.

## Existing implementation inventory

`build_flow()`, `AircraftFleet`/`Pilots`/`OperatingConditionsSet`/
`PerceptionConfig`/`DeltaT` artifact types, `NextAircraftStates`, and
`Events`/`CollisionEvent` all already exist and are reused unchanged
from the core flow (`src/loom/nodes/flight_dynamics/`). Nothing in the
core flow needed to change for this step.

## Applicable invariants

Invariant #8 (`FlightDynamicsFlow` does not own multi-step orchestration
or the simulation clock) is this driver's entire reason to exist as
*example* code rather than core code: looping `session.invoke()` and
carrying `states` forward between iterations is exactly the
caller-owned orchestration the flow itself deliberately does not
provide.

## Decisions

1.  **One long-lived `Session` for the whole run**, not one
    `flight_dynamics_step()` call per step. `flight_dynamics_step`
    intentionally rebuilds a fresh `Flow`/`Session` every call (correct
    for a single-step facade with no cross-call state); a driver that
    wants `Sampled`'s benefit — feed run-scoped config once, not every
    tick — must hold one `Session` open itself. Rejected alternative:
    calling `flight_dynamics_step` in a loop, which is simpler but
    exercises none of the `Sampled` machinery this example was
    specifically proposed to validate (per the conversation that led to
    this track).
2.  **Rewrap `NextAircraftStates` into `AircraftStates` before the next
    `invoke()`**, exactly as `flight_dynamics_step` does internally.
    Confirmed necessary, not just copied out of caution: Reed dispatches
    a fed value by its exact runtime `type()`
    (`Session._record_input`/`_triggering_types`), so feeding the
    subtype back in finds zero consumers and the next step silently
    produces nothing — the same regression
    `test_flow.py::test_returned_states_can_be_fed_back_in_directly`
    was written against for the old facade.
3.  **Two scenarios, not one**: `convoy_scenario()` (the primary,
    collision-free case `PLAN.md` Phase 1 asks for) and
    `head_on_collision_scenario()` (added beyond the minimum Phase 1
    checklist, pulling forward `PLAN.md` Phase 2's "reproduce
    `test_flow.py`'s old head-on scenario... to confirm the marker
    fires" so both scenarios are available from one driver rather than
    written ad hoc during Step 2). Both scenarios' every number is
    copied verbatim from an already-hand-verified test, not invented.
4.  **Driver and viewer implemented in one file
    (`run_simulation.py`)**, not two, even though `AGENTS.md` tracks
    them as separate Steps with separate governance. Reasoning: they
    share one CLI entry point and `PLAN.md`'s own Phase 3 goal is "one
    command to run" — splitting into two files would mean either a
    second CLI script or an import between them for no isolation
    benefit (the viewer needs the driver's `StepRecord` list directly
    in memory; there is no reason to serialize to disk and reload
    between them). The Step 1/Step 2 governance separation is about
    *decisions and review*, not about *file boundaries* — this decision
    is recorded here and cross-referenced from
    `step-02-architect-results.md` rather than silently assumed.
5.  **`StepRecord` carries positions only, not velocities**, contrary to
    an earlier informal sketch. The viewer (Step 2) only ever needs
    position to draw a top-down trace; carrying velocity through would
    be dead data for this minimal example. If a future extension wants
    a velocity readout, it is a small, additive change to `StepRecord`
    and `_trace_json`, not a redesign.
6.  **Sibling import (`from scenario import ...`), not a package
    import.** `run_simulation.py` is invoked directly
    (`python examples/flight_dynamics_viewer/run_simulation.py`), which
    Python resolves by prepending the script's own directory to
    `sys.path` — a plain `import scenario` works regardless of the
    caller's working directory, with no `__init__.py`/package
    installation needed for `examples/`. Matches `pyproject.toml`'s own
    exclusion of `examples/` from `ruff`'s `src=[...]` and pytest's
    `testpaths=[...]` (`PLAN.md` Phase 3) — this directory is
    deliberately not a package.

## Alternatives considered

-   A driver that re-feeds all five run-scoped inputs on every step
    (i.e., ignoring `Sampled` and calling `flight_dynamics_step` in a
    loop) — rejected per Decision 1.
-   A third, larger stress scenario (many aircraft) — rejected as
    unnecessary for a *minimal* validator (`AGENTS.md`'s Mission
    statement: "minimal, dependency-free example"); two scenarios
    already exercise both the positive (car-following holds) and
    negative (collision marker fires correctly) cases.

## External evidence, if used

Reed's installed source (`reed/execution/session.py`), read directly —
same discipline as Slice 10 and the core AGENTS.md's "Reed-facing APIs"
requirement.

## Exact files/interfaces affected

`examples/flight_dynamics_viewer/scenario.py` (new),
`examples/flight_dynamics_viewer/run_simulation.py` (new, driver half:
`StepRecord`, `run()`). No core-flow files touched.

## Acceptance criteria

1.  `scenario.py` exposes `convoy_scenario()`, `head_on_collision_scenario()`,
    and a `SCENARIOS` registry keyed by scenario name.
2.  Every number in both scenarios traces to an existing, already-passing
    test — no invented physics inputs.
3.  `run()` opens exactly one `Flow`/`Session` per call and feeds each
    `Sampled` input exactly once, not once per step.
4.  `run()` correctly rewraps `NextAircraftStates` before the next
    `session.invoke()` call.
5.  `run_simulation.py` is syntactically valid Python (checkable in this
    sandbox) — dynamic correctness (does it actually run against real
    `reed`/`numpy`) cannot be checked here; see Validator doc.

## Required tests

None added as automated tests — `AGENTS.md`'s own guidance for this
track ("a Reed-composition regression test for Step 1 is worth having")
is noted as non-blocking future work (see Implementer doc); this step
ships as example code exercised by running it, consistent with
`examples/` sitting outside `pytest`'s `testpaths`.

## Risks

Same environment risk as Slice 10: this sandbox cannot execute
`python examples/flight_dynamics_viewer/run_simulation.py` (needs
`numpy`/`reed`/`loom` installed, i.e. the project's real `.venv`, which
only runs on the owner's actual Mac Terminal). Mitigated the same way:
`py_compile` for syntax, a manual line-by-line trace of `run()`'s Reed
API usage against the source read in "External evidence" above, plus —
new for this step — extracting and syntax/smoke-checking the embedded
JS with Node (available in this sandbox), which is real, non-fabricated
verification of the viewer half even though the Python glue could not
be dynamically exercised.

## Handoff to Implementer

Proceed with Decisions 1-6 above. No open questions escalated — consistent
with the project owner's standing "implemente até o fim" instruction.
