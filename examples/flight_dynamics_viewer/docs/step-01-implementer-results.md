# Step 01 — Implementer results (driver)

Executes `step-01-architect-results.md`'s six decisions.

## Changes made

-   **`scenario.py`** (new): `Scenario` frozen dataclass (`name`,
    `description`, `aircraft`, `pilots`, `operating_conditions`,
    `initial_states`, `radius`, `delta_t`, `num_steps`);
    `convoy_scenario()` (three-aircraft convoy, numbers from
    `tests/test_end_to_end.py`, 8 steps, `radius=200.0`,
    `delta_t=1.0`); `head_on_collision_scenario()` (two-aircraft
    perpendicular collision, numbers from `tests/test_flow.py::
    test_flow_detects_a_genuine_collision_end_to_end`, 1 step,
    `radius=0.0`); `SCENARIOS: Mapping[str, Callable[[], Scenario]]`
    registry with keys `"convoy"`/`"collision"`.
-   **`run_simulation.py`** (new), driver half: `StepRecord` frozen
    dataclass (`step`, `time`, `positions`, `collisions`); `run(scenario)
    -> list[StepRecord]` — builds `build_flow()`, opens
    `flow.session()`, feeds `AircraftFleet`/`Pilots`/
    `OperatingConditionsSet`/`PerceptionConfig`/`DeltaT` exactly once
    before the loop, then for each of `scenario.num_steps`:
    `session.invoke(states)`, reads `snapshot[NextAircraftStates]` and
    `snapshot[Events]`, extracts `CollisionEvent`s into
    `(aircraft_id, aircraft_id)` pairs, appends a `StepRecord`, and
    rewraps `states = AircraftStates(states=next_states.states)` before
    the next iteration.
-   `from scenario import SCENARIOS, Scenario` (sibling import, per
    Architect Decision 6).

## Existing code reused

`build_flow()`, all five `Sampled`-annotated artifact input types, and
`NextAircraftStates`/`Events`/`CollisionEvent` are all imported and used
unchanged from the core flow — no core-flow modification needed for
this step.

## Files changed

```text
examples/flight_dynamics_viewer/scenario.py         (new)
examples/flight_dynamics_viewer/run_simulation.py    (new, driver half — see step-02 for the rest)
```

## Tests added/changed

None (see Architect doc, "Required tests" — noted as non-blocking
future work, not a gap silently dropped).

## Commands/checks executed

Same sandbox constraint as Slice 10 — `.venv`'s macOS binaries cannot
execute inside this Linux `device_bash` shell. Ran instead:

1.  `python3 -m py_compile` on both new files (this sandbox's system
    Python 3.10.12) — clean.
2.  Manual line-by-line review of `run()` against
    `reed/execution/session.py`'s actual `feed`/`push`/`snapshot`/
    `invoke`/`_record_input` bodies (read in full during Slice 10 and
    re-checked here) — confirmed `Session.invoke(value)` is exactly
    `feed(value); push(); return snapshot()`, and that feeding
    `NextAircraftStates` back in directly (rather than the rewrapped
    `AircraftStates`) would be silently absorbed with zero consumers,
    confirming Decision 2 is not just cautious but necessary.
3.  Cross-checked every literal number in both `scenario.py` functions
    against the two source tests
    (`test_end_to_end.py`/`test_flow.py::test_flow_detects_a_genuine_collision_end_to_end`)
    field by field — all match exactly, no transcription errors found.

## Results

-   `py_compile`: clean, both files.
-   Manual Reed-API review: no discrepancy found between `run()`'s usage
    and the actual `Session` implementation.
-   Scenario number cross-check: exact match, both scenarios.
-   No dynamic execution — `run_simulation.py` has never actually been
    run against real `reed`/`numpy`/`loom` by anyone. This is the one
    gap carried into the Validator doc, same as Slice 10's own.

## Deviations from plan

`PLAN.md` Phase 1's checklist describes `run_simulation.py` as if it
only contains the driver; in practice the viewer (Step 2) is in the same
file. This is Architect Decision 4, recorded there, not an
undocumented deviation.

## Remaining concerns

The project owner must run
`uv run python examples/flight_dynamics_viewer/run_simulation.py` (and,
to exercise the collision marker, `... --scenario collision`) in a real
Terminal to get the first actual dynamic confirmation that this driver
works end to end. This is a stated environmental fact, not a question.

## Handoff to Validator

Focus on: (1) whether `run()` genuinely uses `Sampled`/`Session`
correctly per Reed's real semantics, not just per this doc's claim; (2)
whether the rewrap-before-refeed step is present and correctly placed
(inside the loop, before the next `invoke`, not after); (3) whether
`scenario.py`'s numbers are a faithful, not just plausible-looking, copy
of their source tests.
