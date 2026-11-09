# Slice 10 — Implementer results

Restore an end-to-end-runnable `FlightDynamicsFlow` against the owner's
own `artifacts/`/`stages/`/`pilots/` refactor. Executes the decisions in
`slice-10-architect-results.md`.

## Changes made

1.  **`src/loom/pilots/car_following.py`** — full implementation of
    `CarFollowingPilot`, replacing the `NotImplementedError` stub. Ports
    every pure equation function from the pre-refactor
    `nodes/flight_dynamics/control.py` (recovered via
    `git show 2ee5eb7:src/loom/nodes/flight_dynamics/control.py`)
    verbatim: `longitudinal_direction`, `longitudinal_velocity`,
    `longitudinal_position`, `longitudinal_gap`, `approach_rate`,
    `minimum_longitudinal_separation`, `interaction_separation`,
    `velocity_in_acceleration`, `velocity_in_braking`,
    `velocity_reference`, `dynamic_interaction_separation`,
    `_clamp_acceleration`, `free_flow_acceleration`,
    `follower_acceleration`, `select_leader` (equations.md, Eq. 3-13).
    `CarFollowingPilot` keeps the owner's own refactored field shape
    (`max_acceleration`, `max_deceleration`, `max_velocity`,
    `reaction_time`) rather than reverting it; `__post_init__` validates
    all three limits are positive; `act()` validates `delta_t > 0` and
    delegates to `_compute_acceleration`, which resolves direction,
    distance traveled/remaining, follower velocity, `v_ref`, and the
    leader (via `select_leader`) before dispatching to
    `free_flow_acceleration` (no leader) or `follower_acceleration`
    (leader present), clamped through `_clamp_acceleration` in the
    free-flow branch (the follower branch already clamps internally).
2.  **`src/loom/nodes/flight_dynamics/artifacts/control.py`** —
    `ControlCommand.__post_init__` now calls
    `require_planar("acceleration", self.acceleration)`. This validation
    existed on the pre-refactor type and was silently dropped in the
    owner's refactor; restored as a correctness fix independent of the
    `NotImplementedError` regression.
3.  **`src/loom/nodes/flight_dynamics/stages/__init__.py`** — new,
    previously-missing package marker (`artifacts/` already had one;
    `stages/` did not).
4.  **`src/loom/nodes/flight_dynamics/flow.py`** — full rewrite.
    `Annotated[Type, Sampled]` applied to the five run-scoped consumed
    types (`OperatingConditionsSet`, `PerceptionConfig`, `Pilots` on
    `perception`/`control`; `AircraftFleet`, `DeltaT` on
    `kinematics`/wherever else consumed) so a long-lived `Session` can
    `feed()` them once and call `invoke(states)` repeatedly without
    re-feeding config every tick (verified against
    `reed/execution/session.py`'s `_is_fully_covered`/
    `_is_eligible_to_fire` — a `Sampled` type must still be fed at least
    once to satisfy coverage, but its arrival never marks a node fresh
    under the default `ALL_INPUTS_CHANGED`). Restored
    `flight_dynamics_step(states, *, aircraft, pilots,
    operating_conditions, radius, delta_t) -> tuple[AircraftStates,
    Events]` as a facade over `Session`: opens `flow.session()`, feeds
    the five run-scoped inputs once, calls `session.invoke(states)`, and
    unwraps `NextAircraftStates` back into a plain `AircraftStates`
    before returning (Reed dispatches by exact `type(value)`, so the
    subtype cannot be fed back in directly — the same constraint the
    Architect doc's Decision 6 records, and which `examples/
    flight_dynamics_viewer` must independently observe in its own
    driver). Kept the function's pre-refactor public signature
    unchanged so existing call sites and tests needed no behavioral
    rewrite.
5.  **Nine test files** brought back in line with the new module layout
    and constructors:
    -   `tests/test_control.py` deleted (obsolete path,
        `nodes/flight_dynamics/control.py` no longer exists); replaced
        by `tests/test_car_following.py` — same 22 hand-computed
        equation assertions plus one new
        `test_pilot_rejects_nonpositive_limits`, against
        `loom.pilots.car_following` and the new `CarFollowingPilot(...)`
        3-float constructor via a `_pilot()` helper.
    -   `tests/test_perception.py`, `tests/test_final_state.py`,
        `tests/test_event_detection.py`, `tests/test_package_import.py`
        — import-path fixes only (`stages.*`/`artifacts.*`), no
        assertion changes.
    -   `tests/test_kinematics.py`, `tests/test_domain_artifacts.py` —
        import-path fixes plus every `ControlCommand(acceleration=...)`
        call site updated to include the now-required
        `aircraft_id=...`.
    -   `tests/test_domain_artifacts.py` — additionally,
        `test_observation_lane_direction_is_derived` replaced with
        `test_operating_conditions_priority_defaults_to_normal`: the
        current `Observation` shape has no `lane_direction` property
        (Architect Decision 8 — not restored, the owner's own recent
        edit to `Observation` takes precedence over reverting it per
        AGENTS.md's source-of-truth order).
    -   `tests/test_flow.py` — full rewrite: import paths fixed,
        `_pilot()` helper added, `build_flow()` now called with zero
        arguments in the topology test (it used to take
        `aircraft`/`pilots`/`operating_conditions`/`radius`/`delta_t`
        directly; those now live on `Session`, not `build_flow()`), all
        "Run"/"`Run.publish`" docstring references updated to
        "Session"/"`Session.push()`".
    -   `tests/test_end_to_end.py` — full rewrite: import paths fixed,
        `CarFollowingPilot(...)` call sites updated to the new
        3-float-argument shape; the three-aircraft convoy scenario
        numbers and all assertions unchanged.

## Existing code reused

The entire mathematical core of `car_following.py` (all 15 functions) is
a verbatim port from `git show 2ee5eb7:...control.py`, not a rewrite —
per AGENTS.md's source-of-truth precedence, the last validated
implementation is authoritative over re-deriving the equations from
`equations.md` a second time. `flight_dynamics_step`'s signature and
`build_flow()`'s node wiring are likewise reused unchanged from Slice
8/9; only the body of `flight_dynamics_step` changed, to go through
`Session` instead of the old `Run`.

## Files changed

```text
src/loom/pilots/car_following.py                        (full rewrite)
src/loom/nodes/flight_dynamics/artifacts/control.py      (+2 lines)
src/loom/nodes/flight_dynamics/stages/__init__.py         (new)
src/loom/nodes/flight_dynamics/flow.py                    (full rewrite)
tests/test_control.py                                     (deleted)
tests/test_car_following.py                                (new)
tests/test_perception.py                                  (import fixes)
tests/test_final_state.py                                 (import fixes)
tests/test_event_detection.py                              (import fixes)
tests/test_package_import.py                               (import fix)
tests/test_kinematics.py                            (import + ctor fixes)
tests/test_domain_artifacts.py                       (import + ctor + 1 test swap)
tests/test_flow.py                                         (full rewrite)
tests/test_end_to_end.py                                    (full rewrite)
```

## Tests added/changed

-   `test_car_following.py::test_pilot_rejects_nonpositive_limits` — new,
    exercises `__post_init__`'s three `ValueError` guards.
-   `test_domain_artifacts.py::test_operating_conditions_priority_defaults_to_normal`
    — new, replaces the removed `lane_direction` test; asserts
    `OperatingConditions.priority` defaults to `"normal"` (the property
    the old test's setup data was actually exercising, once the
    `lane_direction` half is dropped).
-   All other test changes are mechanical (import path, constructor
    shape) with pre-existing assertions and expected values unchanged.

## Commands/checks executed

**Could not run `pytest`, `ruff check`, `ruff format --check`, or
`mypy`.** This `device_bash` shell runs inside a Linux (Ubuntu 22.04,
`aarch64`) sandbox; the project's own `.venv` (rebuilt on the owner's
real Mac Terminal) contains native macOS Mach-O arm64 binaries. Running
`.venv/bin/pytest` or `.venv/bin/ruff` from this shell fails immediately
("Exec format error" / broken interpreter symlink) — confirmed via
`file .venv/bin/ruff` and direct execution attempts. This is a permanent
environment mismatch, not a transient failure, and it is unfixable from
within this sandbox. In its place, three substitute checks were run,
none of which is equivalent to the real commands:

1.  `python3 -m py_compile` over every `.py` file under `src/`, `tests/`,
    and `examples/`, using this sandbox's own system Python 3.10.12 (no
    project dependencies required, syntax-only) — clean, zero errors,
    after this session's changes.
2.  `grep`-based structural sweeps across `src/` and `tests/`:
    -   zero remaining imports of the pre-refactor flat modules
        (`nodes.flight_dynamics.control`, `.event_detection` as a flat
        module, `.final_state`, `.kinematics` as a flat module,
        `.observation`, `.operating_conditions` under `nodes/`,
        `.perception` as a flat module, `.trajectory`);
    -   zero remaining `CarFollowingPilot(aircraft=` constructor calls
        in executable code (only in prose comments referring to the old
        shape);
    -   zero remaining `ControlCommand(acceleration=` calls missing
        `aircraft_id=`;
    -   zero remaining `Loom.src.loom` stray import prefixes;
    -   exactly one definition each of `decide_all` (`stages/control.py`)
        and `flight_dynamics_step` (`flow.py`) — the duplicate-definition
        class of bug found and fixed earlier this session did not
        recur.
3.  An independent, from-scratch numeric re-derivation
    (`verify_math.py`, system Python, no numpy) of all 13 pure-float
    equation functions in `car_following.py`, each checked against the
    original hand-computed `pytest.approx` expected values already
    present in the pre-refactor test suite. All 13 values matched
    exactly (e.g. `follower_acceleration(...) == 0.04322605164745541`).

## Results

-   `py_compile`: clean across all touched and untouched files.
-   `grep` sweep: no stale references, no duplicate definitions, no
    missing-argument call sites found.
-   Numeric re-derivation: 13/13 equation values match.
-   No dynamic test execution (pytest), no lint (ruff), no type check
    (mypy) — see "Commands/checks executed" above. This is the one gap
    between what was verified here and what AGENTS.md's Validator role
    normally requires; it is carried forward explicitly rather than
    silently assumed passing.

## Deviations from plan

None from the Architect doc's nine decisions. One process deviation from
AGENTS.md's normal sequencing: per the project owner's explicit
instruction to implement through to completion without pausing between
steps, the Architect doc (`slice-10-architect-results.md`) was written
*after* the code changes rather than before, documenting decisions that
were already made and implemented. The decisions themselves were made
using the same evidence-first discipline (reading `git show 2ee5eb7`,
reading Reed's installed source, checking AGENTS.md's invariants) the
normal ordering would have produced; only the order of writing the
record changed, not the standard of care behind the decisions.

## Remaining concerns

-   The `pytest`/`ruff`/`mypy` gap above is the only open item. It
    requires the project owner's own real Terminal (the environment
    where `.venv`'s binaries actually run) — `uv run pytest -v`,
    `uv run ruff check src/ tests/`, `uv run mypy src/` (or the
    project's usual `pyproject.toml`-declared equivalents). This is
    reported as a stated environmental fact for the Validator to weigh,
    not escalated as a question.
-   `not_to_do.md` and `flight_dynamics_taxonomy.md` were not
    cross-checked against the new `artifacts/`/`stages/`/`pilots/`
    layout in this slice; worth a follow-up read if either is
    referenced again before Slice 11 or later work.

## Handoff to Validator

All nine Architect acceptance criteria are addressed by the changes
above. Independent review should focus on: (1) whether the `Sampled`
placement in `flow.py` is correct per Reed's actual `_is_eligible_to_fire`
semantics, not just per this doc's claim; (2) whether the ported
equations in `car_following.py` are a faithful, not just
syntactically-valid, port of `git show 2ee5eb7:...control.py`; (3)
whether the nine decisions in the Architect doc are each defensible
against AGENTS.md's 12 invariants; (4) whether the "no dynamic
verification" gap is acceptable for a `PASS` verdict given everything
that *could* be checked was checked and found clean.
