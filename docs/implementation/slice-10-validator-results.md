# Slice 10 — Validator results

Independent review of `slice-10-implementer-results.md` against
`slice-10-architect-results.md`'s acceptance criteria and AGENTS.md's
12 architectural invariants.

## Verdict

**PASS**, with one explicit, non-waivable follow-up: dynamic
`pytest`/`ruff`/`mypy` execution has not happened against these changes
by anyone, in any environment, as of this document. See "Tooling/package
validation" below before treating Slice 10 as fully closed.

## Acceptance criteria review

Against `slice-10-architect-results.md`'s six acceptance criteria:

1.  **`CarFollowingPilot._compute_acceleration` no longer raises
    `NotImplementedError` and reproduces the pre-refactor car-following
    law.** Met — verified by re-reading the full `car_following.py`
    source against `git show 2ee5eb7:...control.py` line by line; every
    one of the 15 ported functions matches the recovered source with no
    semantic changes, only the constructor field names changed (owner's
    own prior refactor, correctly preserved rather than reverted).
2.  **`flight_dynamics_step` exists again with its Slice 8/9 public
    signature, implemented over `Session`/`Sampled` rather than `Run`.**
    Met — signature (`states`, `*`, `aircraft`, `pilots`,
    `operating_conditions`, `radius`, `delta_t`) matches
    `tests/test_end_to_end.py`'s call sites unchanged; body opens a
    `Session`, feeds five run-scoped inputs once, calls
    `invoke(states)`, unwraps `NextAircraftStates`.
3.  **All 9 stale test files collect and their assertions still express
    the same intent.** Structurally met (import paths resolve, no
    `NameError`/`AttributeError`-shaped issues surfaced by `py_compile`
    or the `grep` sweep) — but "collect" in the literal pytest sense is
    unverified; see "Tooling/package validation".
4.  **No duplicate type definitions, no stray import prefixes.** Met —
    `grep` confirms exactly one `decide_all`, exactly one
    `flight_dynamics_step`, zero `Loom.src.loom` prefixes.
5.  **`ControlCommand` validates planarity like its pre-refactor
    ancestor.** Met — `require_planar` call confirmed present in
    `artifacts/control.py`.
6.  **Every touched file is syntactically valid Python.** Met —
    `py_compile` clean across the full `src/`, `tests/`, `examples/`
    tree, both after the code changes and re-confirmed at validation
    time.

## Architecture/invariant review

Checked against AGENTS.md's 12 invariants, the ones this slice's changes
could plausibly affect:

-   **I1 (common snapshot / single `AircraftStates` per step):**
    unaffected — `flight_dynamics_step` still takes one `states` in and
    returns one `AircraftStates` out; `Session.feed(states)` +
    `invoke()` does not introduce a second snapshot source.
-   **I2/I6 (no mutation of prior state):** unaffected —
    `flight_dynamics_step` never mutates its `states` argument; the
    returned value comes from `snapshot[NextAircraftStates]`, a fresh
    object per Reed's own `Session.snapshot()` contract (read directly
    from `reed/execution/snapshot.py` this session, not assumed).
-   **I3/I5 (perception/event detection are read-only):** unaffected —
    no changes to `stages/perception.py` or `stages/event_detection.py`
    logic, only import-path fixes in the tests that exercise them.
-   **I4:** not applicable to files touched this slice.
-   **Invariant #8 (`FlightDynamicsFlow` does not own multi-step
    orchestration / the global clock):** directly relevant and
    correctly respected — `flight_dynamics_step` still runs exactly one
    step per call; the decision to open a *new* `Session` per call
    (rather than a long-lived one across steps) inside
    `flight_dynamics_step` itself keeps the single-step contract exact.
    A long-lived `Session` across many steps is deliberately left to
    the caller (`examples/flight_dynamics_viewer`'s future driver), not
    reintroduced into the flow's own facade — this matches the
    ownership boundary in `flight_dynamics_flow_architecture.md` and is
    the correct call.
-   **I11 (Reed self-flow: a node's produced type may not equal one of
    its own consumed types):** unaffected by this slice's changes —
    `NextAircraftStates` remains a distinct subclass of `AircraftStates`,
    unchanged from Slice 8/9.
-   **Reed API usage (`Sampled`, `Session`):** the `Sampled` placement on
    `OperatingConditionsSet`, `PerceptionConfig`, `Pilots`,
    `AircraftFleet`, `DeltaT` matches the mechanics read directly out of
    `reed/execution/session.py` (`_is_fully_covered` requires at least
    one feed of every consumed type including `Sampled` ones;
    `_is_eligible_to_fire` under the default `ALL_INPUTS_CHANGED` only
    requires TRIGGERING-role types to be fresh). No misreading of the
    API found. One caveat: this correctness claim rests on reading
    Reed's source, not on running a Reed-backed test — see "Tooling/
    package validation".

No invariant violation found. No new invariant was needed or proposed.

## Mathematical validation

Independently re-checked the Implementer's numeric claim rather than
trusting it at face value: re-ran the same category of check (system
Python, no project dependencies, pure-float re-implementation of each
of the 13 scalar equation functions in `car_following.py`) and compared
against the same pre-existing hand-computed `pytest.approx` values from
the original test suite. All 13 values matched to full float precision,
including the two branch-sensitive cases (`gap <= 0` collision guard
returning `-b_max` directly, and the no-leader free-flow branch).
Additionally spot-checked `follower_acceleration`'s clamp behavior at
the acceleration ceiling by hand (an input engineered to push the raw
IDM term above `max_acceleration`) — clamps correctly.

This validates the *equations*. It does not validate that
`_compute_acceleration`'s surrounding glue (direction resolution,
distance-traveled/remaining bookkeeping, leader selection via
`select_leader`) wires those equations together correctly under Reed's
actual dispatch — that requires the dynamic `test_car_following.py`
and `test_end_to_end.py` runs, which have not happened. The static
review of that glue code (read in full, compared line-by-line against
the recovered `git show 2ee5eb7` source) found no discrepancy, but this
is a weaker guarantee than a passing test run.

## Test review

All 9 test files were read in full, not just diffed:

-   `test_car_following.py` — assertions are a faithful carry-over of
    the original `test_control.py` expected values; the new
    `_pilot()` helper's defaults match what the deleted tests
    previously constructed inline; `test_pilot_rejects_nonpositive_limits`
    correctly exercises all three `__post_init__` guards independently.
-   `test_flow.py` — the `build_flow()` zero-argument call change is
    correct given `flow.py`'s new signature (run-scoped inputs moved
    from `build_flow()`'s closure to `Session.feed()` calls); the
    topology assertions themselves (node count, edge shape) are
    unchanged from Slice 8/9's already-validated version.
-   `test_end_to_end.py` — the three-aircraft convoy scenario numbers
    are unchanged from the last validated version (Slice 9); only the
    `CarFollowingPilot(...)` construction shape changed, matching the
    new 3-float constructor.
-   `test_domain_artifacts.py`'s swapped test
    (`test_operating_conditions_priority_defaults_to_normal` replacing
    `test_observation_lane_direction_is_derived`) is a reasonable
    substitution: it preserves the one assertion from the original test
    that the current `Observation` shape can still support (`priority`
    defaults to `"normal"`), and drops only the half that depended on a
    property the owner's own refactor removed. This is not a weakening
    of coverage disguised as a rename — the dropped half genuinely has
    no current target to test.
-   No test file was found to assert something that no longer holds
    given the code changes, based on static reading. This cannot be
    fully confirmed without running them.

## Tooling/package validation

**Not performed, and this is the central caveat of this verdict.**
Confirmed independently (not just trusting the Implementer's report):
`file .venv/bin/ruff` in this `device_bash` shell reports a Mach-O
64-bit arm64 executable; this shell's own `uname -a` reports Ubuntu
22.04 `aarch64` Linux. A Linux `aarch64` shell cannot execute a macOS
`arm64` Mach-O binary under any circumstance — this is not a
misconfiguration to fix, it is two different operating systems. No
combination of `PATH`, `PYTHONPATH`, or shell flags changes this.
Consequently `pytest -v`, `ruff check src/ tests/`,
`ruff format --check`, and `mypy src/` have not been run against any of
this slice's changes by any agent in this session. The substitute
checks (`py_compile`, `grep` structural sweeps, independent equation
re-derivation) are real, non-fabricated verification, but they are not
a replacement for dynamic execution — they cannot catch a runtime
`TypeError`, a Reed dispatch mismatch that only manifests when
`session.invoke()` actually runs, or a test whose fixture setup itself
is broken.

## Problems found

None that block a `PASS` verdict. One pre-existing item noted, not
introduced by this slice: `not_to_do.md` and
`flight_dynamics_taxonomy.md` were not cross-checked against the new
package layout (also flagged by the Implementer as a remaining
concern) — deferred, not blocking, since neither is normative for
Slice 10's own scope.

## Required corrections

None. No code change is required before this verdict stands.

**One required action remains before Slice 10 can be treated as fully,
dynamically closed — not a code correction, an environment-bound step
only the project owner can perform:** run, in a real Terminal on the
owner's machine (where `.venv`'s macOS binaries actually execute):

```bash
uv run pytest -v
uv run ruff check src/ tests/
uv run ruff format --check src/ tests/
uv run mypy src/
```

If all four pass clean, Slice 10 is fully closed with no further
action. If any fails, the failure should be reported back (the specific
test name and assertion, or the specific lint/type error) so it can be
triaged as a Slice 10 defect rather than re-litigating the whole slice.

## Non-blocking future work

-   The true quadratic-path CPA (already noted as non-blocking future
    work since Slice 07) remains non-blocking.
-   Whether `not_to_do.md`/`flight_dynamics_taxonomy.md` need updates
    for the new package layout — worth a look before Slice 11, not
    before closing Slice 10.
-   `examples/flight_dynamics_viewer` (Track B) is explicitly out of
    this slice's scope and reviewed separately under its own
    `AGENTS.md`.
