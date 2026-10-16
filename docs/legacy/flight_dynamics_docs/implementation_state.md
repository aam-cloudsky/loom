# Flight Dynamics Implementation State

## Status

**Phase:** Slice 10 COMPLETE (Validator verdict `PASS`, with one
non-blocking follow-up -- see below). V1 shipped complete as of Slice 9
(2026-09-19); the owner's own subsequent manual refactor of
`src/loom/nodes/flight_dynamics` and `src/loom/pilots` (separating
`artifacts/`/`stages/`, introducing the `pilots/` package) briefly left
the flow unable to run end to end -- see "Regression found after V1,
resolved in Slice 10" immediately below for the full writeup and its
resolution.

**Current objective:** none in this track. The next work is
`examples/flight_dynamics_viewer` (Track B, its own `AGENTS.md` and
`IMPLEMENTATION_STATE.md` in that directory) -- Slice 10 closing is
exactly the prerequisite that track was waiting on.

**Update -- the owner ran the real commands.** `uv run pytest -v` and
`uv run ruff check src/ tests/` were run for real in the owner's own
Terminal after Slice 10. Result: 87 passed / 2 failed / 1 skipped, plus
3 ruff findings. Both failures and all three lint findings were real,
pre-existing gaps in Slice 10's own `grep`-based sweep, not new
regressions from anything after Slice 10 -- and both are now fixed:

-   `test_package_import.py::test_package_tree_is_discoverable` and
    `::test_state_import_cycle_is_broken` asserted `loom.legacy.*`
    exists. It does not -- the owner's own manual refactor deleted
    `src/loom/legacy/` entirely (confirmed via `git status`: every file
    under it shows `D` against the pre-refactor commit, a clean, total
    removal, not a partial/accidental one). Slice 10's own sweep only
    grepped for the flight-dynamics-specific stale imports it was
    scoped to fix, not this unrelated, already-broken assertion.
    Fixed: both tests updated/removed to match the owner's own decision
    (`not_to_do.md`'s "do not delete legacy code until... explicitly
    rejected" -- the owner's own deletion *is* that explicit rejection).
-   Three `ruff` import-order/`__all__`-sort findings in
    `artifacts/__init__.py` and `stages/perception.py`, introduced by
    Slice 10's own edits to those files and never caught because `ruff`
    could not run in this sandbox. Fixed by hand, matching `ruff`'s own
    suggested diff exactly (verified against the pasted `ruff check`
    output field for field).

**Still outside this sandbox's reach:** `ruff format --check src/ tests/`
and `mypy src/` have still not been run against these two fixes, and
`pytest`/`ruff` have not been *re*-run to confirm the fixes actually
resolve what they were meant to resolve -- both remain the owner's own
next step, same underlying reason as before (native macOS `.venv`
binaries, Linux `device_bash` sandbox). See
`docs/implementation/slice-10-validator-results.md`, "Tooling/package
validation".

## Regression found after V1, resolved in Slice 10

Found while preparing an `examples/` viewer that exercises the flow
end to end (see `examples/flight_dynamics_viewer/PLAN.md` and
`examples/flight_dynamics_viewer/AGENTS.md`). **Resolved as of Slice
10** -- see `docs/implementation/slice-10-architect-results.md`,
`slice-10-implementer-results.md`, and `slice-10-validator-results.md`
(verdict `PASS`) for the full record. The bullets below are kept as the
historical description of the regression as found; each is annotated
with its resolution.

-   `pilots/car_following.py`'s `CarFollowingPilot._compute_acceleration`
    is `raise NotImplementedError("Move the existing car-following
    policy from control.py here.")` -- the pre-refactor
    `control.py`'s car-following law (equations.md, Eq. 3-13) was never
    ported into the new `pilots/` package. No step can run to
    completion until this exists.
    **Resolved:** the full law (all 15 functions, Eq. 3-13) is ported
    verbatim from `git show 2ee5eb7:...control.py` into
    `pilots/car_following.py`; see Slice 10 implementer/validator docs.
-   The `flight_dynamics_step` facade function Slice 8/9 built no
    longer exists; `flow.py` now only exposes `build_flow()`. There is
    currently no driver that runs the flow across multiple steps.
    **Resolved:** `flight_dynamics_step` is restored in `flow.py` with
    its original public signature, now implemented over Reed's
    `Session`/`Sampled` API instead of the retired `Run` API. It still
    runs exactly one step per call, by design (invariant #8) -- a
    multi-step driver is `examples/flight_dynamics_viewer`'s job, not
    this facade's.
-   8 of the 9 files under `tests/` (`test_control.py`,
    `test_domain_artifacts.py`, `test_end_to_end.py`,
    `test_event_detection.py`, `test_final_state.py`, `test_flow.py`,
    `test_kinematics.py`, `test_perception.py`) import the pre-refactor
    flat module layout (`loom.nodes.flight_dynamics.control`, etc.),
    the deleted `flight_dynamics_step`, and the old
    `CarFollowingPilot(aircraft=...)` constructor -- confirmed via
    `grep`, not by running `pytest` (this repo's `.venv` is native
    macOS and cannot execute from the Linux sandbox this note was
    written from). These will not collect against the current layout.
    **Resolved:** all 9 files (the 8 listed plus `test_package_import.py`,
    found to have the same issue during Slice 10) are updated --
    `test_control.py` deleted and replaced by `tests/test_car_following.py`
    (new file, same assertions), the remaining 8 fixed in place.
    **Still not confirmed by an actual `pytest` run** -- see Slice 10's
    Validator doc, "Tooling/package validation", and the Status section
    above.
-   Two duplicate-definition bugs from the same refactor were found and
    fixed separately (not part of this regression, already corrected):
    `NextAircraftStates` and `FlightEvent`/`CollisionEvent` were each
    defined twice (once under `artifacts/`, once under `stages/`);
    `flow.py`'s `control()` called an undefined `decide_all` (now
    restored as `stages/control.py`); several `stages/*.py` files
    imported via a stray `Loom.src.loom....` prefix instead of `loom....`.

**Net effect, updated post-Slice-10:** every "V1 is COMPLETE" checklist
item below that depends on running the flow is now implemented again in
source and verified by static/manual means (see Slice 10 docs); the one
remaining gap against the original Slice 9 bar is that this has not yet
been confirmed by an actual `pytest`/`ruff`/`mypy` run, for the
environment reasons explained above. Historical note, accurate at the
time it was written: none of those checklist items held against the
repository as it stood immediately after the owner's refactor and
before Slice 10 started.

## Agreed architecture

The current target flow is:

``` text
AircraftStates(t)
      │
      ▼
Perception
      │
Observations
      │
      ▼
Control / Pilot
      │
ControlCommands
      │
      ▼
Kinematics
      │
Trajectories
   ┌──┴─────────────┐
   ▼                ▼
Final State     Event Detection
   │                │
   ▼                ▼
AircraftStates'   Events
```

`Final State` also receives the original `AircraftStates(t)` snapshot.

## Key decisions already made

-   The flow is named `FlightDynamicsFlow`, not `AircraftDynamicsFlow`.
-   `Aircraft` does not own its pilot.
-   `Pilot` is a policy/controller that consumes an observation and
    emits an action.
-   The foundation-model analogy of observation + capabilities -\>
    action is conceptual only.
-   `Perception` is explicit even in V1.
-   V1 perception may be very simple: own state plus neighboring
    aircraft within a radius.
-   Every aircraft observes the same logical snapshot (X_t).
-   Kinematics does not contain behavioral/control policy.
-   Kinematics produces a trajectory representation used by both
    final-state construction and event detection.
-   Final-state construction also receives the previous `AircraftState`.
-   Events describe what happened during the interval and do not mutate
    aircraft state.
-   Shared domain artifacts should not automatically be buried under
    `nodes/flight_dynamics`; package placement must reflect
    reuse/ownership.

### Accepted decision --- asymmetric acceleration and braking limits

The model keeps **two distinct symbols**, `a_max` for acceleration and
`b_max` for braking, throughout the equations, following the original
Intelligent Driver Model formulation.

The research proposal
(`references/raw/research_proposal/02.09.2026 - davi.aragao - research
proposal.pdf`) writes a single `a_max` in Equations 3, 8, 12 and 13. That
is the *a = b* special case, collapsed early in the write-up rather than
in the model itself.

Loom therefore implements the general asymmetric form and obtains the
proposal's equations by configuring `a_max = b_max` in the aircraft
**definition**, never by collapsing the symbols inside the equations.
This decision is the project owner's and is authoritative; Slice 4
transcribes the resulting equations into `equations.md` with the
supporting citation.

### Constraint discovered --- Reed resolves node annotations at runtime

Reed calls
`typing.get_type_hints(function, globalns=function.__globals__)` in
`reed/composition/node/domain_signature.py` when a node is added to a
`Flow`. Verified empirically: a node function annotated with a name that
is only imported under `if TYPE_CHECKING:` raises `NameError` at
composition time.

Consequence: **every type used in the signature of a node function must
be imported at runtime.** The `TYPE_CHECKING` guards introduced by Slice
0 decision D0.4 are confined to `loom.states`, which Reed does not
introspect, so they are safe today. Slices 3 through 8 must not extend
that pattern to node signatures.

## Repository condition observed before implementation

The working tree currently appears partially reorganized and
mechanically inconsistent.

Observed/reported symptoms include:

-   incomplete/broken imports in `flow.py`;
-   unresolved symbols such as perception, propagation, final-state
    application, and event detection;
-   package/folder organization still in transition;
-   `pyproject.toml` and environment configuration require review;
-   `.venv`/interpreter/project resolution appears inconsistent;
-   several pieces of the desired implementation already exist and
    should be recovered rather than recreated.

The screenshot used during planning showed VS Code/Pylance/Ruff
reporting multiple unresolved names in the in-progress flow composition.
This should be treated as a repository-recovery problem first, not
evidence that the architecture itself is wrong.

## Slice tracker

  Slice   Name                                  State
  ------- ------------------------------------- ---------
  0       Repository and environment recovery   COMPLETE
  1       Inventory and package boundary        COMPLETE
  2       Domain artifacts and contracts        COMPLETE
  3       Perception                            COMPLETE
  4       Pilot/control extraction              COMPLETE
  5       Kinematics and trajectory             COMPLETE
  6       Final state                           COMPLETE
  7       Event detection                       COMPLETE
  8       Flow composition                      COMPLETE
  9       Integration and cleanup               COMPLETE
  10      Core fix -- restore end-to-end flow   COMPLETE

### Slice 00 --- Repository and environment recovery

**Status:** COMPLETE. Validator verdict `PASS`
(`docs/implementation/slice-00-validator-results.md`).

**Summary:** the repository is now mechanically trustworthy. The project
declares a build system and installs as a real package, every directory
under `src/loom` is a regular package, no module imports through the
non-existent `Loom.src.loom` prefix, the state import cycle is broken,
and pytest, ruff and mypy run reproducibly from `pyproject.toml`.

**Files changed:** `pyproject.toml`; import headers only in
`states/{aircraft,droneport,mission,lane,payload}.py` and
`nodes/aircraft_dynamics.py`; six new `__init__.py`; `tests/`;
`.vscode/settings.json`; `../loom.code-workspace` (outside the
repository).

**Decisions:** D0.1 hatchling build backend targeting `src/loom`; D0.2
explicit `__init__.py` everywhere; D0.3 import-path correction only; D0.4
break the state cycle with `TYPE_CHECKING` rather than reorganizing; D0.5
pytest + ruff + mypy as a PEP 735 `dev` group; D0.6 keep
`requires-python = ">=3.12"`; D0.7 defer the 22 `F821` errors to later
slices behind a transitional, self-expiring exclusion; D0.8 workspace and
editor configuration; D0.9 `uv.lock` stays untracked.

**Validation:** 17 tests pass; `ruff check` clean; the package imports
from a clean environment built only from a wheel, with no `PYTHONPATH`;
the exclusion lists in `pyproject.toml`, the mypy `exclude` regex and
`SKETCH_MODULES` were verified to agree; the tests were verified
non-tautological by mutation.

**Open questions carried into Slice 1:**

-   `kinematics/trajectory.py` is **partially correct, not a sketch**. It
    has a complete `Trajectory` dataclass and a working `apply_trajectory`
    body; only `AircraftState` and `dataclasses.replace` were never
    imported. Slice 6 must reuse it.
-   `states/droneport.py:16` annotates `fleet: [Aircraft]`, which is not
    a valid type. Masked at runtime by `from __future__ import
    annotations`; only mypy sees it.
-   `kinematics.py` binds the name `velocity` to a scalar longitudinal
    speed and then rebinds it to a vector. This is the scalar/vector
    ambiguity `equations.md` asks Slices 4 and 5 to resolve, and it is
    the source of both remaining mypy errors.
-   `kinematics.py` `propagate()` mutates the `Aircraft` passed to it and
    returns the same object. This violates invariants I2 and I6 and must
    not survive into the V1 flow.
-   `Aircraft` is defined twice: `states/aircraft.py` and
    `nodes/flight_dynamics/input/aircraft.py`. Slice 1 must resolve the
    duplicate.
-   `minimum_longitudinal_separation(velocity, b_max, reaction_time)`
    takes three adjacent positional floats that can be swapped silently.

**Known non-blocking debt:** `ruff format` would rewrite seven
pre-existing files and is deliberately not yet part of the gate;
format-on-save is disabled in `.vscode/settings.json` until Slice 9
performs the one-time repository-wide format. mypy reports four
pre-existing errors, all listed above. The built wheel declares
`Requires-Dist: reed-sync`, which cannot be resolved from PyPI because
Reed is a private Git dependency; consumers must install Loom through uv
with `[tool.uv.sources]`, or with `--no-deps`.

**Action required from the developer:** re-run `uv sync` once. The
existing `uv.lock` still records `source = { virtual = "." }` from before
the build system was declared, so the local `.venv` does not yet contain
`loom` and the editor will keep reporting unresolved imports until the
lock is refreshed.

**Next:** Slice 1 --- inventory every existing flight-dynamics symbol and
map it to the agreed architecture.

### Slice 01 — Inventory and package boundary

**Status:** COMPLETE.

**Summary:** every flight-dynamics symbol inventoried and mapped; the
duplicate `Aircraft` resolved in favor of the `Aircraft`/`AircraftState`
split; the deferred corridor/fleet layer (package, particle, lane,
corridor, droneport concepts) quarantined to `loom.legacy` rather than
deleted, per not_to_do.md's "delete only migrated/superseded/obsolete
code" rule.

**Files changed:** `states/*.py` moved to `legacy/*.py` (import prefixes
only); obsolete `aircraft_dynamics.py`/`dynamics_preparation.py` deleted
(classified obsolete: dead imports and an empty-bodied sibling).

**Decisions:** D1.1 `legacy.aircraft.Aircraft` superseded by
`loom.models`; D1.8 leader selection belongs to the pilot (control.py),
not perception.

**Validation:** `tests/test_package_boundary.py` established (legacy
self-containment, no V1 dependency on legacy).

**Next:** Slice 2 — domain artifacts and contracts.

### Slice 02 — Domain artifacts and contracts

**Status:** COMPLETE.

**Summary:** `loom.models` created (`Aircraft`, `AircraftId`,
`AircraftState`, `AircraftStates`) as the shared, flow-agnostic domain
vocabulary; `loom.nodes.flight_dynamics` flattened; the 2D-lock invariant
(`require_planar`, Z fixed at 0 — project owner's explicit instruction)
established at `AircraftState`/`ControlCommand`/`Trajectory`
construction; `Observation` enlarged per the project owner's request to
carry mission info (origin/destination via `OperatingConditions`),
package priority, and a derived `lane_direction` — beyond the taxonomy's
original "own state + neighbors," justified because every added field is
still per-aircraft, already-scoped information, not arbitrary global
state.

**Files changed:** `models/{__init__,aircraft,geometry}.py` (new);
`nodes/flight_dynamics/{operating_conditions,observation}.py` (new).

**Decisions:** self-expiring `NotImplementedError` stub pattern
established for incomplete functions, paired with a test asserting the
raise that is designed to fail (and force an update) the moment the
function is completed.

**Validation:** `tests/test_domain_artifacts.py` established (planarity,
`AircraftStates` snapshot lookup, `Observation.lane_direction`).

**Next:** Slice 3 — perception.

### Slice 03 — Perception

**Status:** COMPLETE.

**Summary:** `perceive`/`perceive_all` implemented. Boundary decisions
fixed: Euclidean metric, self-exclusion by identity (not distance),
inclusive radius boundary (`distance <= radius`), deterministic neighbor
ordering from `AircraftStates.states`' own order. Leader selection
confirmed to belong to the pilot, not perception (D1.8).

**Files changed:** `nodes/flight_dynamics/perception.py` (new).

**Validation:** `tests/test_perception.py` (own-state derivation,
self-exclusion, inclusive radius, deterministic ordering, common-snapshot
invariant I1).

**Next:** Slice 4 — pilot/control extraction.

### Slice 04 — Pilot/control extraction

**Status:** COMPLETE.

**Summary:** the research proposal's car-following model (Eq. 3-13)
fully recovered and reconciled against the pre-decomposition
implementation, with five documented conflicts resolved and cited —
`equations.md` (170 lines) is now the frozen, authoritative mathematical
reference. `CarFollowingPilot.act` implemented, orchestrating
minimum/interaction separation, the reference velocity profile
`v_ref(x)`, and the IDM-based interaction law. Collision avoidance
(a standing question from the project owner: "busque o collision
avoidance mais simplezinho possível... determinístico") resolved as the
acceleration clamp to `[-b_max, a_max]` plus the `gap <= 0` guard,
citing Albeaik et al. (2022, SIAM J. Applied Dynamical Systems, DOI
10.1137/21M1406477, "Acceleration Projected IDM," Definition 5.6) — the
simplest already-documented, deterministic mechanism satisfying the
project owner's request.

**Key accepted decision (project owner's, authoritative):** `a_max`
(acceleration) and `b_max` (braking) stay distinct symbols in every
equation; the proposal's simplified `a = b` case is obtained only by
setting `a_max = b_max` in the `Aircraft` **definition**, never inside an
equation.

**Files changed:** `nodes/flight_dynamics/control.py` (rewritten);
`equations.md` (rewritten).

**Validation:** `tests/test_control.py` (23 tests, every equation
independently hand-computed, never validated by calling the function
under test with different inputs).

**Next:** Slice 5 — kinematics and trajectory.

### Slice 05 — Kinematics and trajectory

**Status:** COMPLETE.

**Summary:** `kinematics.py` reduced to physics only (Eq. 1's
constant-acceleration integration plus the `v_max` speed-rescaling
bound) — every decision function that used to live there (velocity
reference, gap, interaction separation, follower acceleration) had
already moved to `control.py` in Slice 4. The transitional dependency on
`loom.legacy` this module carried since Slice 1 is fully removed:
`kinematics.py` now imports only `loom.models`.

**Files changed:** `nodes/flight_dynamics/kinematics.py` (rewritten, 302
-> ~85 lines); `nodes/flight_dynamics/trajectory.py` (`Trajectory`
dataclass, planarity-validated).

**Validation:** `tests/test_kinematics.py` (7 tests);
`tests/test_package_boundary.py::test_no_v1_module_depends_on_legacy`
now asserts zero V1 dependents on `loom.legacy` (renamed from
`test_only_kinematics_depends_on_legacy`).

**Next:** Slice 6 — final state.

### Slice 06 — Final state

**Status:** COMPLETE.

**Summary:** `apply_trajectory`'s body reused verbatim from the
pre-decomposition sketch (already correct, only unimportable for two
missing imports, per Slice 0's finding) plus one new defensive
aircraft-id mismatch check.

**Files changed:** `nodes/flight_dynamics/final_state.py` (new).

**Validation:** `tests/test_final_state.py` (3 tests: materialization,
non-mutation of the previous snapshot invariant I6, mismatched-id
rejection).

**Next:** Slice 7 — event detection.

### Slice 07 — Event detection

**Status:** COMPLETE.

**Summary:** `detect_events`/`CollisionEvent` implemented via closest
point of approach (CPA) under linear interpolation between each
trajectory's endpoints — a standard, closed-form technique (a single
quadratic in `s ∈ [0,1]`), chosen because `Trajectory` deliberately does
not store acceleration, so checking only the two endpoints would miss
aircraft that cross paths and separate again within the interval.

**Files changed:** `nodes/flight_dynamics/event_detection.py` (new).

**Validation:** `tests/test_event_detection.py` (8 tests, all
independently hand-computed).

**Next:** Slice 8 — flow composition using Reed.

### Slice 08 — Flow composition (Reed)

**Status:** COMPLETE. Full detail:
`docs/implementation/slice-08-architect-implementer-validator-results.md`.

**Summary:** wired Slices 3-7 together as a `reed.Flow`, matching this
file's own "Agreed architecture" diagram above exactly. Two real Reed
constraints, found by reading Reed's actual source rather than guessed
at, shaped the design: (1) Reed's self-flow rule
(`DomainNodeSignatureParser._validate_self_flow`) forces Final State's
output to be a distinct type from its `AircraftStates` input, resolved
with `NextAircraftStates` (a field-free subclass, internal to the flow —
`flight_dynamics_step` converts it back to plain `AircraftStates` before
returning, a fix added in Slice 9 after an actual multi-step run
surfaced that `Run.publish(...)` dispatches by exact `type(value)`, not
`isinstance`); (2) Reed routes artifacts by `type(value)`, so the
fleet-wide `Observations`/`ControlCommands`/`Trajectories`/`Events`
collections are each their own frozen dataclass, not bare `Mapping`/
`tuple` aliases.

**Files changed:** `observation.py`, `control.py`, `trajectory.py`,
`kinematics.py`, `final_state.py`, `event_detection.py` (fleet-wide
wrapper types and `_all`/`_from_trajectories` functions added
throughout); `flow.py` (rewritten: `build_flow`, `flight_dynamics_step`).

**Validation:** `tests/test_flow.py` (end-to-end wiring cross-checked
against the same computation composed directly without Reed; exact
producer/consumer graph asserted against the architecture diagram).

**Next:** Slice 9 — integration and cleanup.

### Slice 09 — Integration and cleanup

**Status:** COMPLETE. V1 delivered.

**Summary:** repository-wide `ruff format` run once (two remaining
pre-existing unformatted files: `legacy/lane.py`, `models/geometry.py`);
`.vscode/settings.json`'s `formatOnSave` flipped to `true`; the fleet-wide
`Events` wrapper renamed from an earlier `FlightEvents` to `Events` to
match `flight_dynamics_taxonomy.md`'s explicit "Singular and plural
naming" table exactly (a doc/code mismatch caught during this slice's
own "verify docs match code" pass); a real multi-step,
three-aircraft-convoy end-to-end scenario added and run, which is what
surfaced the `NextAircraftStates`/`isinstance`-vs-`type()` bug fixed in
Slice 8's code above. No obsolete files remained to remove — Slices 1-8
already deleted or quarantined everything superseded/obsolete as they
went.

**Files changed:** `pyproject.toml`, `.vscode/settings.json`,
`legacy/lane.py`, `models/geometry.py` (formatting only);
`nodes/flight_dynamics/{event_detection,flow}.py` (`Events` rename,
`NextAircraftStates`-leak fix); `tests/test_flow.py` (rename, two new
regression tests); new `tests/test_end_to_end.py`.

**Validation:** 87 passed, 1 skipped (the intentionally-empty
`SKETCH_MODULES` parametrize) — see "Definition of V1 complete" below.

**Next:** none — V1 is complete. See this file's final wrap-up note to
the project owner (delivered in-chat, not repeated here) for the
deferred PID-controller question and the collision-avoidance answer.

### Slice 10 — Core fix: restore end-to-end flow

**Status:** COMPLETE. Validator verdict `PASS`
(`docs/implementation/slice-10-validator-results.md`), with one
non-blocking follow-up: dynamic `pytest`/`ruff`/`mypy` execution has not
happened against these changes (see that doc's "Tooling/package
validation" and the Status section at the top of this file).

**Summary:** the owner's own manual refactor (separating
`artifacts/`/`stages/`, introducing `pilots/`) had left three things
broken — `CarFollowingPilot` unimplemented, the `flight_dynamics_step`
facade deleted, 9 test files pointing at the old flat-module layout.
This slice restored all three: ported the full car-following law
(Eq. 3-13) from the last validated pre-refactor source into
`pilots/car_following.py`; rebuilt `flight_dynamics_step` over Reed's
new `Session`/`Sampled` API (the old `Run` API this flow was built
against has itself been retired upstream in Reed); fixed all 9 test
files. Also fixed, as a related but independent correctness gap found
along the way: `ControlCommand` was missing the planarity validation
its pre-refactor ancestor had.

**Files changed:** `src/loom/pilots/car_following.py` (full
implementation); `src/loom/nodes/flight_dynamics/artifacts/control.py`
(+`require_planar` call); `src/loom/nodes/flight_dynamics/stages/__init__.py`
(new); `src/loom/nodes/flight_dynamics/flow.py` (full rewrite, `Sampled`
annotations + `Session`-based `flight_dynamics_step`); `tests/test_control.py`
deleted, `tests/test_car_following.py` new; `tests/test_perception.py`,
`tests/test_final_state.py`, `tests/test_event_detection.py`,
`tests/test_package_import.py`, `tests/test_kinematics.py`,
`tests/test_domain_artifacts.py`, `tests/test_flow.py`,
`tests/test_end_to_end.py` all updated.

**Decisions:** see `docs/implementation/slice-10-architect-results.md`,
"## Decisions" (9 numbered decisions) — most notably: keep the owner's
own refactored `CarFollowingPilot` field shape rather than reverting it;
mark five run-scoped `flow.py` inputs `Sampled` so a long-lived `Session`
(needed by the Track B driver) can feed them once; do not restore
`Observation.lane_direction` (the owner's current `Observation` shape
takes precedence over silently reverting their own recent edit);
`flight_dynamics_step` opens a fresh `Session` per call, keeping its
one-step-per-call contract exact per invariant #8.

**Validation:** `python3 -m py_compile` clean across `src/`, `tests/`,
`examples/`; `grep` structural sweep found zero stale imports, zero
duplicate definitions, zero missing-argument call sites; independent
from-scratch numeric re-derivation of all 13 pure-float equation
functions matched the original hand-computed `pytest.approx` values
exactly. **Not run:** `pytest`, `ruff`, `mypy` — this repository's
`.venv` contains native macOS binaries that cannot execute inside the
Linux `device_bash` sandbox this slice was implemented from; see
`docs/implementation/slice-10-validator-results.md` for the exact four
commands the project owner should run in a real Terminal to close this
gap.

**Open questions carried forward:** none blocking. `not_to_do.md` and
`flight_dynamics_taxonomy.md` were not cross-checked against the new
package layout — flagged as non-blocking future work, worth a look
before Slice 11 or later core-flow work.

**Next:** `examples/flight_dynamics_viewer` (Track B) was waiting
specifically on this slice closing (its own `AGENTS.md` refuses to
start Step 1 until this file shows the regression resolved). That work
starts next, under its own orchestrator and state file in that
directory — see `examples/flight_dynamics_viewer/AGENTS.md`,
`PLAN.md`, `IMPLEMENTATION_STATE.md`.

## What should happen next

**Superseded twice over -- kept as historical record.** The original
claim below ("nothing is pending") was accurate as of Slice 9; the
regression note that superseded it pointed at Slice 10; Slice 10 is now
COMPLETE (see "Regression found after V1, resolved in Slice 10" and the
Slice 10 tracker entry above). The actual next step, as of this
writing, is `examples/flight_dynamics_viewer` Track B, Step 1 -- see
that directory's own `AGENTS.md`, `PLAN.md`, and
`IMPLEMENTATION_STATE.md`, which are the process/state documents for
that track (deliberately separate from this file, per that `AGENTS.md`'s
"State file" section).

Nothing was pending for V1 as of Slice 9. All ten slices (0-9) were
COMPLETE, delivered, tested (87 passed, 1 intentional skip), and
self-validated against AGENTS.md's Architect/Implementer/Validator
cycle; see the "Definition of V1 complete" checklist below for the
confirmation recorded against each criterion at that time.

Any further work is future work outside this flow's ownership boundary,
not a continuation of V1:

-   multi-step simulation orchestration (repeated `flight_dynamics_step`
    calls, feeding each step's returned `AircraftStates` back in) is left
    to the external caller by design (flight_dynamics_flow_architecture.md,
    "Ownership boundary");
-   whether a PID controller between pilot and drone would make the
    dynamics more realistic was explicitly deferred by the project owner
    to this final wrap-up -- answered in-chat, not implemented in V1;
-   additional event kinds beyond `CollisionEvent` (`FlightEvent` is
    already an extensible Protocol);
-   the true quadratic-path CPA noted as non-blocking future work in the
    Slice 07 result file, if a future scenario needs more precision than
    the current linear-interpolation CPA.

## Update protocol

Update this file at four moments:

1.  when a slice starts;
2.  after architect conclusions are accepted;
3.  after implementation is completed;
4.  after validator pass/fail.

For each completed slice, append:

``` text
### Slice NN — <name>

Status:
Summary:
Files changed:
Decisions:
Validation:
Open questions:
Next:
```

Keep this file as a concise narrative of implementation history.
Detailed investigations belong in the per-slice result files.

## Definition of V1 complete

V1 is complete when:

-   [x] the project/environment is reproducible -- `uv sync` plus
    `$HOME/devenv` (Python 3.13) reproduce a clean pass of
    `pytest`/`ruff check`/`ruff format --check`/`mypy`;
-   [x] the package structure is coherent -- `loom.models` (shared
    domain vocabulary) / `loom.nodes.flight_dynamics` (the flow's
    stages) / `loom.legacy` (quarantined, self-contained, zero V1
    dependents, `tests/test_package_boundary.py`);
-   [x] the flow runs end to end -- `build_flow`/`flight_dynamics_step`
    (Slice 8), exercised single-step (`tests/test_flow.py`) and
    multi-step across a three-aircraft convoy
    (`tests/test_end_to_end.py`, Slice 9);
-   [x] perception produces observations from one common snapshot --
    `AircraftStates` has no producer inside the Flow, so every pilot
    perceives the same X_t (`test_flow_topology_matches_the_architecture_diagram`,
    `test_two_aircraft_step_matches_direct_composition_and_shares_snapshot`);
-   [x] pilot/control produces commands -- `CarFollowingPilot.act`/
    `decide_all` (Slice 4/8), 23 hand-computed equation tests plus
    fleet-level wiring tests;
-   [x] kinematics produces validated trajectories -- `propagate`/
    `propagate_all` (Slice 5/8), planarity-validated `Trajectory`;
-   [x] final state produces the next snapshot -- `apply_trajectory`/
    `apply_trajectories_all` (Slice 6/8), non-mutation of the previous
    snapshot verified (invariant I6);
-   [x] supported events are detected -- `detect_events`/
    `CollisionEvent` via linear-CPA (Slice 7), including the genuine
    end-to-end collision scenario added in Slice 9
    (`test_flow_detects_a_genuine_collision_end_to_end`);
-   [x] architecture invariants have tests -- I1 (common snapshot), I3/I5
    (read-only perception/event detection), I6 (non-mutation), I7
    (determinism), I10 (no event feedback into control), I11 (Reed
    self-flow) are each covered by a named test or by construction;
-   [x] obsolete transitional code is removed or explicitly retained --
    `aircraft_dynamics.py`/`dynamics_preparation.py` deleted (Slice 1,
    genuinely obsolete); the deferred corridor/fleet/lane/droneport
    layer quarantined to `loom.legacy` rather than deleted, per
    not_to_do.md;
-   [x] documentation matches the implemented system -- this file's
    slice tracker and per-slice entries above reflect the delivered
    code; the `FlightEvents`/`Events` naming mismatch caught and fixed
    in Slice 9's own "verify docs match code" pass;
    `flight_dynamics_taxonomy.md`, `equations.md`, and the per-slice
    result docs in `docs/implementation/` are the detailed record.

**V1 is COMPLETE as of Slice 9.**
