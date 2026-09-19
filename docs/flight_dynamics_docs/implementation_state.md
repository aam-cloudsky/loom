# Flight Dynamics Implementation State

## Status

**Phase:** V1 COMPLETE. All 10 slices (0-9) delivered, tested, and
self-validated; see "Definition of V1 complete" at the end of this file
for the checked-off criteria and the per-slice files in
`docs/implementation/` for full detail on each decision.

**Current objective:** none remaining for V1. Any further work
(multi-step orchestration by an external caller, the deferred PID/plant
question, additional event kinds) is future work outside this flow's
ownership boundary -- see equations.md and the Slice 8/9 docs.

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

## What should happen next

Nothing is pending for V1. All ten slices (0-9) are COMPLETE, delivered,
tested (87 passed, 1 intentional skip), and self-validated against
AGENTS.md's Architect/Implementer/Validator cycle; see the "Definition
of V1 complete" checklist below for the final confirmation against each
criterion.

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
