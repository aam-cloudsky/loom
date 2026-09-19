# Flight Dynamics Implementation State

## Status

**Phase:** repository recovered; architectural migration in progress.

**Current objective:** inventory the existing flight-dynamics code, map
every symbol to the agreed architecture, and complete the first
end-to-end `FlightDynamicsFlow` without unnecessarily rewriting working
pieces.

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
  1       Inventory and package boundary        NEXT
  2       Domain artifacts and contracts        Pending
  3       Perception                            Pending
  4       Pilot/control extraction              Pending
  5       Kinematics and trajectory             Pending
  6       Final state                           Pending
  7       Event detection                       Pending
  8       Flow composition                      Pending
  9       Integration and cleanup               Pending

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

## What should happen next

Start **Slice 1 --- Inventory and package boundary**.

Produce a migration table covering every symbol in `src/loom`, resolve
the duplicate `Aircraft`, and decide which types are shared domain
artifacts and which are flow-internal. The open questions listed under
Slice 00 above are its required inputs.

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

-   the project/environment is reproducible;
-   the package structure is coherent;
-   the flow runs end to end;
-   perception produces observations from one common snapshot;
-   pilot/control produces commands;
-   kinematics produces validated trajectories;
-   final state produces the next snapshot;
-   supported events are detected;
-   architecture invariants have tests;
-   obsolete transitional code is removed or explicitly retained;
-   documentation matches the implemented system.
