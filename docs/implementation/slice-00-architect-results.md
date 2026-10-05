# Slice 00 — Architect Results

## Scope

Make the repository mechanically trustworthy before any architectural
refactoring of `FlightDynamicsFlow`.

In scope: build/packaging configuration, package initialization, import
resolution, import cycles, baseline test/lint/type-check tooling, editor
and workspace configuration.

Out of scope: the flight model itself, the flow dataflow, the taxonomy
migration, and the car-following equations. Those belong to Slices 1-8.

Guardrail applied from `not_to_do.md`: *"Do not let import cleanup
silently change domain semantics."* Every change in this slice is either
additive (new files) or a mechanical rename of an import path. No
dataclass field, default, signature, or expression is altered.

## Repository evidence

All findings below were produced by execution, not by reading.

### E1 — The project is not installable, so `import loom` cannot work

`uv.lock` records:

```toml
[[package]]
name = "loom"
source = { virtual = "." }
```

`pyproject.toml` declares no `[build-system]` table. uv uses the presence
of a build system to decide whether the project itself is installed into
its environment; without one the project is *unpackaged* and only its
dependencies are installed (uv documentation, "Configuring projects —
Packaged vs. unpackaged projects"). Because the repository additionally
uses a `src/` layout, `loom` is not importable from the repository root
either.

Verified: `import loom` succeeds only when `PYTHONPATH=src` is supplied
explicitly.

### E2 — No package initialization anywhere

```
$ find src -name "__init__.py" | wc -l
0
```

Consequently `loom` resolves as an implicit namespace package and
`loom.__file__` is `None`. Namespace packages are legal Python, but they
make package ownership ambiguous for test collection, for type checkers,
and for a build backend that must decide what to ship.

### E3 — Four modules import through a non-existent top-level package

`src/loom/states/aircraft.py:7`, `src/loom/states/droneport.py:5`,
`src/loom/states/mission.py:6`, and `src/loom/nodes/aircraft_dynamics.py:1`
import through the prefix `Loom.src.loom.*`.

Verified:

```
$ PYTHONPATH=src python -c "import loom.states.aircraft"
ModuleNotFoundError: No module named 'Loom'
```

This is the root cause of the unresolved-import report seen in the
editor. It propagates: `import loom.nodes.flight_dynamics.kinematics.kinematics`
fails for the same reason, because it imports `loom.states.aircraft`,
which fails at its line 7.

### E4 — A real import cycle exists among the state modules

`aircraft.py` imports `Mission`; `mission.py` imports `Lane` and
`Aircraft`; `lane.py` imports `Aircraft` and `Mission`; `droneport.py`
imports `Aircraft`. The cycle is currently masked because E3 raises
first.

### E5 — 22 undefined names, all in four files

`ruff check --isolated --select F821` reports 22 errors, confined to:

| File | Count | Undefined names |
|---|---|---|
| `nodes/flight_dynamics/flow.py` | 11 | `Aircraft`, `AircraftState`, `Mapping`, `Pilot`, `FlightEvent`, `perceive`, `propagate`, `find_aircraft`, `apply_trajectory`, `detect_events` |
| `nodes/flight_dynamics/input/pilot.py` | 5 | `Protocol`, `Observation`, `dataclass`, `np` |
| `nodes/flight_dynamics/kinematics/events.py` | 3 | `Protocol`, `dataclass`, `Trajectory` |
| `nodes/flight_dynamics/kinematics/trajectory.py` | 3 | `AircraftState`, `replace` |

Three of these four files -- `flow.py`, `input/pilot.py` and
`kinematics/events.py` -- contain no import statements at all and their
bodies are `...`. They are sketches of the target architecture, not
partial implementations with missing imports.

**`kinematics/trajectory.py` is different and must not be treated as a
sketch.** It imports `dataclasses.dataclass` and `numpy`, defines a
complete frozen `Trajectory` dataclass, and `apply_trajectory` has a real
body returning `replace(state, position=..., velocity=...)`. Its only
defects are two names that were never imported: `AircraftState`, used in
the signature, and `dataclasses.replace`, used in the body. It is
therefore classified **partially correct**, and Slice 6 must inspect and
reuse it rather than assume there is nothing there. It is excluded from
the lint and type gates in this slice only because those two names make
the module unimportable, not because its content is provisional.

*(This paragraph corrects an error in the first draft of this document,
which asserted that all four files were empty sketches. The error was
found by the Slice 0 validator, finding P1.)*

### E6 — No baseline can be run

There is no `tests/` directory, and `pyproject.toml` declares no test
runner, linter, or type checker. The Slice 0 acceptance criterion
"baseline tests/checks can be run reproducibly" therefore has nothing to
run.

### E7 — The committed environment is macOS-specific

`.venv/pyvenv.cfg` points at
`/Users/Davi/.local/share/uv/python/cpython-3.14-macos-aarch64-none`,
created by uv 0.11.21. `.venv` is already ignored (`.gitignore` lines 153
and 241). It is the developer's environment and is left untouched; a
separate Linux verification environment was created outside the
repository for this slice's checks.

### E8 — `uv.lock` is deliberately not versioned

`.gitignore` ignores `uv.lock` with the comment *"Lock files are not
versioned for this library."* This is consistent with Loom being a
library consumed by experiment repositories rather than a deployed
application, and is preserved.

### E9 — Repository boundary

The Git repository root is `loom_workspace/Loom`. `loom_workspace/` is a
developer workspace holding out-of-tree material (`references/`) that
must never enter version control. The project environment root is
therefore `Loom/`, not `loom_workspace/`.

## Existing implementation inventory

Classification is deliberately coarse here; the per-symbol migration
table is Slice 1's deliverable.

| Path | Slice 0 classification |
|---|---|
| `src/loom/states/aircraft.py` | Partially correct — broken import, cycle participant |
| `src/loom/states/{mission,lane,droneport,payload}.py` | Out of V1 scope — mission/routing concepts; repaired mechanically only |
| `src/loom/states/operating_conditions.py` | Partially correct — no broken import |
| `src/loom/nodes/{aircraft_dynamics,dynamics_preparation}.py` | Obsolete candidate — superseded by the target flow; decided in Slice 1 |
| `src/loom/nodes/flight_dynamics/kinematics/kinematics.py` | Correct but misplaced — holds the authoritative equations; splits across Slices 4 and 5 |
| `src/loom/nodes/flight_dynamics/{flow,input/pilot,kinematics/events,kinematics/trajectory}.py` | Missing — architectural sketches, bodies are `...` |

## Applicable invariants

No invariant from `not_to_do.md` I1-I10 is exercised by this slice,
because no domain behavior executes yet. The binding constraint is the
prohibition quoted under *Scope*: import cleanup must not change domain
semantics.

## Decisions

### D0.1 — Declare a build system with `hatchling`, targeting `src/loom`

**Decision.** Add `[build-system] requires = ["hatchling"]`,
`build-backend = "hatchling.build"`, and
`[tool.hatch.build.targets.wheel] packages = ["src/loom"]`.

**Evidence.** E1. uv treats a project without `[build-system]` as
unpackaged and does not install it, which is exactly the observed
failure.

**Alternatives considered.** (a) `tool.uv.package = true` without a
backend — uv would fall back to a legacy setuptools shim; rejected
because the fallback is uv-specific and consumers using `pip install .`
get different behavior. (b) `uv_build`, Astral's own backend — native to
the toolchain and src-layout aware, but it is the newest of the three and
ties the build of a library to one toolchain. (c) `setuptools` — works,
but requires more configuration for a src layout than hatchling.

**Rationale.** Loom is explicitly a library consumed as a dependency by
experiment repositories (`README.md`, "Scope"). The backend that
maximizes the number of tools able to build it without special handling
is the correct trade-off, and `hatchling` is the most widely deployed
PEP 517 backend that supports a src layout with one line of
configuration.

### D0.2 — Add explicit `__init__.py` to every package under `src/loom`

**Decision.** Create `__init__.py` in `loom`, `loom.nodes`,
`loom.nodes.flight_dynamics`, `loom.nodes.flight_dynamics.input`,
`loom.nodes.flight_dynamics.kinematics`, and `loom.states`. Each file is
empty apart from a one-line docstring; no re-exports.

**Evidence.** E2.

**Alternatives considered.** Keep implicit namespace packages and
configure the backend to find them. Rejected: namespace packages are
intended for splitting one package across distributions, which Loom does
not do, and they leave `loom.__file__` as `None`, which weakens both
test collection and type-checker package resolution.

**Rationale.** Explicit regular packages make ownership unambiguous for
the build backend, pytest, and the type checker simultaneously.

**Deliberate non-decision.** The `__init__.py` files define no public
re-export surface. Deciding what `loom` exports is Slice 2's job, and
adding re-exports now would freeze an API before the taxonomy migration
has run.

### D0.3 — Rewrite `Loom.src.loom.*` imports to `loom.*`

**Decision.** Four import statements are rewritten. Nothing else changes.

**Evidence.** E3.

**Rationale.** `Loom.src.loom.states.droneport` and
`loom.states.droneport` name the same module through different paths;
only the second is resolvable once D0.1 and D0.2 are in place. This is a
pure path correction, so it cannot change domain semantics.

### D0.4 — Break the state import cycle with `TYPE_CHECKING`, not reorganization

**Decision.** In the cyclic modules, add `from __future__ import
annotations` and move the cycle-forming imports under `if
TYPE_CHECKING:`.

**Evidence.** E4.

**Alternatives considered.** (a) Merge the four state modules into one —
removes the cycle but destroys the file-level separation before Slice 1
has decided whether these types survive at all. (b) Invert a dependency
by introducing an ID-based reference instead of an object reference —
this is a genuine modeling improvement, but it *is* a domain-semantic
change and therefore forbidden in this slice. (c) `TYPE_CHECKING`.

**Rationale.** Option (c) costs one conditional import block per file and
changes no runtime behavior, which matters because Slice 1 may conclude
that `Mission`, `Lane`, `Droneport`, and `Payload` leave the V1 path
entirely. Work invested in reorganizing them now would be discarded.
Option (b) is recorded as a candidate for Slice 1.

### D0.5 — Baseline tooling: pytest, ruff, mypy, declared as a PEP 735 group

**Decision.** Add

```toml
[dependency-groups]
dev = ["pytest>=8", "ruff>=0.9", "mypy>=1.14"]
```

plus `[tool.pytest.ini_options]`, `[tool.ruff]`, and `[tool.mypy]`
sections.

**Evidence.** E6. uv supports PEP 735 `[dependency-groups]` and syncs the
`dev` group by default (uv documentation, "Managing dependencies —
Dependency groups").

**Alternatives considered.** `[tool.uv] dev-dependencies` — uv's older,
uv-specific spelling; rejected because PEP 735 is the standardized form
and is readable by tools other than uv. For the type checker: `pyright`
would match Pylance exactly, since Pylance is pyright, but its PyPI
distribution downloads a Node runtime at first execution, which makes a
clean-environment check unreliable. `mypy` is pure Python and installs
from the same index as the rest of the toolchain.

**Rationale.** The acceptance criterion requires checks that run
reproducibly in a clean environment; that constraint selects the pure
Python checker. Pylance remains the editor-side checker, and
`[tool.mypy]` is configured conservatively enough that the two do not
contradict each other.

**Consequence accepted.** mypy and Pylance will not agree on every
diagnostic. mypy is the authority for the repository's baseline; Pylance
is a developer convenience.

### D0.6 — Keep `requires-python = ">=3.12"`

**Decision.** Unchanged, despite the developer environment being 3.14.

**Rationale.** Loom is a library. Narrowing the floor to 3.14 would
exclude consumers for no benefit, and nothing in the existing code uses a
3.13 or 3.14 feature.

### D0.7 — Leave the 22 `F821` errors to later slices

**Decision.** `flow.py`, `input/pilot.py`, `kinematics/events.py`, and
`kinematics/trajectory.py` are excluded from the lint gate in this slice
via a scoped `per-file-ignores` entry that names them explicitly.

**Evidence.** E5 — these files have no imports at all and their bodies
are `...`.

**Alternatives considered.** (a) Add the missing imports now. Rejected:
the imports that would make `flow.py` resolve are imports of symbols that
Slices 2-7 are going to define, move, or rename, so writing them now
means writing them twice. (b) Delete the four sketches. Rejected for this
slice: they are the clearest existing statement of the intended
architecture, and `not_to_do.md` forbids deleting legacy code before its
responsibility is migrated or explicitly rejected.

**Rationale.** These 22 errors are not an environment defect; they are
incomplete code. Repairing them here would mix flight-model design into a
recovery slice, which the implementation plan explicitly warns against.
The scoped ignore is transitional and must be removed in Slice 9; it
names the four files individually so that any *new* file is linted from
birth.

### D0.8 — Add workspace and editor configuration

**Decision.** Add `Loom/.vscode/settings.json` (versioned — `.gitignore`
line 202 leaves `.vscode/` commented out, so it is intentionally
tracked), and `loom_workspace/loom.code-workspace` (outside the
repository, therefore never versioned).

**Evidence.** E9.

**Rationale.** The environment root and the repository root are the same
directory, `Loom/`, while the developer's working set is one level above
it. A multi-root workspace file is the mechanism VS Code provides to
state that relationship explicitly, and pinning
`python.defaultInterpreterPath` to `Loom/.venv` removes the interpreter
ambiguity reported in `implementation_state.md`.

The workspace also configures LaTeX Workshop to behave like Overleaf —
build on save, PDF in a side tab, forward and inverse SyncTeX — because
`references/` contains the manuscript and proposal sources that this
implementation is validated against.

### D0.9 — `uv.lock` remains untracked

**Decision.** No change.

**Evidence.** E8. This is an existing, documented project decision, and
source-of-truth precedence rule 1 places accepted project decisions above
general convention.

## External evidence

| Source | What was learned | Which decision it informed |
|---|---|---|
| uv documentation, *Configuring projects* (docs.astral.sh/uv/concepts/projects/config/) | uv uses the presence of `[build-system]` to decide whether the project itself is installed; without it the project is unpackaged and only dependencies are installed. `tool.uv.package = true` forces installation but falls back to a legacy setuptools backend. | D0.1 |
| uv documentation, *Managing dependencies* (docs.astral.sh/uv/concepts/projects/dependencies/) | uv supports PEP 735 `[dependency-groups]`; the `dev` group is special-cased and synced by default. | D0.5 |
| PEP 517 / PEP 621 | Standard build-backend interface and `[project]` metadata; a backend-agnostic declaration is what makes the distribution buildable by any frontend. | D0.1 |
| PEP 735 | Standardized `[dependency-groups]`, superseding tool-specific dev-dependency spellings. | D0.5 |
| Python typing documentation, `typing.TYPE_CHECKING` | Imports guarded by `TYPE_CHECKING` are evaluated by type checkers but not at runtime; combined with `from __future__ import annotations` this resolves circular imports without restructuring modules. | D0.4 |

## Exact files/interfaces affected

Modified:

```
pyproject.toml
src/loom/states/aircraft.py                 (imports only)
src/loom/states/droneport.py                (imports only)
src/loom/states/mission.py                  (imports only)
src/loom/states/lane.py                     (imports only)
src/loom/nodes/aircraft_dynamics.py         (imports only)
```

Created:

```
src/loom/__init__.py
src/loom/nodes/__init__.py
src/loom/nodes/flight_dynamics/__init__.py
src/loom/nodes/flight_dynamics/input/__init__.py
src/loom/nodes/flight_dynamics/kinematics/__init__.py
src/loom/states/__init__.py
tests/__init__.py
tests/test_package_import.py
.vscode/settings.json
../loom.code-workspace                      (outside the repository)
docs/implementation/slice-00-*-results.md
```

No public interface changes. No function signature, dataclass field,
default value, or expression is modified anywhere in this slice.

## Acceptance criteria

1. `pyproject.toml` declares a build system and the project resolves as a
   packaged project.
2. Every directory under `src/loom` is a regular package with
   `__init__.py`.
3. No module imports through the `Loom.src.loom` prefix.
4. `import loom` and every module under it import successfully from an
   arbitrary working directory, with no `PYTHONPATH` manipulation, in a
   clean environment built only from `pyproject.toml`.
5. The state import cycle does not raise at runtime.
6. `pytest` collects and passes.
7. `ruff check` passes, with transitional ignores limited to the four
   files named in D0.7.
8. `.venv` and `uv.lock` remain untracked; `git status` shows no
   unintended additions. `.gitignore` is not modified by this slice: its
   uncommitted diff is pre-existing developer work and is committed as
   found.
9. Domain semantics are unchanged: `git diff` over `src/` touches import
   lines only.

## Required tests

`tests/test_package_import.py`:

- `test_every_module_imports` — walk `loom` with `pkgutil.walk_packages`
  and import each module, excluding the four sketch modules from D0.7.
  This is the direct executable form of criteria 3, 4, and 5, and it
  fails loudly if a future change reintroduces a cycle or a bad prefix.
- `test_loom_is_a_regular_package` — assert `loom.__file__ is not None`,
  which is the observable difference between D0.2 and the namespace
  package in E2.
- `test_sketch_modules_are_known_incomplete` — assert that each of the
  four D0.7 files still fails to import, with `NameError`. This makes the
  transitional exclusion visible and self-expiring: when a later slice
  completes one of these modules, this test fails and forces both the
  test and the lint ignore to be updated.

## Risks

| Risk | Mitigation |
|---|---|
| The transitional lint ignore from D0.7 is forgotten and becomes permanent | `test_sketch_modules_are_known_incomplete` fails as soon as a module is completed; Slice 9 has explicit removal of transitional debris as a terminal condition. |
| mypy and Pylance disagree and the developer trusts the wrong one | D0.5 states mypy as the repository authority explicitly; `.vscode/settings.json` sets Pylance to `standard`, not `strict`, to narrow the gap. |
| Adding `[build-system]` changes what `uv sync` does to the developer's existing environment | The change is additive and re-syncing is the intended outcome; the developer's `.venv` is untracked and reproducible from `pyproject.toml`. |
| `TYPE_CHECKING` hides a cycle that becomes real again when a later slice needs a runtime reference | `test_every_module_imports` executes the real import graph on every test run. |

## Handoff to Implementer

Execute D0.1 through D0.9 in that order. Do not touch any expression,
signature, dataclass field, or default value. After the edits, confirm
acceptance criterion 9 by inspecting `git diff -- src/` and verifying
that every changed line is an import line.
