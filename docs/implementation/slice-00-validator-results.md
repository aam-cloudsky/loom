# Slice 00 — Validator Results

## Verdict

```
PASS
```

All nine acceptance criteria from `slice-00-architect-results.md` were
independently reproduced. No architectural invariant (I1-I10) is violated,
no domain semantics changed, and no unauthorized scope creep was found.

Every number below was obtained by executing the check, not by reading the
Implementer's report. The verification environment is a separate Linux
interpreter outside the repository (Python 3.13.15, ruff 0.16.8,
mypy 2.3.1, pytest 9.1.1). Nothing in the repository was modified; all
mutation experiments were performed on a copy under `$HOME/scratch/`.

Several genuine defects were found, but all of them are either pre-existing
code that Slice 0 was explicitly forbidden to touch, or editor-convenience
configuration outside the Python package. They are recorded under
**Problems found** and **Non-blocking future work** and handed to Slices 1,
5 and 6.

## Acceptance criteria review

### 1. `pyproject.toml` declares a build system and the project resolves as a packaged project

**Met.** `[build-system] requires = ["hatchling"]` /
`build-backend = "hatchling.build"` is present at `pyproject.toml:16-18`,
with `[tool.hatch.build.targets.wheel] packages = ["src/loom"]` at
`pyproject.toml:20-21`.

Verified by building, not by reading. `uv build --out-dir $HOME/wheelout`
(run from the repository, output written outside it) produced
`loom-0.1.0-py3-none-any.whl` and `loom-0.1.0.tar.gz`, exit status 0.

Wheel contents are correct: all 20 modules appear under a top-level
`loom/` prefix with no `src/` leakage, plus
`loom-0.1.0.dist-info/licenses/LICENSE`. The `src` layout is therefore
handled correctly by the one-line hatchling configuration.

The sdist contains `LICENSE`, `README.md`, `pyproject.toml`, `main.py`,
`src/`, `tests/`, `docs/`, `.vscode/`, `.gitignore` and `PKG-INFO`, and
contains **no** `.DS_Store`, `.venv`, `__pycache__`, `.ruff_cache` or
`uv.lock` entries.

`uv build` left the repository clean: `git status --porcelain` is
byte-identical before and after, and no `dist/`, `build/` or `*.egg-info`
directory was created inside the repository.

### 2. Every directory under `src/loom` is a regular package with `__init__.py`

**Met.** Enumerated every directory under `src/loom` (excluding
`__pycache__`) and checked for `__init__.py`:

```
OK  src/loom
OK  src/loom/nodes
OK  src/loom/nodes/flight_dynamics
OK  src/loom/nodes/flight_dynamics/input
OK  src/loom/nodes/flight_dynamics/kinematics
OK  src/loom/states
```

6 of 6. Each file contains only a one-line docstring and no re-exports,
matching the deliberate non-decision in D0.2. `loom.__file__` is not
`None`, confirming a regular package rather than the namespace package
recorded in evidence E2.

### 3. No module imports through the `Loom.src.loom` prefix

**Met.** `grep -rn "Loom\.src\|from Loom\|import Loom" src tests pyproject.toml`
returns exactly one hit, `tests/test_package_import.py:62`, which is prose
inside a docstring describing the criterion. No import statement anywhere
uses the prefix.

### 4. `import loom` and every module under it import from an arbitrary working directory, with no `PYTHONPATH`, in a clean environment built only from `pyproject.toml`

**Met**, verified the hard way rather than through the editable install the
Implementer used.

A throwaway virtual environment (`$HOME/cleanenv`) was created containing
only the **built wheel** and `numpy`. From `$HOME/elsewhere` — a directory
outside the repository — with `PYTHONPATH` explicitly unset via
`env -u PYTHONPATH`:

```
cwd: /sessions/.../elsewhere | PYTHONPATH: <unset>
loom.__file__: /sessions/.../cleanenv/lib/python3.13/site-packages/loom/__init__.py
```

The assertion that the resolved path does **not** contain
`mnt/loom_workspace` passed, which proves the import came from the
installed distribution and not from the source tree.

Walking the package with `pkgutil.walk_packages` and importing every
module gave 15 successes and 4 failures:

```
OK (15): loom.nodes, loom.nodes.aircraft_dynamics,
         loom.nodes.dynamics_preparation, loom.nodes.flight_dynamics,
         loom.nodes.flight_dynamics.input,
         loom.nodes.flight_dynamics.input.aircraft,
         loom.nodes.flight_dynamics.kinematics,
         loom.nodes.flight_dynamics.kinematics.kinematics,
         loom.states, loom.states.aircraft, loom.states.droneport,
         loom.states.lane, loom.states.mission,
         loom.states.operating_conditions, loom.states.payload

FAILED (4):
   loom.nodes.flight_dynamics.flow:                  NameError: name 'Aircraft' is not defined
   loom.nodes.flight_dynamics.input.pilot:           NameError: name 'Protocol' is not defined
   loom.nodes.flight_dynamics.kinematics.events:     NameError: name 'Protocol' is not defined
   loom.nodes.flight_dynamics.kinematics.trajectory: NameError: name 'AircraftState' is not defined
```

The four failures are exactly the sketch modules of D0.7, which the
architect's own "Required tests" section scopes out of this criterion
("excluding the four sketch modules from D0.7") and which
`test_sketch_modules_are_known_incomplete` asserts must fail. The criterion
is met as the architect operationalized it. The literal wording of
criterion 4 ("every module") is broader than the test that implements it;
that wording gap is recorded under non-blocking future work.

### 5. The state import cycle does not raise at runtime

**Met**, and verified more strictly than the repository's own test does.

`test_state_import_cycle_is_broken` imports the four state modules
sequentially inside an interpreter that has already imported all of `loom`,
so it does not actually test "importing any state module **first**". I
tested that property directly: ten separate fresh interpreters, one per
module, each importing a single module as the very first `loom` import,
from `$HOME` with `PYTHONPATH` unset, against the wheel-installed package:

```
FRESH-INTERPRETER-FIRST loom.states.aircraft                             OK
FRESH-INTERPRETER-FIRST loom.states.droneport                            OK
FRESH-INTERPRETER-FIRST loom.states.lane                                 OK
FRESH-INTERPRETER-FIRST loom.states.mission                              OK
FRESH-INTERPRETER-FIRST loom.states.payload                              OK
FRESH-INTERPRETER-FIRST loom.states.operating_conditions                 OK
FRESH-INTERPRETER-FIRST loom.nodes.aircraft_dynamics                     OK
FRESH-INTERPRETER-FIRST loom.nodes.dynamics_preparation                  OK
FRESH-INTERPRETER-FIRST loom.nodes.flight_dynamics.kinematics.kinematics OK
FRESH-INTERPRETER-FIRST loom.nodes.flight_dynamics.input.aircraft        OK
```

The cycle is genuinely broken, not merely deferred. See the next section
for the proof that `TYPE_CHECKING` is not masking a live runtime need.

### 6. `pytest` collects and passes

**Met.** Run from `$HOME`, not from the repository root, with
`PYTHONDONTWRITEBYTECODE=1` and `-p no:cacheprovider`:

```
platform linux -- Python 3.13.15, pytest-9.1.1, pluggy-1.6.0
configfile: pyproject.toml
collected 17 items
17 passed in 0.10s
```

17 cases, matching the Implementer's claim. `filterwarnings = ["error"]`
and `--strict-markers --strict-config` are active, so the run is a real
gate and not a permissive one.

### 7. `ruff check` passes, with transitional ignores limited to the four files named in D0.7

**Met.** `ruff check .` exits 0 with "All checks passed!".
`ruff format --check .` exits 1 (7 files would be reformatted) — this is
not part of criterion 7, and is discussed under **Problems found**.

The transitional exclusions are consistent across all three places that
name them. Parsed `[tool.ruff.lint.per-file-ignores]` and `[tool.mypy]
exclude` from `pyproject.toml` and `SKETCH_MODULES` from
`tests/test_package_import.py` programmatically and compared the three
sets:

```
ruff : loom.nodes.flight_dynamics.flow, ...input.pilot,
       ...kinematics.events, ...kinematics.trajectory
mypy : (identical)
test : (identical)
ruff == mypy == test : True
```

No drift.

The mypy `exclude` regex was tested directly rather than assumed. It
matches all four target paths and none of four control paths
(`input/aircraft.py`, `kinematics/kinematics.py`, `states/aircraft.py`,
`nodes/aircraft_dynamics.py`). It is also doing real work: running mypy on
the four excluded files explicitly produces **25 errors**, all of which the
exclusion currently suppresses. And mypy's own accounting confirms the
regex fires — it reports "checked 18 source files", which is exactly the 20
modules under `src/loom` plus the 2 test modules, minus the 4 excluded.

D0.7's claim that naming the four files individually keeps any *new* file
linted from birth was also verified, not accepted. Adding a new module to a
scratch copy of the repository produced:

```
F821 Undefined name `Undefined`   --> src/loom/nodes/newfile.py:1:24
B905 `zip()` without an explicit `strict=` parameter --> src/loom/nodes/newfile.py:2:12
Found 3 errors.
```

Both suppressed rules fire on a new file. The ignore is genuinely scoped.

The one deviation — `B905` added alongside `F821` for `flow.py` — stays
within the four named files and was disclosed by the Implementer.

### 8. `.venv` and `uv.lock` remain untracked; `git status` shows no unintended additions

**Met.** `git check-ignore -v` confirms the ignore rules are active:

```
.gitignore:223:uv.lock       uv.lock
.gitignore:241:.venv/        .venv
.gitignore:241:.venv/        .venv/pyvenv.cfg
.gitignore:207:.ruff_cache/  .ruff_cache
```

`git add -A --dry-run` lists 46 paths, all of them intended: `.gitignore`,
`.vscode/settings.json`, the documentation tree, `main.py`,
`pyproject.toml`, the 20 modules under `src/loom`, and the 2 test modules.
No `.venv`, no `uv.lock`, no `__pycache__`, no `.ruff_cache`, no
`.DS_Store`, no `references/`. `src/loom/__pycache__` and `.ruff_cache`
exist on disk and are correctly excluded.

One correction to the record: the architect result lists `.gitignore` under
"Exact files/interfaces affected" as "(trailing newline only)". The file's
modification time is 2026-09-16 08:58, three days before the Slice 0 work
(2026-09-19 09:28 onward), so the Implementer did not touch it at all. The
23-line unstaged diff it carries (the `uv.lock`, macOS and `.venv` blocks)
is pre-existing developer work, not a Slice 0 change. It is correct and
desirable, so criterion 8 is unaffected.

### 9. Domain semantics are unchanged

**Met.** The architect's stated method for this criterion — `git diff` over
`src/` — is not available, because `src/` is untracked. I established it by
five independent means instead.

**(a) Which files were touched at all.** File modification times partition
the tree cleanly. The Implementer's edit batch ran at 09:29:06 and touched
exactly five pre-existing modules — `states/aircraft.py`,
`states/droneport.py`, `states/mission.py`, `states/lane.py`,
`nodes/aircraft_dynamics.py` — plus `states/payload.py` at 09:30:24 and
`pyproject.toml` at 09:31:03. The six new `__init__.py` files are stamped
09:28:25 and the two test files 09:29:26.

Everything else predates the slice and was therefore not modified:
`kinematics/kinematics.py` (08:35:23), `kinematics/trajectory.py`
(08:36:01), `kinematics/events.py` (08:36:27), `flow.py` (08:36:41),
`input/pilot.py` (08:33:38), `input/aircraft.py` (08:30:53),
`dynamics_preparation.py` and `operating_conditions.py` (2026-09-18).

In particular **`kinematics.py`, which holds the authoritative equations,
was not touched.** This is the single most important negative result of
this review.

**(b) Content coherence of the six edited files.** Each was read in full.
In every case the edit boundary is visible and the body below it is
self-consistent: no dangling name, no half-renamed symbol, no dataclass
field whose default no longer matches its type, no enum member removed.

**(c) No `TYPE_CHECKING` name is needed at runtime.** This was the highest
risk in D0.4, so I tested it structurally rather than by inspection. An AST
pass over each edited module collected the names imported under
`if TYPE_CHECKING:` and every `Name` load *outside* an annotation position
(annotations skipped in `AnnAssign`, argument annotations and return
annotations). The intersection is empty for all six files:

```
states/aircraft.py    TYPE_CHECKING: ['Mission']  used at runtime: []
states/droneport.py   TYPE_CHECKING: ['Aircraft'] used at runtime: []
states/lane.py        TYPE_CHECKING: ['Aircraft'] used at runtime: []
states/mission.py     TYPE_CHECKING: ['Payload']  used at runtime: []
states/payload.py     TYPE_CHECKING: []           used at runtime: []
nodes/aircraft_dynamics.py TYPE_CHECKING: []      used at runtime: []
```

`lane.py`'s runtime dependency on `MissionType` is a genuine runtime import
at `lane.py:10`, used at `lane.py:60` and `lane.py:64`, and is correctly
left outside the `TYPE_CHECKING` block.

**(d) The specific traps named in the review brief were executed.**
`lane.py` combines `@dataclass`, `@cached_property` and
`from __future__ import annotations`; `droneport.py` combines
`@dataclass`, `field(default_factory=list)` and a `TYPE_CHECKING` name.
Both were instantiated and exercised:

```
Lane.length       = 5.0
Lane.direction    = [0.6 0.8]
usage_imbalance   = 1
cached twice ok   = 5.0
Droneport.fleet   = ['ac']
dataclasses.fields(): OK for all five state dataclasses
dataclasses.replace(): OK for all five state dataclasses
```

`Lane` is not `frozen`, so `cached_property` can write its cache; both
cached properties resolve and memoize correctly. `dataclasses.fields()`
reads `__annotations__` without evaluating it, so the string annotations
introduced by `from __future__ import annotations` are harmless.

`typing.get_type_hints()` is the one introspection API that *does* break,
on four of the five state dataclasses. This is the documented and accepted
cost of D0.4, nothing currently calls it, and — critically — it does not
affect Reed (see the architecture section). Recorded as future work.

**(e) The one change that is more than a path rename.** The Implementer
redirected `nodes/aircraft_dynamics.py:2` from the nonexistent
`loom.models.particle` to `loom.nodes.flight_dynamics.kinematics.kinematics`.
I verified the claim that this is argument-compatible rather than accepting
it. The call site at `aircraft_dynamics.py:12-23` passes
`aircraft, origin, destination, v_min, longitudinal_separation,
reaction_time, delta_t, leader`; the definition at
`kinematics.py:302-311` declares exactly those eight parameters in that
order. Reed's own signature parser accepts the resulting module:

```
Reed parse of loom.nodes.aircraft_dynamics: OK
  consumed: (('inputs', list[loom.nodes.dynamics_preparation.AircraftDynamicsInput]),)
  produced: list[loom.states.aircraft.Aircraft]
```

There was no prior behavior to preserve — `loom.models.particle` does not
exist anywhere in the repository, so the module was unimportable — and the
deviation was disclosed, not silent. It does not violate "do not let import
cleanup silently change domain semantics."

## Architecture/invariant review

**Invariants I1-I10 are not exercised by this slice.** The architect's
assessment is correct: no domain behavior executes, no flow is composed, no
step is propagated. Nothing in Slice 0 introduces a snapshot violation, a
same-step read-after-update, a policy/physics leak, a mutating event
detector, or a responsibility merge.

The binding constraint was the `not_to_do.md` prohibition *"Do not let
import cleanup silently change domain semantics."* It holds — see criterion
9 above.

**The `TYPE_CHECKING` decision does not collide with Reed.** This was worth
checking because Reed resolves annotations dynamically and the review brief
correctly flagged runtime annotation resolution as the way a
`TYPE_CHECKING` fix can be a hidden landmine. Reed calls
`typing.get_type_hints(function, globalns=function.__globals__)` at
`reed/composition/node/domain_signature.py:117`, with a single retry using
the caller's locals at `reed/composition/flow/flow_composition.py:229`.

Two facts follow. First, Reed resolves **node function** annotations only;
it never calls `get_type_hints` or `dataclasses.fields` on the domain
dataclasses it passes between nodes (the only `asdict` in Reed is on its
own logging record at `reed/observability/logging.py:79`). The broken
`get_type_hints` on `Aircraft`, `Droneport`, `Lane` and `Mission` therefore
cannot reach Reed. Second, a node function whose *own* module hides its
annotation types behind `TYPE_CHECKING` **will** fail. I confirmed both
directions empirically:

```
Reed parse of loom.nodes.aircraft_dynamics: OK
TYPE_CHECKING-annotated node: FAILS -> NameError name 'Aircraft' is not defined
```

This is a real constraint that Slices 3-8 must respect, and it is recorded
as future work rather than as a Slice 0 defect, because no node function in
the repository currently violates it.

**Package ownership and duplicate types.** Two distinct `Aircraft` classes
coexist: `src/loom/states/aircraft.py:23` (mutable, mission-aware) and
`src/loom/nodes/flight_dynamics/input/aircraft.py:7` (frozen, physical
limits only), the latter alongside `AircraftState` at
`input/aircraft.py:15`. This duplication is pre-existing, is exactly what
Slice 1 ("Inventory and package boundary") exists to resolve, and Slice 0
correctly did not attempt to resolve it.

**Scope creep.** None material. Beyond D0.1-D0.9 the Implementer added a
`description`, `license` and `[project.urls]` to `[project]` (replacing the
`uv init` placeholder) and removed one unused `TYPE_CHECKING` import from
`payload.py`. Both are disclosed, both are metadata or dead-name removal,
and neither touches behavior. `main.py` — the `uv init` "Hello from loom!"
stub — was correctly left alone.

## Mathematical validation

Slice 0 contains no mathematics. `equations.md` assigns equation recovery
to Slices 4 and 5 and explicitly declines to freeze the car-following
formulas until then. There is accordingly nothing in this slice to validate
against the model.

What I did validate is the *negative* claim that matters here: that the
authoritative equations module was not altered. `kinematics.py` has a
modification time of 2026-09-19 08:35:23, before the Implementer's first
edit at 09:28:25, and does not appear in any edit batch.

As a cross-check that the module behaves as `equations.md` describes, I
hand-computed five reference cases against the wheel-installed package:

| Call | Result | Hand computation |
|---|---|---|
| `new_position((0,0),(10,0),(2,0),2)` | `[24. 0.]` | `0 + 10·2 + ½·2·2² = 24` |
| `new_velocity((10,0),(2,0),2)` | `[14. 0.]` | `10 + 2·2 = 14` |
| `longitudinal_direction((0,0),(3,4))` | `[0.6 0.8]` | `(3,4)/5` |
| `longitudinal_velocity((3,4),(0.6,0.8))` | `5.0` | `3·0.6 + 4·0.8 = 5` |
| `minimum_longitudinal_separation(10, 2, 1.5)` | `40.0` | `v·t + v²/(2b) = 15 + 25 = 40` |

The first two match the constant-acceleration convention that
`equations.md` §1 marks **VERIFY**, and the fifth matches §2's
`d(v) = v·t_react + v²/(2·a_max)` with `b_max` supplying the braking
magnitude — which is the reconciliation §2 asks Slice 4/5 to make explicit.
Recording it here so Slice 4 starts from evidence rather than re-deriving
it.

Two observations about `kinematics.py` that Slice 5 needs are recorded
under **Non-blocking future work**: a scalar/vector name collision and an
in-place mutation of the input `Aircraft`.

## Test review

**The tests are not tautological.** Rather than reason about this, I
mutated a scratch copy of the repository (`$HOME/scratch/Loom`, installed
into a throwaway virtual environment) three ways and confirmed each
mutation is caught. The repository itself was never modified.

*Mutation A — reintroduce the `Loom.src.loom` prefix* in
`states/aircraft.py`, as a genuine runtime import rather than a
`TYPE_CHECKING` one:

```
FAILED test_every_module_imports[loom.nodes.aircraft_dynamics]
FAILED test_every_module_imports[loom.nodes.dynamics_preparation]
FAILED test_every_module_imports[loom.nodes.flight_dynamics.kinematics.kinematics]
FAILED test_every_module_imports[loom.states.aircraft]
FAILED test_state_import_cycle_is_broken
```

The answer to the brief's question is yes: `test_every_module_imports`
fails loudly, and it fails transitively across every dependent module, not
only at the edited file.

*Mutation B — complete a sketch module* by adding the missing imports to
`kinematics/trajectory.py`:

```
E  Failed: DID NOT RAISE NameError
FAILED test_sketch_modules_are_known_incomplete[...kinematics.trajectory]
```

The self-expiring mechanism described in D0.7 and in the Risks table works:
completing a sketch immediately breaks the test that records it as
incomplete, forcing `SKETCH_MODULES` and the two `pyproject.toml` ignores
to be updated in the same change.

*Mutation C — reintroduce a real runtime cycle* by adding
`from loom.states.lane import Lane` to `mission.py` outside the
`TYPE_CHECKING` block:

```
scratch/Loom/src/loom/states/mission.py:9: ImportError
FAILED test_every_module_imports[loom.states.lane]
FAILED test_every_module_imports[loom.states.mission]
FAILED test_state_import_cycle_is_broken
```

The cycle guard is real, not decorative.

After restoring each mutation the scratch suite returned to 17 passed.

**One test is weaker than its docstring.**
`test_state_import_cycle_is_broken` (`tests/test_package_import.py:80-94`)
documents itself as "Importing any state module first must not raise", but
it runs inside an interpreter where `import loom` at module scope and the
parametrized `test_every_module_imports` cases have already populated
`sys.modules`. It therefore never observes a first import. It still detects
a reintroduced cycle (mutation C), so it is useful, but the property it
claims is not the property it checks. I verified the stronger property
separately with ten fresh interpreters (criterion 5).

**Collection-time parametrization.** `_module_names()` runs at import time
of the test module, so a module that fails to import is still enumerated
and still produces a test case. `pkgutil.walk_packages` needs to import
subpackages to obtain `__path__`, and all six `__init__.py` files are
trivially importable, so there is no silent swallowing of a broken package.

**Coverage gap.** The suite tests import mechanics only, which is the
correct scope for Slice 0. No behavioral or numerical test exists yet; that
is Slices 3-8's work and `equations.md` explicitly defers it.

## Tooling/package validation

| Check | Command | Result |
|---|---|---|
| Tests | `python -m pytest <repo>` from `$HOME` | **17 passed** |
| Lint | `ruff check .` | **exit 0**, "All checks passed!" |
| Format | `ruff format --check .` | **exit 1**, 7 files would be reformatted |
| Types | `python -m mypy` | **exit 1**, 4 errors in 3 files (18 files checked) |
| Wheel | `uv build --out-dir $HOME/wheelout` | **exit 0**, wheel + sdist correct |
| Clean import | wheel-only venv, `$HOME/elsewhere`, no `PYTHONPATH` | **15/15** non-sketch modules |

Every number matches the Implementer's report. Nothing was overstated.

The four mypy errors, confirmed as pre-existing by file modification times:

- `src/loom/states/droneport.py:16` — `Bracketed expression "[...]" is not
  valid as a type`. The field is `fleet: [Aircraft]`, a list literal used
  as an annotation where `list[Aircraft]` was intended.
- `src/loom/nodes/dynamics_preparation.py:15` — `Missing return statement`
  for a function whose body is `...`.
- `src/loom/nodes/flight_dynamics/kinematics/kinematics.py:399` and `:406`
  — the scalar/vector collision described below.

**Editor configuration.** Both `Loom/.vscode/settings.json` and
`loom_workspace/loom.code-workspace` fail strict `json.loads` (they contain
`//` comments) and parse cleanly as JSONC, which is what VS Code accepts.
26 and 3 top-level keys respectively.

Every setting key was checked against an authoritative source rather than
assumed:

- The nine `latex-workshop.*` keys were checked against the extension's own
  `package.json` (192 contributed properties) on `master`. All nine exist.
  The enum values used are all valid: `autoBuild.run = "onSave"` ∈
  `[never, onSave, onFileChange]`; `view.pdf.viewer = "tab"` ∈
  `[browser, tab, external, legacy, singleton]`; `autoClean.run = "onBuilt"`
  ∈ `[never, onFailed, onSucceeded, onBuilt]`.
- `python.defaultInterpreterPath`,
  `python.terminal.activateEnvInCurrentTerminal`,
  `python.testing.pytestEnabled`, `python.testing.unittestEnabled` and
  `python.testing.pytestArgs` were confirmed present in the
  `microsoft/vscode-python` `package.json`.
- The `python.analysis.*` keys belong to Pylance and were confirmed against
  the VS Code Python settings reference. `typeCheckingMode = "standard"`
  was the only genuinely uncertain value; the pyright configuration
  documentation lists `["off", "basic", "standard", "strict"]` with
  `"standard"` as the default, so it is valid despite not appearing on the
  older VS Code reference page.
- `${workspaceFolder:Name}` is real VS Code syntax for multi-root
  workspaces, but the variables reference states substitution applies only
  to "a select number of setting keys". See **Problems found**.

**`git status` is clean of anything that should not be committed.** No
`.venv`, no `uv.lock`, no caches, no `__pycache__`, no `.DS_Store`.

### Limits of this verification

Two things, stated plainly rather than assumed.

1. **`uv sync` / `uv lock` could not be run.** The `reed-sync` dependency
   resolves to `git+https://github.com/aam-cloudsky/Reed.git`, a private
   repository. `uv lock --check` failed with
   `fatal: could not read Username for 'https://github.com': terminal
   prompts disabled`. The implementation plan's acceptance item "project
   installs/syncs cleanly using the chosen package manager" therefore could
   not be executed end to end from this environment. I substituted the
   strongest available equivalent: a full `uv build` followed by a
   wheel-only clean-environment import test, which exercises the same
   `[build-system]` configuration. A Reed-installed copy was available in
   the verification environment, which is how the Reed signature-parser
   checks above were possible.
2. **The pre-edit contents of the six modified source files are not
   recoverable.** `src/` is untracked, there is no reflog, no stash, and no
   installed copy of `loom` in `.venv` to compare against. Criterion 9 was
   therefore established by modification times, full reading, AST analysis,
   runtime execution and call-site signature comparison — five independent
   lines of evidence, all consistent with the Implementer's claim — rather
   than by a diff. I consider the claim substantiated, but it rests on
   inference, not on a byte-level comparison.

## Problems found

Numbered by decreasing importance. None of them blocks the slice; the
reasoning for each is given.

**P1 — `trajectory.py` is misdescribed as an empty sketch in three places,
and it is not empty.**

`src/loom/nodes/flight_dynamics/kinematics/trajectory.py` contains two real
imports (`from dataclasses import dataclass`, `import numpy as np`), a
fully defined `Trajectory` dataclass (lines 6-12), and an
`apply_trajectory` function whose body is a real
`return replace(state, position=..., velocity=...)` (lines 19-23), not
`...`.

Three artifacts assert the opposite:

- `docs/implementation/slice-00-architect-results.md`, evidence E5: *"These
  four files contain no import statements at all and their function bodies
  are `...`."*
- `pyproject.toml:55-56`: *"These four modules are architectural sketches:
  they contain no imports and their bodies are `...`."*
- `tests/test_package_import.py:19-21`: *"They contain no import statements
  and their bodies are `...`."*

Why it is not blocking: the *mechanical* consequence is correct. The module
genuinely does fail to import (`NameError: AircraftState`), so excluding it
from lint, from mypy and from `test_every_module_imports` is right, and all
three lists agree.

Why it still matters: `not_to_do.md` forbids deleting legacy code before
its behavior is preserved, replaced, or explicitly rejected.
`apply_trajectory` is implemented behavior that Slice 6 ("Final state") owns.
If Slice 6 trusts the label "body is `...`" it may discard working code
without classifying it. The comment should be corrected in all three places
before Slice 6 runs.

**P2 — the format gate and the editor configuration disagree, and the
editor will win.**

`ruff format --check .` fails on 7 files:
`nodes/aircraft_dynamics.py`, `nodes/dynamics_preparation.py`,
`nodes/flight_dynamics/flow.py`, `nodes/flight_dynamics/input/pilot.py`,
`nodes/flight_dynamics/kinematics/events.py`,
`nodes/flight_dynamics/kinematics/kinematics.py`, `states/lane.py`.

The Implementer deliberately did not run `ruff format`, correctly citing
`AGENTS.md`'s prohibition on broad formatting unrelated to the active
slice. But the same slice added `.vscode/settings.json:24-32`, which sets
`"editor.formatOnSave": true` with `charliermarsh.ruff` as the Python
formatter. The next time the developer opens and saves any of those seven
files — including `kinematics.py`, the authoritative equations module — Ruff
will reformat the whole file, and that reformatting will land inside a
later slice's diff, which is precisely the outcome the prohibition exists
to prevent.

Why it is not blocking: it violates no acceptance criterion and no
invariant; criterion 7 names `ruff check`, not `ruff format`. It is a
process hazard, not a defect in the delivered state.

**P3 — the developer's own environment is still stale, and this cannot be
fixed from here.**

`uv.lock` still records `source = { virtual = "." }`, and
`find .venv -name "loom*"` returns nothing: `loom` is **not** installed in
`Loom/.venv`. On the developer's machine `import loom` therefore still
fails until `uv sync` is re-run to pick up the new `[build-system]`.

The architect deliberately left `.venv` untouched (E7, and the Risks table
accepts re-syncing as "the intended outcome"), and `uv.lock` is untracked
and regenerated, so this is expected rather than wrong. But it means the
symptom that motivated Slice 0 — unresolved imports in the editor — will
persist on the developer's machine until they run `uv sync`. That should be
stated in `implementation_state.md` when the slice is closed.

**P4 — the built wheel is not installable by a non-uv consumer.**

The wheel declares `Requires-Dist: reed-sync`, and `reed-sync` exists only
as a git dependency declared in `[tool.uv.sources]` (`pyproject.toml:23-24`),
which is workspace-local metadata and is **not** embedded in the
distribution. Verified: `pip install loom-0.1.0-py3-none-any.whl` into a
clean environment fails with

```
ERROR: Could not find a version that satisfies the requirement reed-sync (from loom)
ERROR: No matching distribution found for reed-sync
```

Installing with `--no-deps` succeeds and the package imports correctly.

Why it is not blocking: criterion 1 asks that the project resolve as a
packaged project (it does), and the plan's acceptance names "the chosen
package manager", which is uv. Loom is a private library consumed by
experiment repositories that will carry the same git source. Worth
recording because D0.1's stated rationale was explicitly "the backend that
maximizes the number of tools able to build it without special handling",
and dependency resolution — not the backend — is what actually limits that.

**P5 — the LaTeX configuration contradicts its own stated goal.**

`.vscode/settings.json` sets `latex-workshop.synctex.afterBuild.enabled =
true` (line 43) for forward and inverse SyncTeX, but also sets
`latex-workshop.latex.autoClean.run = "onBuilt"` (line 44) with
`"*.synctex.gz"` in `latex-workshop.latex.clean.fileTypes` (line 49).
`onBuilt` cleans after *every* build, so the `.synctex.gz` file SyncTeX
needs is deleted immediately after it is produced. The comment block at
lines 35-40 states the intent is to reproduce Overleaf's bidirectional
source/PDF jumping; as configured, that will not work.

Separately, the default `clean.fileTypes` uses `%DOCFILE%.ext` patterns
scoped to the built document. Replacing them with bare `*.ext` globs
broadens cleaning to every matching file in the directory, which will
delete a hand-maintained `.bbl` or an unrelated `.log`.

Why it is not blocking: it is editor convenience for out-of-tree material
in `references/`, touches no repository code, and breaks nothing in the
Python package.

**P6 — two settings in `loom.code-workspace` will not take effect.**

- `loom.code-workspace:32` sets
  `"python.analysis.exclude": ["${workspaceFolder:references (not versioned)}/**"]`.
  The VS Code variables reference states substitution is supported only in
  "a select number of setting keys" in `settings.json`, and the Pylance
  documentation describes `python.analysis.exclude` as accepting glob
  patterns relative to the workspace root, with no variable support. The
  entry will most likely be taken literally and match nothing.
- `loom.code-workspace:33-37` sets `search.exclude` patterns prefixed with
  the folder's *display name* (`"references (not versioned)/**/.venv"`).
  `search.exclude` globs resolve relative to each workspace folder root, so
  a display-name prefix cannot match. `"**/.venv": true` is the working
  form.

`files.watcherExclude` at line 38-40 uses `"**/references/**"`, a plain
path glob, and will work.

Why it is not blocking: this file lives outside the repository, is never
versioned, and affects editor convenience only.

**P7 — the architect result overstates one file's change.**

`slice-00-architect-results.md` lists `.gitignore` under "Exact
files/interfaces affected" as modified "(trailing newline only)". Its
modification time (2026-09-16 08:58) predates the entire slice, so it was
not modified at all. Cosmetic, but it means the "Exact files affected" list
is not exact.

**P8 — `implementation_state.md` has not been updated.**

The slice tracker still marks Slice 0 as `NEXT` and no `### Slice 00`
section has been appended. `AGENTS.md`'s implementation-state protocol asks
for updates when a slice starts and when implementation finishes, not only
after validation. The flow diagram does place the update after a PASS
verdict, and it is the orchestrator's file rather than the Implementer's
mandated output, so this is a handoff note rather than a defect.

## Required corrections

**None.** The slice passes as delivered. No correction is required before
Slice 1 begins.

P1 and P2 should be addressed early in Slice 1 because they can corrupt a
later slice's diff or mislead a later slice's classification, but neither
invalidates any Slice 0 result.

## Non-blocking future work

Ordered by the slice that should absorb each item.

**For Slice 1 (inventory and package boundary)**

1. Correct the "no imports, bodies are `...`" claim in
   `pyproject.toml:55-56`, `tests/test_package_import.py:19-21` and the
   architect result's E5, and reclassify
   `kinematics/trajectory.py::apply_trajectory` as implemented behavior
   that Slice 6 must migrate rather than replace. (P1)
2. Decide the format gate before the editor forces it: either run
   `ruff format` once as an isolated, clearly labeled commit, or drop
   `"editor.formatOnSave": true` from `.vscode/settings.json` until the
   repository is format-clean. Leaving both as they are guarantees churn.
   (P2)
3. Fix `src/loom/states/droneport.py:16`: `fleet: [Aircraft]` should be
   `fleet: list[Aircraft]`. This is the one mypy error that is a genuine
   annotation bug rather than an artifact of an unfinished body. Note that
   `from __future__ import annotations` now stores it as the string
   `'[Aircraft]'`, so it is invisible at runtime and only the type checker
   will catch it.
4. Resolve the duplicate `Aircraft` — `states/aircraft.py:23` (mutable,
   mission-aware) versus `nodes/flight_dynamics/input/aircraft.py:7`
   (frozen, physical limits) — and decide the ownership of `AircraftState`
   at `input/aircraft.py:15`.
5. Decide the fate of `nodes/aircraft_dynamics.py` and
   `nodes/dynamics_preparation.py`. The former is now importable and bound
   to `kinematics.propagate`; the latter's `dynamics_preparation` has an
   unimplemented `...` body (the `empty-body` mypy error) and is not
   covered by the sketch-module exclusion, so any mypy gate added later
   will trip on it.
6. Record in `implementation_state.md` that the developer must run
   `uv sync` before the editor's unresolved-import symptoms disappear. (P3)

**For Slices 3-8 (flow construction)**

7. **Reed constraint, verified empirically:** any function registered with
   `flow.add(...)` must import the types used in its parameter and return
   annotations at **runtime**, not under `TYPE_CHECKING`. Reed calls
   `typing.get_type_hints` against the function's own module globals
   (`reed/composition/node/domain_signature.py:117`) and raises `NameError`
   otherwise. Reed's single retry only inspects the direct caller's locals,
   so it does not rescue a module-level `TYPE_CHECKING` import. The state
   modules themselves are safe because Reed never introspects the
   dataclasses it passes.
8. `typing.get_type_hints()` currently raises `NameError` on `Aircraft`,
   `Droneport`, `Lane` and `Mission`. Nothing calls it today. If any later
   slice adds serialization, schema generation or runtime validation that
   needs resolved hints, D0.4's `TYPE_CHECKING` blocks must be revisited —
   the architect's own alternative (b), an ID-based reference replacing the
   object reference, is the recorded candidate.

**For Slices 5-6 (kinematics, trajectory, final state)**

9. **Scalar/vector name collision in `kinematics.py::propagate`.** Line 355
   binds `velocity = longitudinal_velocity(...)`, a **scalar** longitudinal
   speed, used at line 371 in `1 - (velocity / v_reference) ** 4`. Line 399
   rebinds the same name to `new_velocity(...)`, a **vector**. This is the
   source of the two mypy errors at `kinematics.py:399` and `:406`, and it
   is exactly the ambiguity `equations.md`'s validation checklist asks to
   be resolved ("verify whether quantities are scalar longitudinal values
   or vectors"). Give the two quantities distinct names.
10. **`propagate` mutates its input.** `kinematics.py:405-406` assigns
    `aircraft.position` and `aircraft.velocity` on the passed-in object and
    returns the same instance. Under the target architecture this is an
    I2/I6 hazard: it makes a propagated aircraft visible to anything still
    holding the snapshot reference. It is pre-existing and Slice 0 was
    correctly forbidden to touch it, but Slice 5 must replace it with
    construction of a new state, and Slice 6 must own the final-state
    assembly.
11. **Fragile parameter ordering.**
    `minimum_longitudinal_separation(velocity, b_max, reaction_time)`
    (`kinematics.py:137-140`) takes three positional floats with no
    keyword enforcement; `b_max` and `reaction_time` are adjacent and
    silently swappable. I made this exact mistake while hand-checking it
    and got `53.33` instead of `40.0` with no error. Consider keyword-only
    parameters for the equation functions in Slice 5.

**For Slice 9 (integration and cleanup)**

12. Remove the three transitional mechanisms together: the
    `[tool.ruff.lint.per-file-ignores]` block, the `[tool.mypy] exclude`
    regex, and `SKETCH_MODULES` in `tests/test_package_import.py`. They are
    currently consistent; keep them that way. A drift check could be made
    mechanical by deriving all three from a single list.
13. Decide whether `main.py` (the `uv init` "Hello from loom!" stub, which
    ships in the sdist) should be deleted or turned into a real entry
    point.
14. Consider whether the four sketch modules should ship in the wheel at
    all. Today a consumer installing `loom` receives four modules that
    raise `NameError` on import. Slices 2-8 are expected to complete them,
    so this resolves itself, but it should not survive a release.
15. Tighten `test_state_import_cycle_is_broken`
    (`tests/test_package_import.py:80-94`) so it tests what its docstring
    claims. Spawning a subprocess per entry point, or using
    `importlib.reload` against a cleared `sys.modules`, would make it
    detect a first-import cycle rather than a warm-interpreter one.
16. Strengthen criterion 4's wording, or the test that implements it, so
    the "every module" claim and the sketch-module exclusion agree
    explicitly.

---

# Slice 00 — Post-Validation Correction Record

Appended by the orchestrator after the `PASS` verdict above. The verdict
is unchanged; none of these corrections was required to reach `PASS`.
They were applied because the findings identified genuine errors in the
Slice 0 artifacts themselves.

| Finding | Disposition | What changed |
|---|---|---|
| **P1** `trajectory.py` mislabeled as an empty sketch | **Fixed** | `slice-00-architect-results.md` E5 rewritten to classify it *partially correct*, with an explicit note that Slice 6 must reuse it; the explanatory comments in `pyproject.toml` and `tests/test_package_import.py` were corrected to match. The exclusion itself is unchanged, because the module genuinely cannot be imported. |
| **P2** format-on-save would rewrite seven legacy files | **Fixed** | `.vscode/settings.json` sets `editor.formatOnSave: false` for Python, with a comment stating that Slice 9 performs the one-time repository-wide `ruff format` and flips it to `true` in the same change. `source.fixAll`/`organizeImports` on save were removed for the same reason. |
| **P3** `uv.lock` still records `source = { virtual = "." }` | **Recorded, not fixable here** | Refreshing the lock requires authenticated access to the private Reed repository, which this environment does not have. `implementation_state.md` now carries an explicit *Action required from the developer*: re-run `uv sync` once. |
| **P4** wheel declares an unresolvable `Requires-Dist: reed-sync` | **Recorded as known debt** | Inherent to a private Git dependency: `[tool.uv.sources]` is intentionally not embedded in built distributions. Documented in `implementation_state.md` under known non-blocking debt. |
| **P5** `autoClean` deleted the SyncTeX index it had just built | **Fixed** | `*.synctex.gz` removed from `latex-workshop.latex.clean.fileTypes`, with a comment explaining the interaction. The remaining patterns were changed from bare `*.ext` globs to the safer `%DOCFILE%.ext` form, so cleaning is scoped to the built document. |
| **P6** workspace-level exclusions could not match | **Fixed** | `loom.code-workspace` rewritten: folder names shortened to `Loom` and `references` so `${workspaceFolder:NAME}` substitution is unambiguous; `python.analysis.exclude` removed, since that key does not support the substitution; `search.exclude` and `files.watcherExclude` rewritten as plain relative globs. Both files re-verified as valid JSONC. |
| **P7** `.gitignore` listed as modified by this slice | **Fixed** | Removed from the affected-files list in `slice-00-architect-results.md`; acceptance criterion 8 now states that its uncommitted diff is pre-existing developer work, committed as found. |
| **P8** `implementation_state.md` still marked Slice 0 `NEXT` | **Fixed** | Slice tracker updated, a full Slice 00 entry appended, and Slice 1 marked `NEXT`. |

## Findings handed forward, unchanged

Every item the validator listed under *handed forward* — the invalid
`fleet: [Aircraft]` annotation, the scalar/vector rebinding of `velocity`
in `kinematics.py`, the in-place mutation in `propagate()`, the
swappable positional floats in `minimum_longitudinal_separation`, and the
duplicate `Aircraft` definition — is now recorded verbatim as a required
input to Slice 1 in `implementation_state.md`.

## Constraint promoted to a project-level record

The validator's Reed observation is the most consequential finding in
this slice and was promoted out of the slice documents into
`implementation_state.md`:

> Reed calls `typing.get_type_hints(function, globalns=function.__globals__)`
> in `reed/composition/node/domain_signature.py` when a node is added to a
> `Flow`. Every type used in the signature of a node function must
> therefore be imported at runtime. The `TYPE_CHECKING` guards introduced
> by D0.4 are confined to `loom.states`, which Reed does not introspect,
> so they are safe today; Slices 3 through 8 must not extend that pattern
> to node signatures.

## Re-verification after corrections

```
pytest        17 passed
ruff check    All checks passed!
JSONC parse   .vscode/settings.json OK; ../loom.code-workspace OK
```
