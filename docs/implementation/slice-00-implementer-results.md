# Slice 00 — Implementer Results

## Changes made

### D0.1 — Build system

`pyproject.toml` gained:

```toml
[build-system]
requires = ["hatchling"]
build-backend = "hatchling.build"

[tool.hatch.build.targets.wheel]
packages = ["src/loom"]
```

`[project]` also gained a real `description` (it carried the `uv init`
placeholder "Add your description here"), a `license` reference to the
existing `LICENSE` file, and a `[project.urls]` entry. `requires-python`,
`dependencies` and `[tool.uv.sources]` are unchanged.

### D0.2 — Package initialization

Six `__init__.py` files created, one per package directory under
`src/loom`. Each contains only a one-line docstring naming the package.
No re-exports, per the deliberate non-decision in the architect result.

### D0.3 — Import path correction

Five files were patched. Each patch is a single exact-literal replacement
of the module's import header; no other text in any file was touched.

| File | Before | After |
|---|---|---|
| `states/aircraft.py` | `from Loom.src.loom.states.{droneport,mission} import ...` | `Mission` under `TYPE_CHECKING`; unused `Droneport` and `Optional` dropped |
| `states/droneport.py` | `from Loom.src.loom.states.aircraft import Aircraft` | `Aircraft` under `TYPE_CHECKING` |
| `states/mission.py` | `from Loom.src.loom.states.lane import Lane` plus three `loom.states.*` imports | `Payload` under `TYPE_CHECKING`; unused `Lane`, `Aircraft`, `Droneport` dropped |
| `states/lane.py` | duplicated `loom.states.mission` import, unsorted block | single runtime import of `MissionType`; `Aircraft` under `TYPE_CHECKING`; unused `Mission` dropped |
| `nodes/aircraft_dynamics.py` | `from Loom.src.loom.nodes.dynamics_preparation import ...` and `from loom.models.particle import propagate` | `loom.nodes.dynamics_preparation` and `loom.nodes.flight_dynamics.kinematics.kinematics` |

**Deviation from the architect plan, accepted.**
`nodes/aircraft_dynamics.py` imported `propagate` from
`loom.models.particle`, a module that does not exist anywhere in the
repository. Correcting only the `Loom.src.loom` prefix would have left
the module unimportable, so the import was redirected to the module that
actually defines `propagate`,
`loom.nodes.flight_dynamics.kinematics.kinematics`. The call site was
checked against that definition: the keyword arguments
(`aircraft`, `origin`, `destination`, `v_min`, `longitudinal_separation`,
`reaction_time`, `delta_t`, `leader`) match the signature exactly, so
this remains a path correction and not a behavioral change. Whether
`aircraft_dynamics.py` survives at all is Slice 1's decision.

### D0.4 — Import cycle

`from __future__ import annotations` plus `TYPE_CHECKING` blocks were
added to the four state modules. The resulting runtime import graph is
acyclic:

```
lane    --runtime--> mission        (MissionType is compared at runtime)
mission --typing---> payload
aircraft --typing--> mission
droneport --typing-> aircraft
```

Only `lane -> mission` survives as a runtime edge, and `mission` no
longer imports anything from `loom` at runtime, so the cycle is gone
rather than merely deferred.

### D0.5 — Baseline tooling

`[dependency-groups] dev = ["mypy>=1.14", "pytest>=8", "ruff>=0.9"]`,
plus `[tool.pytest.ini_options]`, `[tool.ruff]`, `[tool.ruff.lint]`,
`[tool.ruff.lint.per-file-ignores]` and `[tool.mypy]`.

pytest is configured with `filterwarnings = ["error"]` and
`--strict-markers --strict-config`, so a warning or a typo in the
configuration fails the run rather than being printed and ignored.

**Deviation from the architect plan, accepted.** The architect result
specified a `[[tool.mypy.overrides]] module = "reed.*"` block. It was
written and then removed, because with `warn_unused_configs = true` mypy
reports it as an unused section: nothing in `src/loom` imports `reed`
yet. It is re-added by Slice 8, which introduces the Reed composition.

### D0.7 — Transitional lint scope

`per-file-ignores` names the four sketch modules individually.
`flow.py` needed `B905` in addition to the planned `F821`, because its
`zip(states, trajectories)` call has no explicit `strict=`. Adding
`strict=True` would have been a behavioral change to a module that Slice
8 replaces, so it was ignored transitionally instead.

### D0.8 — Editor and workspace configuration

`Loom/.vscode/settings.json` (tracked) pins the interpreter to
`${workspaceFolder}/.venv/bin/python`, puts `src` on the analysis path,
enables pytest discovery, makes Ruff the formatter with fix-and-organize
on save, and sets Pylance to `standard`.

The same file configures LaTeX Workshop to reproduce Overleaf's working
loop: `autoBuild.run = "onSave"`, `view.pdf.viewer = "tab"`,
`synctex.afterBuild.enabled = true` for forward and inverse jumps, and
`autoClean.run = "onBuilt"` with an explicit auxiliary-file list.

`loom_workspace/loom.code-workspace` (outside the repository, untracked
by construction) declares the two-folder layout, labels `references` as
not versioned, anchors the interpreter to the repository folder, and
excludes `references` from Python analysis, search and file watching so
its vendored `.venv` directories do not pollute symbol lookup.

### Additional change

`src/loom/states/payload.py` imported `typing.TYPE_CHECKING` without
using it. The import was removed. This is the same class of change as
D0.3 — removal of a name that is never referenced — and cannot alter
behavior.

## Existing code reused

All of it. No function, class, dataclass field, default value, signature
or expression was added, removed or modified in any pre-existing module.
Every edit to a pre-existing file is confined to its import header, and
each was applied as one exact-literal string replacement, so nothing
outside the replaced header could have changed.

## Files changed

Modified (6): `pyproject.toml`, `src/loom/states/aircraft.py`,
`src/loom/states/droneport.py`, `src/loom/states/mission.py`,
`src/loom/states/lane.py`, `src/loom/states/payload.py`,
`src/loom/nodes/aircraft_dynamics.py`.

Created (12): six `__init__.py` files under `src/loom`;
`tests/__init__.py`; `tests/test_package_import.py`;
`.vscode/settings.json`; `../loom.code-workspace`; the three
`docs/implementation/slice-00-*` documents.

## Tests added/changed

`tests/test_package_import.py`, five test functions, 17 cases after
parametrization:

- `test_loom_is_a_regular_package`
- `test_package_tree_is_discoverable`
- `test_every_module_imports` (parametrized over 12 non-sketch modules)
- `test_sketch_modules_are_known_incomplete` (parametrized over the 4 sketches)
- `test_state_import_cycle_is_broken`

## Commands/checks executed

```
uv pip install --no-deps -e .
python -c "import loom"            # run from $HOME, no PYTHONPATH
python -m pytest <repo> -q         # run from $HOME, not the repo root
ruff check .
ruff format --check .
python -m mypy
```

## Results

```
pytest        17 passed
ruff check    All checks passed!
mypy          Found 4 errors in 3 files (checked 18 source files)
ruff format   7 files would be reformatted
```

`import loom` from `$HOME` resolves to
`.../Loom/src/loom/__init__.py` with no `PYTHONPATH` set, which is the
direct confirmation that the project is now installed rather than
virtual.

The four mypy errors and the seven unformatted files are **pre-existing
findings, not regressions**; both are analyzed in the validator result
and handed to Slice 1.

## Deviations from plan

1. `aircraft_dynamics.py` import redirected to the module that defines
   `propagate` (see D0.3 above).
2. `[[tool.mypy.overrides]] module = "reed.*"` removed as an unused
   section; deferred to Slice 8 (see D0.5 above).
3. `B905` added to `flow.py`'s transitional ignores (see D0.7 above).

## Remaining concerns

- mypy is not green. Four pre-existing errors remain; see the validator
  result for the disposition of each.
- `ruff format` is not yet part of the gate. Applying it would rewrite
  seven pre-existing files, which `AGENTS.md` forbids as broad formatting
  unrelated to the active slice.
- Two transitional mechanisms exist and must expire: the
  `per-file-ignores` block and the `mypy` `exclude` regex, both of which
  name the same four sketch modules, and `SKETCH_MODULES` in the test.

## Handoff to Validator

Verify in particular that no domain semantics changed, that the import
cycle is genuinely broken rather than hidden, and that every transitional
mechanism introduced here has a test or a terminal condition that forces
its removal.
