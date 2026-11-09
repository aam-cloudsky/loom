# Slice 01 — Implementer Results

## Changes made

### D1.2 — Quarantine of the corridor and fleet layer

`src/loom/legacy/` created. Five modules moved into it with `git mv`, so
Git records each as a rename and the file history survives:

```
states/aircraft.py    -> legacy/aircraft.py
states/droneport.py   -> legacy/droneport.py
states/lane.py        -> legacy/lane.py
states/mission.py     -> legacy/mission.py
states/payload.py     -> legacy/payload.py
```

The only edit inside them is the import prefix `loom.states.` ->
`loom.legacy.`, which `git diff -M` confirms: one changed line in
`aircraft.py`, `droneport.py` and `mission.py`, two in `lane.py` (it has
both a runtime and a `TYPE_CHECKING` import), and zero in `payload.py`,
which imports nothing from `loom`.

`legacy/__init__.py` states the package's admission criterion, records
why the code is quarantined rather than deleted, names
`legacy.aircraft.Aircraft` as the superseded god-object, and states the
two boundary invariants the tests enforce.

### D1.3 — Deletion of the non-functional node pair

`nodes/aircraft_dynamics.py` (27 lines) and
`nodes/dynamics_preparation.py` (20 lines) deleted with `git rm`.

Recovery: `git show b228e80:src/loom/nodes/aircraft_dynamics.py`,
`git show b228e80:src/loom/nodes/dynamics_preparation.py`.

### D1.4 — `loom/states/` removed

The package is empty after the quarantine and after D1.5's move, so
`states/__init__.py` was deleted and the directory removed.

### D1.5 — `OperatingConditions` moved into the flow package

`states/operating_conditions.py` ->
`nodes/flight_dynamics/operating_conditions.py`, unchanged (zero changed
lines). Slice 4 folds it into `control.py` as part of the pilot contract.

### Transitional edge

`nodes/flight_dynamics/kinematics/kinematics.py` line 5 now reads
`from loom.legacy.aircraft import Aircraft`. One changed line.

This is the deliberate, recorded exception to the dependency direction.
It exists because `propagate`, `follower_acceleration` and
`dynamic_interaction_separation` read `aircraft.position`,
`aircraft.velocity`, `aircraft.a_max` and `aircraft.b_max`, and only the
pre-V1 god-object carries position and velocity. It is removed by Slice 5.

### Tests

`tests/test_package_boundary.py` created, four test functions, seven
cases after parametrization. It parses ASTs instead of importing, so a
violation is reported as a named edge and the four not-yet-importable
modules are still covered.

`tests/test_package_import.py` updated: the four state modules named in
`test_state_import_cycle_is_broken` and the one named in
`test_package_tree_is_discoverable` moved from `loom.states.*` to
`loom.legacy.*`. `SKETCH_MODULES` is unchanged; the package walk now
covers `loom.legacy`, so the quarantined modules are proven to still
import.

## Existing code reused

All of it. No type was redesigned, no field added or removed, no
signature changed. Across the seven surviving pre-existing modules
touched by this slice, the total content change is six import lines.

## Files changed

```
A   src/loom/legacy/__init__.py
R   src/loom/states/aircraft.py            -> src/loom/legacy/aircraft.py
R   src/loom/states/droneport.py           -> src/loom/legacy/droneport.py
R   src/loom/states/lane.py                -> src/loom/legacy/lane.py
R   src/loom/states/mission.py             -> src/loom/legacy/mission.py
R   src/loom/states/payload.py             -> src/loom/legacy/payload.py
R   src/loom/states/operating_conditions.py
        -> src/loom/nodes/flight_dynamics/operating_conditions.py
D   src/loom/states/__init__.py
D   src/loom/nodes/aircraft_dynamics.py
D   src/loom/nodes/dynamics_preparation.py
M   src/loom/nodes/flight_dynamics/kinematics/kinematics.py   (1 line)
A   tests/test_package_boundary.py
M   tests/test_package_import.py
A   docs/implementation/slice-01-*.md
```

## Tests added/changed

| Test | Criterion |
|---|---|
| `test_legacy_is_self_contained` | 2 |
| `test_only_kinematics_depends_on_legacy` | 3 |
| `test_models_has_no_loom_dependencies` | deferred to Slice 2, skipped until `loom/models/` exists |
| `test_removed_modules_are_gone` (4 cases) | 4, 5 |

## Commands/checks executed

```
git mv / git rm
python -m pytest -q
ruff check .
python -m mypy --cache-dir=...
git diff --cached -M --stat
```

## Results

```
pytest        21 passed, 1 skipped
ruff check    All checks passed!
mypy          Found 3 errors in 2 files (checked 17 source files)
```

mypy fell from four errors to three: the `empty-body` error on
`dynamics_preparation` disappeared with the file. The remaining three are
the two `velocity` scalar/vector rebindings in `kinematics.py` and the
invalid `fleet: [Aircraft]` annotation, now at
`legacy/droneport.py:16`. All three were recorded by Slice 0 and are
unchanged.

`git diff --cached -M --stat` shows every move as a rename with between
zero and two changed lines, which is the direct evidence for acceptance
criterion 7: no field, default, enum member, signature or expression
differs from Slice 0.

## Deviations from plan

None.

## Remaining concerns

- The `kinematics.py -> loom.legacy` edge points the wrong way. It is
  tested, named and scheduled for removal in Slice 5, but until then the
  V1 package does not build without the quarantined one.
- `loom.models` does not exist yet, so
  `test_models_has_no_loom_dependencies` is skipped. Slice 2 must confirm
  it unskips and passes.
- The `legacy/droneport.py:16` annotation `fleet: [Aircraft]` is invalid
  and will keep mypy red. It is inside the quarantined package, so fixing
  it is not V1 work; a decision is needed in Slice 9 on whether
  `loom.legacy` stays inside the type-check gate at all.

## Handoff to Validator

Verify in particular that the moved files are byte-identical apart from
their import lines, that `loom.legacy` is genuinely self-contained
including under `TYPE_CHECKING`, that the boundary tests would actually
fail on a violation rather than passing vacuously, and that every one of
the 40 inventoried symbols is accounted for exactly once in the architect
document's tables.
