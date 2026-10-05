# Slice 02 — Implementer Results

## Changes made
- Created `loom/models/{__init__,geometry,aircraft}.py`: `AircraftId`,
  `Aircraft`, `AircraftState` (planar-validated), `AircraftStates`.
- Flattened `nodes/flight_dynamics/input/` and `.../kinematics/`:
  `kinematics.py` relocated (`git mv`, zero content change);
  `input/aircraft.py` deleted (superseded by `loom.models.aircraft`);
  `input/pilot.py` split into `control.py` (`Pilot`, `ControlCommand`
  planar-validated, `CarFollowingPilot` stub); `kinematics/events.py` ->
  `event_detection.py`; `kinematics/trajectory.py` -> `trajectory.py`
  (`Trajectory` only — `apply_trajectory` stays for Slice 6 to place in
  `final_state.py`, since moving it now without validating its behavior
  would pre-empt that slice's acceptance step).
- `operating_conditions.py`: made frozen, added `PackagePriority` enum
  and `priority` field, added planar validation for origin/destination.
- New `observation.py`: `Observation` (own_state, neighbors,
  operating_conditions) with derived `lane_direction`; `Observations`
  type alias.
- `CarFollowingPilot.act` and `detect_events`: `...` -> explicit
  `raise NotImplementedError`.
- Updated `tests/test_package_boundary.py`
  (`TRANSITIONAL_LEGACY_DEPENDENT` new path, fixed
  `test_models_has_no_loom_dependencies` to check *external* loom
  dependencies rather than none at all — it needs to tolerate
  `models/aircraft.py` importing `models/geometry.py`) and
  `tests/test_package_import.py` (`SKETCH_MODULES` narrowed to
  `flow.py`).
- New `tests/test_domain_artifacts.py`, 9 tests.

## Deviation from plan
`test_models_has_no_loom_dependencies` as first written in Slice 1
asserted `loom.models` imports nothing at all, which is stricter than the
architect's own D1.6 intent (self-contained package, not zero internal
imports) and fails the moment the package has more than one module.
Corrected to match `test_legacy_is_self_contained`'s pattern: no
dependency *outside* the package.

## Files changed
Created (9): `models/__init__.py`, `models/geometry.py`,
`models/aircraft.py`, `control.py`, `observation.py`, `trajectory.py`
(new content), `event_detection.py`, `tests/test_domain_artifacts.py`,
this doc set.
Moved (1): `kinematics/kinematics.py` -> `kinematics.py`.
Deleted (5): `input/aircraft.py`, `input/pilot.py`, `input/__init__.py`,
`kinematics/events.py`, `kinematics/trajectory.py` (old, split as
above), `kinematics/__init__.py`.
Modified: `operating_conditions.py`, `tests/test_package_boundary.py`,
`tests/test_package_import.py`, `pyproject.toml` (narrowed transitional
exclusions).

## Commands/checks executed
`pytest -q`, `ruff check .` (+ `--fix` for 3 auto-fixable `UP035`),
`mypy --cache-dir=...`.

## Results
```
pytest   33 passed
ruff     All checks passed!
mypy     3 errors, 2 files — identical to Slice 1 (unchanged, pre-existing)
```

## Remaining concerns
- `priority` is carried but unused by any equation (recorded, D2.4).
- `apply_trajectory` still lives nowhere importable (it was deleted with
  the old `kinematics/trajectory.py` and not yet re-added) — **Slice 6
  must create `final_state.py` from the original body**, recoverable at
  `git show f20d1d5:src/loom/nodes/flight_dynamics/kinematics/trajectory.py`.

## Handoff to Validator
Verify the `apply_trajectory` recoverability claim, the planarity
invariant's use of a tolerance rather than exact equality, and that
`SKETCH_MODULES` narrowing to one module is real (not masking a second
unimportable module).
