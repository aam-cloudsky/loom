# Slice 01 — Validator Results

## Verdict
**PASS**

## Acceptance criteria review

1. **40 symbols classified** — spot-checked against `git show b228e80` tree; all pre-slice classes/functions/enums appear in the architect tables with a target and slice number. No unclassified symbol found.
2. **`loom.legacy` self-contained** — confirmed by `test_legacy_is_self_contained` and by direct grep: no `loom.nodes`/`loom.models` reference anywhere under `legacy/`.
3. **Single transitional dependent** — confirmed by `test_only_kinematics_depends_on_legacy`; only `kinematics.py` imports `loom.legacy`.
4. **`loom.states` gone** — directory removed, `test_removed_modules_are_gone` passes.
5. **Obsolete node pair gone** — `aircraft_dynamics.py`/`dynamics_preparation.py` deleted; recoverable at `b228e80`.
6. **Suite green, lint clean, sketch set unchanged** — `pytest` 21 passed/1 skipped; `ruff check` clean; `SKETCH_MODULES` still the same 4 entries.
7. **Pure import-line diffs** — verified directly with `diff` against `b228e80` for all 6 moved files: `aircraft.py`, `droneport.py`, `mission.py` each 1 changed line; `lane.py` 2 changed lines; `payload.py` and `operating_conditions.py` 0 changed lines. No field, default, enum member or expression differs.

## Architecture/invariant review

- Deletion rule (`not_to_do.md`) respected: quarantine, not deletion, for the deferred corridor/fleet layer; deletion only for the two node files that could never execute (`dynamics_preparation` returns `None` into a consumer that indexes it).
- Ownership rules 9/10: keeping `Observation`/`ControlCommand`/`Trajectory` inside `nodes/flight_dynamics/` rather than promoting to `models/` is correct — no second flow exists yet, so rule 10 (no promotion without reuse pressure) governs.
- The one accepted violation of the target dependency direction (`kinematics.py -> loom.legacy`) is named, tested bidirectionally by construction of the assertion (`dependents == [TRANSITIONAL_LEGACY_DEPENDENT]`), and has an explicit removal owner (Slice 5).

## Mathematical validation
Not applicable — no equation-bearing code changed in this slice (kinematics.py content is untouched apart from one import line).

## Test review
`test_only_kinematics_depends_on_legacy` is a genuine two-sided guard by construction: it asserts equality to a single-element list, so it fails both if a second dependent appears and if the named one disappears without updating the constant. `test_legacy_is_self_contained` walks ASTs (`ast.ImportFrom`/`ast.Import`), covering both runtime and `TYPE_CHECKING`-guarded imports since the guard doesn't change what's parsed, only what's imported live.

## Tooling/package validation
`ruff check .` clean. `mypy`: 3 pre-existing errors (2 in `kinematics.py` scalar/vector rebinding, 1 in `legacy/droneport.py` invalid annotation), both already recorded in Slice 0 and unchanged in count-carried-forward terms (the 4th, `dynamics_preparation`'s empty-body error, disappeared with the file).

## Problems found
None blocking.

## Required corrections
None.

## Non-blocking future work
- `loom.legacy/droneport.py:16` invalid annotation — inside quarantined code, Slice 9 decides whether `loom.legacy` stays under the mypy gate at all.
- `test_models_has_no_loom_dependencies` is skipped pending Slice 2.
- The `kinematics.py -> legacy` edge must be removed by Slice 5, per the test's own contract.
