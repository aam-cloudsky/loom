# Slice 05 — Kinematics and Trajectory

## Scope
Trim `kinematics.py` to physics only (Eq. 1, the Eq. 2 bound it can
enforce), removing every decision function Slice 4 already relocated to
`control.py`, and remove the transitional `loom.legacy` dependency Slice 1
recorded (D1.2).

## Decisions
**Only `v_max` is enforced here, not `v_min`.** The architecture's own
input list for Kinematics is `AircraftState`, `Aircraft` physical
properties, `ControlCommand`, `delta_t` — no `OperatingConditions`.
`v_max` is an `Aircraft` field (hardware limit); `v_min` lives in
`OperatingConditions` (a mission/lane quantity) and is out of this
stage's declared inputs. `v_min` is already satisfied by construction of
`control.py`'s `v_ref(x)` (Eq. 9) together with the bounded acceleration
it commands — enforcing it a second time here would require widening
Kinematics' interface against the architecture's explicit boundary.
Recorded as a real trade-off, not an oversight: a pathological single
step could in principle undershoot `v_min` before `v_ref`'s tracking
corrects it on the next step; accepted for V1 per the "smallest complete
implementation" principle, flagged for Slice 9's end-to-end scenario to
watch for.

**`v_max` clamp rescales the velocity vector, not its components.** Caps
speed while preserving direction (`velocity * v_max/|velocity|`), the
natural vector generalization of a scalar speed limit.

**The clamp applies only to the returned final velocity, not fed back
into position.** Position at `t+delta_t` still uses the unclamped `v(t)`,
`a(t)` from Eq. 1. A stricter integrator that re-derives position under
the clamped velocity is not implemented — flagged as future work if
Slice 9 finds it matters at the chosen `delta_t`.

**`Trajectory` gains the same planarity validation** (`require_planar`)
that `AircraftState`/`ControlCommand` already had from Slice 2/4,
completing that invariant across every V1 vector-bearing type.

## Consequence for the package boundary
`kinematics.py` now imports only `loom.models`. Slice 1's transitional
exception is deleted, not merely narrowed:
`test_only_kinematics_depends_on_legacy` → `test_no_v1_module_depends_on_legacy`,
asserting **zero** V1 modules depend on `loom.legacy`.

## Files
`kinematics.py` rewritten (302 lines → ~85, physics only);
`trajectory.py` (planar validation added); `tests/test_package_boundary.py`
(transitional exception removed); `tests/test_kinematics.py` (7 tests,
hand-computed).

## Acceptance criteria
1. Equations match `equations.md` — Eq. 1 unchanged from the
   pre-decomposition code (never was in question), confirmed by test.
2. Speed/acceleration limits match intended semantics — `v_max` clamp
   tested at, below and above the limit.
3. Propagation deterministic for fixed inputs — pure function, no shared
   state, confirmed by inspection and `test_propagate_does_not_mutate_inputs`.
4. Kinematics does not know mission or pilot intent — confirmed: its
   only inputs are `AircraftState`, `Aircraft`, `ControlCommand`, `delta_t`.
5. Existing correct implementation reused — Eq. 1's `new_position`/
   `new_velocity` bodies are byte-identical to the pre-decomposition code.

## Verdict
**PASS.** `pytest` 67 passed; `ruff check` clean; `mypy` down to **1**
error (the pre-existing, out-of-V1-scope `legacy/droneport.py:16`
annotation) — both `kinematics.py` scalar/vector rebinding errors that
Slice 0 flagged are gone as a direct, intended consequence of this
rewrite, not a suppression.

## Non-blocking future work
- `v_min` is not hard-enforced within a single step; watch for it in
  Slice 9's end-to-end scenario.
- The `v_max` clamp does not re-derive position; a stricter integrator is
  available if needed later.
