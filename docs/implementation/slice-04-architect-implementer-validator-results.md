# Slice 04 — Pilot/Control Extraction

Combined record. This is the slice with the most real design decisions;
each is fully argued in `docs/flight_dynamics_docs/equations.md`, which
this doc does not repeat, only indexes.

## Scope
Recover the car-following equations against the authoritative source
(the research proposal, per the project owner's identification), freeze
`equations.md`, and implement `CarFollowingPilot.act` plus every
longitudinal helper the decomposition table (Slice 1) assigned to
`control.py`.

## Decisions (full argument in equations.md)
1. **d(v) uses `b_max`, not `a_max`** — braking distance, resolving
   equations.md's own flagged "VERIFY naming".
2. **β_ℓ is a multiplicative gain (Eq. 4-5), not the old code's absolute
   floor.** `OperatingConditions.longitudinal_separation` renamed to
   `separation_gain` (validated ≥ 1.0). Source-of-truth precedence
   (paper > existing implementation) decided this against the
   pre-decomposition `max(d(v), longitudinal_separation)`.
3. **Eq. 12's interaction margin uses the general `2·sqrt(a_max·b_max)`**
   (Treiber, Hennecke & Helbing 2000, Phys. Rev. E 62, 1805, DOI
   10.1103/PhysRevE.62.1805), which the pre-decomposition code already
   had — it specializes to the proposal's `2·a_max` exactly at `a_max =
   b_max`, so it was *not* a bug, and is kept.
4. **Acceleration clamp `[-b_max, a_max]`**, absent from the
   pre-decomposition code, added — the natural asymmetric generalization
   of the proposal's stated `[-a_max, a_max]` bound.
5. **Collision guard**: `gap <= 0` short-circuits to `-b_max` rather than
   evaluating an undefined/divergent term. Grounded in Albeaik et al.
   (2022, SIAM J. Applied Dynamical Systems, DOI 10.1137/21M1406477,
   arXiv:2104.02583), "Limitations and Improvements of the Intelligent
   Driver Model", which documents exactly this divergence and proposes
   this class of fix as the simplest one. This is V1's answer to the
   project owner's collision-avoidance question: the deterministic,
   already-documented, minimal mechanism, not a new avoidance subsystem —
   consistent with the proposal's own Assumption/Remark 2 ("Aircrafts
   collision do not happen") treating collision-freedom as a property of
   a correctly bounded car-following law.
6. **Leader selection lives in `select_leader` (control.py), not
   perception** — confirms Slice 1 decision D1.8. Nearest neighbor with
   positive longitudinal gap; no one ahead → free-flow branch.
7. **`CarFollowingPilot` is constructed per aircraft**
   (`dataclass(frozen=True)` holding `aircraft: Aircraft`), matching
   `flow.py`'s existing `pilots: Mapping[str, Pilot]` sketch, which
   already implies one pilot instance per aircraft. This resolves a real
   interface gap: `Observation` carries no physical limits, so the pilot
   must own them.

## Files
`control.py` rewritten in full (13 pure functions + `CarFollowingPilot`);
`operating_conditions.py` field rename; `equations.md` rewritten as the
frozen reference; `tests/test_control.py` (23 tests, every expected value
hand-computed independently — shown as a standalone calculation, never by
calling the function under test with different inputs, per not_to_do.md);
`tests/test_domain_artifacts.py` and `tests/test_perception.py` updated
for the field rename.

The old `kinematics.py` is untouched (still holds superseded copies of
these same functions plus `new_position`/`new_velocity`): Slice 5 trims
it to physics-only and removes the transitional `loom.legacy` dependency,
per the Slice 1 decomposition table.

## Acceptance criteria
1. `Pilot` maps `Observation` → `ControlCommand` — `CarFollowingPilot.act`.
2. Car-following equations match `equations.md` — 23 tests, hand-computed.
3. Pilot does not mutate global state — every function pure; verified by
   inspection (no assignment to any argument, no module-level state).
4. Kinematics contains no leader-selection or behavioral logic —
   `select_leader` lives in `control.py`; `kinematics.py` untouched.

## Verdict
**PASS.** `pytest` 60 passed; `ruff check` clean; `mypy` 3 pre-existing
errors, unchanged (same 2 files, same lines, none in a file this slice
gave new content to).

## Non-blocking future work
- Full "Improved IDM"/CAH (Treiber & Kesting 2013, DOI
  10.1007/978-3-642-32460-4) recorded as the next step if Slice 9's
  end-to-end scenario finds the simple guard insufficient.
- `select_leader` is O(neighbors); fine at V1 scale, would want a
  spatial index if neighbor counts grow.
