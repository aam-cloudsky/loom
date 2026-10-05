# Slice 02 — Architect Results

## Scope
Establish the minimum typed vocabulary the flow needs: `Aircraft`,
`AircraftState`, `AircraftStates`, `Observation`, `ControlCommand`,
`Trajectory`, `FlightEvent`. Complete the directory flatten that Slice 1's
target tree specified (`input/`, `kinematics/` subpackages removed).
Fold in two project-owner decisions made mid-implementation: an amplified
`Observation` (mission context, lane direction, package priority) and a
locked-Z planarity invariant for V1's 2D motion.

Out of scope: any equation (Slice 4-5), event semantics (Slice 7), Reed
composition (Slice 8).

## Repository evidence
Slice 1 left `Observation`/`ControlCommand`/`Trajectory`/`FlightEvent`
undefined (referenced by `flow.py` but nowhere declared) and
`Aircraft`/`AircraftState` misplaced under
`nodes/flight_dynamics/input/aircraft.py`, duplicating the now-quarantined
`loom.legacy.aircraft.Aircraft`.

## Decisions

**D2.1 — `loom/models/aircraft.py` is the single shared `Aircraft`.**
Confirms Slice 1's D1.1/D1.5. `AircraftStates` added as the taxonomy's
`(X_t)` snapshot: a frozen tuple of `AircraftState` with a `by_id`
lookup (`cached_property` over `MappingProxyType`), so it is genuinely
immutable once constructed (invariant I1).

**D2.2 — flatten `input/` and `kinematics/` into flat modules under
`nodes/flight_dynamics/`.** Executes Slice 1's target tree literally.
`kinematics.py` (the equations file) relocates with zero content change,
so the recorded transitional dependency on `loom.legacy` moves with it
(`TRANSITIONAL_LEGACY_DEPENDENT` updated to the new path).

**D2.3 — `Observation` gains `operating_conditions: OperatingConditions`
and a derived `lane_direction` property, on explicit project-owner
request** ("dá mais contexto para o pilot... vai saber pra onde ele tem
que ir"). Embedding the existing `OperatingConditions` type (rather than
flattening origin/destination/priority into new ad hoc fields) avoids a
second source of truth for the mission input Slice 1 already scoped.
`lane_direction` is a `cached_property`, not a stored field, so it cannot
disagree with `origin`/`destination`. This stays inside the taxonomy's
boundary for `Observation` ("pilot-facing representation... not a copy of
arbitrary Loom internals") because every added field is still
per-aircraft, already-scoped flow input.

**D2.4 — `PackagePriority` (NORMAL/HIGH) added to `OperatingConditions`,
on explicit project-owner request.** Named after the research proposal's
own vocabulary (§1: "a priority package", "honoring a high-priority
request"). Recorded honestly as informational in V1: the proposal ties
priority to the *admission* gate ("its only privilege is at the admission
gate"), which is outside `FlightDynamicsFlow`'s ownership boundary, so no
V1 car-following equation reads it. It is data flowing through, not yet
policy.

**D2.5 — planarity invariant: 2D motion via a locked Z-component, not
2-vectors.** On explicit project-owner request ("a movimentação é em
2d... o eixo Z vai ficar travado por padrão"). `loom/models/geometry.py`
adds `require_planar()`, called from `AircraftState.__post_init__` and
`ControlCommand.__post_init__`. Alternative considered: use `shape (2,)`
vectors throughout, which is smaller (V1 design principle) but forecloses
a future 3D extension the project owner's phrasing ("por padrão")
anticipates; keeping 3-vectors with an enforced z=0 invariant costs one
validation call per constructor and changes no equation, since every
dot-product/norm in `kinematics.py` is dimension-agnostic.

**D2.6 — incomplete stages raise `NotImplementedError`, not `...`.**
`CarFollowingPilot.act` and `detect_events` previously had `...` bodies,
which is a legal no-op that silently returns `None`. Both now raise
explicitly. This is a safety correction, not a redesign: it makes
Slice 0's self-expiring pattern apply at the function level too (a new
test, `test_pilot_and_event_detection_stubs_fail_loudly`, fails the
instant Slice 4 or 7 completes one of them, forcing that test to be
updated in the same change).

## Consequence: `SKETCH_MODULES` narrows to one
Because `control.py`, `event_detection.py` and `trajectory.py` now have
real imports (only their function *bodies* are incomplete), all three
import cleanly. `flow.py` is the only module Slice 0 flagged that remains
genuinely unimportable — it has no import statements at all.

## Acceptance criteria
1. `Aircraft`, `AircraftState`, `AircraftStates` exist in `loom.models`
   and nowhere else in V1.
2. No pilot embedded in `Aircraft`; no mission/routing concept added to
   any V1 type.
3. `Observation`, `ControlCommand`, `Trajectory`, `FlightEvent` have
   stable homes under `nodes/flight_dynamics/`, one module per stage.
4. `AircraftState`/`ControlCommand` reject any vector with nonzero z.
5. `SKETCH_MODULES` contains only `flow.py`.
6. Full suite green, ruff clean, mypy error count unchanged (3, all
   pre-existing, none in a file this slice touches for content).
7. No equation, dataclass field carried over from Slice 0/1, or existing
   expression is altered — only additions and relocations.

## Required tests
`tests/test_domain_artifacts.py` (new): planarity acceptance/rejection,
`AircraftStates.by_id`, `Observation.lane_direction` derivation,
`CarFollowingPilot`/`detect_events` fail-loudly. `test_package_boundary.py`
and `test_package_import.py` updated for the new paths and the narrowed
`SKETCH_MODULES`.

## Risks
`Observation` now carries a field (`priority`) unused by any V1 equation.
Flagged explicitly in D2.4 rather than left implicit, and it is real,
already-scoped input data, not a speculative abstraction.

## Handoff to Implementer
Executed directly by the architect in this session (small mechanical
slice); see implementer results for the exact diff.
