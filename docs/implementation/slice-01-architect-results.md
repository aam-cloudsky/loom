# Slice 01 — Architect Results

## Scope

Map every symbol that exists today onto the architecture fixed by
`flight_dynamics_flow_architecture.md` and `flight_dynamics_taxonomy.md`,
decide which types are shared domain artifacts and which are
flow-internal, and establish the package boundary that the remaining
slices migrate into.

In scope: classification of all 40 existing symbols, the target package
tree, and the one structural move that the boundary decision requires —
separating the deferred corridor/fleet layer from the V1 flight-dynamics
surface.

Out of scope: redesigning any type (Slice 2), implementing any stage
(Slices 3-7), and the Reed composition (Slice 8).

## Repository evidence

The inventory below was extracted by walking the AST of every module
under `src/loom`, not by reading. 40 symbols in 14 modules.

### The central finding: `propagate` is the particle god-function

`kinematics.py::propagate` (lines 302-412) performs, in one function,
all four responsibilities that invariant I10 forbids combining:

1. **planning** — computes `distance_traveled`, `distance_remaining` and
   calls `velocity_reference`, which is the paper's `v_ref(x)` (Eq. 9);
2. **policy** — chooses between the free-flow law and
   `follower_acceleration`, which is the paper's IDM interaction law
   (Eq. 13);
3. **physics** — applies `new_position` and `new_velocity`, the paper's
   Eq. 1;
4. **state mutation** — assigns `aircraft.position` and
   `aircraft.velocity` on the object it was given and returns that same
   object.

Item 4 alone violates I2 (no same-step read-after-update) and I6 (final
state preserves fields outside kinematics' ownership). If two aircraft
were propagated in a loop, the second would observe the first already
advanced to `t + delta_t`.

Decomposing this function is the substance of Slices 4 and 5. Everything
else in this slice exists to make that decomposition possible.

### Duplicate concept: `Aircraft` is defined twice

| | `states/aircraft.py::Aircraft` | `nodes/flight_dynamics/input/aircraft.py::Aircraft` |
|---|---|---|
| Mutability | mutable `@dataclass` | `@dataclass(frozen=True)` |
| Fields | `id, position, velocity, v_max, a_max, b_max, home_droneport_id, current_droneport_id, current_mission` | `id, v_max, a_max, b_max` |
| Time-varying state | yes — `position`, `velocity` | no |
| Mission ownership | yes — `current_mission` | no |
| Taxonomy compliance | violates "It is not the time-varying flight state"; violates "`Aircraft` is not a mission" | matches exactly |

The second definition, together with the `AircraftState` beside it, is
the taxonomy's split of the first into a stable description and a
time-varying snapshot. The first is therefore **intentionally
superseded**, which is one of the three conditions `not_to_do.md` requires
before legacy code may be retired.

### The corridor and fleet layer is modeled but not reachable from V1

`Lane`, `Mission`, `Droneport` and `Payload` are real modeling work,
corresponding to named objects in the research proposal's taxonomy
(§4.1: *the package, the particle, the lane, the corridor, the
droneport*). `Lane.capacity_reserve` is the proposal's single free
regime variable `R`; `Lane.usage_imbalance` is the corridor-level
directional correction.

None of them is required by `FlightDynamicsFlow`, whose ownership
boundary explicitly excludes mission planning, routing and scheduling.
Their responsibility is **deferred**, which is *not* one of the three
conditions permitting deletion.

### `FlightPhase` is contradicted by the authoritative model

`states/aircraft.py::FlightPhase` enumerates
`STATIONARY, TAKING_OFF, ACCELERATING, CRUISING, DECELERATING, LANDING`.
It is referenced by no code anywhere in the repository.

The research proposal §4.3.1 states the opposite design directly:

> The planner therefore requires no explicit switching between
> acceleration, cruise, and deceleration phases. These regions emerge
> directly from the active constraint in Equation 9.

A discrete phase variable is therefore not merely unused; the
authoritative model says the phases are a *consequence* of which of
`vacc(x)`, `vmax`, `vbrake(x)` is currently binding, not an input.
Materializing them as state would create a second source of truth that
can disagree with `v_ref(x)`.

### `nodes/aircraft_dynamics.py` + `dynamics_preparation.py` cannot run

`dynamics_preparation` is annotated
`-> list[AircraftDynamicsInput]` but its body is `...`, so it returns
`None`. `aircraft_dynamics` consumes exactly that function's output.
The pair is therefore non-functional as written: there is no behavior to
preserve, only an intent. That intent — assigning each aircraft its
leader — is redistributed by the architecture to perception (Slice 3,
which neighbors are visible) and to the pilot (Slice 4, which neighbor is
the leader).

### `OperatingConditions` is the paper's own term

`states/operating_conditions.py` carries `aircraft_id, origin,
destination, v_min, longitudinal_separation`. Those are precisely the
inputs the planner needs for `v_ref(x)`: the lane endpoints give the
length `l` and the longitudinal direction, `v_min` is the mandatory entry
and exit velocity, and `longitudinal_separation` is the lane-imposed
separation term.

The name is not ad hoc. The research proposal, Introduction, uses it for
this exact set of quantities:

> It depends on the performance characteristics of the aircraft operating
> within it and on the operating conditions adopted. [...] Among these
> conditions, aircraft velocity and longitudinal separation directly
> affect how traffic progresses through a corridor.

The type is kept and the name is kept.

### `trajectory.py` is partially correct, not a sketch

Recorded by the Slice 0 validator and confirmed here: `Trajectory` is a
complete frozen dataclass and `apply_trajectory` has a real body. Only
`AircraftState` and `dataclasses.replace` were never imported.

Note that `apply_trajectory` is misplaced rather than wrong: by the
architecture it *is* the Final State stage, not part of Trajectory.

## Existing implementation inventory

Classification vocabulary, per `AGENTS.md`: **reusable** (correct and
kept), **misplaced** (correct, wrong package), **partial** (correct as far
as it goes), **superseded** (replaced by a better definition),
**deferred** (correct modeling, outside V1), **obsolete** (no behavior
worth preserving), **missing** (does not exist yet).

### Shared domain artifacts

| Symbol | Today | Class | Target | Slice |
|---|---|---|---|---|
| `Aircraft` (frozen, 4 fields) | `nodes/flight_dynamics/input/aircraft.py` | misplaced | `loom/models/aircraft.py` | 2 |
| `AircraftState` | `nodes/flight_dynamics/input/aircraft.py` | misplaced | `loom/models/aircraft.py` | 2 |
| `AircraftId` | — | missing | `loom/models/aircraft.py` | 2 |
| `AircraftStates` | — | missing | `loom/models/aircraft.py` | 2 |

### Flight-dynamics flow surface

| Symbol | Today | Class | Target | Slice |
|---|---|---|---|---|
| `Observation` | — | missing | `flight_dynamics/observation.py` | 2, 3 |
| `perceive` | referenced by `flow.py`, undefined | missing | `flight_dynamics/perception.py` | 3 |
| `Pilot` (Protocol) | `input/pilot.py` | misplaced | `flight_dynamics/control.py` | 2 |
| `ControlCommand` | `input/pilot.py` | misplaced | `flight_dynamics/control.py` | 2 |
| `CarFollowingPilot` | `input/pilot.py`, body `...` | partial | `flight_dynamics/control.py` | 4 |
| `OperatingConditions` | `states/operating_conditions.py` | misplaced | `flight_dynamics/control.py` | 1 move, 4 fold-in |
| `Trajectory` | `kinematics/trajectory.py` | reusable, misplaced | `flight_dynamics/trajectory.py` | 2 |
| `apply_trajectory` | `kinematics/trajectory.py` | reusable, misplaced | `flight_dynamics/final_state.py` | 6 |
| `FlightEvent` (Protocol) | `kinematics/events.py` | misplaced | `flight_dynamics/event_detection.py` | 2 |
| `CollisionEvent` | `kinematics/events.py` | misplaced | `flight_dynamics/event_detection.py` | 2 |
| `detect_events` | `kinematics/events.py`, body `...` | missing | `flight_dynamics/event_detection.py` | 7 |
| `flight_dynamics` | `flow.py`, unresolvable | partial | `flight_dynamics/flow.py` | 8 |
| `find_aircraft` | referenced by `flow.py`, undefined | obsolete | — resolved by passing an `Aircraft` mapping | 8 |

### Decomposition of `kinematics.py`

This is the slice's most consequential table. The middle column answers
the question `flight_dynamics_implementation_plan.md` poses for Slice 4:
which of these are perception helpers, which are policy, which are
physics.

| Function | Paper equation | Responsibility | Target | Slice |
|---|---|---|---|---|
| `new_position` | Eq. 1 | physics | `flight_dynamics/kinematics.py` | 5 |
| `new_velocity` | Eq. 1 | physics | `flight_dynamics/kinematics.py` | 5 |
| `longitudinal_direction` | — (geometry) | policy support | `flight_dynamics/control.py` | 4 |
| `longitudinal_velocity` | — (projection) | policy support | `flight_dynamics/control.py` | 4 |
| `longitudinal_position` | `x` in Eq. 7-9 | policy support | `flight_dynamics/control.py` | 4 |
| `longitudinal_gap` | Eq. 10 `g_i(t)` | policy | `flight_dynamics/control.py` | 4 |
| `minimum_longitudinal_separation` | Eq. 3 `d(v)` | policy | `flight_dynamics/control.py` | 4 |
| `velocity_in_acceleration` | Eq. 7 `vacc(x)` | policy (planner) | `flight_dynamics/control.py` | 4 |
| `velocity_in_braking` | Eq. 8 `vbrake(x)` | policy (planner) | `flight_dynamics/control.py` | 4 |
| `velocity_reference` | Eq. 9 `vref(x)` | policy (planner) | `flight_dynamics/control.py` | 4 |
| `approach_rate` | Eq. 11 `Δv_i` | policy | `flight_dynamics/control.py` | 4 |
| `dynamic_interaction_separation` | Eq. 12 `s*_i` | policy | `flight_dynamics/control.py` | 4 |
| `follower_acceleration` | Eq. 13 `a_i` | policy | `flight_dynamics/control.py` | 4 |
| `propagate` | Eq. 1 + 9 + 13 + mutation | **split** | policy half to `control.py`, physics half to `kinematics.py` | 4, 5 |

The decisive observation for the split: every longitudinal projection is
needed only to decide *what acceleration to command*. Once the pilot has
emitted a `ControlCommand` carrying an acceleration vector, kinematics
needs Eq. 1 and the bounds of Eq. 2 and nothing else — no direction, no
gap, no reference velocity. Kinematics therefore owns two functions, and
the remaining eleven are policy. This is the concrete form of invariant
I3.

### Deferred corridor and fleet layer

| Symbol | Today | Class | Target | Slice |
|---|---|---|---|---|
| `Aircraft` (mutable, 9 fields) | `states/aircraft.py` | superseded | `loom/legacy/aircraft.py` | 1 |
| `FlightPhase` | `states/aircraft.py` | superseded by `vref(x)` | `loom/legacy/aircraft.py` | 1 |
| `Droneport` | `states/droneport.py` | deferred | `loom/legacy/droneport.py` | 1 |
| `Lane`, `LaneStatus` | `states/lane.py` | deferred | `loom/legacy/lane.py` | 1 |
| `Mission`, `MissionType`, `MissionStatus` | `states/mission.py` | deferred | `loom/legacy/mission.py` | 1 |
| `Payload` | `states/payload.py` | deferred | `loom/legacy/payload.py` | 1 |

### Obsolete

| Symbol | Today | Class | Disposition |
|---|---|---|---|
| `aircraft_dynamics` | `nodes/aircraft_dynamics.py` | obsolete | deleted in Slice 1 |
| `dynamics_preparation` | `nodes/dynamics_preparation.py` | obsolete | deleted in Slice 1 |
| `AircraftDynamicsInput` | `nodes/dynamics_preparation.py` | obsolete | deleted in Slice 1 |

## Applicable invariants

- **I10, one responsibility per stage** — the binding constraint. The
  `kinematics.py` decomposition table exists to satisfy it.
- **I3, decision/physics separation** — determines where the boundary in
  that table falls.
- **`not_to_do.md`, deletion rule** — determines that the corridor/fleet
  layer is quarantined rather than deleted, and that the three obsolete
  symbols may be deleted.
- **Ownership rules 9 and 10** — determine that `Aircraft` and
  `AircraftState` leave the node-private package, and that `Observation`,
  `ControlCommand` and `Trajectory` do not enter the shared package.

## Decisions

### D1.1 — One `Aircraft`: the frozen four-field definition wins

**Decision.** `nodes/flight_dynamics/input/aircraft.py::Aircraft` becomes
the single `Aircraft` in V1. `states/aircraft.py::Aircraft` is
quarantined.

**Evidence.** The comparison table above: the frozen definition satisfies
every boundary the taxonomy states for `Aircraft`; the mutable one
violates two of them.

**Alternatives considered.** Keep the rich definition and add the frozen
one as a projection of it. Rejected: it leaves the mutable god-object as
the authority, so the invariant violation remains reachable.

**Consequence recorded.** Three fields are dropped from the V1
`Aircraft`. `current_mission` is already representable the other way
round, through the existing `Mission.aircraft_id`.
`home_droneport_id` and `current_droneport_id` belong to fleet
assignment, which V1 does not model; `Droneport.fleet` already carries
the same relation. Both are recoverable from
`git show b228e80:src/loom/states/aircraft.py`.

### D1.2 — Quarantine the corridor/fleet layer in `loom/legacy/`, do not delete it

**Decision.** `lane.py`, `mission.py`, `droneport.py`, `payload.py` and
the superseded `aircraft.py` move unchanged into a new `loom/legacy/`
package whose docstring states that nothing in it is part of V1.

**Evidence.** These types model named objects of the research proposal
and are not required by the flow. Their responsibility is deferred, which
is not one of the three conditions under which `not_to_do.md` permits
deletion.

**Alternatives considered.** (a) Delete, since Slice 0 committed
everything and git can restore it. Rejected: the deletion rule is
explicit, and "I will probably delete it later anyway" is a prediction,
not a classification. (b) Leave them in `states/` and adapt them to the
new `Aircraft`. Rejected: `Lane.usage_imbalance` reads
`aircraft.current_mission`, so adapting it means designing the fleet and
mission layer now, which is out of scope for every slice in this plan.

**Rationale.** Moving them preserves the modeling, keeps the quarantined
unit internally consistent and runnable, and removes it from the V1
import graph so it cannot create accidental coupling. The cost is that
the distribution contains two classes named `Aircraft`; that cost is paid
down by the package docstring and by an enforcement test, below.

**Accepted consequence.** `loom.legacy.Aircraft` and
`loom.models.Aircraft` coexist. This is an *explained* duplicate, not an
unexplained one: one is the pre-V1 god-object retained so the deferred
corridor modeling stays runnable, the other is the V1 domain artifact.
`tests/test_package_boundary.py` asserts that no V1 module imports
`loom.legacy`, so the two can never be confused in live code.

### D1.3 — Delete the non-functional node pair

**Decision.** `nodes/aircraft_dynamics.py` and
`nodes/dynamics_preparation.py` are deleted in this slice.

**Evidence.** `dynamics_preparation` has an empty body and therefore
returns `None` into a consumer that indexes its result. The pipeline
cannot execute.

**Rationale.** `not_to_do.md` permits deleting code classified as
obsolete. Code that cannot run has no behavior to preserve, and the one
thing it expresses — leader assignment — is explicitly redistributed by
the architecture to perception and to the pilot. Retaining it in
`legacy/` would additionally force a backwards dependency from the
quarantined package onto V1 kinematics.

Recovery: `git show b228e80:src/loom/nodes/aircraft_dynamics.py` and
`git show b228e80:src/loom/nodes/dynamics_preparation.py`.

### D1.4 — The shared package is `loom/models/`, and `loom/states/` is removed

**Decision.** Shared domain artifacts live in `loom/models/`.
`loom/states/` ceases to exist.

**Evidence.** After D1.2 and D1.3, `loom/states/` contains only
`operating_conditions.py`, which D1.5 moves into the flow package. The
package becomes empty.

**Alternatives considered.** Keep the name `states/` because it already
exists (precedence rule 4, existing implementation). Rejected on two
grounds. First, the rule protects existing *behavior*, and after the
quarantine there is no implementation left in `states/` to protect —
keeping the name would preserve nothing. Second, the name is factually
wrong for its principal inhabitant: the taxonomy defines `Aircraft` as
the *stable* description and states as its boundary that "it is not the
time-varying flight state".

`flight_dynamics_implementation_plan.md` proposes `src/loom/models/` as
its starting hypothesis. With no existing implementation to preserve,
that hypothesis stands.

### D1.5 — `Aircraft` and `AircraftState` share one module

**Decision.** `loom/models/aircraft.py` holds `AircraftId`, `Aircraft`,
`AircraftState` and `AircraftStates`.

**Evidence.** `nodes/flight_dynamics/input/aircraft.py` already groups
`Aircraft` and `AircraftState` in one file.

**Rationale.** `AircraftState` references its aircraft by id and is
meaningless without `Aircraft`; splitting them would create two modules
that must always be imported together.
`flight_dynamics_implementation_plan.md` warns against one file per
trivial dataclass unless it materially improves cohesion.

### D1.6 — `Observation`, `ControlCommand` and `Trajectory` stay in the flow package and are re-exported

**Decision.** They remain under `nodes/flight_dynamics/` and are exported
from its `__init__.py`.

**Evidence.** Ownership rule 9 forbids burying shared artifacts in a
node-private package *if other flows must consume them*; rule 10 forbids
promoting flow-private values to a global package *without reuse
pressure*. No second flow exists, so rule 10 binds and rule 9 does not.

**Rationale.** An `Observation` is defined by this flow's perception
stage and has no meaning outside it. What is genuinely public is the
*pilot contract* — a caller supplying a custom `Pilot` must import
`Observation` and `ControlCommand` — and re-exporting from the package
`__init__` satisfies that without claiming they are cross-flow domain
state. The distinction to keep in mind: `AircraftStates` crosses the flow
boundary as data the caller owns before and after the step;
`Observation` never leaves the step.

### D1.7 — The `input/` and `kinematics/` subpackages are flattened

**Decision.** `nodes/flight_dynamics/input/` and
`nodes/flight_dynamics/kinematics/` are removed; their contents become
modules directly under `nodes/flight_dynamics/`.

**Evidence.** `input/` currently holds `aircraft.py`, which leaves the
package entirely under D1.4, and `pilot.py`, which is control rather than
input. `kinematics/` currently holds `events.py` and `trajectory.py`,
neither of which is kinematics: event detection is a separate stage that
must not be coupled to propagation (I5), and `Trajectory` is the artifact
kinematics produces, consumed by two *other* stages.

**Rationale.** Both directory names assert groupings the architecture
denies. One module per stage, flat, makes the stage boundaries the
package boundaries, which is the layout
`flight_dynamics_implementation_plan.md` proposes.

### D1.8 — Leader selection belongs to the pilot, neighbor visibility to perception

**Decision.** Perception returns neighbors by radius and nothing else.
The pilot chooses which neighbor is its leader.

**Evidence.** `not_to_do.md` states "`Kinematics` is not leader
selection" but assigns it to nothing. The research proposal §4.3.1 makes
leader identity a property of lane ordering: "Each particle interacts
only with its immediate leader, and the ordering established at admission
is preserved throughout the lane traversal." Ordering along the lane is
defined by the longitudinal projection, which is policy support by the
decomposition table above.

**Rationale.** Perception must not choose, only reveal (taxonomy:
"It formulates what is visible to a pilot; it does not decide an
action"). Selecting *the leader* among the visible neighbors is a
decision, and the criterion is policy-specific — a different pilot could
legitimately attend to more than one neighbor. Placing it in the pilot
keeps perception reusable and keeps I3 intact.

## Alternatives considered

Recorded inline with each decision above. The two that were closest to
being decided the other way:

1. **Deleting the corridor/fleet layer instead of quarantining it** —
   argued for by the project owner's stated expectation of deleting it
   later and by git's ability to restore it. Decided against on the
   explicit wording of the deletion rule; "deferred" is not "obsolete".
2. **Keeping the package name `states/`** — argued for by precedence
   rule 4. Decided against because, after the quarantine, the rule has no
   implementation left to protect.

## External evidence

| Source | What was learned | Which decision it informed |
|---|---|---|
| Research proposal §4.3.1, *Trajectory: Planning and Execution* | The planner requires no explicit acceleration/cruise/deceleration phase switching; the regions emerge from whichever of `vacc(x)`, `vmax`, `vbrake(x)` is binding in Eq. 9. | `FlightPhase` classified superseded rather than merely unused |
| Research proposal §4.3.1, *Particle Interaction Model* | "Each particle interacts only with its immediate leader, and the ordering established at admission is preserved throughout the lane traversal." | D1.8 — leader selection is a longitudinal-ordering decision, hence policy |
| Research proposal, Introduction | "operating conditions" names exactly the set velocity + longitudinal separation adopted for a corridor. | Retaining the name `OperatingConditions` rather than inventing one |
| Research proposal §4.1 | Names the five modeled objects: package, particle, lane, corridor, droneport. | D1.2 — `Lane`, `Droneport`, `Payload`, `Mission` are real deferred modeling, not debris |
| Slice 0 validator, Reed finding | Reed calls `typing.get_type_hints` on node functions at composition time. | Every type in a node signature must be imported at runtime; constrains Slices 3-8, recorded in `implementation_state.md` |

## Exact files/interfaces affected

Created:

```
src/loom/legacy/__init__.py
src/loom/legacy/aircraft.py          (from states/aircraft.py)
src/loom/legacy/droneport.py         (from states/droneport.py)
src/loom/legacy/lane.py              (from states/lane.py)
src/loom/legacy/mission.py           (from states/mission.py)
src/loom/legacy/payload.py           (from states/payload.py)
tests/test_package_boundary.py
```

Moved:

```
src/loom/states/operating_conditions.py
    -> src/loom/nodes/flight_dynamics/operating_conditions.py
```

Deleted:

```
src/loom/states/                     (package, now empty)
src/loom/nodes/aircraft_dynamics.py
src/loom/nodes/dynamics_preparation.py
```

Edited (import paths only):

```
src/loom/nodes/flight_dynamics/kinematics/kinematics.py
```

No type is redesigned in this slice. The only content change anywhere is
an import path.

### Transitional dependency, recorded

`kinematics.py` uses `Aircraft.position`, `.velocity`, `.a_max` and
`.b_max`, which only the pre-V1 god-object has. After this slice it
therefore imports `loom.legacy.aircraft.Aircraft` — a V1 module depending
on the quarantined package, which is the wrong direction.

This edge is deliberate and temporary: it makes visible, in the import
graph, exactly why Slices 4 and 5 must decompose `propagate`. It is
asserted by `test_only_kinematics_depends_on_legacy`, which fails as soon
as a second V1 module acquires the same dependency, and must be gone by
Slice 5.

## Target package tree

```
src/loom/
├── __init__.py
├── models/                        # shared domain artifacts        [Slice 2]
│   ├── __init__.py
│   └── aircraft.py                # AircraftId, Aircraft, AircraftState, AircraftStates
├── nodes/
│   ├── __init__.py
│   └── flight_dynamics/
│       ├── __init__.py            # public surface: the pilot contract
│       ├── observation.py         # Observation, Observations        [2, 3]
│       ├── perception.py          # perceive                         [3]
│       ├── control.py             # Pilot, ControlCommand,
│       │                          # OperatingConditions,
│       │                          # CarFollowingPilot, Eq. 3, 7-13   [2, 4]
│       ├── kinematics.py          # Eq. 1, Eq. 2 bounds, clamp       [5]
│       ├── trajectory.py          # Trajectory, Trajectories         [2]
│       ├── final_state.py         # apply_trajectory                 [6]
│       ├── event_detection.py     # FlightEvent, CollisionEvent,
│       │                          # detect_events                    [7]
│       └── flow.py                # Reed composition                 [8]
└── legacy/                        # deferred corridor/fleet layer, not V1
    ├── __init__.py
    ├── aircraft.py                # pre-V1 Aircraft god-object, FlightPhase
    ├── droneport.py
    ├── lane.py
    ├── mission.py
    └── payload.py
```

Dependency direction, which the boundary tests enforce:

```
models/  <──  nodes/flight_dynamics/          legacy/   (isolated)
```

`models/` imports nothing from `loom`. `legacy/` imports only from
`legacy/`. `nodes/flight_dynamics/` imports from `models/` and from
itself — with the single, tested, transitional exception recorded above.

## Acceptance criteria

1. Every one of the 40 inventoried symbols appears exactly once in the
   classification tables with a target and a slice number.
2. `loom.legacy` exists, contains the five deferred modules unchanged
   apart from import paths, and imports nothing outside `loom.legacy`.
3. No module outside `loom.legacy` imports `loom.legacy`, with the single
   recorded exception of `kinematics.py`.
4. `loom.states` no longer exists.
5. `loom.nodes.aircraft_dynamics` and `loom.nodes.dynamics_preparation`
   no longer exist.
6. The full test suite passes, `ruff check` is clean, and the set of
   modules that cannot be imported is unchanged from Slice 0 — the four
   recorded in `SKETCH_MODULES`, no more.
7. No dataclass field, default, enum member, function signature or
   expression differs from Slice 0 anywhere in the repository.

## Required tests

`tests/test_package_boundary.py`, which encodes the dependency direction
above by parsing the AST of every module rather than by importing it, so
it reports a violation as a named edge rather than as an import error:

- `test_legacy_is_self_contained` — no module in `loom.legacy` imports
  any `loom.*` module outside `loom.legacy`. Criterion 2.
- `test_only_kinematics_depends_on_legacy` — exactly one V1 module
  imports `loom.legacy`, and it is `kinematics.py`. This is the
  self-expiring guard on the transitional edge: it fails both if a second
  module acquires the dependency and if Slice 5 removes the last one
  without updating the test. Criterion 3.
- `test_models_has_no_loom_dependencies` — `loom.models` imports nothing
  from `loom`. Written now, skipped until Slice 2 creates the package.
- `test_removed_packages_are_gone` — `loom.states`,
  `loom.nodes.aircraft_dynamics` and `loom.nodes.dynamics_preparation`
  are not importable. Criteria 4 and 5.

`tests/test_package_import.py` is updated: `SKETCH_MODULES` is unchanged
in content, but the walk now covers `loom.legacy`, so the quarantined
modules are proven to still import.

## Risks

| Risk | Mitigation |
|---|---|
| Two classes named `Aircraft` are confused in live code | `test_only_kinematics_depends_on_legacy` makes any new V1 dependency on `loom.legacy` a test failure. |
| The transitional `kinematics.py -> legacy` edge becomes permanent | The same test names the exception explicitly, so Slice 5 cannot remove the dependency without touching the test, and cannot leave it without the test still passing by accident. |
| `loom/legacy/` becomes a dumping ground | Its `__init__.py` docstring states the single admission criterion — correct modeling of the corridor/fleet layer, deferred out of V1 — and the package is closed: no slice in this plan adds to it. |
| Quarantining rather than deleting leaves the project owner with code he expects to delete | The decision is recorded with its rationale and a one-line recovery command per file; retiring `loom/legacy/` is a decision he can take at any time, and nothing in V1 depends on it. |
| The classification of a symbol is wrong and a later slice rediscovers it | Each table row carries its slice number, so a misclassification surfaces at a known point rather than silently. |

## Handoff to Implementer

Perform the moves and deletions listed under *Exact files/interfaces
affected*, in that order. Use `git mv` so the moves are recorded as
renames and the history of each file survives. Change nothing but import
paths. Then write `tests/test_package_boundary.py` as specified and
confirm acceptance criterion 7 with `git diff -M --stat`, which must show
the moved files as pure renames.
