# Flight Dynamics Implementation Plan

## Objective

Complete the first end-to-end `FlightDynamicsFlow` by **recovering,
reorganizing, validating, and completing the code that already exists**.

This is not a greenfield rewrite. Existing files are evidence of
intended behavior and should be inspected before replacing them.

The terminal goal is a tested transition:

``` text
AircraftStates(t)
    -> Perception
    -> Control
    -> Kinematics
    -> Trajectories
    -> AircraftStates(t + delta_t) + Events
```

## Working rules

1.  Inspect existing code, tests, documentation, Git history,
    `pyproject.toml`, package structure, and imports before proposing
    replacements.
2.  Preserve working behavior unless a documented architectural decision
    requires change.
3.  Prefer small refactors over wholesale rewrites.
4.  Search authoritative documentation, scientific literature, and
    mature reference repositories when a design uncertainty materially
    affects correctness or maintainability.
5.  Record important decisions with **decision, evidence, alternatives
    considered, and rationale**. Do not attempt to record private
    chain-of-thought.
6.  Every slice ends with tests, lint/type checks where configured, and
    a validator review.
7.  Keep `implementation_state.md` current after each slice.
8.  Do not implement future capabilities merely because the architecture
    could support them.

## Repository organization: target direction

Do not force every domain type under `nodes/flight_dynamics/`.

A useful default separation is:

``` text
src/loom/
├── models/                 # shared domain/state types when reused across flows
│   ├── aircraft.py
│   └── ...
├── nodes/
│   └── flight_dynamics/
│       ├── perception.py
│       ├── control.py
│       ├── kinematics.py
│       ├── final_state.py
│       ├── event_detection.py
│       ├── flow.py
│       └── _internal_types.py   # only if truly flow-private types are needed
└── ...
```

This is a **starting hypothesis**, not a mandated tree. During Slice 1,
the architect must inspect the actual Reed/Loom conventions and decide
the smallest coherent structure.

Decision rule:

-   If a type is a domain artifact exchanged across flows or represents
    durable Loom state, prefer a shared domain/model package.
-   If a type exists only to connect internal stages of
    `FlightDynamicsFlow`, keep it close to the flow.
-   Avoid a generic `utils.py`.
-   Avoid creating one file per trivial dataclass unless it materially
    improves cohesion.

## Slice pipeline

For every implementation slice, run the following roles sequentially:

``` text
Repository inspection
        │
        ▼
   Architect
        │
        ▼
   Implementer
        │
        ▼
    Validator
        │
        ├── pass ──► close slice
        │
        └── fail ──► Architect/Implementer correction loop
```

### Architect

Must:

-   inspect current implementation relevant to the slice;
-   inspect tests and existing public APIs;
-   identify invariants from the architecture/taxonomy/equations
    documents;
-   consult external references when uncertainty warrants it;
-   propose exact files and interfaces to change;
-   minimize scope;
-   define acceptance tests before implementation.

Write:

``` text
docs/implementation/<slice>-architect-results.md
```

The document should contain conclusions and decision rationale, not
hidden reasoning transcripts.

### Implementer

Must:

-   follow the approved slice plan;
-   reuse existing correct code;
-   make the smallest coherent change;
-   add/update tests with the implementation;
-   run relevant checks locally;
-   document deviations from the architect plan.

Write:

``` text
docs/implementation/<slice>-implementer-results.md
```

### Validator

Must independently compare:

-   implementation vs architecture;
-   implementation vs taxonomy;
-   implementation vs equations;
-   implementation vs acceptance criteria;
-   tests vs claimed behavior;
-   package/import health;
-   lint/type/test results.

It should actively look for order dependence, accidental mutation,
duplicated responsibilities, incorrect equations, and unnecessary
abstractions.

Write:

``` text
docs/implementation/<slice>-validator-results.md
```

A failed validation returns the slice for correction. Do not silently
move to the next slice.

## Proposed slices

### Slice 0 --- Repository and environment recovery

**Goal:** make the project mechanically trustworthy before architectural
refactoring.

Inspect and repair:

-   `pyproject.toml`;
-   package name and `src` layout;
-   Python version constraints;
-   dependency declarations;
-   editable/local Reed dependency configuration;
-   test configuration;
-   Ruff/type-check configuration if intended;
-   `.venv` treatment;
-   `.gitignore`;
-   broken imports and package `__init__.py` files.

Acceptance:

-   project installs/syncs cleanly using the chosen package manager;
-   interpreter resolves the intended environment;
-   package imports from `src/loom`;
-   baseline tests/checks can be run reproducibly;
-   `.venv` is not versioned.

Do not mix flight-model redesign into this slice unless necessary to
restore imports.

### Slice 1 --- Inventory and package boundary

**Goal:** map existing flight-dynamics code to the agreed architecture.

Inspect existing files such as the current dynamics preparation,
aircraft dynamics, trajectory, events, flow, states, and
input/kinematics packages.

Produce a migration table:

``` text
existing symbol/file -> keep / move / rename / split / remove -> target responsibility
```

Decide which types are shared domain artifacts versus flow-internal
values.

Acceptance:

-   target package tree documented;
-   no unexplained duplicate concepts;
-   public/import boundaries identified;
-   migration can occur incrementally.

### Slice 2 --- Domain artifacts and contracts

**Goal:** establish the minimum typed vocabulary needed by the flow.

Expected concepts:

-   `Aircraft`;
-   `AircraftState`;
-   `Observation`;
-   `ControlCommand`;
-   `Trajectory`;
-   `FlightEvent`;
-   collection/mapping types only where useful.

Acceptance:

-   types have single responsibilities;
-   no pilot embedded in `Aircraft`;
-   no mission/routing concepts added;
-   artifacts needed across nodes have stable imports;
-   existing correct fields are preserved unless a documented migration
    is required.

### Slice 3 --- Perception

**Goal:** implement the simplest useful observation model.

V1 behavior:

-   input: common `AircraftStates(t)` snapshot;
-   output: one observation per aircraft;
-   observation contains own state;
-   neighbors are selected from the same snapshot using a configured
    radius.

Questions the architect must settle from existing code:

-   Euclidean metric and coordinate assumptions;
-   whether the aircraft itself is excluded by identity;
-   radius boundary semantics (`<` vs `<=`);
-   deterministic ordering, if exposed;
-   representation of observations.

Acceptance:

-   all observations derive from exactly the same snapshot;
-   own state is unambiguous;
-   neighbor selection has boundary tests;
-   no sensor/noise/FOV framework is introduced.

### Slice 4 --- Pilot/control extraction

**Goal:** move decision logic out of particle/kinematics code.

Recover and classify existing functions such as longitudinal direction,
velocity, gap, minimum separation, velocity reference, approach rate,
and follower acceleration.

The architect must determine which are:

-   perception helpers;
-   policy/control calculations;
-   physical propagation calculations.

Implement a minimal pilot protocol/interface and the existing
car-following policy.

Acceptance:

-   `Pilot` maps observation to `ControlCommand`;
-   car-following equations match `equations.md`;
-   pilot does not mutate global state;
-   kinematics contains no leader-selection or behavioral decision
    logic.

### Slice 5 --- Kinematics and trajectory

**Goal:** isolate physical propagation.

Inputs should include the current state, aircraft physical properties as
required, control command, and `delta_t`.

Output is a `Trajectory`.

Acceptance:

-   equations match `equations.md`;
-   speed/acceleration limits match intended semantics;
-   propagation is deterministic for fixed inputs;
-   kinematics does not know mission or pilot intent;
-   existing correct implementation is reused where possible.

### Slice 6 --- Final state

**Goal:** materialize (X\_{t+`\Delta `{=tex}t}).

Implement:

``` text
AircraftState(t) + Trajectory -> AircraftState(t + delta_t)
```

Acceptance:

-   fields not owned by kinematics are preserved;
-   original snapshot is not accidentally mutated;
-   IDs remain stable;
-   tests demonstrate correct state transition.

### Slice 7 --- Event detection

**Goal:** produce supported V1 flight events from the interval
evolution.

Start with only events justified by current requirements/code,
especially collision if already present.

Acceptance:

-   event detection is read-only with respect to state;
-   events refer to the interval, not merely the endpoint;
-   duplicate pair events are prevented where applicable;
-   event semantics are explicitly tested.

### Slice 8 --- Flow composition

**Goal:** wire the stages using Reed according to the agreed dataflow.

Required graph:

``` text
AircraftStates -> Perception -> Control -> Kinematics
AircraftStates ---------------------------> Final State
Kinematics/Trajectories ------------------> Final State
Kinematics/Trajectories ------------------> Event Detection
```

Acceptance:

-   end-to-end step works;
-   all pilots perceive the same (X_t);
-   output contains next states and events;
-   node/artifact ownership follows Reed conventions;
-   no hidden sequential update changes same-step observations.

### Slice 9 --- Integration and cleanup

**Goal:** remove transitional debris and prove the V1.

Tasks:

-   remove obsolete files only after replacement is validated;
-   normalize imports/names;
-   run complete tests/lint/type checks;
-   add an end-to-end scenario with multiple aircraft;
-   verify docs match code;
-   update `implementation_state.md`.

Terminal condition:

-   clean environment setup;
-   clean imports;
-   complete V1 flow;
-   architecture invariants covered by tests;
-   no known dead transitional implementation;
-   `implementation_state.md` reports V1 complete.

## External research protocol

When uncertainty cannot be resolved from repository evidence:

1.  search official language/library/framework documentation first for
    API/tooling questions;
2.  inspect mature, actively maintained reference repositories for
    implementation patterns;
3.  use scientific literature for modeling, simulation, control,
    collision/event semantics, and terminology;
4.  record the source, the specific decision it informed, and why it
    applies to Loom;
5.  never copy an architecture merely because a popular repository uses
    it.

## Documentation protocol

Keep durable architecture documents concise. Put slice-specific
investigation in `docs/implementation/`.

Recommended layout:

``` text
docs/
├── flight_dynamics_flow_architecture.md
├── flight_dynamics_taxonomy.md
├── flight_dynamics_implementation_plan.md
├── not_to_do.md
├── equations.md
├── implementation_state.md
└── implementation/
    ├── slice-00-architect-results.md
    ├── slice-00-implementer-results.md
    ├── slice-00-validator-results.md
    └── ...
```
