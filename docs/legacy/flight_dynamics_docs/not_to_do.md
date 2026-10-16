# Flight Dynamics --- Non-Goals, Invariants, and Implementation Prohibitions

## What the concepts are not

### `Aircraft` is not

-   a pilot;
-   a mission;
-   a route;
-   a mutable container for everything associated with a flight;
-   the owner of `FlightDynamicsFlow`.

### `AircraftState` is not

-   a trajectory;
-   an observation;
-   a control policy;
-   the entire global simulation state.

### `Observation` is not

-   a copy of arbitrary Loom internals;
-   the authoritative simulation state;
-   a place to put future concepts "just in case";
-   a control action.

### `Pilot` is not

-   kinematics;
-   an aircraft property that must live inside `Aircraft`;
-   event detection;
-   necessarily an LLM, RL model, or agentic tool user.

The foundation-model analogy --- observation, capabilities/tools, action
--- is a thinking aid, not a V1 implementation mandate.

### `Kinematics` is not

-   leader selection;
-   car-following policy;
-   mission execution;
-   collision avoidance policy;
-   event detection.

### `Trajectory` is not

-   merely a renamed final state;
-   required to become a general-purpose continuous-geometry framework
    in V1.

### `Event` is not

-   a command;
-   a state mutation;
-   proof that the pilot intended the event;
-   a reason to couple event detection into pilot logic.

### `FlightDynamicsFlow` is not

-   the whole simulator;
-   the global clock;
-   a scheduler;
-   a mission planner;
-   a route planner;
-   a GIS orchestration layer.

## System invariants

### I1 --- Common snapshot

All observations and pilot decisions for one step derive from the same
logical (X_t).

### I2 --- No same-step read-after-update

No aircraft may perceive another aircraft's (t+`\Delta `{=tex}t) state
while computing its own transition from (t) to (t+`\Delta `{=tex}t).

### I3 --- Decision/physics separation

Pilot/control decides what action is requested. Kinematics determines
physical propagation.

### I4 --- Perception/state separation

Pilots consume observations, not Loom's unrestricted global state
representation.

### I5 --- Event/state separation

Event detection reports facts and must not mutate the next state.

### I6 --- State preservation

Final-state construction preserves fields outside kinematics' ownership
unless an explicit transition owns them.

### I7 --- Determinism of the deterministic core

Given equal snapshot, policies/configuration, and `delta_t`,
deterministic V1 components should produce equal results.

### I8 --- Explicit interval

Every propagation step is defined over an explicit `delta_t`.

### I9 --- Physical constraints

Propagation must respect the physical constraints defined by the adopted
model and equations.

### I10 --- One responsibility per stage

Do not reintroduce perception, policy, propagation, and event detection
into one "particle" function or class.

## Do not do this during V1

-   Do not rewrite working code without first classifying and testing
    it.
-   Do not introduce a general sensor framework.
-   Do not introduce weather/environment state without a current
    requirement.
-   Do not introduce mission logic into the flight-dynamics package.
-   Do not implement tool-calling/agent frameworks for `Pilot`.
-   Do not optimize for distributed execution yet.
-   Do not add concurrency before snapshot semantics and correctness are
    tested.
-   Do not create a mutable god `Context`.
-   Do not expose the entire repository/state object to a pilot.
-   Do not use a generic `dict[str, Any]` as the long-term domain
    contract merely to avoid modeling.
-   Do not create abstractions solely for hypothetical future aircraft
    models.
-   Do not bury shared domain artifacts under a node-private package if
    other flows must consume them.
-   Do not move flow-private intermediate values into a global models
    package without reuse pressure.
-   Do not let import cleanup silently change domain semantics.
-   Do not delete legacy code until its behavior is either preserved,
    intentionally replaced, or explicitly rejected.
-   Do not let tests reproduce the implementation algorithm so closely
    that they cannot detect equation/semantic errors.

## Research guardrail

External repositories and papers are references, not specifications.
Loom's architecture documents, equations, tests, and explicit project
decisions determine the implementation.

When external references disagree with the current design, document the
conflict before changing the design.
