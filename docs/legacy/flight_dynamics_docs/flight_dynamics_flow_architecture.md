# Flight Dynamics Flow Architecture

## Purpose

`FlightDynamicsFlow` advances the flight state of a set of aircraft over
one simulation interval `delta_t`.

The flow is intentionally concerned with **flight evolution**, not with
mission planning, routing, scheduling, or ownership of global simulation
time.

At the external boundary, its conceptual transition is:

\[ F\_{`\mathrm{flight}`{=tex}}: (X_t,`\Pi`{=tex},`\Delta `{=tex}t)
`\rightarrow`{=tex}
(X\_{t+`\Delta `{=tex}t},E\_{\[t,t+`\Delta `{=tex}t\]}) \]

where:

-   (X_t) is the snapshot of all aircraft states at the beginning of the
    step;
-   (`\Pi`{=tex}) is the set of pilot/control policies;
-   (`\Delta `{=tex}t) is the simulated interval;
-   (X\_{t+`\Delta `{=tex}t}) is the next aircraft-state snapshot;
-   (E\_{\[t,t+`\Delta `{=tex}t\]}) is the set of events detected during
    the interval.

## Proposed dataflow

``` text
INPUT ARTIFACTS
──────────────────────────────────────────────

AircraftStates ─────────────► [ Perception ]
                                   │
                                   │ Observations
                                   ▼
Pilot(s) ───────────────────► [ Control ]
                                   │
                                   │ ControlCommands
                                   ▼
delta_t ────────────────────► [ Kinematics ]
                                   │
                                   │ Trajectories
                          ┌────────┴────────┐
                          │                 │
                          ▼                 ▼
AircraftStates ─────► [ Final State ]   [ Event Detection ]
                          │                 │
                          ▼                 ▼
                   AircraftStates'        Events
```

The same `AircraftStates` snapshot must feed both `Perception` and
`Final State`.

## Step semantics

### 1. Perception

`Perception` transforms the global aircraft-state snapshot into one
observation per aircraft.

For the first implementation, perception should be deliberately simple.
An observation may contain the aircraft's own state and neighboring
aircraft states within a configurable spatial radius.

Conceptually:

\[ O_i(t)=P_i(X_t) \]

A practical representation may initially be mapping-like:

``` python
ObservationMap = Mapping[AircraftId, Observation]
```

where each `Observation` contains at least:

``` text
own_state
neighbors
```

The representation should not force the `Pilot` to know how the global
simulation state is stored.

### 2. Control

A `Pilot` consumes an observation and produces a control action.

\[ u_i(t)=`\pi`{=tex}\_i(O_i(t)) \]

For the first implementation, the action is expected to be a commanded
acceleration. The API should nevertheless name the artifact
`ControlCommand`, rather than exposing a bare vector across node
boundaries.

``` text
Observation + Pilot -> ControlCommand
```

The current car-following equations belong conceptually to the
pilot/control policy, not to kinematics.

### 3. Kinematics

`Kinematics` applies the control command subject to the aircraft
physical limits and propagates motion over `delta_t`.

``` text
AircraftState
Aircraft physical properties
ControlCommand
delta_t
        │
        ▼
    Trajectory
```

Kinematics must not decide *why* an aircraft accelerates. It only
determines the physical evolution implied by the command and the adopted
motion model.

### 4. Trajectory

`Trajectory` represents the evolution needed to connect the initial and
final states over the interval. It exists so that event detection does
not have to infer everything from two endpoint snapshots.

At minimum, the V1 trajectory may contain initial and final
position/velocity plus enough information to evaluate events supported
by V1.

Do not over-generalize the trajectory representation before the event
requirements demand it.

### 5. Final State

`Final State` combines the previous state with the result of
propagation.

\[ (X_i(t),`\gamma`{=tex}\_i)`\rightarrow `{=tex}X_i(t+`\Delta `{=tex}t)
\]

It receives the original `AircraftState` because kinematics should not
be responsible for reconstructing fields that it does not own.

### 6. Event Detection

Event detection observes trajectories over (\[t,t+`\Delta `{=tex}t\])
and emits facts about what occurred.

\[ `\Gamma`{=tex}*{\[t,t+`\Delta `{=tex}t\]}
`\rightarrow `{=tex}E*{\[t,t+`\Delta `{=tex}t\]} \]

Examples include collision and, later, minimum-separation violations or
objective-reaching events.

Event detection does not command the aircraft and does not modify the
next state.

## Snapshot invariant

Every aircraft must make its control decision from the **same state
snapshot (X_t)**.

An aircraft updated earlier in an implementation loop must never become
visible as (X\_{t+`\Delta `{=tex}t}) to another aircraft that is still
deciding for the same step.

This invariant removes iteration-order dependence and makes per-aircraft
perception/control naturally parallelizable later.

## Ownership boundary

The flow owns:

-   perception derived from the current flight-state snapshot;
-   pilot/control evaluation;
-   kinematic propagation;
-   construction of the next flight-state snapshot;
-   detection of flight-dynamics events.

The flow does not own:

-   mission planning;
-   route generation;
-   scheduling;
-   simulation-clock advancement;
-   persistence;
-   visualization;
-   global orchestration.

## V1 design principle

Implement the smallest complete transition:

``` text
snapshot -> observations -> commands -> trajectories -> next snapshot + events
```

Prefer completing and testing this end-to-end path over introducing
abstractions for future sensors, missions, tools, weather,
communication, or agentic pilots.
