# Time and State Evolution

## 1. Purpose

Loom models systems whose state evolves over simulation time.

This introduces a distinction between two structures:

- the **computational dependency graph**, which describes how States depend on other States through Models;
- the **temporal evolution**, which describes how the system moves from one simulation instant to another.

These structures are related, but they are not the same.

```text
Structural dependency:

State A ──┐
          ├──► Model ──► State C
State B ──┘


Temporal evolution:

State(t)
   │
   ▼
 transition
   │
   ▼
State(t + Δt)
```

Loom must keep these concepts separate.

---

## 2. Simulation Time

Loom uses **simulation time**, which is distinct from wall-clock execution time.

Let:

$begin:math:display$
t\_k
$end:math:display$

represent the current simulation instant.

The next simulation instant is:

$begin:math:display$
t\_\{k\+1\} \= t\_k \+ \\Delta t\_k
$end:math:display$

where $begin:math:text$\\Delta t\_k$end:math:text$ is the simulation time increment.

Therefore:

```text
t₀
 │
 │ Δt₀
 ▼
t₁
 │
 │ Δt₁
 ▼
t₂
 │
 │ Δt₂
 ▼
...
```

The time required by the computer to execute a transition does not determine the amount of simulated time that has elapsed.

For example, advancing:

```text
10.0 s → 10.1 s
```

may require:

```text
2 ms
20 ms
500 ms
```

of wall-clock execution without changing its simulation semantics.

---

## 3. Simulation Step

A **simulation step** represents the transition from one simulation instant to the next.

Conceptually:

$begin:math:display$
S\_\{k\+1\} \= F\(S\_k\, \\Delta t\_k\)
$end:math:display$

where:

- $begin:math:text$S\_k$end:math:text$ is the simulation state at $begin:math:text$t\_k$end:math:text$;
- $begin:math:text$F$end:math:text$ represents the composition of Models involved in the transition;
- $begin:math:text$\\Delta t\_k$end:math:text$ is the time increment;
- $begin:math:text$S\_\{k\+1\}$end:math:text$ is the resulting state at $begin:math:text$t\_\{k\+1\}$end:math:text$.

```text
Simulation State(tₖ)
        │
        │
        ├────────── Δtₖ
        │
        ▼
      Models
        │
        ▼
Simulation State(tₖ₊₁)
```

A simulation step may require many Model evaluations and Reed Node executions.

Therefore:

> A simulation step is a Loom concept and should not be assumed to correspond to a single Reed Node execution.

---

## 4. Snapshot Semantics

Loom conceptually distinguishes the state available at the beginning of a simulation step from the state being produced for the next instant.

```text
             STEP k

      Snapshot S(tₖ)
             │
             ▼
       computation
             │
             ▼
     Snapshot S(tₖ₊₁)
```

Models evaluating step $begin:math:text$k$end:math:text$ should observe a consistent representation of the state associated with $begin:math:text$t\_k$end:math:text$.

This provides a conceptual boundary between:

```text
previous state
```

and:

```text
next state
```

rather than allowing state to be progressively mutated without an explicit temporal meaning.

---

## 5. Previous and Next State

A dynamic Model conceptually performs:

$begin:math:display$
x\_\{k\+1\} \= f\(x\_k\, u\_k\, e\_k\, \\Delta t\_k\)
$end:math:display$

For example:

```text
AircraftState(tₖ) ───────┐
                         │
ReferenceState(tₖ) ──────┤
                         ├──► AircraftDynamics
EnvironmentState(tₖ) ────┤
                         │
Δtₖ ─────────────────────┘
                              │
                              ▼
                      AircraftState(tₖ₊₁)
```

The distinction between:

```text
AircraftState(tₖ)
```

and:

```text
AircraftState(tₖ₊₁)
```

is temporal, even when both values share the same domain type.

---

## 6. Structural Dependency Is Not Temporal Dependency

A Reed Flow describes structural dependencies between Artifacts and Nodes.

For example:

```text
VelocityProfile ──┐
                  │
LeaderState ──────┼──► Guidance ──► ReferenceState
                  │
CorridorState ────┘
```

This graph answers:

> What information is required to compute this State?

Temporal evolution answers a different question:

> Which simulation state becomes the basis for the next simulation step?

The temporal recurrence:

```text
State(tₖ)
    │
    ▼
  Model
    │
    ▼
State(tₖ₊₁)
    │
    └────────────► next step
```

should therefore not necessarily be represented as a structural cycle in the Reed Flow.

---

## 7. Temporal Feedback

Dynamic systems naturally contain feedback across simulation steps.

For example:

```text
                  step k
                     │
                     ▼
AircraftState(tₖ) ──► Dynamics ──► AircraftState(tₖ₊₁)
                                           │
                                           │
                  step k + 1               │
                     ┌─────────────────────┘
                     ▼
AircraftState(tₖ₊₁) ─► Dynamics ──► AircraftState(tₖ₊₂)
```

This is a **temporal recurrence**, not necessarily a cycle within a single computational propagation.

The distinction is important because Reed currently prevents a Node from depending directly on the Artifact it produces.

Loom should not work around this constraint by introducing artificial structural cycles.

Instead, temporal feedback should be handled explicitly by the simulation mechanism.

---

## 8. Temporal Context

Models may require information about the current temporal transition.

Conceptually, Loom may provide a temporal context containing information such as:

```text
TemporalContext
├── time
├── previous_time
├── delta_time
└── step
```

For example:

```text
TemporalContext
    time       = 10.1 s
    previous   = 10.0 s
    delta_time = 0.1 s
    step       = 101
```

The exact API and ownership of this context remain implementation decisions.

The important architectural rule is:

> Models should receive temporal information from the simulation mechanism rather than independently maintaining their own clocks.

This guarantees that all Models participating in a simulation step share the same temporal interpretation.

---

## 9. Δt as Simulation Input

The time increment $begin:math:text$\\Delta t$end:math:text$ affects the mathematical behavior of dynamic Models.

For example:

$begin:math:display$
x\_\{k\+1\} \= x\_k \+ v\_k \\Delta t
$end:math:display$

and:

$begin:math:display$
v\_\{k\+1\} \= v\_k \+ a\_k \\Delta t
$end:math:display$

Therefore, $begin:math:text$\\Delta t$end:math:text$ is semantically an input to Models whose transformations depend on elapsed simulation time.

Conceptually:

```text
Previous State ──────┐
                     │
Δt ──────────────────┼──► Dynamic Model ──► Next State
                     │
Other Dependencies ──┘
```

Whether `Δt` is represented as a Reed Artifact, execution context, simulation context, or another mechanism is an implementation decision and should not be assumed by the domain model.

---

## 10. State Consistency Within a Step

Consider two aircraft:

```text
Aircraft A
Aircraft B
```

At time $begin:math:text$t\_k$end:math:text$:

```text
A(tₖ)
B(tₖ)
```

Suppose A depends on B for longitudinal separation.

The intended computation is:

$begin:math:display$
A\_\{k\+1\} \= f\(A\_k\, B\_k\, \\Delta t\)
$end:math:display$

not:

$begin:math:display$
A\_\{k\+1\} \= f\(A\_k\, B\_\{k\+1\}\, \\Delta t\)
$end:math:display$

merely because B happened to execute first.

Therefore, execution order inside a simulation step must not accidentally change the temporal semantics of the model.

Conceptually:

```text
                 Snapshot(tₖ)

              ┌──────┴──────┐
              ▼             ▼
            A(tₖ)          B(tₖ)
              │             │
              └──────┬──────┘
                     ▼
                  Models
                     │
              ┌──────┴──────┐
              ▼             ▼
          A(tₖ₊₁)        B(tₖ₊₁)

                Snapshot(tₖ₊₁)
```

This snapshot boundary is particularly important if Reed executes eligible Nodes concurrently.

---

## 11. Step Commit

The transition between simulation instants can be understood conceptually as a **commit boundary**.

During step $begin:math:text$k$end:math:text$:

```text
READ
    Snapshot(tₖ)

COMPUTE
    candidate State(tₖ₊₁)

COMMIT
    Snapshot(tₖ₊₁)
```

After the transition is complete:

```text
current snapshot = Snapshot(tₖ₊₁)
```

and the next simulation step may begin.

This model prevents partially updated state from unintentionally becoming input to computations belonging to the same simulation instant.

The term *commit* here describes the temporal semantics of Loom and does not prescribe a particular transaction mechanism.

---

## 12. Propagation and Simulation Steps

A Reed propagation wave and a Loom simulation step represent different concepts.

Conceptually:

```text
Loom
Simulation Step
      │
      ├── Reed propagation
      ├── Node executions
      ├── Artifact production
      ├── possible additional propagation
      │
      ▼
Step completion
```

Therefore:

```text
Simulation Step ≠ Node Execution
Simulation Step ≠ Artifact Update
Simulation Step ≠ necessarily one propagation wave
```

A simulation step may contain one or more computational propagations before the resulting state is considered complete.

The exact relationship between Reed propagation and Loom step completion should be defined by the integration layer.

---

## 13. Fixed and Variable Time Steps

The temporal model should not assume that $begin:math:text$\\Delta t$end:math:text$ must always be constant.

### Fixed-step simulation

$begin:math:display$
\\Delta t\_k \= \\Delta t
$end:math:display$

for every step.

```text
0.0
 │ +0.1
 ▼
0.1
 │ +0.1
 ▼
0.2
 │ +0.1
 ▼
0.3
```

### Variable-step simulation

$begin:math:display$
\\Delta t\_k \\neq \\Delta t\_\{k\+1\}
$end:math:display$

may eventually be useful for adaptive integration or other simulation strategies.

```text
0.0
 │ +0.1
 ▼
0.1
 │ +0.05
 ▼
0.15
 │ +0.2
 ▼
0.35
```

The architecture should therefore treat $begin:math:text$\\Delta t$end:math:text$ as part of the temporal semantics rather than assuming it is a global constant.

The initial Loom implementation may nevertheless use a fixed time step.

---

## 14. Events and Continuous Evolution

Not every state transition must eventually be driven by periodic time stepping.

Loom may contain both:

```text
time-driven transitions
```

and:

```text
event-driven transitions
```

For example:

```text
Aircraft dynamics
    → time-driven

Package arrival
    → potentially event-driven

Corridor admission
    → potentially event-driven

Mission completion
    → condition/event-driven
```

These mechanisms should share a coherent simulation timeline.

The initial architecture does not need to define the complete event scheduling mechanism, but it should avoid assuming that every future Loom Model must execute at every fixed simulation step.

---

## 15. Time Ownership

Simulation time belongs to **Loom's simulation mechanism**.

It should not belong independently to:

```text
AircraftDynamics
CorridorModel
MissionModel
DroneportModel
```

Incorrect conceptual structure:

```text
AircraftDynamics.time
CorridorModel.time
MissionModel.time
```

Preferred structure:

```text
               Simulation
                   │
             TemporalContext
                   │
        ┌──────────┼──────────┐
        ▼          ▼          ▼
    Aircraft    Corridor    Mission
      Model       Model      Model
```

This provides a single temporal reference for the modeled system.

---

## 16. Initial Temporal Model

The first Loom implementation should use the simplest temporal semantics capable of validating the architecture:

```text
fixed Δt
   +
consistent previous-state snapshot
   +
state propagation
   +
next-state commit
```

Conceptually:

```text
                 Simulation
                     │
                 step(Δt)
                     │
                     ▼
               Snapshot(tₖ)
                     │
                     ▼
                  Flow
                     │
                     ▼
            Candidate State
                     │
                  commit
                     │
                     ▼
              Snapshot(tₖ₊₁)
```

This is sufficient for the initial aircraft propagation model.

More advanced mechanisms such as adaptive integration, asynchronous Models, event scheduling, multirate simulation, or continuous-time solvers should be introduced only when required by the modeled system.

---

## 17. Open Architectural Questions

The following questions intentionally remain unresolved:

- How is the previous simulation snapshot exposed to Reed Nodes?
- Is `TemporalContext` a Reed Artifact, execution context, or Loom-specific abstraction?
- What constitutes completion of a simulation step?
- How are candidate Artifacts committed to become the next snapshot?
- Can multiple Reed propagation waves occur within one simulation step?
- How should event-driven and time-driven Models interact?
- Should Loom eventually support different update rates for different Models?
- How should numerical integration methods interact with the simulation clock?

These questions should be resolved through concrete modeling requirements rather than prematurely encoded into the architecture.

---

## 18. Temporal Invariants

The initial temporal architecture follows these invariants:

1. **Simulation time is distinct from wall-clock execution time.**
2. **Simulation time is owned by Loom's simulation mechanism, not individual Models.**
3. **A simulation step represents a transition between simulation instants.**
4. **Models observe a temporally consistent input state.**
5. **Execution order must not accidentally alter the temporal meaning of a Model.**
6. **Temporal recurrence is distinct from structural dependency.**
7. **Temporal feedback should not require artificial cycles in the Reed dependency graph.**
8. **State produced for the next simulation instant should not become current state before the appropriate temporal boundary.**
9. **Δt is explicit in the semantics of time-dependent Models.**
10. **A Loom simulation step and a Reed propagation wave are distinct abstractions.**
11. **The architecture may support both time-driven and event-driven evolution.**
12. **The initial implementation should prefer simple fixed-step semantics while preserving room for more advanced temporal models.**