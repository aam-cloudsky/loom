# Aircraft Dynamics Flow


`AircraftDynamics` is the Loom Model responsible for propagating the physical state of aircraft through simulation time. It is implemented as a **stateful Reed `Node`** that receives a set of input `Artifacts` and produces an `AircraftState` `Artifact`. Unlike its explicit inputs, the aircraft state retained from previous executions is accessed through the `Node`'s internal memory. This allows successive executions to evolve the aircraft state over time without introducing a structural dependency on the `Artifact` produced by the `Node` itself.

```mermaid
graph LR
    subgraph IN["Input"]
        DT[/"Δt"/]
        MS[/"Mission"/]
        CT[/"Dynamic Context"/]
    end

    subgraph AD["Aircraft Dynamics · Node"]
        direction TB
        U["State Update"]
        MEM[("Memory")]
        U -.-> MEM
        MEM -.-> U
    end

    subgraph OUT["Output"]
        AS[/"Aircraft State"/]
    end

    DT --> U
    MS --> U
    CT --> U

    U --> AS
```

The input side of `AircraftDynamics` represents the information made available to the model at each execution. These inputs describe both the progression of simulation time and the conditions under which the aircraft must evolve. `Δt` defines the temporal interval to be propagated, while `Mission` provides the operational intent of the aircraft and `DynamicContext` represents external conditions that may influence its motion. Together, these `Artifacts` define the execution context for the current state transition.

Upon execution, `AircraftDynamics` combines these explicit inputs with information retained in the `Node`'s memory. In particular, the previously produced aircraft state provides the physical starting point from which the next state is determined. The role of the `Node` is therefore not to reconstruct the aircraft from its inputs, but to advance an already evolving system according to the current temporal, operational, and environmental conditions.





## Input

The inputs of `AircraftDynamics` describe the information required to advance the aircraft from its previously known state to its next state. They do not contain the aircraft's previous physical state itself, since this information is retained by the `Node` through its internal memory. Instead, the input `Artifacts` describe the temporal progression, operational intent, and external conditions associated with the current execution.

| Input | Role | Description |
|---|---|---|
| `Δt` | Temporal progression | Defines the simulation-time interval over which the aircraft state is propagated. |
| `Mission` | Operational intent | Describes the mission currently assigned to the aircraft and therefore the intended direction and purpose of its movement. |
| `DynamicContext` | External conditions | Provides information about the surrounding dynamic system that may influence or constrain the aircraft motion. |

Together with the previous `AircraftState` retrieved from memory, these inputs provide the information required by `AircraftDynamics` to compute the next state.



## Aircraft Dynamics

The motion model adopted by `AircraftDynamics` represents each aircraft as a particle evolving through the simulation space. This abstraction captures the translational motion required by the simulation while avoiding the complexity of a full rigid-body or aerodynamic model.

Each aircraft $i$ is characterized by its position, velocity, and acceleration. These quantities may be represented according to the dimensionality required by the adopted model; for example, position may be expressed as a scalar coordinate in a one-dimensional model or as a vector 
$$
\mathbf{p}_i = (x_i, y_i, z_i)
$$
when motion is represented in three-dimensional space.



For the corridor dynamics considered here, aircraft motion is constrained by a prescribed `Lane`, and interactions between aircraft are primarily longitudinal. Aircraft motion within the `Lane` is governed by a car-following model, in which each aircraft adjusts its motion according to the aircraft immediately ahead. Aircraft $i-1$ therefore acts as the leader of aircraft $i$, which must maintain an appropriate longitudinal separation from it. As a consequence of this interaction, the ordering of aircraft along the `Lane` is preserved and overtaking does not occur.








Aircraft move in an ordered stream without overtaking. Each aircraft attempts to follow a reference motion profile while adapting its motion to the aircraft immediately ahead. The resulting dynamics combine three elements: **particle kinematics**, which governs the evolution of position and velocity; a **trapezoidal velocity profile**, which describes the desired motion along the lane; and a **car-following interaction model**, which modifies that motion when longitudinal separation from the preceding aircraft becomes relevant.


```mermaid
graph LR
    P["Particle<br/>Representation"] --> K["Longitudinal<br/>Kinematics"]
    K --> R["Reference<br/>Motion"]
    R --> C["Car-Following<br/>Adjustment"]

    K -.->|"physical evolution"| M["Aircraft Motion"]
    R -.->|"desired motion"| M
    C -.->|"interaction constraint"| M
```





### 3.1 Current Aircraft State

The first input is the physical State being propagated.

For the initial model:

```text
AircraftState
├── aircraft_id
├── position
├── velocity
└── acceleration
```

The exact representation may evolve, but the initial longitudinal model requires at least:

\[
x_i(t)
\]

for longitudinal position and

\[
v_i(t)
\]

for longitudinal velocity.

Acceleration may either be stored as part of the resulting State or treated as an instantaneous value produced during propagation.

The important distinction is that these values describe the aircraft **at the current simulation instant**.

---

### 3.2 Simulation Time Increment

The second input is

\[
\Delta t.
\]

It determines how far the dynamic model advances the aircraft State.

Conceptually:

```text
t_k ───────────────► t_k + Δt
```

`AircraftDynamics` does not own the simulation clock.

It receives the temporal information required for the current transition from Loom's simulation mechanism.

Therefore:

```text
Simulation
    │
    │ Δt
    ▼
AircraftDynamics
```

rather than:

```text
AircraftDynamics
    └── internal mutable clock
```

---

### 3.3 Dynamic Context

Aircraft motion cannot always be determined from its own physical State alone.

The Model may require external information describing the environment in which the aircraft is currently moving.

For the corridor model, the relevant context may include:

```text
Dynamic Context
├── active lane
├── lane length
├── operating regime
├── aircraft profile
├── mission information
└── leader State, when applicable
```

These values should not automatically become fields of `AircraftState`.

They are dependencies of the dynamic transformation.

Conceptually:

```text
AircraftState ──────────────┐
                            │
AircraftProfile ────────────┤
                            │
Lane Context ───────────────┼──► AircraftDynamics
                            │
Mission Context ────────────┤
                            │
Leader State ───────────────┤
                            │
Δt ─────────────────────────┘
```

The exact computational representation of this context should remain open until the Reed integration is implemented.

The important architectural requirement is that dependencies remain explicit.

---

## 4. Output

The output of `AircraftDynamics` is the propagated aircraft State:

\[
S_i(t+\Delta t).
\]

Conceptually:

```text
AircraftDynamics
       │
       ▼
AircraftState(t + Δt)
```

For the longitudinal model, this primarily means producing updated values for:

```text
position
velocity
acceleration
```

while preserving aircraft identity.

For example:

```text
AircraftState(t)

aircraft_id = AC-01
position    = 120.0 m
velocity    = 18.0 m/s
acceleration = 2.0 m/s²

        │
        │ Δt = 0.5 s
        ▼

AircraftDynamics

        │
        ▼

AircraftState(t + Δt)

aircraft_id = AC-01
position    = ...
velocity    = ...
acceleration = ...
```

The output represents a new simulation State rather than an in-place mutation of the previous State.

---

## 5. Aircraft Profile

The aircraft's physical limits are not dynamic State.

They are characteristics constraining the dynamic transformation.

For the current longitudinal model, the relevant profile is conceptually:

```text
AircraftProfile
├── minimum_velocity
├── maximum_velocity
├── maximum_acceleration
├── maximum_deceleration
└── maximum_operating_distance
```

The dynamic distinction is therefore:

```text
AircraftState
    position = 100 m
    velocity = 20 m/s

AircraftProfile
    v_min = 5 m/s
    v_max = 30 m/s
    a_max = 3 m/s²
```

The profile constrains the State transition but is not itself propagated at every simulation step.

No explicit battery State is required by the initial model. Operational feasibility is represented through aircraft range or maximum operating distance when needed.

---

## 6. Longitudinal Particle Dynamics

Inside a lane, the aircraft is modeled as a particle moving along a longitudinal coordinate \(x\).

For constant acceleration over a sufficiently small simulation interval, the kinematic primitive is

\[
x(t+\Delta t)
=
x(t)
+
v(t)\Delta t
+
\frac{1}{2}a(t)\Delta t^2,
\]

with

\[
v(t+\Delta t)
=
v(t)
+
a(t)\Delta t.
\]

The velocity remains constrained by

\[
v_{\min}
\leq
v(t)
\leq
v_{\max}.
\]

Conceptually:

```text
x(t), v(t)
     │
     │ a(t), Δt
     ▼
Kinematic Propagation
     │
     ▼
x(t + Δt), v(t + Δt)
```

The remaining problem is therefore to determine the acceleration \(a(t)\) that should be applied during the current step.

That acceleration depends on both the desired isolated trajectory and, when applicable, interaction with the aircraft immediately ahead.

---

## 7. Reference Velocity

An aircraft traveling alone should follow a kinematically feasible trajectory through its active lane.

For a lane of length \(l\), the aircraft enters at \(v_{\min}\), may accelerate with magnitude bounded by \(a_{\max}\), may not exceed \(v_{\max}\), and should reach the end of the lane at \(v_{\min}\).

The maximum velocity reachable from the entrance at longitudinal position \(x\) is

\[
v_{\mathrm{acc}}(x)
=
\sqrt{
v_{\min}^{2}
+
2a_{\max}x
}.
\]

The maximum velocity that still permits braking to \(v_{\min}\) at the lane endpoint is

\[
v_{\mathrm{brake}}(x)
=
\sqrt{
v_{\min}^{2}
+
2a_{\max}(l-x)
}.
\]

The position-dependent reference velocity is therefore

\[
v_{\mathrm{ref}}(x)
=
\min
\left\{
v_{\mathrm{acc}}(x),
v_{\max},
v_{\mathrm{brake}}(x)
\right\}.
\]

Conceptually:

```text
position x
    │
    ▼
┌──────────────────────┐
│ Reference Velocity   │
│                      │
│ v_acc(x)             │
│ v_max                │
│ v_brake(x)           │
└──────────────────────┘
    │
    ▼
v_ref(x)
```

This produces the motion that would be feasible for an isolated aircraft.

It does not yet account for traffic ahead.

---

## 8. Longitudinal Interaction

When another aircraft occupies the same lane ahead of aircraft \(i\), the realized motion must also account for the leader.

Let aircraft \(i-1\) be the immediate leader.

The longitudinal gap is

\[
g_i(t)
=
x_{i-1}(t)-x_i(t),
\]

and the closing speed is

\[
\Delta v_i(t)
=
v_i(t)-v_{i-1}(t).
\]

The physical minimum longitudinal separation associated with the follower velocity is

\[
d(v)
=
v t_{\mathrm{react}}
+
\frac{v^2}{2a_{\max}}.
\]

The active lane may impose a separation gain

\[
\beta_\ell \geq 1,
\]

giving the operational interaction separation

\[
d_\beta(v)
=
\beta_\ell d(v).
\]

The dynamic desired separation may additionally account for closing speed:

\[
s_i^*
=
d_\beta(v_i)
+
\max
\left(
0,
\frac{v_i\Delta v_i}{2a_{\max}}
\right).
\]

The current interaction model then determines acceleration from the planned reference and the leader-follower relationship:

\[
a_i(t)
=
a_{\max}
\left[
1
-
\left(
\frac{v_i(t)}
     {v_{\mathrm{ref}}(x_i(t))}
\right)^4
-
\left(
\frac{s_i^*(t)}
     {g_i(t)}
\right)^2
\right],
\]

with acceleration bounded according to the aircraft profile.

Conceptually:

```text
Current State ─────────────┐
                           │
Leader State ──────────────┤
                           │
v_ref(x) ──────────────────┼──► Interaction Model
                           │
β_lane ────────────────────┘
                                  │
                                  ▼
                                a(t)
```

For the front-most aircraft:

\[
g_i(t)=\infty,
\]

so the interaction term vanishes and its motion is governed only by the reference trajectory.

---

## 9. Internal Dynamic Pipeline

The complete longitudinal transformation can therefore be viewed as a small computational pipeline:

```text
                    AircraftState(t)
                           │
                           │ position
                           ▼
                  Reference Velocity
                           │
                           │ v_ref(x)
                           ▼
Leader State ─────► Particle Interaction ◄──── Lane Regime
                           │
                           │ a(t)
                           ▼
Δt ───────────────► Kinematic Propagation
                           │
                           ▼
                  AircraftState(t + Δt)
```

More explicitly:

```text
INPUTS
│
├── AircraftState(t)
├── AircraftProfile
├── Lane Context
├── Leader State (optional)
└── Δt
        │
        ▼
REFERENCE
        │
        └── compute v_ref(x)
                │
                ▼
INTERACTION
        │
        └── compute gap and closing speed
        └── compute required separation
        └── compute acceleration
                │
                ▼
PROPAGATION
        │
        └── integrate x and v over Δt
                │
                ▼
OUTPUT
        │
        └── AircraftState(t + Δt)
```

This pipeline describes the **Model semantics**.

It does not yet prescribe how many Reed Nodes should implement it.

The initial implementation may represent the complete transformation as one `AircraftDynamics` Node.

If later decomposition provides meaningful benefits, internal calculations may be exposed as additional Models or Nodes without changing the conceptual responsibility of `AircraftDynamics`.

---

## 10. Mission as Dynamic Context

The aircraft dynamics should not manage the complete mission lifecycle.

However, the current mission may provide information necessary to interpret the aircraft's physical State.

For the first demonstration, the mission identifies the current traversal:

```text
Mission
├── home: Droneport A
├── destination: Droneport B
├── delivery lane: AB
└── shadow lane: BA
```

During delivery:

```text
A ─────────────────────────────► B
               Lane AB
```

During the shadow return:

```text
A ◄───────────────────────────── B
               Lane BA
```

From the perspective of `AircraftDynamics`, the mission is therefore **context**, not the object being propagated.

The central transformation remains:

```text
AircraftState(t)
       │
       ▼
AircraftDynamics
       │
       ▼
AircraftState(t + Δt)
```

Mission information only helps determine the active physical context in which that transformation occurs.

---

## 11. Boundary Conditions

The longitudinal coordinate is local to the active lane.

For a lane of length \(l\):

```text
origin                                   destination
x = 0                                        x = l
  ●────────────────────────────────────────────●
```

When propagation reaches the lane endpoint, a boundary condition has been reached.

The physical dynamic model can report or expose this condition:

```text
position >= lane.length
```

but the semantic meaning of that event belongs to the surrounding operational model.

For example:

```text
AircraftDynamics
       │
       ▼
reached lane endpoint
       │
       ▼
Operational / Mission Logic
       │
       ├── delivery completed → begin shadow
       │
       └── shadow completed   → mission completed
```

This prevents `AircraftDynamics` from becoming responsible for mission management.

For the first demonstration, this boundary handling may be implemented locally for convenience, provided the conceptual separation remains explicit.

---

## 12. First Demonstration

The first demonstration should be deliberately small and localized.

It contains:

```text
2 Droneports
1 Sky Corridor
2 directional Lanes
1 Aircraft
1 Mission
```

The aircraft belongs to Droneport \(A\).

Its mission is:

```text
A ───────────────► B
     DELIVERY

A ◄─────────────── B
      SHADOW
```

The initial State is:

```text
AircraftState

aircraft_id = AC-01
position    = 0
velocity    = v_min
acceleration = 0
```

The aircraft initially occupies Lane \(AB\).

Because there is only one aircraft:

```text
leader = None
gap = ∞
```

The demonstration therefore isolates the basic dynamic transformation:

```text
AircraftState(t)
       │
       ├── AircraftProfile
       ├── active Lane
       ├── Mission
       └── Δt
       │
       ▼
AircraftDynamics
       │
       ▼
AircraftState(t + Δt)
```

Repeated application produces the trajectory:

```text
A                                              B
●──────────────────────────────────────────────●

          ───────── DELIVERY ─────────►

          ◄───────── SHADOW ──────────
```

The expected sequence is:

```text
start at A
    │
    ▼
accelerate
    │
    ▼
follow v_ref(x)
    │
    ▼
decelerate
    │
    ▼
reach B at v_min
    │
    ▼
reverse traversal context
    │
    ▼
accelerate along BA
    │
    ▼
decelerate
    │
    ▼
reach A at v_min
```

This demonstration intentionally excludes:

```text
package queues
fleet assignment
corridor admission
lane admission
priority policies
DCB
network routing
```

Its purpose is only to demonstrate that Loom can express and execute a dynamic State transition through Reed.

---

## 13. Reed Representation

The initial computational representation should remain minimal.

Conceptually:

```text
                         Reed

                 ┌──────────────────┐
                 │ AircraftDynamics │
                 │       Node       │
                 └────────┬─────────┘
                          │
                          ▼
                   AircraftState
                      Artifact
```

At the Loom level:

```text
                       Loom

AircraftState(t) ───────────────┐
                                │
Mission / Context ──────────────┼──► AircraftDynamics
                                │
Δt ─────────────────────────────┘
                                       │
                                       ▼
                              AircraftState(t + Δt)
```

The exact Reed API required to express temporal recurrence is intentionally not specified here.

In particular, Loom must preserve the distinction between:

```text
structural dependency

Artifact ─► Node ─► Artifact
```

and:

```text
temporal recurrence

State(t)
   │
   ▼
State(t + Δt)
   │
   ▼
State(t + 2Δt)
```

The structural computational graph should not require a self-dependency merely because the same domain State evolves across simulation instants.

---

## 14. Extension to Multiple Aircraft

The first demonstration contains one aircraft, but the dynamics is defined so that leader-follower interaction can be introduced without changing its fundamental responsibility.

With multiple aircraft:

```text
direction ─────────────────────────────────────────►

Aircraft 3             Aircraft 2             Aircraft 1
    ●──────────────────────●──────────────────────●
 follower                follower                leader
```

the State transition for aircraft \(i\) additionally depends on the previous-snapshot State of its leader:

\[
S_i(t+\Delta t)
=
\mathcal{D}
\left(
S_i(t),
S_{i-1}(t),
C_i(t),
\Delta t
\right).
\]

This should preserve snapshot consistency.

All aircraft at \(t+\Delta t\) are computed from States belonging to the same instant \(t\):

```text
                   Snapshot(t)

          AC-03      AC-02      AC-01
             │          │          │
             └──────────┼──────────┘
                        ▼
                 AircraftDynamics
                        │
             ┌──────────┼──────────┐
             ▼          ▼          ▼
          AC-03'     AC-02'     AC-01'

                  Snapshot(t + Δt)
```

Execution order must not change the physical meaning of the model.

---

## 15. Initial Responsibility Boundary

For the first Loom implementation, `AircraftDynamics` **is responsible for**:

- reading current aircraft physical State;
- receiving the simulation time increment;
- reading aircraft physical limits;
- reading the relevant lane context;
- computing the position-dependent velocity reference;
- accounting for the immediate leader when one exists;
- determining acceleration;
- propagating position and velocity;
- producing the next aircraft physical State.

It is **not responsible for**:

- assigning packages;
- selecting package routes;
- managing droneport fleets;
- managing demand queues;
- deciding corridor authorization;
- deciding lane admission;
- controlling the capacity reserve;
- performing demand-capacity balancing;
- managing network-level logistics.

The intended boundary is:

```text
                 surrounding system
                        │
                        │ context
                        ▼
                AircraftDynamics
                        │
                        │ physical evolution
                        ▼
                  AircraftState
```

This narrow responsibility makes `AircraftDynamics` a useful first Model for demonstrating Loom's architecture.

---

## 16. Initial Success Criterion

The first implementation is successful when Loom can repeatedly evaluate:

\[
S(t+\Delta t)
=
\mathcal{D}
\left(
S(t),
C(t),
\Delta t
\right)
\]

and obtain a physically coherent aircraft trajectory.

The first demonstration should show a single aircraft:

1. initialized at Droneport \(A\);
2. propagated along Lane \(AB\);
3. accelerated according to the reference profile;
4. decelerated toward the destination;
5. arriving at Droneport \(B\);
6. propagated back through Lane \(BA\);
7. returning to Droneport \(A\).

The important result is not the round trip itself.

The important result is that the round trip emerges from repeated applications of the same fundamental Loom transformation:

```text
              AircraftDynamics

State(t) ───────────┐
                    │
Context ────────────┼────► State(t + Δt)
                    │
Δt ─────────────────┘
```

This is the first concrete dynamic Model through which Loom can demonstrate the relationship between domain State, simulation time, Model composition, and Reed execution.
