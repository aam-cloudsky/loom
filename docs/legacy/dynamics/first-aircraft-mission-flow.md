# First Flow: Round-Trip Aircraft Mission

## 1. Purpose

This document defines the first demonstrative Flow implemented in Loom.

The objective is intentionally small: demonstrate how Loom represents and propagates a dynamic airspace model using Reed without introducing the complete logistics, fleet-management, admission-control, or demand-capacity-balancing system.

The scenario contains two neighboring droneports connected by a bidirectional Sky Corridor:

```text
                     Sky Corridor

Droneport A                                   Droneport B
    ●─────────────────────────────────────────────●
                     Lane AB
                aircraft ─────►

    ●─────────────────────────────────────────────●
                     Lane BA
                ◄───── aircraft
```

An aircraft belongs to Droneport A and executes one complete round-trip mission:

```text
Droneport A
     │
     │ delivery traversal
     │ Lane AB
     ▼
Droneport B
     │
     │ shadow traversal
     │ Lane BA
     ▼
Droneport A
```

The delivery traversal carries the package from the aircraft's home droneport to the neighboring droneport. After delivery, the aircraft performs an empty return traversal, called the **shadow mission**, and returns to its home droneport.

This example is not intended to reproduce the complete Sky Corridor service system. It is a minimal vertical slice designed to exercise Loom's fundamental modeling semantics:

- explicit State;
- explicit Models;
- simulation time;
- State propagation;
- Model composition;
- aircraft kinematics;
- trajectory planning;
- longitudinal interaction;
- mission-phase transitions;
- Reed-backed computational execution.

---

## 2. Scope

The Flow begins after the operational decision to dispatch an aircraft has already been made.

Therefore, the first demonstration does **not** model:

- package routing through the network;
- package demand queues;
- fleet assignment;
- fleet availability floors;
- corridor-level authorization;
- lane admission queues;
- demand-capacity balancing;
- priority policies;
- network routing.

These mechanisms belong to later Loom models.

For this example, the `Mission` is already defined and supplied as an input.

The Flow answers only:

> Given the current aircraft state, its assigned round-trip mission, the relevant lane conditions, and a simulation time increment, what is the aircraft state at the next simulation instant?

---

## 3. Demonstration Scenario

Let Droneports \(A\) and \(B\) be neighboring endpoints connected by a Sky Corridor containing two directional lanes:

\[
\ell_{AB}: A \rightarrow B
\]

and

\[
\ell_{BA}: B \rightarrow A.
\]

An aircraft associated with Droneport \(A\) receives a mission consisting of two traversals:

```text
Mission
├── home_droneport: A
├── delivery
│   ├── origin: A
│   ├── destination: B
│   ├── lane: AB
│   └── payload: loaded
│
└── shadow
    ├── origin: B
    ├── destination: A
    ├── lane: BA
    └── payload: empty
```

The aircraft does not own a network route.

The package may have a route across multiple droneports, but that route is outside this Flow. From the aircraft perspective, the mission is strictly local: travel to the neighboring droneport, deliver the package, and return home.

---

## 4. External Contract

Conceptually, the first Flow exposes a compact interface:

```text
                    AircraftMissionFlow

Aircraft State ───────────┐
                          │
Mission ──────────────────┤
                          ├────► Updated Aircraft State
Δt ───────────────────────┤
                          │
Lane Context ─────────────┘
```

Its fundamental transition is

\[
S_{k+1}
=
F\left(
S_k,
M,
C_k,
\Delta t
\right),
\]

where:

- \(S_k\) is the aircraft state at simulation instant \(t_k\);
- \(M\) is the assigned mission;
- \(C_k\) is the relevant lane and interaction context;
- \(\Delta t\) is the simulation time increment;
- \(S_{k+1}\) is the resulting aircraft state.

The external contract should remain simple even if the internal model becomes more sophisticated.

---

## 5. Minimal State

For the demonstration, the aircraft requires only enough State to describe its current physical and mission-local condition.

Conceptually:

```text
AircraftState
├── aircraft_id
├── position
├── velocity
├── acceleration
├── lane
├── phase
└── loaded
```

The mission phase initially requires only:

```text
DELIVERY
SHADOW
COMPLETED
```

The progression is:

```text
DELIVERY
    │
    │ reaches Droneport B
    ▼
SHADOW
    │
    │ reaches Droneport A
    ▼
COMPLETED
```

This deliberately combines a small amount of physical and operational information into one demonstration State.

It should not be interpreted as the final Loom aircraft-state architecture. Physical and operational State may later be separated when doing so creates meaningful computational boundaries.

---

## 6. Mission

The `Mission` describes the local transport task assigned to the aircraft.

It does not describe the complete route of the package through the network.

Conceptually:

```text
Package Route

A ─────► B ─────► C ─────► D
          ▲
          │
       package may
       continue
```

An aircraft associated with \(A\), however, only performs:

```text
Aircraft Mission

A ─────► B
  loaded
A ◄───── B
   empty
```

Therefore:

```text
Package
    owns network delivery intent / route

Aircraft
    owns no network route

Mission
    binds one aircraft to one neighboring delivery
    plus its corresponding shadow return
```

The mission provides the aircraft with the information required to determine its active lane and traversal direction.

---

## 7. Internal Model Composition

Although the Flow has a small external contract, its internal behavior may be decomposed into the same physical mechanisms used by the Sky Corridor model.

Conceptually:

```text
                         AircraftMissionFlow

                               Mission
                                  │
                                  ▼
Aircraft State ─────────► Trajectory Planning
                                  │
                                  ▼
                             v_ref(x)
                                  │
                                  ▼
Aircraft / Leader State ─► Particle Interaction
                                  │
                                  ▼
                                a(t)
                                  │
Δt ─────────────────────► Particle Dynamics
                                  │
                                  ▼
                         Propagated State
                                  │
                                  ▼
                         Mission Transition
                                  │
                                  ▼
                       Updated Aircraft State
```

These blocks identify conceptual Models.

They do **not** imply that every block must immediately become an independent Reed Node.

The first implementation should use the smallest useful computational decomposition and refine Node boundaries only when they provide meaningful observability, dependency, reuse, or execution benefits.

---

## 8. Trajectory Planning

For the currently active lane, the planner determines the position-dependent velocity reference that an isolated aircraft would attempt to follow.

For lane length \(l\), minimum operating velocity \(v_{\min}\), maximum velocity \(v_{\max}\), and acceleration limit \(a_{\max}\), the acceleration envelope is

\[
v_{\mathrm{acc}}(x)
=
\sqrt{
v_{\min}^{2}
+
2a_{\max}x
}.
\]

The braking envelope is

\[
v_{\mathrm{brake}}(x)
=
\sqrt{
v_{\min}^{2}
+
2a_{\max}(l-x)
}.
\]

The reference velocity is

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

Thus:

```text
velocity

v_max            ┌───────────────┐
                /                 \
               /                   \
              /                     \
v_min ───────┘                       └──────
        acceleration     cruise      braking

        ───────────────────────────────► position
```

The same mechanism is used during both delivery and shadow traversal. Only the active lane and its associated context change.

---

## 9. Particle Interaction

The aircraft may interact with the aircraft immediately ahead of it in the same lane.

For follower \(i\) and leader \(i-1\), the longitudinal gap is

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

The physical minimum longitudinal separation is

\[
d(v)
=
v t_{\mathrm{react}}
+
\frac{v^2}{2a_{\max}}.
\]

The active lane may impose a separation gain \(\beta_\ell\), giving

\[
d_{\beta}(v)
=
\beta_\ell d(v).
\]

The interaction model combines the planned reference velocity with the current leader-follower condition to determine the acceleration applied during the current simulation step.

Conceptually:

```text
Aircraft State ───────────┐
                          │
Leader State ─────────────┼──► Particle Interaction
                          │
v_ref(x) ─────────────────┘
                                  │
                                  ▼
                               a_i(t)
```

For the front-most aircraft, no leader exists:

```text
leader = None
gap = ∞
```

and the interaction term vanishes.

This means the same Flow can begin with a single-aircraft demonstration and later support multiple interacting aircraft without changing its external purpose.

---

## 10. Particle Dynamics

The particle dynamics propagates the physical state over \(\Delta t\).

Using the current kinematic model,

\[
x(t+\Delta t)
=
x(t)
+
v(t)\Delta t
+
\frac{1}{2}a(t)\Delta t^2,
\]

and

\[
v(t+\Delta t)
=
v(t)
+
a(t)\Delta t.
\]

The propagated velocity remains subject to the aircraft operating bounds:

\[
v_{\min}
\leq
v(t)
\leq
v_{\max}.
\]

Conceptually:

```text
Current Physical State
          │
          ├──── acceleration
          │
          ├──── Δt
          ▼
   Particle Dynamics
          │
          ▼
Propagated Physical State
```

Particle dynamics is concerned only with physical propagation.

It does not decide whether the aircraft is performing delivery or shadow traversal.

---

## 11. Mission Transition

Mission transitions are evaluated after physical propagation.

During the delivery phase:

```text
Droneport A                     Droneport B
    ●───────────────────────────────●
              DELIVERY ─────►
```

When the aircraft reaches the end of Lane \(AB\), the delivery traversal completes.

The mission then transitions to:

```text
Droneport A                     Droneport B
    ●───────────────────────────────●
              ◄───── SHADOW
```

Conceptually:

```text
DELIVERY reaches B
        │
        ▼
package delivered
        │
        ▼
phase = SHADOW
lane  = BA
loaded = false
position = entrance of BA
```

When the shadow traversal reaches Droneport \(A\):

```text
SHADOW reaches A
        │
        ▼
phase = COMPLETED
```

The aircraft has then returned to its home droneport and the round-trip mission is complete.

This distinction is important:

> Particle dynamics determines how the aircraft moves inside a lane. Mission transition determines what reaching the end of that lane means operationally.

---

## 12. One Simulation Step

A single simulation step can therefore be understood as:

```text
Snapshot(t_k)
     │
     ▼
Read Aircraft State
     │
     ▼
Identify active mission phase
     │
     ▼
Identify active lane
     │
     ▼
Compute v_ref(x)
     │
     ▼
Observe leader, if any
     │
     ▼
Compute interaction acceleration
     │
     ▼
Propagate with Δt
     │
     ▼
Evaluate endpoint transition
     │
     ▼
Candidate Aircraft State(t_k+1)
     │
     ▼
Commit
     │
     ▼
Snapshot(t_k+1)
```

The Flow therefore represents the transition

\[
S(t_k)
\rightarrow
S(t_{k+1}),
\]

rather than a continuously mutating aircraft object.

---

## 13. First Demonstration

The first demonstration should contain exactly one aircraft.

Initial condition:

```text
Aircraft
├── home: A
├── phase: DELIVERY
├── lane: AB
├── position: 0
├── velocity: v_min
└── loaded: true
```

Because the aircraft has no leader:

\[
g(t)=\infty.
\]

Its motion is therefore determined by the planned velocity profile and particle dynamics.

Expected behavior:

```text
A                                                     B
●─────────────────────────────────────────────────────●

t0   Aircraft starts at A
     │
     ▼
     accelerates
     │
     ▼
     follows reference profile
     │
     ▼
     decelerates
     │
     ▼
     reaches B at v_min
     │
     ▼
     DELIVERY → SHADOW
     │
     ▼
     traverses BA
     │
     ▼
     reaches A at v_min
     │
     ▼
     COMPLETED
```

This is the minimum end-to-end demonstration of Loom.

---

## 14. Natural Extension: Multiple Aircraft

Once the single-aircraft case works, the same conceptual Flow can be exercised with multiple aircraft.

For example:

```text
direction ───────────────────────────────────────────►

Aircraft 3              Aircraft 2              Aircraft 1
 follower                follower                 leader
    ●──────────────────────●────────────────────────●
```

Each aircraft still receives:

```text
current State
mission
Δt
lane context
```

but its interaction context may now contain a leader.

The resulting update becomes approximately:

\[
S_{i,k+1}
=
F(
S_{i,k},
S_{i-1,k},
M_i,
C_k,
\Delta t
).
\]

All interactions must use the same previous simulation snapshot.

Therefore:

\[
S_{i,k+1}
=
F(S_{i,k},S_{i-1,k},\ldots)
\]

and never depend on whether another aircraft happened to execute first.

This extension demonstrates why Loom's State, temporal, and computational semantics matter without requiring any change to the basic scenario.

---

## 15. What This Demonstrates About Loom

Despite its small scope, this Flow exercises the central architectural ideas of Loom.

```text
DOMAIN

Aircraft
Mission
Droneports
Lanes
   │
   ▼

MODELING

State
Trajectory Planning
Particle Interaction
Particle Dynamics
Mission Transition
   │
   ▼

LOOM

Simulation Time
Snapshot Semantics
State Evolution
Model Composition
   │
   ▼

REED

Artifacts
Nodes
Flow
Propagation
Execution
```

The example is deliberately more than a trivial constant-velocity update.

It demonstrates that Loom can represent a scientifically meaningful dynamic model while keeping the model decomposed into explicit State transformations.

At the same time, it remains small enough to serve as the first executable example of the framework.

---

## 16. Initial Implementation Boundary

The first implementation should stop when the following behavior works end to end:

```text
Mission + Aircraft State + Δt
             │
             ▼
      AircraftMissionFlow
             │
             ▼
      State(t + Δt)
             │
             ▼
          repeat
             │
             ▼
A ─────► B ─────► A
delivery   shadow
             │
             ▼
         COMPLETED
```

The following are explicitly deferred:

```text
package routing
fleet management
package assignment
demand queues
lane admission
corridor authorization
priority handling
capacity reserve control
DCB
network-level behavior
```

Those mechanisms can later be connected around this Flow without changing the fundamental aircraft propagation model.

---

## 17. Success Criterion

The first Flow is successful when Loom can initialize an aircraft at Droneport \(A\), repeatedly advance the simulation by \(\Delta t\), propagate the aircraft according to the particle model, transition from delivery to shadow traversal at Droneport \(B\), and terminate the mission when the aircraft returns to Droneport \(A\).

In its simplest form:

```text
                    Δt
                     │
                     ▼
             ┌───────────────────┐
             │                   │
Mission ────►│ AircraftMission   │
             │       Flow        │────► State(t + Δt)
State(t) ───►│                   │
             └───────────────────┘
                     ▲
                     │
               Lane Context
```

This becomes Loom's first small, executable demonstration of a dynamic airspace model built on top of Reed.
