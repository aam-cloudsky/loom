# Aircraft Modeling

## 1. Purpose

This document defines how aircraft are represented and modeled in Loom.

It applies the Entity–State–Model semantics defined in [`state-model.md`](state-model.md), the canonical vocabulary in [`taxonomy.md`](taxonomy.md), the architectural rules in [`invariants.md`](invariants.md), and the temporal semantics in [`time.md`](time.md) to aircraft simulation.

The aircraft model is intentionally narrower than the complete logistics process. An aircraft is a physical carrier owned by a droneport and temporarily assigned to a local round-trip mission. It does not own the package route, corridor admission policy, lane admission policy, or network-level forwarding logic.

The fundamental decomposition is:

```text
Aircraft
   │
   │ described by
   ▼
Aircraft State
   ▲
   │ produced by
   │
Aircraft Models
```

When exposed through Reed:

```text
Loom                         Reed

Aircraft State     ────────► Artifact
Aircraft Model     ────────► Node
Model composition  ────────► Flow
```

Aircraft should not be modeled as active objects responsible for updating themselves. Loom represents aircraft behavior through explicit State transformations whose dependencies are visible in the computational graph.

---

## 2. Aircraft as the Physical Carrier

An **Aircraft** is a domain Entity representing one physical vehicle in the simulated fleet.

In the Sky Corridor formulation, the aircraft corresponds to the physical **particle**: the carrier that occupies a lane and moves according to the continuous kinematic and interaction models.

The terms have different roles:

```text
Aircraft
    domain Entity with persistent identity

Particle
    aircraft as a physical carrier while participating
    in the transport / lane model
```

The aircraft has stable identity across missions and simulation steps. Its physical and operational conditions may change, but the Entity remains the same.

Conceptually:

```text
Aircraft
├── aircraft_id
├── home_droneport_id
└── profile
```

The Aircraft Entity should not implement simulation behavior such as:

```text
update_position()
follow_leader()
request_admission()
select_route()
forward_package()
update_mission()
```

Those operations belong to Models or to other domain responsibilities.

---

## 3. Home Droneport and Fleet Membership

Every aircraft belongs to a **home Droneport**.

The droneport is the fleet manager responsible for the aircraft. This association persists throughout the aircraft's mission, including while the aircraft is away from the droneport.

```text
Droneport A
    │
    │ manages
    ▼
Fleet A
├── Aircraft 1
├── Aircraft 2
└── Aircraft 3
```

An aircraft dispatched from Droneport A does not become part of Droneport B's fleet after delivering a package at B.

Instead:

```text
Droneport A
    │
    │ dispatches Aircraft i
    ▼
Lane AB -- loaded traversal --> Droneport B
                                  │
                                  │ unload
                                  ▼
Lane BA <-- empty shadow -------- Aircraft i
    │
    ▼
Droneport A
```

Only after the shadow traversal is completed does the aircraft become idle and available again in its home fleet.

Therefore, fleet membership and current physical location are distinct concepts.

---

## 4. Local Operating Scope

An aircraft operates only between two **neighboring droneports** connected by a Sky Corridor.

For a mission originating at Droneport A and serving neighboring Droneport B:

```text
A ── Lane AB ──► B
A ◄─ Lane BA ─── B
```

The aircraft does not execute an end-to-end package route through the airspace network.

Its operational scope is one local round trip:

```text
home Droneport
      │
      ▼
neighboring Droneport
      │
      ▼
home Droneport
```

This is an important modeling boundary: **network routing belongs to the package, not to the aircraft**.

---

## 5. Package Route Is Not Aircraft State

A package may require multiple middle-mile hops before reaching its final destination.

Conceptually:

```text
Package P

Droneport A
    │
    ▼
Droneport B
    │
    ▼
Droneport C
    │
    ▼
Droneport D
```

Different aircraft may serve different hops:

```text
Package P

A ── Aircraft α ──► B
B ── Aircraft β ──► C
C ── Aircraft γ ──► D
```

Each aircraft remains associated with its own home droneport and performs only its local round trip.

Consequently, an aircraft should not contain concepts such as:

```text
route
remaining_route
next_network_hop_after_destination
package_final_destination
network_path
```

unless such information is explicitly required as a transient input to a Model. The package and forwarding models own the end-to-end transport path.

---

## 6. Aircraft Profile

Aircraft characteristics that constrain physical behavior but do not normally change during a simulation should be separated from dynamic State.

A minimal profile for the current model is:

```text
AircraftProfile
├── minimum_velocity
├── maximum_velocity
├── maximum_acceleration
├── maximum_deceleration
└── maximum_operating_distance
```

The distinction is:

```text
Aircraft
    │
    ├── identity
    ├── home droneport
    │
    └── AircraftProfile
             │
             │ constrains
             ▼
       Aircraft Models
```

For example:

```text
velocity = 12 m/s
```

is dynamic State, whereas:

```text
maximum_velocity = 30 m/s
```

is a profile parameter.

Loom does not initially require a detailed battery or energy-resource model. Vehicle endurance is represented by a **maximum operating distance** proxy. Because aircraft operations are restricted to round trips between neighboring droneports, this proxy can be evaluated against the distance required by the local mission.

The profile therefore expresses physical feasibility without introducing unnecessary battery-state dynamics into the initial model.

---

## 7. Aircraft Physical State

`AircraftState` represents the physical condition of an aircraft at a simulation instant.

For the current longitudinal corridor model, the relevant dynamic quantities are primarily:

```text
AircraftState
├── aircraft_id
├── position
├── velocity
└── acceleration
```

While the aircraft occupies a lane, position is naturally represented by a longitudinal coordinate along that lane:

\[
x_i(t) \in [0,l_\ell].
\]

Its velocity satisfies:

\[
v_{\min} \leq v_i(t) \leq v_{\max}.
\]

A general three-dimensional spatial representation should not be introduced merely because aircraft can physically move in three dimensions. The State representation should reflect the abstraction required by the model being simulated.

If Loom later introduces models requiring general airspace motion, another spatial State representation may be added without changing the Entity–State–Model separation.

---

## 8. Aircraft State Collection

A simulation may contain many aircraft simultaneously.

Conceptually:

```text
AircraftState<AC-001>
AircraftState<AC-002>
AircraftState<AC-003>
...
```

Under Reed's current producer semantics, Loom may initially expose these states through a keyed collection Artifact:

```text
                 AircraftStates
                       │
          ┌────────────┼────────────┐
          ▼            ▼            ▼
       AC-001        AC-002       AC-003
          │            │            │
          ▼            ▼            ▼
 AircraftState  AircraftState  AircraftState
```

Conceptually:

```python
AircraftStates = Mapping[AircraftId, AircraftState]
```

The key requirement is preservation of individual aircraft identity.

The collection is a **computational aggregation boundary**. It does not imply that the aircraft form a single domain Entity, share one physical State, or lose their independent provenance.

---

## 9. Aircraft Operational State

Physical State should remain distinct from operational State.

An aircraft may simultaneously have:

```text
Physical State
├── position
├── velocity
└── acceleration

Operational State
├── availability
├── current mission
├── mission phase
├── payload condition
└── current local traversal
```

A possible conceptual representation is:

```text
AircraftOperationalState
├── aircraft_id
├── mission_id
├── mission_phase
├── payload_status
└── availability_status
```

This State should remain deliberately small.

In particular, the aircraft operational State should not absorb information owned by other objects merely because that information influences the aircraft. Corridor authorization, lane admission state, package route, fleet policy, and lane operating regime remain external dependencies.

---

## 10. Aircraft Availability

Aircraft availability is determined from the perspective of its home Droneport.

An aircraft is available for assignment only when it is physically idle at that droneport.

```text
IDLE AT HOME
     │
     │ assignment
     ▼
COMMITTED
     │
     ▼
LOADING
     │
     ▼
WAITING / ADMITTED FOR DELIVERY
     │
     ▼
DELIVERY TRAVERSAL
     │
     ▼
UNLOADING AT NEIGHBOR
     │
     ▼
WAITING / ADMITTED FOR SHADOW
     │
     ▼
SHADOW TRAVERSAL
     │
     ▼
IDLE AT HOME
```

An aircraft carrying a package, waiting for corridor/lane admission, being unloaded at the neighboring droneport, or executing its shadow traversal remains unavailable to its home fleet.

This is the aircraft-side basis for the droneport fleet availability state \(F_o(t)\).

The fleet manager owns assignment policy, including any fleet availability floor such as \(F_{\min}\). The aircraft itself does not decide whether it may be assigned.

---

## 11. Aircraft Mission

A complete aircraft mission is local and round-trip.

For an aircraft belonging to Droneport A and serving a package whose next hop is Droneport B:

```text
Mission
├── Delivery Traversal
│      A ── Lane AB ──► B
│      payload = loaded
│
└── Shadow Traversal
       B ── Lane BA ──► A
       payload = empty
```

The mission is not complete when the package reaches B.

Package delivery completes the **delivery traversal**. The aircraft must subsequently return to its home droneport through the opposing lane. This empty return is the **shadow traversal** or **shadow mission**.

Therefore:

```text
Aircraft Mission
      │
      ├── Delivery Traversal
      │
      └── Shadow Traversal
```

and:

```text
Delivery completion ≠ Aircraft mission completion
```

Mission completion occurs only when the aircraft returns to its home Droneport and becomes available again.

---

## 12. Mission and Package Are Different Lifecycles

The package lifecycle and aircraft mission lifecycle overlap temporarily but are not the same process.

```text
PACKAGE

available at A
     │
     ▼
assigned to aircraft
     │
     ▼
loaded
     │
     ▼
delivery traversal A → B
     │
     ▼
unloaded at B
     │
     ▼
available at B for forwarding / completion


AIRCRAFT

idle at A
     │
     ▼
assigned
     │
     ▼
loaded
     │
     ▼
delivery traversal A → B
     │
     ▼
unloaded
     │
     ▼
shadow traversal B → A
     │
     ▼
idle at A
```

At B, the package and aircraft lifecycles diverge.

The package may continue toward another droneport using another locally managed aircraft. The original aircraft returns empty to its home Droneport.

This distinction prevents package routing from leaking into aircraft responsibilities.

---

## 13. Admission Is External to the Aircraft

An assigned aircraft does not decide whether it may enter the airspace.

Two admission layers may affect a traversal:

```text
Aircraft / Traversal
        │
        ▼
Corridor Admission
        │
        ▼
Lane Admission
        │
        ▼
Lane Traversal
```

Corridor admission determines which pending traversals are authorized to request access to the directional lane.

Lane admission determines whether sufficient longitudinal space currently exists at the lane entrance.

The aircraft is therefore a **subject of admission**, not the owner of admission policy.

This applies independently to both parts of the mission:

```text
Delivery Traversal
    → corridor authorization
    → Lane AB admission

Shadow Traversal
    → corridor authorization
    → Lane BA admission
```

An aircraft may consequently remain committed to a mission while waiting outside a lane for admission.

---

## 14. Physical and Operational Evolution

Physical evolution and operational evolution are distinct transformations.

Physical evolution:

```text
AircraftState(t)
       │
       ▼
Physical Models
       │
       ▼
AircraftState(t + Δt)
```

Operational evolution:

```text
AircraftOperationalState(t)
             │
             ▼
      Mission Models
             │
             ▼
AircraftOperationalState(t + Δt)
```

The two may interact through explicit dependencies.

For example, lane entry changes the aircraft operational phase, while reaching the end of a lane may trigger completion of a traversal.

```text
Physical State
      │
      │ endpoint reached
      ▼
Traversal / Mission Model
      │
      ▼
Operational State
```

Conversely, operational State determines whether physical lane propagation is currently applicable:

```text
Operational State
      │
      │ aircraft occupies lane
      ▼
Physical Models
```

These dependencies should not be replaced by a monolithic mutable Aircraft object.

---

## 15. Trajectory Planning

Once admitted to a lane, aircraft motion is divided conceptually into **planning** and **execution**.

The planner determines how an isolated aircraft could traverse the lane while respecting its kinematic limits and the lane geometry.

For a lane of length \(l_\ell\), the aircraft enters at \(v_{\min}\), remains within its velocity and acceleration limits, and must reach the opposite endpoint at \(v_{\min}\).

The acceleration envelope is:

\[
v_{\mathrm{acc}}(x)
=
\sqrt{v_{\min}^{2}+2a_{\max}x}.
\]

The braking envelope is:

\[
v_{\mathrm{brake}}(x)
=
\sqrt{v_{\min}^{2}+2a_{\max}(l_\ell-x)}.
\]

Together with the hardware velocity limit, these define:

\[
v_{\mathrm{ref}}(x)
=
\min\left\{
v_{\mathrm{acc}}(x),
v_{\max},
v_{\mathrm{brake}}(x)
\right\}.
\]

Conceptually:

```text
Aircraft Profile ─────┐
                      │
Lane Geometry ────────┼──► Trajectory Planner
                      │
Aircraft Position ────┘
                              │
                              ▼
                    Reference Velocity
                       v_ref(x)
```

The resulting reference profile is trapezoidal when the lane is sufficiently long to reach \(v_{\max}\).

The planner does not decide lane admission and does not model interactions with other aircraft. It provides the unconstrained physical reference for the traversal.

---

## 16. Lane Operating Regime as an External Constraint

The lane controls its operating regime through the capacity reserve \(R_\ell\).

The reserve determines the separation gain:

\[
\beta_\ell(R_\ell)=\frac{1}{1-R_\ell},
\qquad \beta_\ell \geq 1.
\]

The aircraft does not own \(R_\ell\) or \(\beta_\ell\).

They are lane-side information consumed by the aircraft interaction model while the aircraft occupies that lane.

```text
Lane State / Regime
       │
       │ β_l
       ▼
Aircraft Interaction Model
```

This distinction is essential because changing the lane's capacity reserve changes the behavior of all aircraft subject to that lane without changing their intrinsic profiles.

---

## 17. Minimum Longitudinal Separation

For a follower traveling at velocity \(v\), the current physical lower bound for longitudinal separation is:

\[
d(v)
=
v t_{\mathrm{react}}
+
\frac{v^2}{2a_{\max}}.
\]

The lane operating regime scales this physical lower bound:

\[
d_\beta(v)=\beta_\ell d(v).
\]

The distinction is:

```text
d(v)
    aircraft / kinematic lower bound

β_l
    lane operating-regime parameter

           │
           ▼

d_β(v) = β_l d(v)
    interaction separation imposed during traversal
```

Therefore, the additional separation margin is not an intrinsic aircraft property.

The corresponding headway is:

\[
h(v)=\frac{d_\beta(v)}{v}.
\]

Because the required separation varies with velocity, longitudinal interaction is inherently dynamic during traversal.

---

## 18. Leader–Follower Interaction

Aircraft execution depends on the immediate leader occupying the same directional lane.

For follower \(i\) and leader \(i-1\):

\[
g_i(t)=x_{i-1}(t)-x_i(t)
\]

and:

\[
\Delta v_i(t)=v_i(t)-v_{i-1}(t).
\]

The relevant inputs are therefore explicit:

```text
Follower State ─────────────┐
                            │
Leader State ───────────────┤
                            ├──► Interaction / Tracking Model
Reference Velocity ─────────┤
                            │
Lane Separation Gain β_l ───┘
                                      │
                                      ▼
                              Realized Acceleration
```

The current model defines the dynamic interaction separation as:

\[
s_i^*
=
d_\beta(v_i)
+
\max\left(
0,
\frac{v_i\Delta v_i}{2a_{\max}}
\right).
\]

An IDM-based interaction law then reconciles the planned reference with the current traffic state:

\[
a_i(t)
=
a_{\max}
\left[
1
-
\left(
\frac{v_i(t)}{v_{\mathrm{ref}}(x_i(t))}
\right)^4
-
\left(
\frac{s_i^*(t)}{g_i(t)}
\right)^2
\right],
\]

subject to:

\[
a_i(t)\in[-a_{\max},a_{\max}].
\]

For the front-most aircraft, the leader-dependent interaction term vanishes conceptually because no leader exists.

The leader State must remain an explicit dependency rather than being copied into or permanently embedded inside the follower's State.

---

## 19. No Overtaking

Overtaking is excluded from the current lane model.

Aircraft ordering is established by lane admission and remains invariant during traversal.

```text
lane direction ─────────────────────────►

Aircraft 3      Aircraft 2      Aircraft 1
    ●---------------●---------------●
 follower                         leader
```

Each aircraft interacts only with its immediate leader.

This allows the local interaction structure to be derived from lane occupancy and ordering rather than stored as permanent aircraft identity relationships.

A leader is therefore a **contextual relation inside a lane**, not an intrinsic property of an Aircraft Entity.

---

## 20. Aircraft Dynamics

The aircraft physical transition can be expressed generally as:

\[
x_i(t+\Delta t)
=
f\left(
x_i(t),
r_i(t),
c_i(t),
\Delta t
\right),
\]

where:

- \(x_i(t)\) is the previous physical State;
- \(r_i(t)\) contains the planned/reference motion;
- \(c_i(t)\) contains external interaction and lane constraints;
- \(\Delta t\) is the simulation time increment.

For the corridor model, a more informative dependency structure is:

```text
Aircraft Profile ───────────┐
                            │
Aircraft State(t) ──────────┤
                            │
Lane Geometry ──────────────┼──► Trajectory Planning
                            │          │
                            │          ▼
                            │      v_ref(x)
                            │          │
Leader State(t) ────────────┤          │
                            ├──► Interaction / Tracking
Lane Regime β_l ────────────┤          │
                            │          ▼
                            │     acceleration
                            │          │
Temporal Context ───────────┴──────────┤
                                       ▼
                              State Propagation
                                       │
                                       ▼
                              Aircraft State(t+Δt)
```

This composition is the aircraft-side physical model. Corridor admission, fleet assignment, package forwarding, and mission transitions remain outside it.

---

## 21. Snapshot Consistency

Leader–follower interaction requires temporally consistent State reads.

Suppose:

```text
A follows B
B follows C
```

At simulation instant \(t_k\), all aircraft updates for the next instant should use the same previous snapshot:

```text
                  Snapshot(t_k)

            A(t_k)   B(t_k)   C(t_k)
              │       │       │
              └───────┼───────┘
                      ▼
              Aircraft Models
                      │
              ┌───────┼───────┐
              ▼       ▼       ▼
          A(t_k+1) B(t_k+1) C(t_k+1)

                 Snapshot(t_k+1)
```

The intended relationships are:

\[
A_{k+1}=f(A_k,B_k)
\]

and:

\[
B_{k+1}=f(B_k,C_k),
\]

not scheduler-dependent relationships such as:

\[
A_{k+1}=f(A_k,B_{k+1}).
\]

This requirement is defined more generally in [`time.md`](time.md).

Parallel execution must not alter these temporal semantics.

---

## 22. Aircraft, Lane, Corridor, Droneport, and Package Boundaries

The responsibilities surrounding an aircraft can be summarized as follows.

| Concept | Owns / determines |
|---|---|
| **Package** | demand, priority, end-to-end forwarding requirement / route |
| **Droneport** | fleet membership, aircraft availability, assignment policy, demand queues |
| **Aircraft** | physical identity and intrinsic vehicle profile |
| **Aircraft State** | instantaneous physical condition |
| **Aircraft Mission** | local delivery traversal plus shadow return |
| **Lane** | directional geometry, capacity reserve, operating regime, spatial admission, occupancy |
| **Corridor** | pair of opposing lanes and corridor-level authorization / balancing |
| **Aircraft physical Models** | trajectory planning, interaction, and physical State propagation |

This yields the following responsibility flow:

```text
Package
  │
  │ next-hop demand
  ▼
Droneport / Fleet Manager
  │
  │ aircraft assignment
  ▼
Aircraft Mission
  │
  │ requests local traversal
  ▼
Corridor Admission
  │
  ▼
Lane Admission
  │
  ▼
Aircraft Physical Models
  │
  ▼
Lane traversal
```

No single object owns this complete chain.

---

## 23. Aircraft Model Composition

The complete aircraft-related behavior can therefore be viewed as a composition around a narrow physical core:

```text
                         Package / Next Hop
                                │
                                ▼
                      Droneport Fleet Manager
                                │
                         aircraft assignment
                                │
                                ▼
                         Aircraft Mission
                                │
                 ┌──────────────┴──────────────┐
                 │                             │
                 ▼                             ▼
         Delivery Traversal             Shadow Traversal
                 │                             │
                 └──────────────┬──────────────┘
                                ▼
                     Corridor Authorization
                                │
                                ▼
                         Lane Admission
                                │
                                ▼
                        Lane Occupancy
                                │
          ┌─────────────────────┼──────────────────────┐
          │                     │                      │
          ▼                     ▼                      ▼
  Aircraft Profile       Lane Geometry          Lane Regime β_l
          │                     │                      │
          └─────────────┬───────┘                      │
                        ▼                              │
                Trajectory Planning                   │
                        │                              │
                        ▼                              │
                    v_ref(x)                          │
                        │                              │
                        ├──────────────┐               │
                        │              │               │
                        ▼              ▼               ▼
                 Follower State   Leader State    Separation
                        │              │               │
                        └──────────────┼───────────────┘
                                       ▼
                              Interaction Model
                                       │
                                       ▼
                                Aircraft Dynamics
                                       │
                                       ▼
                              New Aircraft State
```

This diagram represents conceptual responsibility boundaries. It does not require every box to become an independent Reed Node.

Node and Artifact boundaries should be introduced according to semantic dependency, propagation, observability, reuse, recomputation, and execution requirements.

---

## 24. Relation to Demand–Capacity Balancing

The aircraft model provides the physical mechanism through which lane operating decisions become realized motion.

The lane controls its capacity reserve \(R_\ell\), which determines \(\beta_\ell\). The separation gain affects both admission spacing and the interaction separation experienced by aircraft already occupying the lane.

On the aircraft side:

```text
R_l
 │
 ▼
β_l
 │
 ▼
d_β(v)
 │
 ▼
Aircraft Interaction
 │
 ▼
Realized Trajectory
 │
 ▼
Traversal Latency
```

On the lane-admission side:

```text
R_l
 │
 ▼
β_l
 │
 ▼
Admission Spacing
 │
 ▼
Admission Frequency
 │
 ▼
Throughput
```

The aircraft model therefore does not perform demand–capacity balancing itself. It supplies the physical response through which the lane's operating regime produces the throughput–latency trade-off studied by the higher-level DCB mechanism.

This preserves the causal chain of the underlying Sky Corridor model while keeping the responsibilities separated in Loom.

---

## 25. Initial Loom Implementation

The first aircraft implementation should remain substantially smaller than the complete conceptual architecture.

A suitable first slice is longitudinal State propagation for aircraft already occupying a lane:

```text
Previous AircraftStates
          │
          ├───────────────┐
          │               │
          ▼               ▼
   Aircraft Model        Δt
          │
          ▼
    New AircraftStates
```

The first canonical `AircraftState` may contain only:

```text
AircraftState
├── aircraft_id
├── position
└── velocity
```

The implementation can then grow in controlled slices:

```text
basic longitudinal propagation
              │
              ▼
acceleration constraints
              │
              ▼
trajectory planner / v_ref(x)
              │
              ▼
lane operating regime β_l
              │
              ▼
leader–follower interaction
              │
              ▼
mission / traversal integration
              │
              ▼
droneport and admission integration
```

This ordering lets Loom validate its State/Model and temporal architecture before introducing the complete service system.

---

## 26. Open Questions

The following implementation questions intentionally remain unresolved:

- What is the minimum canonical Python representation of `AircraftState`?
- Should `AircraftProfile` be an Entity-owned value object, configuration object, or explicit Artifact when consumed by Reed Nodes?
- How should the home Droneport reference be represented without coupling aircraft physics to the Droneport implementation?
- What is the canonical representation of aircraft availability and mission phase?
- Should `AircraftOperationalState` remain one State or eventually be decomposed into mission/traversal/availability States?
- How should the loaded/empty transport condition be represented relative to Mission State?
- How should lane membership be represented while preserving separation between aircraft and lane ownership?
- Should the velocity reference be materialized as an Artifact or remain an internal result of a composite physical Model?
- Where should immediate-leader relationships be derived: from ordered lane occupancy or from a dedicated derived State?
- How should candidate next States be represented before the temporal transition is committed?
- Which aircraft Models deserve independent Reed Nodes?
- At what point should the collection-based `AircraftStates` representation be revisited if Reed gains instance-level Node/Artifact semantics?

These questions should be resolved from concrete modeling and execution requirements rather than by prematurely expanding the abstraction hierarchy.

---

## 27. Aircraft Modeling Rules

The aircraft model follows the project-wide invariants in [`invariants.md`](invariants.md). The following rules specialize them for the aircraft domain:

1. **An Aircraft is a domain Entity, not a Reed Node.**
2. **Every Aircraft has persistent identity and belongs to one home Droneport fleet.**
3. **Fleet membership does not change when the Aircraft visits a neighboring Droneport.**
4. **An Aircraft operates only on local missions between neighboring Droneports.**
5. **The package owns the end-to-end forwarding requirement; the Aircraft does not own the package route.**
6. **A complete Aircraft mission consists of a loaded delivery traversal followed by an empty shadow traversal back to its home Droneport.**
7. **Delivery completion does not imply Aircraft mission completion.**
8. **An Aircraft becomes available again only after returning to its home Droneport.**
9. **Fleet assignment is a Droneport responsibility, not an Aircraft responsibility.**
10. **Corridor authorization and Lane admission are external to the Aircraft.**
11. **Physical State is separate from operational State and from intrinsic profile parameters.**
12. **Dynamic physical quantities belong to State; intrinsic physical limits belong to the Aircraft profile or equivalent configuration.**
13. **Battery dynamics are not required by the initial model; operational endurance is represented through a maximum-distance proxy.**
14. **Trajectory planning determines the unconstrained position-dependent reference velocity for a Lane traversal.**
15. **The Lane operating regime, including \(R_\ell\) and \(\beta_\ell\), is external to the Aircraft.**
16. **The physical lower-bound separation \(d(v)\) is distinguished from the Lane-adjusted interaction separation \(d_\beta(v)\).**
17. **Leader information is an explicit contextual dependency, not persistent follower State.**
18. **Aircraft ordering is preserved within a Lane; overtaking is excluded from the current model.**
19. **Leader–follower propagation must use temporally consistent snapshots.**
20. **Aircraft physical Models do not own package forwarding, fleet management, corridor balancing, or admission policy.**
21. **Multiple Aircraft may initially be represented through keyed collection Artifacts without losing individual identity.**
22. **Conceptual Model boundaries do not automatically imply independent Reed Nodes.**
23. **Aircraft modeling should be introduced incrementally, beginning with the smallest physical State transition required by Loom.**

---

## 28. Conceptual Boundary

The aircraft architecture can be summarized by four questions:

```text
PACKAGE / NETWORK

Where must the package go next?
          │
          ▼

DRONEPORT / FLEET

Which local aircraft can serve that hop?
          │
          ▼

CORRIDOR / LANE

When may that aircraft enter the airspace,
and under which operating regime?
          │
          ▼

AIRCRAFT PHYSICAL MODEL

How does that aircraft move once admitted?
```

The aircraft is deliberately responsible only for the final question and for maintaining the identity and physical capabilities required to answer it.

That boundary keeps package routing, fleet management, airspace admission, and vehicle dynamics independently modelable while allowing Loom to compose them explicitly through State and Model dependencies.
