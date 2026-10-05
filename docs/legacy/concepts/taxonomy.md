# Loom Taxonomy

## 1. Purpose

This document defines the canonical terminology used throughout Loom.

Loom distinguishes four complementary vocabularies:

1.  **domain concepts**, describing the systems being modeled;
2.  **modeling concepts**, describing how those systems are represented
    and transformed;
3.  **computational concepts**, describing how models are executed
    through Reed;
4.  **temporal concepts**, describing how modeled systems evolve in
    simulation time.

``` text
DOMAIN
   │
   │ represented through
   ▼
MODELING
   │
   │ executed through
   ▼
COMPUTATION

        +

TEMPORAL SEMANTICS
```

These vocabularies are related but must not be conflated. `Aircraft`,
`Droneport`, `Corridor`, and `Lane` are domain concepts; `AircraftState`
is a modeling concept; a Reed `Artifact` is a computational concept; and
a `Simulation Step` is a temporal concept.

The taxonomy also distinguishes three scopes that are particularly
important for the logistics model:

``` text
FREIGHT SCOPE          FLEET SCOPE            AIRSPACE SCOPE

Transport              Droneport              Corridor
Route                   Aircraft               Lane
Package progression     Mission                Admission
```

The package may progress across multiple Droneports. An Aircraft does
not. Aircraft are managed by their home Droneport and operate locally
over the Corridor connecting that Droneport to a neighboring Droneport.

------------------------------------------------------------------------

# 2. Domain Taxonomy

## 2.1 Urban Aerial Logistics Network

An **Urban Aerial Logistics Network (UALN)** is a logistics network in
which aerial transportation is used to move Freight between logistics
facilities.

Its canonical decomposition in Loom is:

``` text
Urban Aerial Logistics Network
│
├── Logistics Nodes
│   └── Droneports
│
├── Airspace Infrastructure
│   └── Corridors
│       ├── Lane AB
│       └── Lane BA
│
├── Mobile Resources
│   └── Aircraft
│
├── Logistics Objects
│   ├── Freight
│   └── Packages / Cargo Units
│
└── Operations
    ├── Logistics Requests
    ├── Transport
    ├── Routes
    └── Missions
```

Structured urban air-corridor planning can be represented through
network-flow and graph-search formulations, supporting the treatment of
the aerial logistics system as a network of nodes and structured
connections \[4\].

## 2.2 Logistics Network

A **Logistics Network** is a network through which goods move between
logistics facilities.

Within Loom, the routing topology is a directed graph

$$
G=(V,E),
$$

where

``` text
V = Droneports
E = Lanes
```

Each Lane represents one admissible direction of movement between
neighboring Droneports.

A Corridor provides the structural connection between a pair of
neighboring Droneports and contains the two directional Lanes associated
with that connection:

``` text
STRUCTURAL VIEW

Droneport A ═══════ Corridor AB ═══════ Droneport B
                         │
                    ┌────┴────┐
                    ▼         ▼
                  Lane AB   Lane BA
```

The corresponding routing graph is directed:

``` text
DIRECTED NETWORK VIEW

Droneport A ───── Lane AB ─────► Droneport B
Droneport A ◄──── Lane BA ────── Droneport B
```

Therefore, Loom uses the following canonical distinction:

``` text
Corridor = structural bidirectional connection
Lane     = directed edge
Route    = ordered path of directed Lanes
```

An Aircraft participates in transportation over this network but is not
part of its topology.

------------------------------------------------------------------------

# 3. Logistics Responsibility Taxonomy

Loom uses the **New Open Logistics Interconnection (NOLI)** model as a
conceptual reference for separating logistics responsibilities. NOLI
proposes a Physical Internet reference model inspired by layered
data-network architectures \[1\].

    Layer NOLI concept        Loom interpretation
  ------- ------------------- -------------------------------------
        7 Product             Freight
        6 Container           Package / Cargo Unit
        5 Order               Logistics Request
        4 Transport           End-to-End Transport
        3 Network             Route through the logistics network
        2 Link                Traversal of a directed Lane
        1 Physical Handling   Aircraft and Droneport operations

This mapping is conceptual. Loom does not implement NOLI as a protocol
stack.

## 3.1 Freight

**Freight** is the good or payload transported through the logistics
network.

``` text
Freight
├── mass
├── volume
├── priority
├── handling constraints
└── delivery requirements
```

``` text
Freight ≠ Aircraft
```

## 3.2 Package and Cargo Unit

A **Cargo Unit** is the physical unit used to contain or handle Freight
during transportation.

Within the current Loom logistics model, the **Package** is the
canonical unit of demand presented to the transportation system. It
carries the service information relevant to the model, including its
origin, destination, and priority class.

A Package may therefore be understood as Loom's operational Cargo Unit.

## 3.3 Logistics Request

A **Logistics Request** represents demand for transporting a Package
from an origin Droneport to a destination Droneport.

``` text
LogisticsRequest
├── origin
├── destination
├── package
├── requested time
├── priority
└── service requirements
```

It specifies **what transportation is requested**, not which Aircraft
will execute each local movement.

## 3.4 Transport

**Transport** is the end-to-end movement of a Package between its
logistics origin and final destination.

``` text
Origin
  │
  ▼
End-to-End Transport
  │
  ▼
Destination
```

A Transport may traverse multiple Droneports, Corridors, and Lanes and
may require multiple local Aircraft Missions.

``` text
Transport ≠ Aircraft Mission
Transport ≠ Aircraft Flight
```

## 3.5 Route

A **Route** is the ordered sequence of directed Lanes selected to
transport a Package from its origin Droneport to its destination
Droneport.

For example:

``` text
Droneport A       Droneport B       Droneport C

     ●────────────────●────────────────●
       Corridor AB       Corridor BC

       Lane AB ─────►     Lane BC ─────►
```

The corresponding Route is:

``` text
Route(A → C) = [Lane AB, Lane BC]
```

Formally,

$$
R=(\ell_1,\ell_2,\ldots,\ell_n),
$$

where each $\ell_i$ is a directed Lane and

$$
destination(\ell_i)=origin(\ell_{i+1}).
$$

Route selection is therefore associated with the Package/Transport scope
rather than the Aircraft scope. Network-flow and graph-search
formulations provide a natural foundation for this representation \[4\].

## 3.6 Package Handoff

A **Package Handoff** occurs when a Package arriving at an intermediate
Droneport becomes available for subsequent forwarding.

``` text
                 Package Route

Droneport A ─────────► Droneport B ─────────► Droneport C
       Lane AB                Lane BC

      Aircraft α             Aircraft β
          │                      │
          └── delivers P         └── forwards P
                   │
                   ▼
              Package Handoff
```

The Package progresses through its Route by successive local deliveries.
The Aircraft that performed the incoming delivery remains associated
with its own home Droneport and does not continue along the Package
Route.

------------------------------------------------------------------------

# 4. Logistics Infrastructure Taxonomy

## 4.1 Logistics Node

A **Logistics Node** is a facility where Packages may enter, leave,
wait, be transferred, or be dispatched through a Logistics Network.

``` text
Logistics Node
├── physical infrastructure
├── service capacity
├── package inventory
└── operational state
```

## 4.2 Aerial Logistics Node

An **Aerial Logistics Node** is a Logistics Node capable of supporting
aerial freight operations.

Relevant services may include:

``` text
landing
takeoff
dispatch
temporary storage
loading
unloading
package forwarding
fleet management
```

## 4.3 Vertiport

A **Vertiport** is ground infrastructure supporting VTOL aircraft
operations. The literature on UAM ground infrastructure addresses
location and network design, throughput and capacity, airspace
operations, ground operations, safety, regulation, and other
infrastructure concerns \[2\].

`Vertiport` is retained as a broader literature term. Loom uses the more
specific term `Droneport` for its unmanned aerial logistics nodes.

## 4.4 Droneport

A **Droneport** is the canonical Loom term for an Aerial Logistics Node
dedicated to unmanned aerial logistics operations.

A Droneport has two primary responsibilities in the Loom domain model:

1.  **package handling**, including queueing, assignment, loading,
    unloading, and forwarding;
2.  **fleet management**, including ownership/association and
    availability of its local Aircraft fleet.

``` text
Droneport
├── identity
├── location
├── package queues
├── local aircraft fleet
├── fleet availability
├── service capacity
└── operational state
```

The Droneport is therefore not merely a geometric endpoint. It is the
**Fleet Manager** for the Aircraft associated with that node.

``` text
Droneport A
│
└── Fleet A
    ├── Aircraft A-01
    ├── Aircraft A-02
    └── Aircraft A-03
```

This fleet association is persistent across a complete Aircraft Mission.

## 4.5 Fleet Manager

A **Fleet Manager** is the domain responsibility that manages the set of
Aircraft associated with a Droneport.

Its concerns include:

``` text
Fleet Manager
├── aircraft association
├── aircraft availability
├── package-to-aircraft assignment
├── protected fleet reserve
├── mission dispatch
└── aircraft return to availability
```

If Aircraft $a$ belongs to Droneport $A$, then completing a Delivery at
neighboring Droneport $B$ does not transfer ownership or fleet
membership to $B$.

``` text
home(a) = A
```

remains invariant throughout the Mission.

Only after the Aircraft completes its Shadow return to $A$ does it
become idle and available again to Fleet Manager $A$.

## 4.6 Fleet

A **Fleet** is the collection of Aircraft associated with a Droneport.

``` text
Fleet(A) = {a₁, a₂, ..., aₙ}
```

Fleet membership is distinct from physical location. During a Mission,
an Aircraft belonging to Droneport $A$ may physically be:

``` text
at A
on Lane AB
at B
on Lane BA
```

while remaining a member of Fleet $A$.

## 4.7 Fleet Availability

**Fleet Availability** describes which Aircraft of a Droneport's Fleet
are currently idle and eligible for assignment.

An Aircraft is not available while it is:

``` text
assigned to a Package
being loaded
waiting for Lane admission
executing Delivery
being unloaded
waiting for Shadow admission
executing Shadow
```

It becomes available again only after completing the Shadow return to
its home Droneport.

## 4.8 Fleet Availability Floor

A **Fleet Availability Floor**, denoted by $F_{\min}$, is a fleet-side
operational reserve that protects a minimum number of idle Aircraft from
normal-priority assignment.

It is distinct from Lane capacity reserve:

``` text
F_min  → fleet-side availability protection
R      → lane-side capacity reserve
```

This distinction is important because a Package can independently wait
for an Aircraft or for permission to enter a Lane.

------------------------------------------------------------------------

# 5. Airspace Structure Taxonomy

## 5.1 Corridor

A **Corridor** is a structured bidirectional airspace connection between
two neighboring Droneports.

For Droneports $A$ and $B$:

``` text
Droneport A ═════════ Corridor AB ═════════ Droneport B
```

A Corridor contains exactly the directional structures required by the
current model:

``` text
Corridor AB
├── Lane AB : A → B
└── Lane BA : B → A
```

The Corridor is the higher-level object coupling the two directions.
Structured corridor networks are used in contemporary urban
drone-delivery research to organize traffic and routing at network scale
\[4\].

## 5.2 Lane

A **Lane** is a directed traffic channel contained within a Corridor.

``` text
                 Corridor AB

        ┌─────────────────────────────┐
A ─────►│ Lane AB                     │─────► B
A ◄─────│ Lane BA                     │◄───── B
        └─────────────────────────────┘
```

A Lane has a well-defined origin and destination:

``` text
Lane AB
├── origin      = Droneport A
└── destination = Droneport B

Lane BA
├── origin      = Droneport B
└── destination = Droneport A
```

A Lane is the canonical **directed edge** of Loom's aerial logistics
routing graph.

A Lane may define or expose:

``` text
Lane
├── direction
├── length
├── traffic state
├── physical capacity
├── operational capacity
├── occupancy
├── capacity reserve
├── operating regime
├── admission queue
├── admission condition
└── separation rules
```

## 5.3 Corridor--Lane Relationship

The Corridor is not a directed graph edge.

``` text
Corridor AB
├── Lane AB : A → B
└── Lane BA : B → A
```

Therefore:

``` text
Corridor ≠ Lane
Corridor ≠ directed edge

Lane = directed edge
```

The Corridor couples the two opposing Lanes operationally, including
directional imbalance and Corridor-level authorization/admission
decisions.

## 5.4 Airspace Network

An **Airspace Network** is the directed graph formed by Droneports and
Lanes:

$$
G=(V,E),
$$

where

``` text
V = Droneports
E = Lanes
```

Corridors group pairs of opposing edges:

``` text
Corridor AB
├── Lane AB : A → B
└── Lane BA : B → A
```

Network topology is distinct from the traffic currently occupying it.

## 5.5 Airspace Restriction

An **Airspace Restriction** limits where or how operations may occur.

Examples include:

``` text
geofence
no-fly zone
temporary restriction
altitude restriction
unavailable corridor
unavailable lane
```

Restrictions constrain admissible Routes, configurations, Missions, or
Aircraft behavior.

------------------------------------------------------------------------

# 6. Mobile Resource Taxonomy

## 6.1 Aircraft

An **Aircraft** is a mobile physical resource capable of executing
aerial movement.

``` text
Aircraft
├── identity
├── home Droneport
├── Aircraft Profile
└── operational availability
```

Within Loom, an Aircraft is permanently associated with a home Droneport
for the duration of the modeled operation.

``` text
Aircraft ──belongs to──► Droneport Fleet
```

An Aircraft performs local transportation between neighboring
Droneports. It does not execute the end-to-end Package Route.

``` text
Route   → Package / Transport scope
Mission → Aircraft / Fleet scope
```

## 6.2 Local Aircraft Operation

A **Local Aircraft Operation** is movement performed by an Aircraft
between its home Droneport and one neighboring Droneport connected
through a Corridor.

For an Aircraft belonging to Droneport $A$ and operating through
Corridor $AB$:

``` text
Droneport A
     │
     │ Lane AB
     ▼
Droneport B
     │
     │ Lane BA
     ▼
Droneport A
```

The Aircraft does not continue from $B$ to another Droneport as part of
the same Package Route.

## 6.3 Particle

A **Particle** is the dynamic representation of an Aircraft while it
participates in the continuous Lane-level kinematic model.

The distinction is:

``` text
Aircraft
    │
    │ represented dynamically as
    ▼
Particle
```

A Particle may be:

``` text
loaded  → carrying a Package
empty   → performing a Shadow return
```

`Aircraft` is the domain resource. `Particle` is the physical carrier
abstraction used by the Lane dynamics.

## 6.4 Aircraft Profile

An **Aircraft Profile** represents relatively stable physical and
operational characteristics of an Aircraft.

The current Loom model intentionally uses a compact kinematic and
operational proxy rather than an explicit battery or energy subsystem.

``` text
AircraftProfile
├── maximum operating distance / range proxy
├── minimum velocity
├── maximum velocity
├── maximum acceleration
└── payload constraints, when required
```

The model should not introduce battery resources, battery state,
charging resources, or battery-replacement resources unless a future
research question explicitly requires them.

Because an Aircraft is restricted to operations between neighboring
Droneports, network design and Aircraft assignment must ensure that the
required round-trip Mission is compatible with its maximum operating
distance.

Conceptually:

$$
d_{\mathrm{mission}} \leq d_{\max},
$$

where the Mission distance includes the loaded Delivery and empty Shadow
return.

------------------------------------------------------------------------

# 7. Package Transportation Taxonomy

## 7.1 Package Progression

A Package progresses through the network independently of the Aircraft
that perform its local deliveries.

For:

``` text
Route(P) = [Lane AB, Lane BC, Lane CD]
```

the Package progression is:

``` text
A ─────────► B ─────────► C ─────────► D
   Lane AB      Lane BC      Lane CD
```

At each intermediate Droneport, the Package may wait until the local
Fleet Manager can assign an Aircraft and the relevant airspace admission
mechanisms authorize the next traversal.

## 7.2 End-to-End Transport

End-to-end Transport is therefore composed of successive local
deliveries:

``` text
Package P

A ─────────► B ─────────► C
```

while Aircraft remain local:

``` text
Aircraft α, Fleet A:
A ─────► B ─────► A
 delivery  shadow

Aircraft β, Fleet B:
B ─────► C ─────► B
 delivery  shadow
```

This separation is canonical:

``` text
Package moves through the network.
Aircraft circulate from and back to their home Droneport.
```

------------------------------------------------------------------------

# 8. Mission and Operation Taxonomy

## 8.1 Mission

A **Mission** is the complete local operational assignment executed by
an Aircraft.

A canonical Loom Mission consists of:

1.  one loaded **Delivery** traversal; and
2.  one empty **Shadow** return traversal.

For an Aircraft belonging to Droneport $A$:

``` text
                       MISSION

             Delivery                  Shadow

Droneport A ───────────────► Droneport B ───────────────► Droneport A
               Lane AB                    Lane BA

             loaded                      empty
```

Therefore:

``` text
Mission = Delivery + Shadow
```

The Mission returns the Aircraft to its home Droneport.

## 8.2 Delivery

A **Delivery** is the loaded movement of an Aircraft from its home
Droneport to the neighboring Droneport.

``` text
Delivery
├── origin      = Droneport A
├── destination = Droneport B
├── lane        = Lane AB
└── payload     = Package
```

A completed Delivery advances the Package by one Lane along its Route.

## 8.3 Shadow

A **Shadow** is the empty return movement performed after a Delivery.

``` text
Shadow
├── origin      = Droneport B
├── destination = Droneport A
├── lane        = Lane BA
└── payload     = none
```

The Shadow does not advance the Package Route.

Its purpose is to restore the Aircraft to the Fleet Manager that owns
it.

## 8.4 Mission Lifecycle

A Mission may pass through operational phases such as:

``` text
ASSIGNED
   │
   ▼
LOADING
   │
   ▼
WAITING_DELIVERY_ADMISSION
   │
   ▼
DELIVERY
   │
   ▼
UNLOADING
   │
   ▼
WAITING_SHADOW_ADMISSION
   │
   ▼
SHADOW
   │
   ▼
COMPLETED
```

Only after `COMPLETED` does the Aircraft return to the available fleet
of its home Droneport.

## 8.5 Mission Profile

A **Mission Profile** describes the operational requirements of a
Mission.

``` text
MissionProfile
├── delivery distance
├── shadow distance
├── payload requirement
├── kinematic requirements
├── operational constraints
└── maximum-distance compatibility
```

Mission Profile describes **requirements of the operation**; Aircraft
Profile describes **capabilities of the Aircraft**.

## 8.6 Flight Plan

A **Flight Plan** describes the intended flight operation associated
with an Aircraft Mission.

It is distinct from the Package Route:

``` text
Package Route
    └── end-to-end sequence of Lanes

Aircraft Flight Plan
    └── local Mission movement
        ├── Delivery Lane
        └── Shadow Lane
```

## 8.7 Operational Intent

An **Operational Intent** describes the intended spatiotemporal use of
airspace associated with an Aircraft operation.

``` text
Mission
   │
   ▼
Flight Planning
   │
   ▼
Operational Intent
```

Its exact representation depends on the UTM abstraction being modeled.

## 8.8 Feasibility

**Feasibility** is the compatibility between Mission requirements and
the capabilities and constraints of available resources.

``` text
Aircraft Capability ───────┐
                           │
Mission Profile ────────────┼──► Feasibility
                           │
Infrastructure ─────────────┤
                           │
Operational Constraints ───┘
```

For the current simplified Aircraft model, maximum operating distance is
an important feasibility proxy.

``` text
Feasibility ≠ Capacity
```

Capacity asks whether the managed airspace resource can accommodate the
traversal. Feasibility asks whether the assigned Aircraft can execute
the Mission.

------------------------------------------------------------------------

# 9. Admission, Authorization, and Permission Taxonomy

## 9.1 Principle

Loom distinguishes **fleet availability** from **airspace permission**.

A Package may be delayed independently by either resource:

``` text
Package
   │
   ▼
Fleet Manager
   │
   │ Aircraft available?
   ▼
Aircraft Assignment
   │
   ▼
Corridor / Lane Admission
   │
   │ airspace access available?
   ▼
Traversal
```

Therefore:

``` text
Aircraft availability ≠ Lane admission
```

and:

``` text
Fleet Manager ≠ Airspace Admission Controller
```

## 9.2 Fleet Assignment

**Fleet Assignment** is the Droneport decision that binds an available
Aircraft to a waiting Package.

The Fleet Manager answers:

> Is there an Aircraft at this Droneport that may be committed to this
> Package?

Assignment consumes local fleet availability but does not grant
permission to enter the airspace.

## 9.3 Corridor Admission

**Corridor Admission** is the higher-level directional permission
mechanism associated with a Corridor.

The Corridor contains two opposing Lanes whose traffic is operationally
coupled by round-trip Missions. Corridor Admission may therefore
regulate which pending traversals are authorized to proceed toward
Lane-level admission.

``` text
                  Corridor AB
                      │
               Corridor Admission
                ┌─────┴─────┐
                ▼           ▼
             Lane AB      Lane BA
```

Corridor Admission answers a policy-level question such as:

> Which directional traversal is currently permitted to request access
> to the Corridor's Lane resources?

This mechanism may account for directional demand imbalance, Corridor
state, priority, or other balancing policies.

## 9.4 Lane Admission

**Lane Admission** is the immediate access-control mechanism associated
with an individual Lane.

A traversal authorized at Corridor level is not necessarily able to
enter the Lane immediately.

The Lane independently verifies whether its physical and operational
admission conditions are satisfied.

``` text
Corridor Authorization
        │
        ▼
Lane Admission Queue
        │
        ▼
Lane Admission Condition
        │
    ┌───┴────┐
    ▼        ▼
 admitted    wait
```

For the current model, Lane Admission is governed by the available
longitudinal admission space relative to the spacing required by the
Lane's current capacity reserve.

Thus:

``` text
Corridor Admission
    = higher-level directional permission

Lane Admission
    = local physical access permission
```

## 9.5 Admission Control

**Admission Control** is the general responsibility governing whether a
requested traversal may enter a managed airspace resource.

Within Loom it is decomposed hierarchically:

``` text
Admission Control
│
├── Corridor Admission
│   └── directional / balancing permission
│
└── Lane Admission
    └── physical / spatial access permission
```

This decomposition preserves the distinction between Corridor-level
traffic coordination and Lane-level physical occupancy constraints.

## 9.6 Permission

A **Permission** is an operational decision allowing a requested action
to proceed under specified conditions.

Permissions should be associated with the resource whose use they
govern.

Examples:

``` text
Fleet assignment permission → Droneport / Fleet Manager
Corridor permission         → Corridor Admission
Lane-entry permission       → Lane Admission
```

Permission is therefore not a global property of the Aircraft.

An Aircraft may simultaneously be:

``` text
assigned to a Package
authorized by the Corridor
waiting for Lane admission
```

These are distinct operational states.

## 9.7 Authorization

**Authorization** is a broader decision that permits an operation or
traversal under specified operational conditions.

Within Loom, authorization may depend on:

``` text
Demand
Capacity
Priority
Feasibility
Operational State
Safety Constraints
```

The exact authorization policy is Model-specific.

## 9.8 Scheduling

**Scheduling** determines when and in what order competing operations
receive access to resources.

Possible policies include:

``` text
FCFS
priority scheduling
multiple priority queues
deferred authorization
```

Scheduling is distinct from admission:

``` text
Scheduling → ordering
Admission  → permission to enter
```

------------------------------------------------------------------------

# 10. Capacity and Demand Taxonomy

## 10.1 Demand

**Demand** is the set of requested transportation operations competing
for logistics and airspace resources.

Depending on abstraction level, demand may be represented through:

``` text
Packages
Logistics Requests
Missions
Lane admission requests
origin-destination flows
```

## 10.2 Package-Demand Pressure

**Package-Demand Pressure** at Droneport $v$ is the accumulation of
accepted Packages waiting for Aircraft assignment.

If $\mathcal{D}_v(t)$ is the waiting set,

$$
D_v(t)=|\mathcal{D}_v(t)|.
$$

This is a Droneport/Fleet-side quantity.

## 10.3 Fleet-Arrival Pressure

**Fleet-Arrival Pressure** represents the need for additional Aircraft
availability at a Droneport.

It is conceptually distinct from Package-Demand Pressure:

``` text
Package-Demand Pressure
    = Packages waiting to leave

Fleet-Arrival Pressure
    = need for Aircraft availability
```

## 10.4 Capacity

**Capacity** is the amount of traffic that a managed airspace resource
can safely accommodate under specified conditions.

Capacity may be defined for:

``` text
Lane
Corridor
Droneport service process
```

Lane Capacity and Corridor Capacity are not automatically equivalent.

## 10.5 Physical Lane Capacity

**Physical Lane Capacity** is the upper occupancy bound imposed by Lane
length and the minimum admissible longitudinal separation.

For Lane $\ell$:

$$
C_{\ell}
=
\left\lfloor
\frac{l_{\ell}}{d_{\min}}
\right\rfloor.
$$

## 10.6 Capacity Reserve

The **Capacity Reserve** $R_{\ell}$ is the fraction of Lane physical
capacity withheld from operation through the Lane's separation regime.

``` text
R_l = 0
    → minimum physical separation regime

R_l ↑
    → larger operational separation
    → lower admission density
```

The reserve controls the Lane's throughput-latency operating point.

## 10.7 Operational Lane Capacity

**Operational Lane Capacity** is the capacity exposed under the current
reserve:

$$
C_{\ell}^{op}(R_{\ell})
=
\left\lfloor
(1-R_{\ell})
\frac{l_{\ell}}{d_{\min}}
\right\rfloor.
$$

## 10.8 Demand-Capacity Balancing

**Demand-Capacity Balancing (DCB)** coordinates requested traffic with
available capacity.

Tang, Xu, and Inalhan separate U-space DCM into interacting demand,
airspace-configuration/capacity, and DCB threads \[3\].

Conceptually:

$$
D_e(t)\leq C_e(t).
$$

For Loom, $e$ may represent a Lane or another managed airspace resource.

## 10.9 Dynamic Capacity Management

**Dynamic Capacity Management (DCM)** adapts or allocates available
airspace capacity in response to changing traffic and operating
conditions \[3\].

``` text
Demand
   │
   ▼
Demand-Capacity Balancing
   ▲
   │
Capacity
```

## 10.10 Airspace Configuration

An **Airspace Configuration** is the operational organization of managed
airspace.

``` text
AirspaceConfiguration
├── active Corridors
├── active Lanes
├── Lane operating regimes
├── capacity allocation
├── restrictions
└── unavailable resources
```

Infrastructure and configuration are distinct:

``` text
Infrastructure
     │
     │ configured as
     ▼
Airspace Configuration
```

## 10.11 Dynamic Airspace Configuration

**Dynamic Airspace Configuration (DAC)** is the adaptation of Airspace
Configuration in response to changing system conditions.

``` text
Demand ────────────┐
Capacity ──────────┤
Operational State ─┼──► DAC ──► Airspace Configuration
Constraints ───────┤
Safety ────────────┘
```

``` text
DAC → changes airspace organization
DCM → manages available capacity
DCB → reconciles demand and capacity
```

------------------------------------------------------------------------

# 11. Performance Taxonomy

## 11.1 Throughput

**Throughput** is the realized rate at which particles are admitted to
or complete service through a managed resource.

For Lane $\ell$ over $[t_0,t_1]$:

$$
K_{\ell}
=
\frac{N_{\ell}^{adm}(t_0,t_1)}
{t_1-t_0}.
$$

## 11.2 Latency

**Latency** is the time required to complete a defined service stage.

Loom should qualify the latency whenever ambiguity is possible:

``` text
assignment latency
admission latency
Lane traversal latency
Mission latency
Transport latency
```

## 11.3 Throughput--Latency Trade-off

Within the Lane model, $R_{\ell}$ controls a throughput-latency
trade-off.

Increasing reserve increases longitudinal spacing and tends to reduce
admission throughput while providing admitted particles with greater
freedom to approach their kinematically feasible trajectories.

## 11.4 Quality of Service

**Quality of Service (QoS)** is the joint service outcome produced by
the interaction of demand, Fleet availability, admission, capacity
regime, priority, and realized movement.

In the current model, two independent reserves are especially important:

``` text
F_min → Fleet-side reserve
R_l   → Lane-side capacity reserve
```

A Package may wait because either reserve becomes binding.

------------------------------------------------------------------------

# 12. Safety and Risk Taxonomy

## 12.1 Operational Risk

**Operational Risk** is risk introduced by performing an operation
within its intended operational environment.

## 12.2 Ground Risk

**Ground Risk** concerns harm to third parties on the ground resulting
from an Aircraft operation.

## 12.3 Air Risk

**Air Risk** concerns collision risk involving the Aircraft and other
airspace users.

## 12.4 Safety Constraint

A **Safety Constraint** restricts admissible operations, behaviors, or
configurations.

Examples include:

``` text
minimum longitudinal separation
maximum velocity
Lane admission spacing
Corridor restrictions
geometric restrictions
```

Safety constraints may influence Capacity, Admission, Feasibility, and
Aircraft behavior.

## 12.5 Minimum Longitudinal Separation

The **Minimum Longitudinal Separation** $d(v)$ is the kinematic lower
bound that a following Particle must preserve from its immediate leader:

$$
d(v)
=
v t_{\mathrm{react}}
+
\frac{v^2}{2a_{\max}}.
$$

A Lane may impose an additional separation gain $\beta_{\ell}\geq1$:

$$
d_{\beta}(v)=\beta_{\ell}d(v).
$$

The physical lower bound belongs to the Particle interaction model; the
gain belongs to the Lane operating regime.

------------------------------------------------------------------------

# 13. Modeling Taxonomy

## 13.1 Entity

An **Entity** is an identifiable concept that exists in the modeled
domain.

Examples:

``` text
Aircraft
Droneport
Corridor
Lane
Package
Mission
```

``` text
Entity ≠ Node
Entity ≠ Artifact
```

## 13.2 Entity Identity

**Entity Identity** uniquely distinguishes one Entity instance from
another and remains stable while its State evolves.

## 13.3 State

A **State** is information describing some aspect of the modeled system
within a simulation context.

Examples:

``` text
AircraftState
DroneportState
FleetState
CorridorState
LaneState
MissionState
PackageState
DemandState
ConfigurationState
```

State contains data rather than the behavior responsible for
transforming it.

## 13.4 Entity State

An **Entity State** describes a particular Entity.

``` text
Aircraft AC-001
      │
      ▼
AircraftState
```

An Entity may have multiple States when separate concerns require
independent representations.

## 13.5 Aggregate State

An **Aggregate State** represents information concerning multiple domain
instances.

``` text
AircraftStates
├── AircraftState<AC-001>
├── AircraftState<AC-002>
└── AircraftState<AC-003>
```

## 13.6 Physical State

A **Physical State** describes physical properties that evolve during
simulation.

``` text
position
velocity
acceleration
heading
```

## 13.7 Operational State

An **Operational State** describes operational status rather than
physical configuration.

``` text
mission phase
package location
fleet availability
queue membership
corridor authorization
lane admission status
```

## 13.8 Reference State

A **Reference State** describes a target, command, or desired condition
consumed by another Model.

``` text
ReferenceVelocity
ReferenceTrajectory
TargetPosition
```

## 13.9 Derived State

A **Derived State** is produced from other States through a Model.

``` text
State A ──┐
          ├──► Model ──► Derived State
State B ──┘
```

## 13.10 Collection

A **Collection** groups multiple values sharing a common semantic type.

``` text
Collection[AircraftState]
Collection[PackageState]
Collection[MissionState]
```

A Collection may serve as a computational boundary while preserving
individual Entity identities.

## 13.11 Model

A **Model** defines a transformation that produces State from a set of
inputs:

$$
y=f(x_1,x_2,\ldots,x_n).
$$

For temporal evolution:

$$
x_{t+\Delta t}=f(x_t,u_t,e_t,\Delta t).
$$

A Model describes behavior or transformation. It does not represent the
Entity itself.

## 13.12 Dynamic Model

A **Dynamic Model** produces State whose value evolves with simulation
time.

``` text
State(t)
   │
   ▼
Dynamic Model
   │
   ▼
State(t + Δt)
```

## 13.13 Constraint

A **Constraint** restricts the admissible behavior or output of a Model.

Examples:

``` text
maximum operating distance
maximum velocity
minimum separation
Lane capacity
Corridor permission
geometric boundary
safety requirement
```

------------------------------------------------------------------------

# 14. Computational Taxonomy

The computational layer is provided primarily by Reed. Loom maps
modeling abstractions onto Reed rather than redefining Reed's execution
semantics.

## 14.1 Artifact

An **Artifact** is Reed's computational representation of information
participating in a dependency graph.

``` text
State ─────────► Artifact
```

State is a modeling concept; Artifact is a computational concept.

## 14.2 Node

A **Node** is Reed's computational representation of a transformation.

``` text
Model ─────────► Node
```

Model is a modeling concept; Node is a computational concept.

A Node does not represent a domain Entity.

## 14.3 Flow

A **Flow** is Reed's representation of a computational dependency
structure composed of Nodes and Artifacts.

Within Loom, a Flow may implement a composition of Models.

## 14.4 Dependency

A **Dependency** expresses that a Model requires information represented
or produced elsewhere.

``` text
Modeling level:       State A ──► Model B
Computational level:  Artifact A ──► Node B
```

## 14.5 Producer

A **Producer** is the Node responsible for producing an Artifact.

Under Reed's current semantics, Loom assumes a unique producer for each
Artifact in the computational graph.

------------------------------------------------------------------------

# 15. Temporal Taxonomy

## 15.1 Simulation Time

**Simulation Time** is the logical time of the modeled system and is
independent of wall-clock execution time.

## 15.2 Simulation Instant

A **Simulation Instant** is a point on the simulation timeline:

$$
t_k.
$$

## 15.3 Time Step

A **Time Step** is the simulated temporal interval:

$$
\Delta t_k=t_{k+1}-t_k.
$$

## 15.4 Simulation Step

A **Simulation Step** advances the modeled system from one Simulation
Instant to another.

``` text
S(t_k)
  │
  ▼
computation
  │
  ▼
S(t_{k+1})
```

A Simulation Step is a Loom concept and is not synonymous with a Reed
Node execution or propagation wave.

## 15.5 Snapshot

A **Snapshot** is a temporally consistent representation of simulation
State associated with a Simulation Instant.

Models participating in the same temporal transition should observe a
consistent input Snapshot.

## 15.6 Temporal Context

A **Temporal Context** represents information about the current
simulation transition.

It may contain:

``` text
simulation time
previous time
Δt
step index
```

Its exact computational representation remains an implementation
decision.

## 15.7 Temporal Transition

A **Temporal Transition** transforms State associated with one
Simulation Instant into State associated with another:

$$
S(t_k)\rightarrow S(t_{k+1}).
$$

Temporal transitions must not be confused with structural dependencies
in a Flow.

------------------------------------------------------------------------

# 16. Canonical Structural Relationships

## 16.1 Infrastructure and Routing

``` text
                    AIRSPACE NETWORK

Droneport A ═══════ Corridor AB ═══════ Droneport B
                         │
                  ┌──────┴──────┐
                  ▼             ▼
               Lane AB       Lane BA
                A → B          B → A


Routing graph:

V = Droneports
E = Lanes
```

## 16.2 Droneport and Fleet

``` text
DRONEPORT A
│
├── Package Queues
│   ├── High Priority
│   └── Normal Priority
│
└── Fleet Manager
    └── Fleet A
        ├── Aircraft A-01
        ├── Aircraft A-02
        └── Aircraft A-03
```

## 16.3 Package Transport

``` text
LOGISTICS REQUEST
       │
       ▼
   TRANSPORT
       │
       ▼
     ROUTE
       │
       ▼
 ordered sequence
    of LANES
       │
       ▼
    PACKAGE
 progresses through
    DRONEPORTS
```

## 16.4 Aircraft Mission

``` text
                    MISSION

              ┌──────────────┐
              │              │
              ▼              ▼
          DELIVERY         SHADOW
          loaded           empty
              │              │
              ▼              ▼
           Lane AB         Lane BA

              A ──► B ──► A
```

## 16.5 Multi-Hop Package Transport

``` text
PACKAGE P

A ─────────────► B ─────────────► C
     Lane AB          Lane BC


Aircraft α belongs to Fleet A:

A ─────────────► B
    Delivery

A ◄───────────── B
     Shadow


Aircraft β belongs to Fleet B:

                  B ─────────────► C
                      Delivery

                  B ◄───────────── C
                       Shadow
```

## 16.6 Resource-Gating Structure

``` text
                         PACKAGE
                            │
                            ▼
                    Droneport Queue
                            │
                            ▼
                      Fleet Manager
                            │
                 Aircraft available?
                            │
                            ▼
                   Aircraft Assignment
                            │
                            ▼
                   Corridor Admission
                            │
                 direction permitted?
                            │
                            ▼
                     Lane Admission
                            │
                   space available?
                            │
                            ▼
                         DELIVERY
                            │
                            ▼
                       UNLOADING
                            │
                            ▼
                     Shadow Admission
                            │
                            ▼
                          SHADOW
                            │
                            ▼
                  Home Fleet Available
```

This structure exposes two independent classes of resource constraint:

``` text
Fleet-side:
    Aircraft availability

Airspace-side:
    Corridor permission
    Lane admission
```

## 16.7 Dynamic Adaptation

``` text
Demand ────────────┐
Capacity ──────────┤
Operational State ─┼──► Dynamic Airspace Configuration
Safety ────────────┘
                            │
                            ▼
                  Airspace Configuration
```

------------------------------------------------------------------------

# 17. Domain--Modeling--Computation Boundary

The domain taxonomy does not determine Loom's computational
decomposition.

``` text
DOMAIN                      MODELING

Aircraft          ───────► AircraftState
                           AircraftDynamics

Droneport         ───────► DroneportState
                           FleetState
                           FleetManagementModel

Corridor          ───────► CorridorState
                           CorridorAdmissionModel

Lane              ───────► LaneState
                           LaneAdmissionModel
                           LaneDynamics

Package           ───────► PackageState
                           PackageProgressionModel

Mission           ───────► MissionState
                           MissionModel

Demand            ───────► DemandState
                           DemandModel

Airspace
Configuration     ───────► ConfigurationState
                           ConfigurationModel
```

Only after the modeling decomposition is defined are these concepts
mapped to Reed:

``` text
State ───────────► Artifact
Model ───────────► Node
Composition ─────► Flow
```

Therefore:

> **Domain taxonomy** defines what the modeled system means.
>
> **Loom modeling** defines how that system is represented and
> transformed.
>
> **Reed** defines how those representations are computationally
> executed.
>
> **Temporal semantics** define how successive simulation states relate
> across simulation time.

------------------------------------------------------------------------

# 18. Canonical Mapping

  Conceptual role      Loom                Reed
  -------------------- ------------------- --------------------------------
  Domain object        Entity              ---
  System information   State               Artifact
  Transformation       Model               Node
  Composition          Model composition   Flow
  Requirement          Dependency          Dependency
  Multiple values      Collection          Artifact containing collection

``` text
DOMAIN                  MODELING                 COMPUTATION

Entity ───────────────► State ─────────────────► Artifact
                           ▲
                           │
                        Model ──────────────────► Node
                           │
                           │ composition
                           ▼
                         Models ────────────────► Flow
```

------------------------------------------------------------------------

# 19. Canonical Terminology Rules

  Use                  Avoid as synonym
  -------------------- ----------------------------------------
  Entity               Node
  State                Entity
  Model                Node, when discussing domain semantics
  Artifact             State, when discussing Reed internals
  Simulation Step      Node execution
  Simulation Time      Wall-clock time
  Collection           Entity group
  Profile              Dynamic State
  Transport            Aircraft Mission
  Route                Aircraft Mission
  Route                Sequence of Corridors
  Lane                 Leg
  Lane                 Corridor
  Corridor             Directed graph edge
  Mission              End-to-End Transport
  Delivery             Complete Mission
  Shadow               Package movement
  Fleet                Aircraft currently at the Droneport
  Fleet membership     Physical location
  Fleet Assignment     Lane Admission
  Corridor Admission   Lane Admission
  Capacity             Feasibility
  DAC                  DCM
  Infrastructure       Airspace Configuration
  Battery State        Aircraft range proxy

The following distinctions are especially important:

``` text
Droneport
    = logistics node
    + package-handling node
    + Fleet Manager

Fleet
    = Aircraft associated with one Droneport

Aircraft
    = local mobile resource belonging to a Droneport Fleet

Corridor
    = structural bidirectional connection between neighboring Droneports

Lane
    = directed traffic channel inside a Corridor
    = directed edge of the routing graph

Route
    = ordered sequence of Lanes followed by a Package

Transport
    = end-to-end movement of a Package

Mission
    = local round-trip operational cycle executed by an Aircraft

Delivery
    = loaded outbound traversal

Shadow
    = empty return traversal

Fleet Assignment
    = allocation of a local Aircraft to a Package

Corridor Admission
    = higher-level permission governing directional access

Lane Admission
    = local physical permission to enter a Lane

Capacity Reserve R
    = Lane-side operational reserve

Fleet Availability Floor F_min
    = Droneport/Fleet-side operational reserve
```

Loom does **not** use `Leg` as a canonical concept.

------------------------------------------------------------------------

# 20. Canonical Operational Example

Consider three Droneports:

``` text
A ⇄ B ⇄ C
```

Their airspace infrastructure is:

``` text
Corridor AB
├── Lane AB
└── Lane BA

Corridor BC
├── Lane BC
└── Lane CB
```

Aircraft are associated with Droneport Fleets:

``` text
Droneport A
└── Fleet A
    └── Aircraft α

Droneport B
└── Fleet B
    └── Aircraft β
```

A Package $P$ must be transported from $A$ to $C$.

Its Route is:

``` text
Route(P) = [Lane AB, Lane BC]
```

At Droneport $A$:

``` text
Package P
   │
   ▼
Demand Queue A
   │
   ▼
Fleet Manager A
   │
   └── assigns Aircraft α
             │
             ▼
      Corridor AB Admission
             │
             ▼
        Lane AB Admission
             │
             ▼
        Delivery A → B
```

After Delivery:

``` text
Package P @ B
Aircraft α @ B
```

These two objects now follow different operational processes.

The Package becomes available for forwarding by Droneport $B$:

``` text
Package P @ B
   │
   ▼
Demand Queue B
   │
   ▼
Fleet Manager B
   │
   └── assigns Aircraft β
             │
             ▼
        Delivery B → C
```

Aircraft $\alpha$ remains associated with Fleet $A$:

``` text
Aircraft α @ B
   │
   ▼
Lane BA Admission
   │
   ▼
Shadow B → A
   │
   ▼
Fleet A Available
```

Aircraft $\beta$ similarly returns to Fleet $B$ after delivering the
Package to $C$:

``` text
Aircraft β @ C
   │
   ▼
Shadow C → B
   │
   ▼
Fleet B Available
```

The complete behavior is therefore:

``` text
PACKAGE P

A ─────────────► B ─────────────► C
      α                    β


AIRCRAFT α — Fleet A

A ─────────────► B
    Delivery

A ◄───────────── B
     Shadow


AIRCRAFT β — Fleet B

                  B ─────────────► C
                      Delivery

                  B ◄───────────── C
                       Shadow
```

The Package has network-wide mobility.

The Aircraft has local Corridor mobility and persistent Fleet
association.

------------------------------------------------------------------------

# 21. Core Domain Invariants

The following invariants should be treated as canonical unless
explicitly revised by the Loom model.

1.  **A Route belongs to Package/Transport progression, not to an
    Aircraft.**

2.  **A Route is an ordered sequence of directed Lanes.**

3.  **A Corridor connects two neighboring Droneports and contains two
    opposing directional Lanes.**

4.  **A Lane is the directed edge of the aerial logistics network.**

5.  **Loom does not use `Leg` as a canonical domain concept.**

6.  **Every Aircraft is associated with a home Droneport and its Fleet
    Manager.**

7.  **Fleet membership does not change when an Aircraft reaches the
    neighboring Droneport.**

8.  **An Aircraft operates locally between neighboring Droneports rather
    than following an end-to-end Package Route.**

9.  **A Mission consists of one loaded Delivery followed by one empty
    Shadow return.**

10. **A completed Delivery advances the Package but does not complete
    the Aircraft Mission.**

11. **A completed Shadow returns the Aircraft to the available fleet of
    its home Droneport.**

12. **Fleet Assignment and Airspace Admission are independent resource
    constraints.**

13. **Corridor Admission and Lane Admission are distinct permissions.**

14. **Corridor Admission governs higher-level directional access; Lane
    Admission governs immediate physical access to a directed Lane.**

15. **A Corridor-level authorization does not imply immediate Lane
    entry.**

16. **Lane Admission depends on the Lane's own state and admission
    condition.**

17. **The Lane capacity reserve $R_{\ell}$ and Droneport fleet reserve
    $F_{\min}$ are independent control variables.**

18. **Aircraft energy is not modeled through an explicit battery
    subsystem in the current taxonomy.**

19. **Aircraft operational reach is represented through a
    maximum-distance/range proxy.**

20. **The Aircraft Profile, Mission requirements, and Corridor geometry
    must remain compatible with this maximum-distance constraint.**

------------------------------------------------------------------------

# 22. References

## \[1\] Colin, Mathieu, and Nakechbandi --- New Open Logistics Interconnection

**Authors:** Jean-Yves Colin, Hervé Mathieu, and Moustafa Nakechbandi.\
**Title:** *A Proposal for an Open Logistics Interconnection Reference
Model for a Physical Internet*.\
**Venue:** 2016 3rd International Conference on Logistics Operations
Management (GOL).\
**Year:** 2016.\
**DOI:** 10.1109/GOL.2016.7731719.\
**Preprint:** arXiv:1904.05069.

**Relevance to Loom.**\
The paper proposes the New Open Logistics Interconnection (NOLI)
reference model for the Physical Internet, drawing inspiration from
layered communication-network architectures. Loom uses it only as a
conceptual reference for separating responsibilities such as
Product/Freight, Container/Cargo Unit, Order/Request, Transport,
Network, Link, and Physical Handling. The Loom taxonomy does not claim
protocol-level compatibility with NOLI.

**Abstract summary.**\
The work introduces NOLI and compares it with OSI, TCP/IP, and earlier
Physical Internet reference models. Its central objective is to organize
logistics-network responsibilities into a layered reference model while
preserving distinctions among physical objects and logistics services.

------------------------------------------------------------------------

## \[2\] Schweiger and Preis --- Vertiport Design and Operations

**Authors:** Karolin Schweiger and Lukas Preis.\
**Title:** *Urban Air Mobility: Systematic Review of Scientific
Publications and Regulations for Vertiport Design and Operations*.\
**Journal:** *Drones*.\
**Volume:** 6.\
**Issue:** 7.\
**Article:** 179.\
**Year:** 2022.\
**DOI:** 10.3390/drones6070179.

**Relevance to Loom.**\
The review supports the distinction between aerial ground infrastructure
and airborne operations and documents the breadth of concerns associated
with UAM ground infrastructure, including network design, throughput,
capacity, airspace operations, ground operations, safety, and
regulation. Loom uses `Droneport` as a more specific domain convention
for unmanned aerial logistics.

**Abstract summary.**\
The paper systematically reviews scientific and regulatory literature
concerning UAM ground infrastructure. It identifies major research areas
including airspace operation, design, location and network structure,
throughput and capacity, ground operations, safety, regulation, weather,
noise, and security, and discusses the increasing convergence of
terminology around `vertiport`.

------------------------------------------------------------------------

## \[3\] Tang, Xu, and Inalhan --- Dynamic Capacity Management in U-Space

**Authors:** Yiwen Tang, Yan Xu, and Gokhan Inalhan.\
**Title:** *An Integrated Approach for On-Demand Dynamic Capacity
Management Service in U-Space*.\
**Journal:** *IEEE Transactions on Aerospace and Electronic Systems*.\
**Volume:** 58.\
**Issue:** 5.\
**Pages:** 4180--4195.\
**Year:** 2022.\
**DOI:** 10.1109/TAES.2022.3159317.

**Relevance to Loom.**\
This work provides a useful scientific basis for Loom's separation among
Demand, Capacity, Airspace Configuration, and Demand-Capacity Balancing.
In particular, it treats flight planning as the demand-producing thread,
airspace configuration as the capacity-producing thread, and DCB as the
mechanism coordinating them.

**Abstract summary.**\
The paper presents an integrated on-demand Dynamic Capacity Management
approach for U-space composed of three interacting threads: flight
planning, airspace configuration, and demand-capacity balancing. The
framework dynamically coordinates traffic demand, trajectory
alternatives, capacity distribution, and airspace configuration.

------------------------------------------------------------------------

## \[4\] He, Li, Mo, Sun, and Qin --- Urban Drone Air-Corridor Planning

**Authors:** Xinyu He, Lishuai Li, Yanfang Mo, Zhankun Sun, and S. Joe
Qin.\
**Title:** *Air Corridor Planning for Urban Drone Delivery: Complexity
Analysis and Comparison via Multi-Commodity Network Flow and Graph
Search*.\
**Journal:** *Transportation Research Part E: Logistics and
Transportation Review*.\
**Volume:** 193.\
**Article:** 103859.\
**Year:** 2025.\
**DOI:** 10.1016/j.tre.2024.103859.

**Relevance to Loom.**\
The paper supports the representation of urban drone-delivery
infrastructure as a structured network of air corridors and the use of
network-flow and graph-search concepts for network planning and routing.
Loom further specializes this idea by representing each bidirectional
Corridor as two directed Lanes and defining Routes directly over those
Lanes.

**Abstract summary.**\
The study investigates city-scale air-corridor planning for urban drone
delivery. It formulates the problem using a minimum-cost Multi-Commodity
Network Flow model, analyzes its computational complexity, and compares
optimization-based solutions with multi-path graph-search methods in
realistic three-dimensional urban scenarios.

------------------------------------------------------------------------

# 23. Reference Notes

-   Citations in Loom documentation should use numeric notation such as
    `[1]`, `[2]`, or `[1,3,4]`.
-   References should be numbered in order of first conceptual use
    unless a project-wide bibliography establishes another ordering.
-   Full bibliographic metadata should be retained in this document so
    the taxonomy remains independently auditable.
-   Abstracts should normally be summarized rather than reproduced
    verbatim. Full abstracts should only be included when their complete
    wording is materially useful.
-   The NOLI mapping is a **conceptual responsibility model**, not a
    direct protocol implementation \[1\].
-   `Droneport` is a **Loom canonical domain term**. The broader
    ground-infrastructure literature commonly uses `vertiport` in UAM
    contexts \[2\].
-   `Droneport` has a stronger meaning in Loom than a simple endpoint:
    it is also the **Fleet Manager** responsible for its associated
    Aircraft.
-   Loom intentionally excludes explicit battery-resource modeling from
    the current abstraction. Aircraft operational reach is represented
    by a maximum-distance/range proxy.
-   `Corridor` is the bidirectional structural connection; `Lane` is the
    directed edge.
-   `Route` is an ordered sequence of Lanes associated with
    Package/Transport progression.
-   `Mission` is local to an Aircraft and consists of Delivery plus
    Shadow.
-   `Corridor Admission` and `Lane Admission` are intentionally
    distinct. The former governs higher-level directional permission;
    the latter governs immediate physical access to the Lane.
-   The separation among Demand, Capacity, Airspace Configuration, and
    DCB is consistent with the integrated U-space capacity-management
    formulation of Tang et al. \[3\].
-   Structured air-corridor network planning and graph-based routing are
    consistent with contemporary urban drone-delivery research \[4\].
