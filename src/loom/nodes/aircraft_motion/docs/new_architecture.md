# Flight Dynamics --- New Architecture

The Flight Dynamics module models how aircraft move inside Loom's
structured airspace. It takes the state of the world at time `t` and
produces the state of the world at time `t + Δt`, together with the
events that occurred in between.

The architecture is built around one principle:

> **Behavior may break operational rules; physics may not break physical
> constraints.**

A **pilot** decides what an aircraft attempts to do. A common **physical
pipeline** decides what actually happens. Compliant and non-compliant
aircraft differ only in their pilot. In controlled paired experiments,
this isolates pilot behavior as the treatment variable while the
physical model, initial conditions, and other experimental conditions
remain fixed.

At the highest level, one simulation step is:

``` text
                               WORLD  X(t)
                                   │
                        immutable snapshot of all aircraft
                                   │
           ┌───────────────────────┼───────────────────────┐
           ▼                       ▼                       ▼
        PILOT A                 PILOT B                 PILOT N
           │                       │                       │
           │     commanded acceleration a_cmd ∈ ℝ²         │
           └───────────────────────┼───────────────────────┘
                                   ▼
                     ┌───────────────────────────┐
                     │         ACTUATOR          │
                     │  (AircraftProfile limits) │
                     └─────────────┬─────────────┘
                                   │
                         applied acceleration a
                                   ▼
                     ┌───────────────────────────┐
                     │        KINEMATICS         │
                     └─────────────┬─────────────┘
                                   │
                          atomic world commit
                                   ▼
                               WORLD  X(t+Δt)
                                   │
                                   ▼
                     ┌───────────────────────────┐
                     │  WORLD EVENT DETECTION    │
                     │      (pairwise)           │
                     └─────────────┬─────────────┘
                                   │
                                   ▼
                                EVENTS
```

This document is the target architectural specification. The diagnosis
of the previous implementation, including the reproduced failures and
characterization probes, remains in
[`architecture.md`](architecture.md). The questions that remain open
are listed in Section 14.

------------------------------------------------------------------------

# 1. Design Principles

### Separation of responsibilities

Each component answers exactly one question.

**World**

> What is the state of every aircraft, pilot, lane and operational
> relationship at time `t`?

**Pilot**

> Given what I know about my situation, what acceleration do I want?

**Actuator**

> Which part of that acceleration can this aircraft physically produce?

**Kinematics**

> Given the applied acceleration, where is the aircraft after `Δt`?

**Event Detection**

> What actually happened between `t` and `t + Δt`?

A change in pilot behavior never requires a change in the actuator or
the kinematics. A different aircraft category changes its physical
profile or, if necessary, its propagation model.

### The lane is a reference, not a constraint

Aircraft move freely in the horizontal plane. A lane gives the pilot a
direction to follow and gives the analysis a frame in which to measure
offsets. It never restricts where an aircraft can physically go. An
aircraft may leave its lane, cross into the opposite lane, or leave the
corridor entirely if its pilot commands it and its profile allows it.

### Two relationships between aircraft

Aircraft are connected by two different networks, and the architecture
keeps them apart:

-   the **operational relationship** says whom an aircraft *follows*;
-   the **physical interaction** says whom an aircraft *must avoid*.

Section 3 describes both. Compliant traffic keeps them aligned;
non-compliance can decouple them.

### The world owns time

All pilots decide from the same snapshot of the world. No pilot ever
sees an aircraft that has already moved in the current step. All new
physical states and pilot states are committed together, and only then
are world events detected. The order in which aircraft are processed
therefore never influences the semantics of the result.

### The complete dynamic state is committed

For deterministic replay, `X(t)` contains all dynamic state needed to
compute the next step, not only position and velocity.

Conceptually:

``` text
X(t)
├── aircraft physical states
│   ├── position
│   ├── velocity
│   └── previous applied acceleration
│
├── pilot states
│   ├── mode
│   ├── active intruder
│   ├── avoidance side
│   └── other explicit behavioral memory
│
└── operational state
    ├── assigned lane
    └── assigned leader
```

Static geometry and immutable run configuration may live outside `X(t)`,
but anything mutable that affects the next step belongs to committed
simulation state.

### Determinism first

The baseline simulation is fully deterministic. Any stochastic component
receives its own random generator, keyed by persistent identity and
stochastic process rather than by execution order, so that two runs with
the same inputs and seeds are identical.

Conceptually:

``` text
random stream = f(run_seed, aircraft_id, stochastic_process_id)
```

This preserves random-number alignment even if aircraft evaluation is
reordered or later parallelized.

------------------------------------------------------------------------

# 2. Physical Model

## 2.1 The aircraft

The first aircraft class is a **multirotor**, represented as a planar
point mass. Its physical state, in global coordinates, is

``` text
p = (x, y)        position       [m]
v = (v_x, v_y)    velocity       [m/s]
a = (a_x, a_y)    acceleration   [m/s²]
```

A multirotor can hover, stop and move backward. Therefore `v_min = 0`,
and no direction of motion is physically forbidden.

This is deliberately a traffic-level abstraction. It does not model
rotor dynamics, attitude dynamics, thrust-vector dynamics, power
consumption, or aerodynamic states.

Higher-fidelity multirotor trajectory models for air-traffic-management
studies exist. For example, Chatterji (2020) models a multirotor UAM
aircraft as a point mass while also using thrust, thrust-vector angle,
and bank angle as control inputs. Loom deliberately
uses a simpler performance-envelope abstraction because its present
research question concerns traffic interactions, non-compliance, safety
propagation, and capacity.

## 2.2 The aircraft profile

What an aircraft can physically do is defined by its `AircraftProfile`,
and nowhere else:

``` text
AircraftProfile
├── max_speed                  [m/s]
├── max_forward_acceleration   [m/s²]
├── max_braking_acceleration   [m/s²]
├── max_lateral_acceleration   [m/s²]
└── max_jolt                   [m/s³]   optional, off by default
```

Pilots and the World never hard-code physical limits. An aircraft
category is represented by its physical profile within the scope of the
current point-mass model.

These values describe a **performance envelope**, not the physics of
rotors and thrust. That level of abstraction is appropriate for studying
traffic interactions and capacity.

`max_jolt` is retained because the capability already exists and may be
useful in later experiments. It is disabled in the baseline model.
Actuator lag, bandwidth, motor dynamics and other actuator dynamics are
outside the scope of this work.

------------------------------------------------------------------------

# 3. Lanes and Relationships

## 3.1 Lane

A lane is a straight, directed segment from `p₀` to `p₁`. It defines a
local frame:

``` text
                          ê  (cross-track)
                          ▲
                          │
      p₀ ●────────────────┼────────────────────► ● p₁      ŝ  (along-track)
                          │
                          │  e > 0 : left of the lane
                          │  e < 0 : right of the lane
```

``` text
ŝ = (p₁ − p₀) / ‖p₁ − p₀‖        ê = (−ŝ_y, ŝ_x)

s   = (p − p₀)·ŝ       along-track position
e   = (p − p₀)·ê       cross-track offset
v_s = v·ŝ              along-track speed
v_e = v·ê              cross-track speed
L   = ‖p₁ − p₀‖        lane length
```

These quantities are **observations** derived from the global state. An
offset `e ≠ 0` is not a physical error. Whether it is intentional,
non-compliant or unsafe is a question for behavior and for metrics.

## 3.2 Corridor

A corridor is a pair of opposite lanes, separated laterally by `w`:

``` text
                 Lane AB   ─────────────────────────────►
                                                              ▲
                                                              │ w
                                                              ▼
                 Lane BA   ◄─────────────────────────────
```

## 3.3 Operational relationship: the queue

When the World admits aircraft to a lane, it records their order and
assigns each aircraft its leader:

``` text
admission order in lane AB:   A, B, C, D

   A.assigned_leader = None
   B.assigned_leader = A
   C.assigned_leader = B
   D.assigned_leader = C

   A ◄── B ◄── C ◄── D
```

This relationship is set by the World. It is not rediscovered at each
step, and no pilot searches geometrically for its leader.

There is therefore **no leader-search cone** in the baseline
architecture.

The operational relationship changes only through explicit World
transitions. For example, if A arrives and leaves the active lane:

``` text
before:   A ◄── B ◄── C ◄── D

after:    B ◄── C ◄── D

          B.assigned_leader = None
          C.assigned_leader = B
          D.assigned_leader = C
```

A compliant pilot never overtakes. Therefore, for fully compliant
traffic, the operational order and the physical order remain aligned for
the mission.

Formally, when an aircraft leaves the operational queue, its direct
follower is assigned to the departing aircraft's leader:

``` text
X ◄── A ◄── B ◄── C        A leaves the queue

X ◄── B ◄── C              B.assigned_leader = A.assigned_leader   (= X)
```

The queue changes **only** through explicit operational events that
remove or reassign an aircraft, such as `Arrival`. It never changes
because of an aircraft's physical position. In particular, `LaneExit`
alone never modifies the queue. An aircraft that physically leaves its
lane, compliant or not, remains in the queue with its operational
relationships intact. This keeps the operational network independent of
the physical network (Section 3.5).

## 3.4 Physical interaction: proximity

Independently of the queue, every aircraft is surrounded by two circles
centered on itself:

``` text
                    . - ~ ~ ~ - .
                .'                 '.
              /      . - ~ - .       \
             ;     /           \      ;
             |    |      ●      |     |        ● aircraft
             ;     \           /      ;
              \      ' - _ - '       /         inner circle: r_collision
                '.                 .'          outer circle: r_conflict
                    ' - _ _ _ - '
```

  ----------------------------------------------------------------------------
  Circle                  Radius                       Meaning
  ----------------------- ---------------------------- -----------------------
  Conflict                `r_conflict`                 Any other aircraft
                                                       inside it *now* is an
                                                       intruder and may
                                                       trigger avoidance

  Collision               `r_collision < r_conflict`   Any other aircraft
                                                       reaching it means a
                                                       collision has occurred
  ----------------------------------------------------------------------------

The circles see **every** aircraft, whatever its lane, compliance status
or role in the queue.

The baseline conflict rule is deliberately **presence-based**:

``` text
distance(i, j) < r_conflict
        ↓
j is an intruder of i now
```

It does not predict a future closest point of approach.

More sophisticated predictive conflict-detection and resolution methods
are well established in the literature (e.g. Kuchar & Yang, 2000; van
den Berg et al., 2011), but they are intentionally outside the baseline
model.

## 3.5 Why two networks

The two relationships answer different questions and are allowed to
disagree:

``` text
OPERATIONAL RELATIONSHIP                 PHYSICAL INTERACTION
(fixed by the World)                     (evaluated every step)

   A ◄── B ◄── C ◄── D                   A ─────── C ─ B ───── D
                                                   ↑
                                            intruder of B
                                            (inside r_conflict)
```

Suppose C is non-compliant and overtakes B:

``` text
Operational order:   A → B → C
Physical order:      A → C → B
```

-   The World does not "fix" this state. It is exactly the
    non-compliance the research wants to observe.
-   B stays compliant and keeps following its assigned operational
    leader A.
-   B does not start following C merely because C moved ahead
    physically.
-   When C comes within `r_conflict` of B, B perceives C as a physical
    intruder and avoids it.

Propagation through the corridor is therefore the dynamics of the
mismatch between the operational network and the physical network.

------------------------------------------------------------------------

# 4. Pilot

## 4.1 Role

The pilot is the behavioral layer of an aircraft. It turns its situation
into a **commanded acceleration**:

``` text
                 own state
                 pilot state (mode, memory)
                 assigned lane
                 assigned leader state
                 aircraft inside r_conflict
                 aircraft profile / behavioral parameters
                 Δt
                            │
                            ▼
                     ┌─────────────┐
                     │    PILOT    │
                     └──────┬──────┘
                            │
             ┌──────────────┼──────────────┐
             ▼              ▼              ▼
   commanded acceleration  next pilot   decision metadata
        a_cmd ∈ ℝ²          state      (mode, intruder, reason)
```

A pilot may command any planar acceleration, including one that the
aircraft cannot produce. It never integrates motion and never modifies
the world.

The World supplies the Pilot with its assigned lane and assigned leader.
The Pilot does not infer either relationship from geometry.

## 4.2 Why the standalone Control layer is removed

The previous architecture separated behavior as:

``` text
Pilot
   │ desired velocity
   ▼
Control
   │ acceleration
   ▼
Actuator
```

The new architecture removes that mandatory layer:

``` text
Pilot
├── behavioral decision
├── longitudinal following
├── lane tracking
├── conflict avoidance
└── arrival
        │
        ▼
     a_cmd ∈ ℝ²
        │
        ▼
    Actuator
```

This is particularly natural for the Intelligent Driver Model (IDM),
because IDM is already an acceleration law. Converting its result into
an intermediate desired velocity only for another generic controller to
reconstruct acceleration would add an unnecessary abstraction.

Reusable control laws still exist. They are composed **inside** a Pilot.

This also gives non-compliant pilots room to implement different
behavioral architectures while preserving the same physical pipeline.

## 4.3 Compliant pilot

The `CompliantPilot` follows the operational rules. It is assembled from
reusable components:

``` text
                         COMPLIANT PILOT
      ┌──────────────┬──────────────┬──────────────┬────────────┐
      │              │              │              │            │
 Longitudinal      Lane          Conflict       Arrival     Pilot state
  Following      Tracking       Avoidance                  (NAVIGATE /
   (IDM)          (PD)                                   AVOID / RECOVER)
      │              │              │              │
      │  a_s         │  a_e         │  e_ref       │  v_des bound
      └──────┬───────┴──────────────┘              │
             │◄────────────────────────────────────┘
             ▼
    a_cmd = a_s·ŝ + a_e·ê
```

All its nominal guidance quantities are expressed in the frame of its
assigned lane.

### Longitudinal following

The longitudinal command comes from the **Intelligent Driver Model
(IDM)**, applied only to the assigned leader L.

The original IDM was introduced by Treiber, Hennecke, and Helbing (2000)
as a continuous microscopic car-following model.

``` text
v_s  = v·ŝ                   own along-track speed
v_Ls = v_L·ŝ                 leader along-track speed
Δs   = (p_L − p)·ŝ           along-track gap
Δv   = v_s − v_Ls            closing speed
```

The classical desired dynamic gap is:

``` text
s* = s₀ + v_s·T + v_s·Δv / (2·√(a·b))
```

and the classical IDM acceleration is:

``` text
a_s = a · [ 1 − (v_s / v_des)^δ − (s* / Δs)² ]
```

  Symbol    Meaning
  --------- -------------------------------------------
  `v_des`   desired speed
  `s₀`      minimum gap
  `T`       desired time headway
  `a`       maximum acceleration of the following law
  `b`       comfortable deceleration
  `δ`       acceleration exponent

Without an assigned leader, only the free-road term acts. The World
never substitutes a geometrically discovered aircraft as leader.

The exact IDM variant must be explicit. Albeaik et al. (2022) show that
the classical IDM can produce negative velocities under some conditions
and study modifications addressing these limitations.

In the baseline model, where jolt limiting is disabled, the compliant
longitudinal law must not numerically drive its own along-track velocity
below zero. If a suitable well-posed IDM variant has not yet been
selected, a baseline stepwise safeguard may be used:

``` text
a_s ≥ −v_s / Δt
```

This is a **behavioral constraint of the compliant following law**, not
a physical prohibition on reverse flight. A non-compliant or other Pilot
may deliberately command reverse motion.

Longitudinal following remains active in every compliant mode. Avoidance
changes the lateral motion; it does not give a compliant aircraft
permission to pass its assigned leader.

### Lane tracking

The lateral command keeps the aircraft near a lateral reference `e_ref`:

``` text
a_e = −k_p (e − e_ref) − k_d v_e
```

In nominal flight:

``` text
e_ref = 0
```

so the aircraft tracks the lane centerline.

For a normalized second-order model, critical damping gives:

``` text
k_d = 2√k_p
```

This relationship must only be used if the implemented lateral dynamics
have the corresponding normalized form. Otherwise the gains must be
derived from the actual model.

The simple PD law is the baseline. More sophisticated UAV path-following
laws remain possible extensions. Nelson et al. (2007), for example,
develop vector-field path following for straight and curved paths with
stability analysis and flight-test results.

### Conflict avoidance

Avoidance is triggered by **presence**.

If any aircraft is currently inside `r_conflict`, the Pilot treats it as
an intruder and shifts its lateral reference:

``` text
e_ref = σ · e_avoid,       σ ∈ {+1, −1}
```

The aircraft then moves laterally while its longitudinal following
remains active.

The exact rule for choosing `σ`, the value of `e_avoid`, and the
handling of multiple simultaneous intruders remain explicit modeling
decisions.

No CPA prediction is required by the baseline architecture.

### Arrival

As the aircraft approaches the end of the lane, the remaining distance:

``` text
d = L − s
```

may limit its desired speed according to a braking envelope:

``` text
v_des,eff = min(v_des, √(2·b·d))
```

under the assumptions of the baseline point-mass model.

Arrival is therefore a deliberate deceleration behavior, not a side
effect of position integration. The exact terminal tolerance and
removal/landing semantics remain explicit World/mission decisions.

### Modes

The compliant pilot has three baseline modes, stored in its pilot state:

``` text
                     intruder inside r_conflict
        ┌──────────┐ ─────────────────────────► ┌──────────┐
        │ NAVIGATE │                            │  AVOID   │
        └──────────┘                            └──────────┘
             ▲                                     │    ▲
             │                  no intruder inside │    │ intruder inside
             │                        r_conflict   │    │ r_conflict
             │                                     ▼    │
             │  back on lane:                   ┌──────────┐
             │  |e| ≤ e_tol and |v_e| ≤ v_e,tol │ RECOVER  │
             └───────────────────────────────── └──────────┘
```

  Mode       Longitudinal             Lateral reference
  ---------- ------------------------ ---------------------
  NAVIGATE   IDM on assigned leader   `e_ref = 0`
  AVOID      IDM on assigned leader   `e_ref = σ·e_avoid`
  RECOVER    IDM on assigned leader   `e_ref = 0`

`PilotState` is part of the committed World state. It may contain, for
example:

``` text
mode
active_intruder_id
avoidance_side
maneuver_start_time
```

and any other explicit behavioral memory required by the policy.

## 4.4 Non-compliant pilots

Non-compliance is a change of behavior, never a change of physics.

For **controlled treatment experiments**, the preferred construction
follows a minimal-difference principle:

``` text
π_non-compliant = π_compliant + Δπ
```

``` text
                           CompliantPilot
                                 │
       ┌───────────────┬─────────┴─────────┬──────────────────┐
       │               │                   │                  │
 SpeedingPilot   TailgatingPilot    OvertakingPilot   FailureToYieldPilot
       │               │                   │                  │
  higher v_des    smaller T, s₀     ignores assigned     does not avoid a
                                    leader, passes it    class of intruders
       │               │                   │                  │
       └───────────────┴─────────┬─────────┴──────────────────┘
                                 │
                     same Actuator, same Kinematics
```

The overtaking pilot, for example, may run its own maneuver while
reusing shared components where appropriate:

``` text
FOLLOW ──(leader too slow)──► LEAVE_LANE ──(offset reached)──► PASS
                                                                 │
FOLLOW ◄──(lane recaptured)── RETURN ◄──(ahead of leader)────────┘
```

The World does not change the operational queue merely because the
overtaking aircraft has changed physical order.

Because only `Δπ` differs in a controlled treatment, paired experiments
can isolate that behavioral intervention.

Pilots built without the minimal-difference rule---for example an
erratic, adversarial, or deliberately synthetic Pilot---remain useful
for exploratory stress tests, but they are not interpreted as clean
single-factor treatments.

------------------------------------------------------------------------

# 5. Actuator

The actuator turns the commanded acceleration into the acceleration the
aircraft actually applies. It uses only the aircraft profile. It knows
nothing about lanes, assigned leaders, modes or rules.

``` text
commanded acceleration a_cmd
            │
            ▼
   decompose in the motion frame
   t̂ = v/‖v‖ ,  n̂ ⊥ t̂
            │
     ┌──────┴──────┐
     ▼             ▼
 along-track    lateral
    a_t           a_n
     │             │
 clip to        clip to
 [−a_brake,    |a_n| ≤ a_lat
  +a_forward]      │
     └──────┬──────┘
            ▼
   optional jolt limit
   ‖a − a_prev‖ ≤ j_max·Δt
      (off by default)
            │
            ▼
   speed limit
   ‖v + a·Δt‖ ≤ max_speed
            │
            ▼
   applied acceleration a
```

-   Braking and lateral maneuvering have **independent** limits, so a
    lateral maneuver does not automatically reduce braking authority in
    the baseline point-mass envelope.
-   The motion frame is used because "forward" and "sideways" are
    properties of how the aircraft is moving, not of the lane.
-   Near zero speed the direction of motion is undefined, and a
    deterministic fallback frame is used, for example the commanded
    direction or a stored previous heading.
-   Jolt limiting is retained as an optional capability but is
    **disabled in the baseline architecture**.
-   If jolt limiting is enabled in a future experiment, the previous
    applied acceleration is part of committed state and behavioral
    guarantees that assume instantaneous acceleration changes must be
    revalidated.
-   The speed limit is enforced here, by bounding the applied
    acceleration so that the next velocity satisfies
    `‖v + a·Δt‖ ≤ max_speed`. Because the limit acts on the
    acceleration, the position and velocity computed by Kinematics
    remain mutually consistent.
-   Actuator lag and bandwidth dynamics are outside the scope of this
    model.

------------------------------------------------------------------------

# 6. Kinematics

Kinematics propagates motion over the step, holding the applied
acceleration constant:

``` text
p(t+Δt) = p(t) + v(t)·Δt + ½·a·Δt²

v(t+Δt) = v(t) + a·Δt
```

Kinematics enforces no limits. The speed limit is already guaranteed by
the Actuator, which bounds the applied acceleration (Section 5). Clipping
the velocity after integration would make the new position inconsistent
with the new velocity. Kinematics contains no behavior, no lane logic
and no safety logic. It only propagates state.

Treiber and Kanagaraj (2015) compare numerical integration schemes for
time-continuous car-following models and show that ballistic updating
has first-order global convergence, while generally outperforming Euler
integration in that context.

Because acceleration is re-evaluated once per step, Loom treats
time-step convergence as a validation requirement. Every experimental
result is reported with the time step used.

------------------------------------------------------------------------

# 7. The World Step

The World advances all aircraft together:

``` text
 ┌────────────────────────────────────────────────────────────────┐
 │ 1. Freeze X(t)                                                 │
 │       positions, velocities, accelerations, pilot states,      │
 │       assigned lanes, assigned leaders                         │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
 ┌────────────────────────────────────────────────────────────────┐
 │ 2. Derive observations and intruder sets from the same X(t)    │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
 ┌────────────────────────────────────────────────────────────────┐
 │ 3. Every pilot reads the same X(t)                             │
 │       → a_cmd,i and next pilot state                           │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
 ┌────────────────────────────────────────────────────────────────┐
 │ 4. Actuator and kinematics for every aircraft, from X(t)       │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
 ┌────────────────────────────────────────────────────────────────┐
 │ 5. Commit all physical states and pilot states at once         │
 │       → X(t+Δt)                                                │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
 ┌────────────────────────────────────────────────────────────────┐
 │ 6. Detect events from X(t) and X(t+Δt), pair by pair           │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
 ┌────────────────────────────────────────────────────────────────┐
 │ 7. Apply explicit operational updates from events              │
 │       (e.g. Arrival → update the affected lane queue)          │
 └───────────────────────────────┬────────────────────────────────┘
                                 ▼
                     X(t+Δt)  and  events
```

In functional form:

``` text
(a_cmd,i , q_i′)  = Pilot_i( X(t) )                    for every aircraft i
a_i               = Actuator( a_cmd,i ; profile_i )
(p_i′ , v_i′)     = Kinematics( p_i , v_i , a_i ; Δt )
E(t)              = EventDetection( X(t) , X(t+Δt) )
```

where `q_i′` is the next `PilotState`.

Because every pilot reads the same frozen snapshot, the pilots can be
evaluated in any order, or in parallel, without changing the simulation
semantics.

`World.step()` is infrastructure, not a late integration feature. It
should be implemented near the beginning of the redesign so that the
following, avoidance, event, and propagation tests all run under the
correct synchronous semantics.

------------------------------------------------------------------------

# 8. Events

Events describe what actually happened during a step. They are detected
by the World after the commit because many of them are relations between
aircraft.

  -----------------------------------------------------------------------
  Event                               When it occurs
  ----------------------------------- -----------------------------------
  `ConflictEntered` /                 a pair enters or leaves
  `ConflictExited`                    `r_conflict`

  `AvoidEntered` / `AvoidExited` /    a pilot changes mode
  `RecoverEntered`                    

  `Collision`                         a pair reaches `r_collision`,
                                      including a crossing that occurs
                                      between two samples

  `LaneExit` / `LaneRecovered`        an aircraft's cross-track offset
                                      leaves or re-enters the configured
                                      nominal lane region

  `QueueInversion`                    physical order differs from the
                                      operational order

  `Arrival`                           an aircraft reaches the terminal
                                      condition of its lane/mission
  -----------------------------------------------------------------------

`r_conflict` is a behavioral conflict threshold. The baseline
architecture does not introduce a separate "loss of separation" concept
unless an experiment explicitly requires one.

Each event records its **proximal trigger** (`triggered_by`) where such
a trigger is well defined:

``` text
QueueInversion(C, passed=B)
        │
        ▼
ConflictEntered(B, C)
        │
        ▼
AvoidEntered(B, triggered_by=C)
        │
        ▼
LaneExit(B, triggered_by=AvoidEntered(B))
        │
        ▼
ConflictEntered(E, B)        E is in the opposite lane BA
        │
        ▼
AvoidEntered(E, triggered_by=B)
```

This chain shows **how** a perturbation propagated from AB to BA.

It does not by itself establish the counterfactual statement that C
caused a particular throughput reduction. **How much** non-compliance
changed throughput or safety is estimated through paired
baseline/treatment experiments.

### Collision between samples

Collision detection must not rely only on the positions at `t` and
`t + Δt` if a pair can cross `r_collision` between samples.

Within a step, both aircraft move with constant applied acceleration,
so their relative position is a quadratic in time:

``` text
r(τ) = Δp + Δv·τ + ½·Δa·τ²,        0 ≤ τ ≤ Δt
```

The minimum distance over the step is found by evaluating `‖r(τ)‖` at
the interval endpoints and at every real stationary point of `‖r(τ)‖²`
inside `[0, Δt]`. The stationary points are the roots of

``` text
d/dτ ‖r(τ)‖² = 2·r(τ)·ṙ(τ) = 0,
```

which is a cubic in `τ` (a lower-degree polynomial when `Δa = 0`).

This check is deterministic, needs no substepping, and is exact within
the kinematic model. It must be regression-tested, including the
degenerate cases `Δa = 0` and `Δv = Δa = 0`.

------------------------------------------------------------------------

# 9. Compliant and Non-Compliant Traffic Together

``` text
                                  World
                                    │
                  ┌─────────────────┼─────────────────┐
                  │                 │                 │
             Aircraft A        Aircraft B        Aircraft C
                  │                 │                 │
           CompliantPilot    CompliantPilot    OvertakingPilot
                  │                 │                 │
          follows None       follows A          may ignore B
                  │                 │                 │
                  └─────────────────┼─────────────────┘
                                    │
                      same Actuator, same Kinematics,
                      same safety circles for everyone
```

A compliant aircraft and a non-compliant treatment aircraft share the
same aircraft profile, actuator, kinematics, safety geometry and World
time semantics. The controlled experimental difference is their Pilot
behavior.

This makes it possible to ask, for example:

-   Which form of non-compliance is most disruptive at a given
    utilization?
-   How often does a violation in lane AB produce avoidance in lane BA?
-   How deep is the propagation chain?
-   How long does the corridor take to recover its throughput?
-   How much capacity reserve is needed to absorb a violation without
    collisions?

------------------------------------------------------------------------

# 10. Scenario Rules

The circular safety geometry and presence-based avoidance impose a
simple geometric consistency condition on the baseline bidirectional
corridor.

Two nominal aircraft in opposite parallel lanes pass each other with
minimum center-to-center distance equal to the lane spacing `w`.

Therefore, if:

``` text
r_conflict ≥ w
```

every nominal opposite-direction passing encounter enters the conflict
circle.

A baseline scenario intended to allow nominal opposite-direction passing
without avoidance must satisfy:

``` text
r_collision < r_conflict < w
```

This is a **geometric consistency condition**.

The architecture does **not** impose a universal formula claiming that a
particular `r_conflict` guarantees successful avoidance.

Whether an aircraft can avoid collision after a presence-based conflict
trigger depends on:

-   relative speed;
-   encounter geometry;
-   `r_conflict`;
-   `r_collision`;
-   the avoidance policy;
-   lateral acceleration capability;
-   time step;
-   simultaneous reactions of other aircraft.

That relationship is a validation and experimental question, not an
architectural invariant.

------------------------------------------------------------------------

# 11. Capacity Reserve

The capacity reserve `R`, or its separation gain:

``` text
β = 1/(1 − R)
```

is an explicit input.

Where it acts remains a **research question**, and the architecture
supports all three possibilities:

``` text
                        capacity reserve R
                               │
            ┌──────────────────┼──────────────────┐
            ▼                  ▼                  ▼
     AdmissionPolicy    OperationalSpacing      both
     (fewer aircraft     Policy (larger
      admitted)          gaps in flight)
```

The three hypotheses are:

### H1 --- Admission only

Reserve preserves unused corridor capacity by admitting fewer aircraft.
Once admitted, microscopic following behavior is unchanged.

### H2 --- In-flight operational spacing

Reserve changes the desired microscopic spacing or following policy.

If implemented, this should occur through an explicit
`OperationalSpacingPolicy`, not through an undocumented modification of
IDM parameters.

### H3 --- Both

Reserve affects admission and microscopic spacing.

Each experiment records which policy is active. No IDM parameter is
transformed implicitly.

This question remains open because the alternatives represent different
mechanisms and may themselves be worth comparing experimentally.

------------------------------------------------------------------------

# 12. Deterministic Paired Experiments

Event chains explain **mechanism**. Paired experiments estimate
**effect**.

A controlled comparison uses the same:

-   initial World state;
-   demand/admission realization;
-   aircraft profiles;
-   non-treatment parameters;
-   scenario geometry;
-   random streams, when stochasticity is enabled;

and changes only the declared Pilot treatment.

``` text
BASELINE                              TREATMENT

A = CompliantPilot                    A = NonCompliantPilot
same X(0)                             same X(0)
same seeds                            same seeds
     │                                     │
     ▼                                     ▼
    Q₀                                    Q₁

                 ΔQ = Q₁ − Q₀
```

Common random numbers are a standard variance-reduction technique for
comparing alternative stochastic simulations. Rathi and Santiago (1992)
demonstrate the method specifically for traffic-network simulation.

Random streams must be indexed by persistent identity/process rather
than draw order:

``` text
RNG = f(run_seed, aircraft_id, stochastic_process_id)
```

Otherwise changing execution order or treatment behavior could shift all
subsequent draws and contaminate the paired comparison.

------------------------------------------------------------------------

# 13. Extensibility

The composition stays the same when components are replaced:

``` text
World → Pilot → Actuator → Kinematics → World → Event Detection
```

  -----------------------------------------------------------------------
  Component                           Possible alternatives
  ----------------------------------- -----------------------------------
  Longitudinal following              well-posed IDM variants, Gipps,
                                      explicit spacing policies

  Lane tracking                       vector-field or other
                                      path-following guidance

  Conflict avoidance                  CPA-based resolution, Modified
                                      Voltage Potential, velocity
                                      obstacles / ORCA

  Pilots                              further non-compliance treatments,
                                      calibrated or stochastic behavior

  Aircraft profile                    new multirotor categories

  Aircraft class                      fixed-wing, which requires
                                      additional physical constraints
                                      such as minimum airspeed and
                                      turning limits

  Disturbance                         wind as an explicit external
                                      process with injected random
                                      generators
  -----------------------------------------------------------------------

The baseline deliberately does not implement these alternatives until
the simpler model has been validated against the research questions.

------------------------------------------------------------------------

# 14. Scope and Limitations

The model deliberately assumes:

-   planar motion (no altitude);
-   point-mass multirotor aircraft with a declared performance envelope;
-   no actuator lag or bandwidth dynamics;
-   `max_jolt` retained but disabled in the baseline;
-   presence-based conflict detection with circular geometry;
-   no predictive CPA-based avoidance in the baseline;
-   straight lanes;
-   leaders assigned operationally by the World;
-   no geometric leader-search cone;
-   a deterministic baseline with no disturbance;
-   synchronous World updates.

These choices fit the purpose of this stage of Loom: studying how
aircraft behavior, traffic organization, safety and capacity interact in
structured corridors. They are not intended to reproduce high-fidelity
flight.

The main questions that remain open are:

-   the exact well-posed IDM variant or baseline safeguard;
-   avoidance side selection;
-   avoidance magnitude;
-   recovery tolerances;
-   lane-region definition for `LaneExit` / `LaneRecovered`;
-   arrival tolerances;
-   how the speed limit is enforced in the Actuator without leaving the
    longitudinal/lateral envelope (uniform scaling of the acceleration,
    or keeping the lateral component and adjusting the along-track one);
-   numerical parameter values;
-   the precise definitions of non-compliance treatments;
-   where capacity reserve acts.

------------------------------------------------------------------------

# 15. Validation Strategy

The new architecture should be validated from simple limiting cases
toward the full corridor experiment.

## 15.1 Kinematics

Verify analytical constant-acceleration trajectories.

## 15.2 AircraftProfile and Actuator

Verify:

-   forward acceleration limit;
-   braking limit;
-   lateral acceleration limit;
-   speed limit;
-   deterministic zero-speed fallback frame;
-   optional jolt limit separately from the baseline.

## 15.3 Lane geometry

Verify known values of:

``` text
s
e
v_s
v_e
```

for simple positions and velocities.

## 15.4 Single compliant aircraft

With no assigned leader and no intruder, verify:

-   free-road acceleration;
-   lane convergence;
-   arrival behavior.

## 15.5 One-dimensional limiting case

Set:

``` text
e = 0
v_e = 0
```

with no intruders.

The planar model should reduce to longitudinal car-following along the
lane.

This preserves the analytical one-dimensional corridor model as a
validation case.

## 15.6 Assigned-leader following

For multiple compliant aircraft, verify:

-   each aircraft follows only its assigned leader;
-   no geometric leader is inferred;
-   admission order and physical order remain aligned;
-   compliant traffic never overtakes.

## 15.7 Presence-based avoidance

Introduce an intruder inside `r_conflict`.

Verify:

-   AVOID activates because of current presence, not future CPA;
-   assigned-leader following remains active;
-   lateral avoidance occurs;
-   RECOVER returns the aircraft to the lane;
-   event transitions match Pilot-state transitions.

## 15.8 Nominal opposite-lane traffic

For:

``` text
r_collision < r_conflict < w
```

verify that nominal opposite-direction aircraft can pass in their
assigned lanes without triggering conflict avoidance solely because they
are in neighboring lanes.

## 15.9 Non-compliant overtaking

Verify:

-   the non-compliant Pilot can ignore its assigned leader;
-   physical order may differ from operational order;
-   the World does not silently reorder the queue;
-   a `QueueInversion` event is observable;
-   compliant aircraft treat the overtaker as a physical intruder when
    appropriate.

## 15.10 Cross-lane propagation

Construct the target causal mechanism:

``` text
non-compliant aircraft in AB
            │
            ▼
overtaking / local perturbation
            │
            ▼
ConflictEntered in AB
            │
            ▼
avoidance / lateral excursion
            │
            ▼
intrusion toward BA
            │
            ▼
ConflictEntered in BA
            │
            ▼
avoidance in BA
            │
            ▼
delay / throughput degradation
```

## 15.11 Deterministic replay

Verify:

-   identical runs reproduce exactly;
-   aircraft iteration order does not alter deterministic results;
-   PilotState is reproduced;
-   event ordering is reproduced;
-   entity-keyed stochastic streams remain aligned when stochastic
    extensions are enabled.

## 15.12 Paired experiment

Run a compliant baseline and a minimal-difference treatment from the
same initial conditions and random streams.

Verify that the declared treatment is the only intended experimental
difference.

## 15.13 Time-step convergence

Repeat representative scenarios at decreasing `Δt`.

Treiber and Kanagaraj (2015) motivate treating the ballistic update as a
numerical approximation whose convergence must be measured.

The experimental campaign should report the chosen `Δt` and its
sensitivity.

------------------------------------------------------------------------

# 16. Recommended Implementation Order

The synchronous World driver is required early because the scenario
tests that protect later changes depend on correct multi-aircraft time
semantics.

Recommended order:

1.  Define `AircraftProfile`, physical state, `PilotState`, Lane, and
    committed `WorldState`.
2.  Implement lane-frame observations.
3.  Implement the minimal synchronous `World.step()` compute/commit
    skeleton.
4.  Convert the existing diagnostic probes into
    characterization/regression tests against that driver.
5.  Define the new Pilot contract returning planar commanded
    acceleration.
6.  Move longitudinal IDM behavior into `CompliantPilot`.
7.  Remove the standalone `Control` layer.
8.  Implement lateral lane tracking inside `CompliantPilot`.
9.  Implement World-owned assigned-leader relationships and explicit
    queue transitions.
10. Remove geometric/cone-based leader discovery.
11. Implement presence-based `r_conflict` intruder observations.
12. Implement `NAVIGATE / AVOID / RECOVER` Pilot state.
13. Implement the simplified Actuator with independent motion-frame
    limits.
14. Retain jolt support but keep it disabled in baseline scenarios.
15. Implement World-level event detection, including within-step
    collision checks.
16. Implement arrival behavior and explicit queue updates after arrival.
17. Add deterministic entity-keyed RNG infrastructure before restoring
    any stochastic disturbance.
18. Implement minimal-difference non-compliance treatments.
19. Implement paired baseline/treatment experiment utilities.
20. Add capacity-reserve policy alternatives without silently choosing
    H1, H2 or H3.
21. Perform convergence and full scenario validation.

Reed integration and execution parallelism come **after** these
semantics are stable. Reed may optimize scheduling, but it must preserve
the common-snapshot and atomic-commit contract.

------------------------------------------------------------------------

# 17. Relationship to the Previous Findings

  -----------------------------------------------------------------------
  Finding                             Resolution in the new architecture
  ----------------------------------- -----------------------------------
  F1 --- direction error ignored      Pilot produces planar acceleration;
                                      longitudinal and lateral behavior
                                      are explicit

  F2 --- no lane-relative guidance    lane frame plus lateral tracking

  F3 --- disturbance after limits /   deterministic baseline; stochastic
  global RNG                          extensions use entity-keyed RNG

  F4 --- unbounded speed / IDM        `AircraftProfile` plus explicit
  reversal                            compliant longitudinal safeguard /
                                      well-posed IDM

  F5 --- opposite-lane aircraft       leader is assigned by the World;
  selected as leader                  geometric leader discovery is
                                      removed

  F6 --- separation inconsistent with explicit circular geometry plus
  corridor geometry                   `r_collision < r_conflict < w` for
                                      nominal two-lane scenarios

  F7 --- no event detection           World-level pairwise event
                                      detection after atomic commit

  F8 --- no arrival behavior          explicit Pilot arrival behavior
                                      plus `Arrival` event

  F9 --- avoidance lacks              explicit `PilotState` with `AVOID`
  state/hysteresis                    and `RECOVER`

  F10 --- missing tests               existing probes become
                                      characterization/regression tests

  F11 --- documentation mismatch      `architecture.md` is diagnosis;
                                      this document is the normative
                                      target architecture

  F12 --- first-order convergence     ballistic propagation retained with
                                      explicit `Δt` convergence
                                      validation

  F13 --- interface/hygiene           contracts stabilized first; cleanup
                                      follows
  -----------------------------------------------------------------------

------------------------------------------------------------------------

# 18. Scientific References

The architecture deliberately combines ideas from traffic-flow modeling,
UAV guidance, collision avoidance, and simulation methodology. The
references below support specific modeling choices or provide
alternatives for future extensions; no single paper defines the complete
Loom architecture.

## Intelligent Driver Model

**Treiber, M., Hennecke, A., & Helbing, D. (2000).**\
"Congested traffic states in empirical observations and microscopic
simulations."\
*Physical Review E*, 62(2), 1805--1824.\
DOI: `10.1103/PhysRevE.62.1805`

Relevance: original IDM formulation and the basis of the compliant
longitudinal-following component.

**Albeaik, S., Bayen, A. M., Chiri, M. T., Gong, X., Hayat, A., Kardous,
N., Keimer, A., McQuade, S. T., Piccoli, B., & You, Y. (2022).**\
"Limitations and Improvements of the Intelligent Driver Model (IDM)."\
*SIAM Journal on Applied Dynamical Systems*, 21(3), 1862--1892.\
DOI: `10.1137/21M1406477`

Relevance: analyzes mathematical limitations of the classical IDM,
including negative-velocity behavior, and proposes modified
formulations. This supports treating accidental reversal as a property
of the behavioral following law rather than imposing a lane-dependent
constraint on physics.

## Numerical integration

**Treiber, M., & Kanagaraj, V. (2015).**\
"Comparing numerical integration schemes for time-continuous
car-following models."\
*Physica A: Statistical Mechanics and its Applications*, 419, 183--195.\
DOI: `10.1016/j.physa.2014.09.061`

Relevance: comparison of integration schemes for continuous
car-following models; supports retaining a ballistic update while
explicitly validating time-step convergence.

## Multirotor / trajectory abstraction

**Chatterji, G. B. (2020).**\
"Trajectory Simulation for Air Traffic Management Employing a Multirotor
Urban Air Mobility Aircraft Model."\
*AIAA Aviation Forum*. NASA Technical Reports Server, Document ID
`20205002519`.

Relevance: demonstrates a point-mass multirotor trajectory model for
UAM/ATM studies at a higher physical fidelity than Loom's baseline. It
helps position Loom's performance-envelope model as a deliberate
traffic-level abstraction.

## UAV path following

**Nelson, D. R., Barber, D. B., McLain, T. W., & Beard, R. W. (2007).**\
"Vector Field Path Following for Miniature Air Vehicles."\
*IEEE Transactions on Robotics*, 23(3), 519--529.\
DOI: `10.1109/TRO.2007.898976`

Relevance: established UAV path-following method for straight and curved
paths with stability analysis and flight-test validation. It provides a
reference alternative to the simpler baseline cross-track PD law.

## Conflict detection and collision avoidance

**Kuchar, J. K., & Yang, L. C. (2000).**\
"A Review of Conflict Detection and Resolution Modeling Methods."\
*IEEE Transactions on Intelligent Transportation Systems*, 1(4),
179--189.\
DOI: `10.1109/6979.898217`

Relevance: broad taxonomy of conflict-detection and resolution methods.
Loom deliberately chooses a simpler presence-based circular detector for
the baseline while retaining predictive approaches as future extensions.

**van den Berg, J., Guy, S. J., Lin, M., & Manocha, D. (2011).**\
"Reciprocal n-Body Collision Avoidance."\
In *Robotics Research*, Springer Tracts in Advanced Robotics, vol. 70,
pp. 3--19.\
DOI: `10.1007/978-3-642-19457-3_1`

Relevance: representative reciprocal velocity-obstacle approach for
multi-agent collision avoidance. It is not used by the baseline model
but is a principled future alternative if presence-based avoidance
proves insufficient.

## Controlled stochastic comparison

**Rathi, A. K., & Santiago, A. J. (1992).**\
"The use of common random numbers to reduce the variance in network
simulation of traffic."\
*Transportation Research Part B: Methodological*, 26(5), 357--363.\
DOI: `10.1016/0191-2615(92)90031-Q`

Relevance: application of common random numbers to traffic-network
simulation. It motivates matched, entity-stable stochastic streams for
future baseline-versus-treatment comparisons.

------------------------------------------------------------------------

# 19. Final Architectural Statement

The architecture can be summarized as:

> **The World defines the situation. The Pilot decides. The Actuator
> constrains. Kinematics propagates. The World observes the
> consequences.**

``` text
                               WORLD X(t)
                                   │
                                   ▼
                                 PILOT
                                   │
                              a_cmd ∈ ℝ²
                                   │
                                   ▼
                               ACTUATOR
                                   │
                              a_applied
                                   │
                                   ▼
                              KINEMATICS
                                   │
                                   ▼
                           atomic world commit
                                   │
                                   ▼
                              WORLD X(t+Δt)
                                   │
                                   ▼
                           EVENT DETECTION
                                   │
                                   ▼
                                EVENTS
```

The World supplies each Pilot with its assigned lane and assigned
leader. A compliant Pilot respects that relationship and combines
longitudinal car-following, lateral lane tracking, presence-based
conflict avoidance, recovery, and arrival behavior. A non-compliant
Pilot may intentionally violate the operational relationship and explore
a different behavioral policy while remaining subject to the same
physical envelope.

Operational order and physical proximity are intentionally separate:

``` text
operational relationship
        ↓
who should I follow?

physical interaction
        ↓
who is close enough that I must react?
```

Their divergence is not an implementation error. It is one of the
principal phenomena the simulator is intended to study.

The one-dimensional compliant following case remains available as a
limiting validation case, while the full planar model supports
overtaking, lane departure, physical intrusion, cross-lane avoidance
propagation, and corridor-throughput degradation.
