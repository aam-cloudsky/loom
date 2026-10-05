
# Flight Dynamics

The Flight Dynamics module models the evolution of aircraft motion within the Loom simulation environment.

Its purpose is to transform the current aircraft state and information about the surrounding world into a new aircraft state after a simulation time step.

The model deliberately separates **behavior**, **control**, **actuation**, and **kinematics**. This separation allows different pilot behaviors, control strategies, actuator characteristics, and motion models to be investigated independently.

At the highest level, the flight-dynamics pipeline is:

```text
                         WORLD
                           │
              ┌────────────┴────────────┐
              │                         │
        Aircraft State            Environment
              │                         │
              └────────────┬────────────┘
                           ▼
                        PILOT
                  ┌────────┼────────┐
                  │        │        │
             perception decision guidance
                  │                 │
                  │          desired velocity
                  │          selected leader
                  ▼                 │
                           ┌────────▼────────┐
                           │     CONTROL     │
                           │      (IDM)      │
                           └────────┬────────┘
                                    │
                           commanded acceleration
                                    ▼
                           ┌─────────────────┐
                           │    ACTUATOR     │
                           └────────┬────────┘
                                    │
                            applied acceleration
                                    ▼
                           ┌─────────────────┐
                           │   KINEMATICS    │
                           └────────┬────────┘
                                    │
                           new aircraft state
                                    │
                                    ▼
                                  WORLD
```

The Flight Dynamics module therefore defines the boundary between the simulated world and the internal motion evolution of an aircraft.

---

## 1. Design Principles

The flight-dynamics architecture follows four main principles.

### Separation of responsibilities

Each stage answers a different question:

**Pilot**

> Given what I perceive in the world, how do I intend to move?

**Control**

> What acceleration should produce that intended motion while respecting longitudinal interactions?

**Actuator**

> What acceleration can actually be applied by the aircraft?

**Kinematics**

> Given the applied acceleration, where will the aircraft be after the simulation time step?

These responsibilities are intentionally separated. A change in pilot behavior should not require changes to the kinematic model, just as a different actuator model should not require changes to the pilot.

### Stateless transformations

The components of the flight-dynamics pipeline should, whenever possible, behave as transformations of explicit inputs into explicit outputs.

For a simulation time \(t\),

\[
X_{t+\Delta t}
=
F(X_t, W_t, \Delta t)
\]

where:

- \(X_t\) is the current aircraft state;
- \(W_t\) represents relevant information from the world;
- \(\Delta t\) is the simulation time step.

Dynamic simulation state belongs to the world and aircraft state rather than being hidden inside the flight-dynamics components.

A `Pilot`, for example, may contain configuration parameters describing its behavioral policy, but its decision at a given time should depend on explicit simulation inputs rather than hidden mutable state.

### Behavioral policies are interchangeable

Pilot behavior is represented through the `Pilot` contract.

Different behavioral policies can therefore operate on the same aircraft and use the same downstream flight-dynamics pipeline.

For example:

```text
                     Pilot
                       │
          ┌────────────┼─────────────┐
          │            │             │
   CompliantPilot  OverspeedPilot  OvertakingPilot
          │            │             │
          └────────────┴─────────────┘
                       │
                    Control
                       │
                    Actuator
                       │
                   Kinematics
```

This is particularly important for experiments involving compliant and non-compliant aircraft.

### The World owns the simulation

Flight Dynamics does not own the simulation.

The **World** owns aircraft, infrastructure, missions, environment, and the global simulation state. Flight Dynamics receives the information required to propagate an aircraft and returns its resulting state.

Conceptually:

```text
World
  │
  ├── aircraft
  ├── lanes
  ├── droneports
  ├── missions
  ├── environment
  └── disturbances
        │
        ▼
 Flight Dynamics
        │
        ▼
 updated aircraft state
        │
        ▼
      World
```

---

# 2. Physical Quantities

Physical quantities shared by the flight-dynamics modules are defined in `quantities.py`.

Vector quantities use NumPy arrays and semantic `NewType` aliases:

```python
Position = NewType("Position", np.ndarray)
Velocity = NewType("Velocity", np.ndarray)
Acceleration = NewType("Acceleration", np.ndarray)
Jolt = NewType("Jolt", np.ndarray)

Time = NewType("Time", float)
Gain = NewType("Gain", float)
```

These types communicate the physical meaning of values without introducing runtime wrapper objects.

The coordinate system itself is defined by the simulation environment. Flight Dynamics operates on the provided position and velocity vectors without owning the global spatial representation.

---

# 3. Pilot

The Pilot represents the behavioral layer of an aircraft.

It combines three closely related responsibilities:

```text
                 PILOT
          ┌────────┼────────┐
          │        │        │
     Perception Decision Guidance
```

The Pilot observes relevant information about the surrounding world, determines the appropriate behavior, and expresses its decision as a motion intent.

The primary output of the Pilot is a **desired velocity**.

The Pilot does not directly command acceleration and does not propagate aircraft motion.

---

## 3.1 Pilot Contract

Pilot implementations satisfy a common behavioral contract:

```python
class Pilot(Protocol):
    def __call__(
        self,
        position: Position,
        velocity: Velocity,
        destination: Position,
        nearby_positions: list[Position],
        nearby_velocities: list[Velocity],
    ) -> tuple[
        Velocity,
        Position | None,
        Velocity | None,
        PilotState,
    ]: ...
```

The outputs are:

```text
desired_velocity
leader_position
leader_velocity
pilot_state
```

The desired velocity expresses the pilot's current motion intent.

The optional leader information is provided to the longitudinal controller when another aircraft constrains the aircraft's motion.

`PilotState` identifies the behavioral mode selected during the current evaluation.

---

# 4. Compliant Pilot

`CompliantPilot` represents an aircraft that follows the nominal navigation, separation, and collision-avoidance rules adopted by the simulation.

Its behavior can be summarized as:

```text
                WORLD INFORMATION
                       │
                       ▼
               Conflict Detection
                       │
               ┌───────┴───────┐
               │               │
            conflict        no conflict
               │               │
               ▼               ▼
             AVOID          NAVIGATE
                               │
                         Leader Detection
                               │
                               ▼
                      desired velocity
                      + selected leader
```

The compliant pilot therefore distinguishes between two operating modes:

```python
class PilotState(Enum):
    NAVIGATE = auto()
    AVOID = auto()
```

---

## 4.1 Navigation

During nominal navigation, the pilot generates a velocity vector pointing from the current position toward the destination.

Let

\[
\mathbf{r}
=
\mathbf{p}_{destination}
-
\mathbf{p}
\]

be the vector toward the destination.

The desired velocity is

\[
\mathbf{v}_{des}
=
v_{cruise}
\frac{\mathbf{r}}{\|\mathbf{r}\|}
\]

where \(v_{cruise}\) is the nominal cruise speed.

Navigation therefore determines **where the aircraft wants to move**, while the controller determines whether that velocity can be followed given surrounding traffic.

---

# 5. Leader Perception

Longitudinal interaction requires identifying the aircraft immediately ahead.

The compliant pilot searches for a leader inside a finite forward perception cone.

For another aircraft \(j\),

\[
\mathbf{r}_{ij}
=
\mathbf{p}_j-\mathbf{p}_i
\]

defines its relative position.

The current aircraft velocity defines the forward direction:

\[
\hat{\mathbf{d}}_i
=
\frac{\mathbf{v}_i}{\|\mathbf{v}_i\|}
\]

The angular relationship between the forward direction and another aircraft is determined through

\[
\cos(\theta)
=
\frac{\mathbf{r}_{ij}}
{\|\mathbf{r}_{ij}\|}
\cdot
\hat{\mathbf{d}}_i
\]

An aircraft is considered visible to the longitudinal perception mechanism when it satisfies both:

\[
\|\mathbf{r}_{ij}\| \le R
\]

and

\[
\theta \le \frac{\theta_{FOV}}{2}
\]

where:

- \(R\) is the perception range;
- \(\theta_{FOV}\) is the total field of view.

Among the valid candidates, the nearest aircraft is selected as the longitudinal leader.

The aircraft's **current velocity**, rather than its desired velocity, defines the perception direction because perception is based on the aircraft's actual current motion.

---

# 6. Conflict Detection

Leader identification and collision detection are intentionally different perception mechanisms.

Leader detection is concerned with longitudinal traffic immediately ahead.

Collision detection must also identify potentially conflicting trajectories involving aircraft that may not currently be directly ahead, including crossing traffic or aircraft approaching from other directions.

The current implementation uses relative-motion prediction based on the **Closest Point of Approach (CPA)**.

For an ownship \(i\) and intruder \(j\),

\[
\mathbf{r}
=
\mathbf{p}_j-\mathbf{p}_i
\]

and

\[
\mathbf{v}_r
=
\mathbf{v}_j-\mathbf{v}_i
\]

represent relative position and relative velocity.

The time to closest approach is

\[
t_{CPA}
=
-
\frac{
\mathbf{r}\cdot\mathbf{v}_r
}{
\mathbf{v}_r\cdot\mathbf{v}_r
}
\]

when the aircraft are converging.

The predicted relative position at CPA is

\[
\mathbf{r}_{CPA}
=
\mathbf{r}
+
\mathbf{v}_r t_{CPA}
\]

and the predicted minimum separation is

\[
d_{CPA}
=
\|\mathbf{r}_{CPA}\|
\]

A predicted conflict exists when

\[
d_{CPA} < d_{sep}
\]

and the predicted encounter occurs within the configured conflict horizon:

\[
0 < t_{CPA} \le t_{horizon}
\]

When multiple conflicts exist, the most imminent predicted conflict is selected.

This approach follows the relative-motion and CPA principles commonly adopted in sense-and-avoid systems.

---

# 7. Collision Avoidance

When a predicted loss of separation is detected, the compliant pilot transitions from:

```text
NAVIGATE
```

to:

```text
AVOID
```

The navigation velocity is temporarily replaced by an avoidance velocity.

The current implementation uses a simple lateral maneuver in the horizontal plane.

This avoidance strategy is intentionally isolated from conflict detection.

```text
Conflict Detection
        │
        ▼
    intruder
        │
        ▼
Avoidance Strategy
        │
        ▼
 desired velocity
```

This separation allows more sophisticated avoidance algorithms to replace the current maneuver without changing perception, control, actuator, or kinematic components.

---

# 8. Control

The Control stage converts the desired velocity produced by the Pilot into a commanded acceleration.

The current longitudinal controller uses the **Intelligent Driver Model (IDM)**.

Its role is to reconcile two objectives:

```text
desired velocity
      +
longitudinal separation
      │
      ▼
     IDM
      │
      ▼
commanded acceleration
```

In free flight, the aircraft accelerates toward its desired velocity.

When a longitudinal leader exists, the controller modifies the acceleration to maintain an appropriate separation.

The IDM acceleration is

\[
a
=
a_{max}
\left[
1
-
\left(
\frac{v}{v_{des}}
\right)^\delta
-
\left(
\frac{s^*}{s}
\right)^2
\right]
\]

where the desired dynamic separation is

\[
s^*
=
s_0
+
vT
+
\frac{
v\Delta v
}{
2\sqrt{a_{max}b}
}
\]

with:

- \(v\): current aircraft speed;
- \(v_{des}\): desired speed;
- \(s\): current leader separation;
- \(s_0\): minimum separation;
- \(T\): desired time headway;
- \(\Delta v\): closing speed;
- \(a_{max}\): maximum acceleration;
- \(b\): comfortable deceleration;
- \(\delta\): acceleration exponent.

The Pilot therefore decides the desired motion, while IDM determines the acceleration required given the current longitudinal interaction.

---

# 9. Actuator

The controller produces a **commanded acceleration**.

This does not imply that the aircraft can instantaneously achieve that acceleration.

The Actuator represents the physical transition between commanded motion and applied motion.

```text
commanded acceleration
          │
          ▼
       ACTUATOR
     ┌────┼─────┐
     │    │     │
 acceleration  jolt
    limit      limit
          │
     disturbance
          │
          ▼
 applied acceleration
```

The actuator currently applies:

- maximum acceleration constraints;
- maximum jolt constraints;
- external disturbances.

If the commanded acceleration changes too quickly, the actuator limits the acceleration variation according to the maximum allowed jolt.

The result is the **applied acceleration** used by the kinematic model.

This distinction is important:

```text
Pilot      → desired velocity
Control    → commanded acceleration
Actuator   → applied acceleration
Kinematics → resulting motion
```

---

# 10. Disturbances

Disturbances are applied at the actuator level.

This means that the controller expresses what the aircraft attempts to achieve, while the actuator determines what is actually applied after physical limitations and disturbances are considered.

Conceptually:

```text
Controller
    │
    ▼
commanded acceleration
    │
    ▼
Actuator constraints
    │
    ▼
Disturbance
    │
    ▼
applied acceleration
```

This allows wind, uncertainty, noise, actuator imperfections, or other effects to be introduced without modifying the Pilot or Control models.

---

# 11. Kinematics

Kinematics propagates aircraft motion over the simulation time step.

The aircraft is represented as a particle undergoing translational motion.

Given position \(\mathbf{p}_t\), velocity \(\mathbf{v}_t\), applied acceleration \(\mathbf{a}_t\), and time step \(\Delta t\), the new position is

\[
\mathbf{p}_{t+\Delta t}
=
\mathbf{p}_t
+
\mathbf{v}_t\Delta t
+
\frac{1}{2}
\mathbf{a}_t\Delta t^2
\]

and the new velocity is

\[
\mathbf{v}_{t+\Delta t}
=
\mathbf{v}_t
+
\mathbf{a}_t\Delta t
\]

The model assumes constant applied acceleration during the integration interval.

Kinematics does not contain navigation, traffic interaction, collision avoidance, or actuator logic.

Its responsibility is exclusively state propagation.

---

# 12. Complete Flight-Dynamics Step

The complete aircraft propagation can therefore be expressed as:

```text
WORLD
  │
  │ X(t), environment(t)
  ▼
PILOT
  │
  │ desired velocity
  │ leader
  ▼
CONTROL
  │
  │ commanded acceleration
  ▼
ACTUATOR
  │
  │ applied acceleration
  ▼
KINEMATICS
  │
  │ X(t + Δt)
  ▼
WORLD
```

In functional form,

\[
(\mathbf{v}_{des}, L, q)
=
Pilot(X_t,W_t)
\]

where \(L\) represents the selected longitudinal leader and \(q\) the current pilot mode.

The controller computes

\[
\mathbf{a}_{cmd}
=
Control(
X_t,
\mathbf{v}_{des},
L
)
\]

the actuator computes

\[
\mathbf{a}_{applied}
=
Actuator(
\mathbf{a}_t,
\mathbf{a}_{cmd},
\Delta t
)
\]

and kinematics finally computes

\[
X_{t+\Delta t}
=
Kinematics(
X_t,
\mathbf{a}_{applied},
\Delta t
)
\]

The `flow.py` module is responsible only for composing these transformations.

It should not implement behavior belonging to any individual stage.

---

# 13. World Boundary

The World sits outside Flight Dynamics.

It provides the information required to evaluate aircraft motion and receives the resulting aircraft state.

This boundary is intentional.

Flight Dynamics should not need to know how the World stores aircraft, constructs lanes, manages missions, schedules departures, or represents droneports.

Likewise, the World should not need to implement aircraft control or motion equations.

The interaction is conceptually:

```text
             WORLD
               │
       ┌───────┴────────┐
       │                │
    ownship         environment
       │                │
       └───────┬────────┘
               ▼
        Flight Dynamics
               │
               ▼
         updated state
               │
               ▼
             WORLD
```

The exact software representation of this boundary may evolve as the World model is implemented.

---

# 14. Compliant and Non-Compliant Behavior

One important consequence of the architecture is that behavioral compliance belongs primarily to the **Pilot**, rather than to the physical aircraft model.

A compliant and non-compliant aircraft may therefore share exactly the same:

```text
Control
Actuator
Kinematics
Aircraft physical properties
```

while using different behavioral policies.

For example:

```text
                 World
                   │
          ┌────────┴─────────┐
          │                  │
   Aircraft A           Aircraft B
          │                  │
 CompliantPilot      NonCompliantPilot
          │                  │
          └────────┬─────────┘
                   │
             same physical
                pipeline
                   │
                   ▼
         Control → Actuator
                   │
                   ▼
              Kinematics
```

Possible non-compliant policies may include:

- exceeding prescribed velocity limits;
- reducing or ignoring required headway;
- overtaking other aircraft;
- disregarding nominal lane behavior;
- performing maneuvers that trigger collision avoidance in surrounding traffic.

This distinction allows non-compliance to be investigated as a **behavioral perturbation** rather than as a change in aircraft physics.

It also enables experiments in which a non-compliant aircraft creates secondary effects on otherwise compliant traffic, including collision-avoidance maneuvers, capacity degradation, and interactions between neighboring lanes.

---

# 15. Extensibility

The architecture is intentionally modular.

Future implementations may introduce alternative components without changing the overall pipeline.

### Pilot policies

```text
CompliantPilot
NonCompliantPilot
OverspeedPilot
OvertakingPilot
HumanPilot
```

### Control models

```text
IDM
alternative car-following models
trajectory tracking controllers
custom longitudinal controllers
```

### Actuator models

```text
ideal actuator
jolt-limited actuator
delayed actuator
stochastic actuator
```

### Kinematic models

```text
particle model
higher-order kinematics
3D constrained motion
```

The fundamental composition remains:

```text
World
  ↓
Pilot
  ↓
Control
  ↓
Actuator
  ↓
Kinematics
  ↓
World
```

---

# 16. Scope and Current Limitations

The current Flight Dynamics model intentionally uses simplified aircraft dynamics.

Aircraft are represented as particles rather than full rigid-body or aerodynamic systems. The model focuses on the translational behavior required for airspace and traffic simulation.

The current implementation also assumes:

- constant applied acceleration during each simulation step;
- simplified longitudinal interaction through IDM;
- CPA-based conflict prediction;
- a simple lateral collision-avoidance maneuver;
- configurable finite perception for longitudinal leader detection;
- no detailed aerodynamic or attitude dynamics.

These assumptions are appropriate for the current purpose of Loom: studying interactions between aircraft behavior, traffic organization, airspace structure, safety, and capacity rather than reproducing high-fidelity aircraft dynamics.

More detailed models may be introduced later without changing the fundamental Flight Dynamics architecture.

---

# 17. References

Fiorio, M., Galatolo, R., & Di Rito, G. (2025). *Development and Experimental Validation of a Sense-and-Avoid System for a Mini-UAV*. Drones, 9(2), 96.

Zhang, C., & Sun, L. (2024). *Bayesian Calibration of the Intelligent Driver Model*. IEEE Transactions on Intelligent Transportation Systems, 25(8), 9308–9320.