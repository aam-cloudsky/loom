# Loom — Simulation Architecture

**Status:** current — adopted (October 2026) and **implemented** on branch `x1-simulation-core`. Implementation history, experiment criteria and results are in §12. Status of every other document: `docs/README.md`.
**Scope:** the simulation core: aircraft, references, lanes, corridors, missions, and the time-stepping loop. Reed and any graph orchestration are **out of scope** (§11).

---

## 1. Purpose

Loom simulates aircraft flying structured corridors (UAM).
- Each compliant aircraft is guided by a **virtual reference particle** that moves along a lane according to the Intelligent Driver Model (IDM).
- A **pilot** commands the aircraft to track its reference while avoiding neighbors.
- Non-compliant aircraft fly under the same physics without a reference, and appear to lanes as obstacles.

This document fixes *who exists, who knows whom, who writes what, and in which order things happen*. Equations live in `docs/equations.md`, which also maps each equation to its function and lists what changed from the legacy equations.

### 1.1 Role of Loom in the ecosystem

Loom is the **domain and world engine**. It plays for urban airspace the role PyBullet plays for robotics: the world is built and simulated through it. It is a library and framework, not an application.

| Project | Role |
|---|---|
| **SkyWeaver** | Application layer: GIS sandbox for urban airspace (droneports, hex grid, restrictions, corridor network routing, frontend). The future product. |
| **Reed** | Computational infrastructure: generic typed dataflow and incremental state synchronization, with no domain. |
| **Loom** | Simulation: aircraft, pilots, corridors, lanes, references, missions, time stepping. |
| **Experiment repositories** | Import Loom and define studies. |

**Consequences:**
- **Loom provides mechanisms; consumers choose policies.**
  - Loom owns the domain rules: physics, missions, admission rule, arrival criterion, step order, state queries.
  - Experiments and applications decide which aircraft, what demand, when to dispatch, when to stop, and which study-specific metrics and reports to produce.
- **The public API is a product:** stable, typed, constructed explicitly with every required collaborator, no singletons or global state.
- **Dependency direction:** Loom imports neither SkyWeaver nor Reed. They, and experiment repositories, import Loom.
- **The corridor is built from plain data** (origin, destination, lane geometry), so the corridor network planned by SkyWeaver can feed Loom later with no GIS types in Loom's core. *SkyWeaver plans where corridors are; Loom simulates the traffic in them.*

---

## 2. Principles

1. **Existence, participation and motion are separate.**
   - An aircraft can exist without being active.
   - It can be active without belonging to a formation.
   - It can occupy a lane without following its rules.
2. **A lane reserves volume; an aircraft occupies volume.** A lane has no physical power over aircraft. It only says, through its reference particles, where each compliant aircraft should be.
3. **One question per piece** (§3).
4. **One source per datum, and one owner of its evolution during the run.** Explicit Scenario operations (`activate`, `start_mission`) may *initialize* a state. Only its owner *evolves* it afterwards. Everything else is derived (§7).
5. **Mathematical laws are pure functions** (kinematics, dynamics, IDM, pilot law). Domain objects are updated in place by the operations that own them.
6. **Minimal contracts.** Each piece has the smallest contract the current experiment needs. Abstractions are added when an experiment shows they are needed.

---

## 3. Entities

| Entity | Question it answers | Knows | Lifetime |
|---|---|---|---|
| **Aircraft** | What is this physical aircraft and its state? (p, v, a, limits, pilot, held command) | its pilot | created at dispatch; deactivated at mission completion and kept for metrics |
| **Pilot** | Which acceleration does the aircraft command? *Compliant:* tracks a reference. *Non-compliant:* ignores references. | nothing | owned by its aircraft |
| **AircraftRegistry** | Which aircraft exist, and which are active? | aircraft | whole run |
| **Corridor** | Which directional route (origin → destination), with which lanes? | its lanes | whole run |
| **Lane** | Which operational region and rules (geometry, min speed, cruise, capacity reserve R), and which references move in it? | its formation | whole run |
| **Formation** | Which references are in transit, and which are held at the destination? | its references | whole run |
| **ReferenceParticle** | Where should the guided aircraft be now? (virtual p, v moved by the IDM). Carries **constant** kinematic parameters of its motion profile (a_max, b_max, v_max, t_react), copied from the aircraft at mission start. | nothing | from mission start to mission completion |
| **Mission** | Which aircraft flies which corridor, guided by which reference? | aircraft, corridor, reference | from mission start to completion |
| **Simulation** | How do the active entities evolve in time? | registry, corridors | whole run |
| **Scenario** | Which **domain rules** apply? (activation, mission start and completion, admission rule, arrival criterion). Experiment *policies* (demand, dispatch schedule, termination, study metrics) belong to consumers (§1.1). | registry, missions, corridors | whole run |

```mermaid
flowchart LR
    SCN["Scenario"] --> REG["AircraftRegistry"]
    SCN --> MIS["Missions"]
    SIM["Simulation"] --> REG
    SIM --> COR
    REG --> AC["Aircraft"]
    AC --> PIL["Pilot"]
    MIS --> M["Mission"]
    M --> AC
    M --> COR["Corridor"]
    M --> RP
    COR --> LN["Lane"]
    LN --> FOR["Formation"]
    FOR --> RP["ReferenceParticle"]
```

- **The Mission is the only link** between an aircraft (physical world) and its reference (virtual world). Aircraft, ReferenceParticle and Lane never point to one another.
- **Two families, one hybrid.** Traffic simulators either keep vehicles in a registry (vehicle-centric: HighwayEnv, BlueSky, SUMO's vehicle control) or inside lanes (road-centric: MovSim). Loom does both, one per world:
  - the physical world is vehicle-centric (registry);
  - the virtual world is road-centric (formations in lanes).

---

## 4. Mission lifecycle

The lifecycle belongs to the **mission**. The aircraft is simply active while its mission runs. No state machine is implemented.

| Condition | How it is known | Stored |
|---|---|---|
| in progress | the mission exists | the mission |
| arriving | its reference is in `formation.at_destination` | derived |
| complete | the aircraft's progress s ≥ L | derived; the mission is then removed |

**Arrival criterion (modelling hypothesis).**
- The corridor axis is defined by origin O, unit direction d and length L. Progress is s = (p − O)·d.
- The aircraft has arrived when s ≥ L, i.e. it crosses the plane perpendicular to the axis at the destination.
- Lateral and vertical offsets are ignored, so an aircraft far off the axis also counts as arrived. This is accepted for the current experiments.
- SUMO (`arrivalPos`) and HighwayEnv (`_clear_vehicles`) use the same longitudinal criterion.

**Abstractions and scope.**
- Takeoff and landing are abstracted: mission start activates the aircraft at the corridor origin, and completion deactivates it.
- A **non-cooperative** aircraft is activated without a mission (`activate` only, §6.3). It is moved by the same physics and appears to lanes as an obstacle.
- Missions are directional (origin → destination) and belong to the corridor. A future lane change (split from the formation, merge back) does not change the mission.
- Re-using an aircraft for later missions is opt-in (D-21): `start_mission(..., reuse_aircraft=True)` activates the same inactive object again. Without the flag an aircraft flies once, as before. The network dispatch of `loom.experiments.network` uses it for empty returns.

---

## 5. Obstacles

For lane ℓ at time t:

  O_ℓ(t) = { a ∈ A_active(t) | a occupies Ω_ℓ  ∧  a ∉ A_formation,ℓ(t) }

- **Ω_ℓ** is the lane's region.
- **A_formation,ℓ** is the set of aircraft whose mission reference is in ℓ's formation.
- **Occupancy uses the aircraft's volume:** |lateral offset from the lane axis| ≤ width/2 + radius, and 0 ≤ s ≤ L_ℓ. This is HighwayEnv's mechanism (centre plus a margin), with margin = radius, and it is consistent with surface-to-surface clearance.

**Rules for obstacles:**
- Obstacles are **derived, never stored or copied.** Their position and velocity are read from the aircraft when queried.
- The effective leader of a reference is the nearest object ahead along the lane, among formation references and obstacles.
- With a stationary obstacle, the references behind it brake and stop behind it.
- Reference motion never moves obstacles.
- **Implemented** in `simulation/obstacles.py` (`occupies`, `formation_members`, `lane_obstacles`). Formation membership is computed once per decision interval; the obstacles themselves are recomputed at every physics step, after aircraft motion (sequential coupling, §8), from the aircraft's current state.

---

## 6. Contracts

**6.1 Registry**
```python
registry.aircraft: dict[AircraftId, Aircraft]
registry.active_ids: set[AircraftId]
registry.active() -> list[Aircraft]          # stable order (by id): determinism
```

**6.2 Missions**
```python
@dataclass(eq=False)
class Mission:
    aircraft: Aircraft
    corridor: Corridor
    reference: ReferenceParticle

missions: dict[AircraftId, Mission]          # written only by Scenario (6.3)

reference_of(aircraft) -> ReferenceParticle | None
lane_of(mission) -> Lane                     # derived: the corridor lane whose formation holds the reference
```

**6.3 Scenario operations** (the only operations that activate or deactivate aircraft and create or remove references; each atomic)

```python
activate(aircraft, position, velocity):             # any aircraft, cooperative or not
    registry.aircraft[aircraft.id] = aircraft        # if not registered yet
    initialize aircraft state (p, v, a = 0) and aircraft.command = 0
    registry.active_ids.add(aircraft.id)

deactivate(aircraft):
    registry.active_ids.discard(aircraft.id)         # stays in registry.aircraft

start_mission(aircraft, corridor):                  # cooperative aircraft
    lane = corridor.lanes[0]                         # one lane for now
    activate(aircraft, corridor origin, initial velocity)
    reference = ReferenceParticle(at lane origin,    # initializes reference p, v
                                  limits copied from aircraft)  # constants: a_max, b_max, v_max, t_react
    lane.formation.in_transit.append(reference)
    missions[aircraft.id] = Mission(aircraft, corridor, reference)

complete_mission(aircraft):
    mission = missions.pop(aircraft.id)
    lane_of(mission).formation.remove(mission.reference)
    deactivate(aircraft)
```

- **Cooperative aircraft** go through `start_mission` / `complete_mission`.
- **Non-cooperative aircraft** use only `activate` / `deactivate`.
- Reference motion may move a reference from `in_transit` to `at_destination` **within the same formation**. Nothing else changes formation membership.

**6.4 Corridor (minimal)**
```python
@dataclass
class Corridor:
    origin: Position
    destination: Position
    lanes: list[Lane]
```
Derived geometry (length, direction, progress) is added as needed. No routing, capacity or traffic policies.

**6.5 Pilot**
```python
class Pilot(Protocol):
    def __call__(self, aircraft: Aircraft, reference: ReferenceParticle | None,
                 neighborhood: Neighborhood) -> Acceleration: ...
```

**6.6 Held command.** `aircraft.command: Acceleration`. It is initialized by `activate` (Scenario), evolved by piloting at each decision boundary, and only read by aircraft motion. This is the zero-order hold, following dronechase (`setpoint`), HighwayEnv (`vehicle.action`) and BlueSky.

---

## 7. Ownership: one source, one owner of evolution

Initialization and evolution are distinguished. A state may be initialized by an explicit Scenario operation. During the run, exactly one operation evolves it.

| Datum | Lives in (once) | Initialized by | Evolved by | Read only by |
|---|---|---|---|---|
| p, v, a | `Aircraft` | Scenario (`activate`) | aircraft motion | piloting, obstacles, Scenario, metrics |
| held command | `Aircraft.command` | Scenario (`activate`) | piloting | aircraft motion |
| active | `registry.active_ids` | — | Scenario (`activate`, `deactivate`) | Simulation, neighborhood, obstacles |
| aircraft ↔ reference | `Mission` | — | Scenario (`start_mission`, `complete_mission`) | piloting, obstacles |
| reference ↔ lane | `Lane.formation` | Scenario (`start_mission`) | reference motion (in transit → at destination only); Scenario (`complete_mission`) removes | `lane_of` |
| reference p, v | `ReferenceParticle` | Scenario (`start_mission`) | reference motion | piloting |
| reference kinematic parameters (a_max, b_max, v_max, t_react) | `ReferenceParticle` (constants) | Scenario (`start_mission`, copied from the aircraft) | never: constant for the mission | reference motion (IDM) |
| arriving, complete, obstacles, lane of a mission | — | — | derived | — |

**Invariants** (one check function, run in tests and optionally at each decision boundary):
1. Every active aircraft is in `registry.aircraft`.
2. Every mission's aircraft is active. (Active aircraft without a mission are allowed: non-cooperative.)
3. Every mission's reference belongs to exactly one lane of the mission's corridor.
4. At most one mission per aircraft, and at most one mission per reference.
5. Formation membership changes only through `start_mission`, `complete_mission` and the in-transit → at-destination move.
6. Activation, deactivation, mission start and mission completion happen only at decision boundaries.

---

## 8. Time stepping

Two explicit rates, for example `decision_dt = 1/15 s` and `physics_dt = 1/240 s`. The decision period must be an integer multiple of the physics step; otherwise the configuration is rejected. Simulation time is independent of wall-clock time.

```mermaid
sequenceDiagram
    participant SC as Scenario
    participant DE as Decision (pilots)
    participant AM as Aircraft motion
    participant RM as Reference motion

    Note over SC,RM: decision boundary (15 Hz)
    SC->>SC: complete missions with s ≥ L
    SC->>SC: admit from origin queues → start_mission
    DE->>DE: for every active aircraft (one snapshot):<br/>aircraft.command = pilot(aircraft, reference_of(aircraft), neighborhood)
    loop substeps = decision_dt / physics_dt (e.g. 16)
        AM->>AM: advance all active aircraft from one snapshot (commands held)
        RM->>RM: advance references of every lane<br/>(leaders: references + derived obstacles)
    end
```

```python
def decision_interval(simulation, dispatch=None, on_physics_step=None):
    completed = complete_arrived(simulation.registry, simulation.missions)
    if dispatch is not None:
        dispatch(simulation)              # caller policy: admission, intruders
    active = simulation.registry.active()
    piloting.decide(active, simulation.missions, Neighborhood(active))
    simulation.step(on_physics_step)      # substeps × (aircraft motion, then reference motion)
    return completed
```

**Properties:**
- **Decide everything, then move everything.** All commands come from the same snapshot, and all aircraft advance from the same pre-step state, then commit together. The result does not depend on aircraft order.
- **Insertion and removal happen outside the motion phase.** This is the SUMO / MovSim pattern.
- **Coupling is sequential (Lie / Gauss–Seidel):** aircraft first, then references, which see aircraft at t+h. It is first order in h. A simultaneous (Jacobi) scheme is the documented alternative; sequential coupling is kept (D-11 in `decisions.md`).

---

## 9. Laws and numerical schemes

| Law | Where | Notes |
|---|---|---|
| exact constant-acceleration kinematics | `rust/loom_kernel/src/dynamics.rs` (`integrate_motion`) | ballistic for aircraft |
| acceleration shaping (a_max, j_max, v_max envelope) | `rust/loom_kernel/src/dynamics.rs`; derivation in `nodes/aircraft_motion/dynamics.py` | applied between command and kinematics, like BlueSky's performance limits |
| IDM, planned speed v_ref(x) = min(v_acc, v_max, v_op, v_brake) | `rust/loom_kernel/src/lane.rs` | desired gap s* = slot(v) + closing term; slot(v) = 2r + v_e·t_react + v_e²/2b, v_e = max(v, v_min); stops at the floor slot(v_min) braking at most b_max (`docs/equations.md` §7, §9) |
| compliant pilot (APF) | `models/pilot/compliant.py` | **sums** attraction to the reference and repulsion from neighbors |

- **Reference update scheme** (`SimulationConfig.reference_update`, YAML `world.simulation.reference_update`):
  - `semi_implicit_euler` (default): the original update, bit-identical to the golden master;
  - `ballistic`: ballistic update with a stopping rule, as in MovSim's `Vehicle.updatePositionAndSpeed`: advance = v·h + ½·a·h² if a·h ≥ −v, otherwise −v²/(2a); v ← clip(v + a·h, 0, v_max).

  The ballistic scheme gives the correct stopping position. It does not by itself guarantee stopping before the leader (X3, §12.4).
- **The floor (FR-R5; decisions S11, S14, A2 and B2).**
  - **What it guarantees.** A reference never moves deeper into the floor slot(v_min) behind its leader. It brakes, at most at b_max, to stop at the floor whenever that is physically possible. An update that would still end inside the floor stops at the floor.
  - **Condition.** An object that *appears* inside the floor puts the reference there. The reference is held at rest: a corrective intervention on a virtual object. The aircraft keeps its own limits, and its safety is measured by the aircraft metrics (`equations.md` §11).
  - **Detection.** Floor intrusions are geometric, independent of leader selection: −(r_i + r_k) < g < slot(v_min), with g the gap from the reference to the object. They are recorded as `FloorIntrusion` events in `Simulation.floor_intrusions` (detect only). `InfeasibleSeparation` was removed.
- **Methodology note.** BlueSky *selects* between autopilot and conflict-resolution commands. Loom's compliant pilot *sums* attraction and repulsion. Selection-based pilots and velocity-obstacle methods (ORCA/RVO2) are possible future comparisons.

---

## 10. Module layout

Current folders are kept. New files are marked **new**.

```
src/loom/
├── models/                         state and contracts; never imports nodes/ at runtime
│   ├── aircraft.py                 Aircraft (+ command)
│   ├── pilot/base.py, compliant.py, null.py (NullPilot: zero command; hovering obstacle or crossing intruder)
│   ├── reference_particle.py       (no aircraft pointer)
│   ├── formation.py
│   ├── lane.py                     (no obstacle list)
│   ├── corridor.py                 new
│   ├── crossing.py                 new (2026-11-11): Crossing, the orthogonal path of an intruder (A, B, blocking length)
│   ├── mission.py                  new: Mission, reference_of, lane_of, tracking_error
│   ├── registry.py                 new: AircraftRegistry
│   └── separation.py               new (2026-10-17): slot, AircraftProfile, lane capacity (N_max, N_av, v_op, headway)
├── config.py                       YAML world configuration: schema, validation, build_simulation, make_aircraft
├── nodes/                          operations on the domain (historical name)
│   ├── aircraft_motion/            advance(active_aircraft, dt) and shape_acceleration, in the kernel (D-33); neighborhood
│   ├── reference_motion/           advance(lane, obstacles, dt), in the kernel (D-33); lane_dynamics: shared names
│   └── piloting/                   new: decide(active_aircraft, missions, neighborhood) → writes aircraft.command
├── metrics.py                      new (M3): TrafficRecorder, read-only observer (FR-E1, FR-E5); SafetyEvent, RunningStat; close_pairs, minimum_clearance (k-d tree)
├── experiments/                    new (2026-11-11): experiment toolset, never imported by the core (seeds, processes, measures, sinks, checkpoint, callbacks, runner, grid)
└── simulation/                     new
    ├── simulation.py               Simulation.step(decision_dt): the physics substeps, run by the kernel (kernel.py, D-33)
    ├── scenario.py                 activate, deactivate, start_mission, complete_mission, complete_arrived
    ├── obstacles.py                new (X3): occupancy and derived obstacles (§5)
    ├── admission.py                new (M3): admission headway, entry check, OriginQueue, admit (FR-S1)
    ├── invariants.py               check of §7 invariants
    └── state.py                    new (2026-11-11): snapshot(*objects), restore(data); a resumed run is bit-identical
```

Other folders:

```
docs/
├── architecture.md                 this document
├── analysis/                       analyses of experiment results (x1_compliant_pilot.md)
├── implementation/                 slice records of earlier work
└── legacy/                         superseded design documents
examples/                           consumers of the public API (see examples/README.md)
├── x1/  x2/  x3/                   verification experiments (§12.1, §12.3, §12.4)
├── m3_flow/                        demand sweep through the admission queue (§12.5)
├── corridor_flow/                  fixed-headway dispatch, viewer only
└── viewer/                         pygame-ce frontend shared by the examples
```

**Dependency rules:**
- `models` holds state and contracts.
- `nodes/*` operate on models and never import each other, except that piloting uses `Neighborhood`.
- `simulation/` composes the nodes.
- Laws stay pure.
- Loom imports neither SkyWeaver nor Reed (§1.1).

**Examples and experiments.**
- `examples/` (X1, X2, X3, M3) live inside Loom for now and use **only the public API**, exactly as an external experiment repository would. It will move to an experiments repository later.
- A public-API consumer test keeps examples and API in sync. This lesson comes from SkyWeaver, where examples drifted from the core API.

---

## 11. Decisions not taken (and why)

| Alternative | Decision | Reason |
|---|---|---|
| **Reed** (typed dataflow graph) inside the simulation | Not used | The step order is fixed and known, so a graph adds nothing. The domain is mutable objects shared by several writers, while Reed artifacts are values with one producer each. The cost is ~73 µs per push at 240 Hz. Reconsider only for experiment orchestration (above the simulation), if needed. |
| Central `World` with Spec/State split and id-keyed dicts | Not adopted | It trades object relations for id-consistency invariants without solving a requirement the current model cannot. |
| Struct-of-arrays (vectorized) numerics | Postponed | Only after profiling against the throughput benchmark; kept internal to the numerics. |
| Global `commit()` | Not adopted | One logical writer per datum is enough. |
| Mission state machine | Not now | Arriving and complete are derived. |
| Aircraft pool (re-use) | Opt-in since D-21 (2026-12-07) | `reuse_aircraft=True` on `start_mission` and `activate`; a pool policy stays with the caller. |

---

## 12. Implementation history and experiments

This section is historical up to §12.2 and records evidence from §12.1 on. Each subsection is a **dated record**: the definitions it uses were current when it was written. Definitions superseded since (loss of separation over d(v), "open decision S-02", `InfeasibleSeparation` as a criterion, the time headway) are kept as written; the current definitions are in `equations.md` and the history of changes in `decisions.md`.

**Two kinds of evidence (do not confuse them).** The test suite (`pytest`) checks that the code does what it specifies: contracts, invariants, formulas against hand-computed values, determinism, and that each experiment *runs and reports* its criteria. It does **not** require the experiments to pass. Whether the model meets an experiment's criteria (§12.1, §12.3, §12.4) is a separate result, recorded below. A green test suite is therefore verification of the implementation, not validation of the model.

### Migration from the previous code (completed)

| Previous | Now |
|---|---|
| aircraft list derived from `lane.formation.references` | `AircraftRegistry` |
| `ReferenceParticle.aircraft` | removed; `Mission` |
| `Lane.obstacles` (copied state, goes stale) | removed; derived obstacles (§5) |
| `aircraft_motion.decide(lane, …)` over references | `piloting.decide` over active aircraft |
| `aircraft_motion.advance(lane, commands, dt)` over formation members | `advance(active_aircraft, dt)` reading `aircraft.command` |
| `Commands` dict held by the caller | `aircraft.command` |
| `Pilot(aircraft, reference, neighborhood)` | `Pilot(aircraft, reference \| None, neighborhood)` |
| free rider in the example | a non-compliant pilot on a registered aircraft |
| `aircraft.py` ↔ `pilot/base.py` import cycle | fixed with a `TYPE_CHECKING` import |

**Order followed** (all done; results in §12.2–§12.5):
1. Implement what experiment X1 needs:
   - registry, mission, corridor;
   - `start_mission` / `complete_mission`;
   - decision over active aircraft;
   - `advance` over active aircraft;
   - invariant check;
   - tests on the new API.
2. **X1:** one compliant aircraft follows its reference along a one-lane corridor. The pass criterion and tolerances are fixed **before** running (§12.1).
3. **X2:** two compliant aircraft keep separation.
4. **X3:** a compliant aircraft meets a non-compliant aircraft hovering in the lane. Adds derived obstacles and the ballistic-stopping variant.

---

### 12.1 X1 pass criterion (fixed before the experiment)

X1 does **not** pass just because the aircraft arrives. Tracking errors are measured at every physics step:

  e_p(t) = ‖p_a(t) − p_r(t)‖,  e_v(t) = ‖v_a(t) − v_r(t)‖

| Criterion | Tolerance |
|---|---|
| Physical limits, every step | ‖v‖ ≤ v_max, ‖a‖ ≤ a_max, ‖Δa‖ ≤ j_max·dt (relative tolerance 1e-9); no exception raised |
| Maximum tracking error | max e_p ≤ aircraft radius (2.08 m) |
| Cruise tracking | RMS e_p ≤ 0.10 m and RMS e_v ≤ 0.05 m/s, over the window where the reference has held constant speed for ≥ 10 s |
| Convergence | e_p at the end of the cruise window ≤ e_p at its start |
| Oscillation | overshoot of the longitudinal error ≤ 10 % of the maximum transient error |
| Mission completion | s ≥ L within T_ref + 10 s, where T_ref is the reference's traversal time |

- **Also reported, without pass/fail:** the e_p(t) and e_v(t) series, settling time, and sensitivity to dt.
- **The cruise tolerances are a convention, not derived values** (accepted by Davi). They are fixed now so they cannot be tuned after seeing the result.

### 12.2 Implementation status (updated 2026-10-17)

| Commit | Content |
|---|---|
| `43c2199` | S0: recovery point (previous refactor, V1 fix, this document) |
| `78fa968` | S1–S6: registry, corridor, mission, Scenario operations, invariants, piloting, motion over active aircraft, simulation loop, public API, tests |
| `3183e6d` | S6: fixes from an independent review of the core |
| `a620a06` | S7: X1 experiment, interactive viewer, corridor-flow example |
| `d9949a0` | S8: documentation consolidation; old design documents moved to `docs/legacy/` |
| `05f4594` | YAML world configuration (`loom.config`) |
| `b98e274` | X1 analysis (`docs/analysis/x1_compliant_pilot.md`); X2; X3 with derived obstacles, `InfeasibleSeparation` and the ballistic option |
| `248b014` | M3/M4: origin admission queue, traffic metrics, overlap detection, `examples/m3_flow` |
| `77c7380` | documentation of X2, X3, M3/M4 |
| `720e1df` | metric fixes from the external review (2026-10-17): completion stamped at the removal boundary, global minimum clearance, per-mission travel distance |
| `52d316c` | documentation review (2026-10-17): `docs/README.md` (status of every document), `docs/equations.md`, `reed-sync` removed, `aircraft_motion` docs moved to `docs/legacy/` |
| `397d5de` | pilot decision (Davi, 2026-10-17): geometric tracking length L, critically damped; missions enter at v_min; new golden master G5 (§12.6) |
| `cd49d69` | documentation of the pilot decision |
| `5c38e1c` | separation slot with a floor at v_min, reserve on the count, derived operating speed, single aircraft profile (decisions S1–S14; §12.7) |
| `ee4a01c` | reference stops at the floor braking at most b_max (independent review); review fixes |
| `bb42d33` | floor intrusions recorded as events; `InfeasibleSeparation` removed |
| `7728a0c` | leader order maintained by events (F6; §12.8) |
| `6eccd15` | admission by space (F5; §12.8) |

**Behaviour preservation.** A golden master captured at `43c2199` (n = 1 and 5 aircraft, 60 s, every physics step) is reproduced **bit-identically** by the new implementation, at node level and through the full loop. The IDM, APF, kinematics and dynamics formulas are unchanged.

**Implementation notes (beyond or refining §6):**
- `start_mission(..., progress=0, speed=0)`: optional along-lane initial state, validated (0 ≤ progress < L, speed ≥ 0; starting at rest needs min_speed > 0). It supports analytical steady-state starts (FR-S4).
- `activate` rejects an aircraft that is already registered, even if inactive, unless `reuse_aircraft=True` and the registered object is the same and inactive (D-21).
- `Simulation` rejects duplicated corridors and lanes. `decision_interval` rejects missions on corridors outside the simulation. `Corridor` requires its lanes to run along its axis (a lateral offset is allowed).
- **Consumer hooks:**
  - `decision_interval(sim, dispatch=None, on_physics_step=None, *, on_arrivals=None, on_losses=None)` and `run(sim, duration, dispatch, on_interval, on_physics_step)`;
  - `on_losses` receives the aircraft removed by a collision at the boundary (D-24), then `on_arrivals` the missions completed there, both before `dispatch` (D-21), so a policy can hand a package over and request the next flight in the same decision;
  - `dispatch` is the caller's policy, applied after completions and before decisions;
  - the observers are read-only.
- Obstacles are derived (§5) since `b98e274`. With no obstacle present the behavior is bit-identical to the golden master.
- **Configuration files (`loom.config`, YAML).**
  - Loom reads the `world` section: time stepping (exact fractions such as `1/15` allowed), aircraft types, and corridors with their lanes.
  - Any other section (for example `experiment`) is returned untouched for the consumer.
  - Validation is strict: unknown or missing keys and invalid values raise `ConfigError` naming the entry.
  - The X1 world built from `examples/x1/x1.yaml` is bit-identical to the code-built one.
  - Dependency added: `pyyaml` (`types-PyYAML` for mypy). The `reed-sync` dependency was removed on 2026-10-17 and `uv lock` was run (`uv.lock` is ignored by git in this repository).

> **Superseded result.** Obtained with the previous pilot law and entry at rest. Current results: §12.6.

**X1 result** (`examples/x1/run.py`; metrics recomputed independently, all values identical):

| Criterion | Value | Threshold | Result |
|---|---|---|---|
| physical limits every step | ratio 1.0 (jolt at its limit) | ≤ 1 (+1e-9) | pass |
| max e_p | 20.47 m | ≤ 2.08 m | **fail** |
| cruise RMS e_p | 0.517 m | ≤ 0.10 m | **fail** |
| cruise RMS e_v | 0.165 m/s | ≤ 0.05 m/s | **fail** |
| cruise convergence | −3.10 m | ≤ 0 | pass |
| longitudinal overshoot ratio | 0.43 | ≤ 0.10 | **fail** |
| mission completion | 135.08 s | ≤ T_ref + 10 s | pass* |

\* The aircraft crossed s = L before its reference reached the destination, so the mission completed before T_ref existed. This is read as a pass and is flagged for confirmation.

**Reading of the result:**
- The compliant pilot behaves as an under-damped second-order tracker. Starting from rest, it lags its reference by up to 20.5 m about 6 s after dispatch, overshoots by 8.9 m, and decays over roughly 60 s.
- The cruise window, defined as starting 10 s after the reference reaches cruise speed, still contains that decay.
- The results are insensitive to the physics step (1/120, 1/240 and 1/480 s give the same numbers to three digits).
- Per the authorization, nothing was tuned and no tolerance was changed.

### 12.3 X2: two compliant aircraft keep separation

> **Superseded result.** Obtained with the previous pilot law and entry at rest. Current results: §12.6.

**Setup** (`examples/x2/`): one 2 km corridor, two compliant aircraft. Two cases:
- `desired_gap`: both start at cruise speed (15 m/s), spaced at the IDM desired gap s*(15) = 43.59 m;
- `sequential`: both start at rest at the origin, the second 6 s after the first (consumer dispatch policy).

**Criteria, fixed before running:** minimum surface clearance between the aircraft > 0; physical limits every step for both aircraft; both missions completed. Tracking errors are reported without pass/fail.

| Case | Min clearance | Limits | Completed | Result |
|---|---|---|---|---|
| `desired_gap` | 39.43 m | pass | 2 | **pass** |
| `sequential` | 39.46 m | pass | 2 | **pass** |

**Reported findings:**
- The IDM desired gap is not an IDM equilibrium when v equals the free speed v0: the equilibrium gap is s*(v)/√(1 − (v/v0)⁴), unbounded at v = v0. The follower brakes and the gap opens.
- The minimum aircraft gap (43.6 m) is below the APF interaction distance (d_safe = 55.3 m), so compliant aircraft at nominal spacing repel each other (open decision S-02). The repulsion is active about 2 % (`desired_gap`) and 0.7 % (`sequential`) of the time and disturbs the tracking of the lead aircraft (cruise RMS e_p 1.26 m in `desired_gap`).

### 12.4 X3: a stationary obstacle in the lane

> **Superseded result.** Obtained with the previous pilot law and entry at rest. Current results: §12.6.

**Setup** (`examples/x3/`): one compliant aircraft with a mission; one non-compliant aircraft hovering on the lane axis at 600 m (activated without a mission, zero-acceleration pilot). Run once per reference-update scheme.

**Criteria, fixed before running** (FR-R5, open decision 2 set to "bodies only"): the reference never reaches or passes the obstacle and no `InfeasibleSeparation` is raised; the final reference gap to the obstacle centre ≥ r_aircraft + r_obstacle = 4.16 m; the final reference speed ≤ 0.1 m/s; the aircraft–obstacle surface clearance stays > 0.

| Scheme | No reach/pass | Final gap to centre | Final ref. speed | Min clearance | Result |
|---|---|---|---|---|---|
| `semi_implicit_euler` | **fail** (raised at 54.2 s) | 4.0e-5 m | 1.1e-7 m/s | 33.04 m | **fail** |
| `ballistic` | **fail** (raised at 54.2 s) | 8.9e-6 m | 0.024 m/s | 33.07 m | **fail** |

**Reading:**
- Derived obstacles work: the hovering aircraft becomes the reference's leader and is never moved by reference motion.
- The reference creeps to the obstacle's **centre**. The IDM desired gap s* = β·(v·t_react + v²/2b) + closing term has no standstill (jam-distance) term and no body sizes, so s* → 0 as v → 0. The feasibility margin (gap − 4.16 m) is negative from 45.1 s in both schemes.
- The update scheme does not matter here: the defect is in the gap law, not in the integration. The aircraft itself stays 33 m away, because its pilot lags its reference and repels the obstacle.
- `InfeasibleSeparation` makes the failure explicit instead of letting the reference tunnel through the obstacle (the previous behavior).
- Nothing was tuned. Adding a standstill term s0 (as in the standard IDM and in MovSim) would change FR-R2 and is a decision for Davi.

### 12.5 M3 and M4: traffic, admission and metrics

**Mechanisms added (Loom):**
- **Admission (FR-S1, AD-12)**, `simulation/admission.py`:
  - headway from SkyCorridor: h_adm(R) = d(v_min)/v_min/(1 − R), with d(v) = v·t_react + v²/(2b);
  - spatial entry check, as at SUMO insertion: no active aircraft closer to the lane origin than d(v_min) + both radii;
  - `OriginQueue` (FIFO), retried at every decision boundary through `admit`; `AdmissionRecord.depart_delay` as SUMO's `departDelay`.
- **Metrics (FR-E1, FR-E5)**, `metrics.py`: `TrafficRecorder` samples at the end of every decision interval (throughput, traversal time, mean travel and instant speed, minimum clearance, arrivals, occupancy). Entry and completion are stamped at the boundary where the mission starts or is removed; the minimum clearance is over all pairs; the mean travel speed is total distance over total time, per mission (definitions: `docs/equations.md` §11). These three points were corrected in `720e1df` after an external review; re-running M3 changed only the mean travel speed (+0.3 %) and the traversal times (−1/15 s), not the table below. Safety definitions: *collision* = surface clearance < 0; *loss of separation* = consecutive aircraft (by progress) whose longitudinal surface gap is below the follower's d(v).
- **Overlap detection (FR-W5, detect only)**: `SimulationConfig.detect_overlaps` records an `Overlap` for every overlapping pair at every physics step in `Simulation.overlaps`; the run continues.
- **Collision loss (D-24)**: independently of `detect_overlaps`, the simulation records the onset of every contact in `Simulation.collisions` and removes both aircraft from the flight at the next decision boundary; they stay registered as lost.
- Demand (Poisson arrivals) is a consumer policy (`examples/m3_flow/run.py`).

> **Superseded result.** Obtained with the previous pilot law (M3 always entered at v_min). Current results: §12.6.

**M3 measurement** (`examples/m3_flow/`): 500 m corridor, one lane, v_min 5 m/s, cruise 15 m/s, R = 0.2, 240 s per demand level, 60 s warm-up, seed 7. No pass/fail.

Analytical baselines (FR-E3): admission capacity 1/h_adm = 1998 /h (1929 /h rounded to decision boundaries); kinematic capacity at cruise v/d(v) = 1549 /h; IDM desired-gap flow at cruise v/s*(v) = 1239 /h.

| Demand /h | Throughput /h | Mean depart delay | Still queued | Mean occupancy | Losses of separation (samples) | Collisions | Overlaps |
|---|---|---|---|---|---|---|---|
| 300 | 280 | 0.14 s | 0 | 2.5 | 0 | 0 | 0 |
| 600 | 660 | 1.7 s | 0 | 6.2 | 64 | 0 | 0 |
| 900 | 880 | 9.0 s | 3 | 8.5 | 218 | 0 | 0 |
| 1200 | 900 | 30.5 s | 22 | 8.9 | 269 | 0 | 0 |
| 1800 | 900 | 59.0 s | 54 | 9.0 | 274 | 0 | 0 |
| 2400 | 920 | 73.5 s | 87 | 9.0 | 274 | 0 | 0 |

**Reading:**
- The corridor saturates at about **900 /h**, below every analytical baseline. In saturation the median entry interval is 4.0 s against h_adm = 1.8 s: the binding constraint is the spatial entry check, because the previous aircraft leaves the origin slowly (it enters at 5 m/s and lags its reference, §12.2).
- No collision and no overlap at any level. Losses of separation appear from 600 /h: aircraft enter at v_min with the leader closer than the follower's d(v) as both accelerate.
- Without the spatial entry check (first attempt), repelled aircraft drifted behind the origin and new aircraft were inserted on top of them (min clearance −4.16 m). The check is therefore part of the admission rule.
- **Performance (NFR-1):** about 41 s of wall time per 240 s level at saturation (≈ 9 aircraft), i.e. ≈ 87 decision rounds per second. The NFR-1 target (300) is not met; profiling is still pending (AD-7).

**M4 coverage:** FR-S5 (derived obstacles, X3), FR-P4 (non-compliant pilot, X3), FR-W5 (overlap detection), FR-E5 (definitions above), FR-E4 (dt sensitivity in `examples/x1/run.py`). X3 itself fails (§12.4).

### 12.6 Pilot decision and re-run (2026-10-17)

> The X2, X3 and M3 results of this section are superseded by §12.7 (separation and capacity model). The pilot decision itself stands.

**Decisions (Davi):**
1. **Entry at v_min.** In the corridor model an aircraft enters at the lane's minimum speed; `start_mission` now defaults to v_min, as admission already did. This is the model, not a fix: alone it reduced the X1 peak error only from 20.5 m to 17.0 m.
2. **Attraction with a geometric tracking length L** (`docs/equations.md` §5): k_p = a_max/L, k_d = 2√k_p (critically damped), L = aircraft radius by default. The repulsion and d_safe are unchanged. The previous law tied the stiffness to the safety distance (lag up to 55 m) and lost damping with speed.

**Behavior preservation.** The reference trajectories of the golden master are still bit-identical to `43c2199` (reference motion does not depend on aircraft when there are no obstacles); the aircraft trajectories change by design. A new golden master **G5** was captured at `397d5de`.

**Results, with the criteria unchanged:**

| Experiment | Before | Now |
|---|---|---|
| X1 | fail (max e_p 20.47 m; overshoot 0.43) | **pass, 7/7** (max e_p 1.16 m; cruise RMS e_p ≈ 4e-12 m; overshoot 0; insensitive to dt) |
| X2 `desired_gap` | pass (min clearance 39.43 m) | **pass** (39.43 m); lead cruise RMS e_p 1.26 → 0.0019 m; repulsion active 2.0 → 5.6 % of the time |
| X2 `sequential` | pass (39.46 m) | **pass** (68.42 m; no repulsion: entering at v_min 6 s apart leaves a larger gap) |
| X3 (both schemes) | fail (reference reaches the obstacle centre; aircraft 33 m away) | **fail, and worse:** the reference still reaches the centre (`InfeasibleSeparation` at 53.6 s) and the aircraft now **touches the obstacle** (min clearance −0.05 m / −0.01 m) |

X1 completion: the aircraft still crosses s = L before its reference reaches the destination (1.16 m ahead while the reference brakes); the completion criterion is read as a pass, as before (open question 7).

**X3 reading.** This is the predicted cost of L = r: a compliant aircraft now follows its reference almost rigidly, so avoidance can no longer keep it away from an obstacle that its reference runs into. Safety rests on the reference being feasible, which makes the missing standstill distance (open question 5) the first issue to decide.

**M3 re-run** (same setup and seed):

| Demand /h | Throughput /h | Mean depart delay | Still queued | Mean occupancy | Mean travel speed | Losses of separation (samples) | Collisions | Overlaps |
|---|---|---|---|---|---|---|---|---|
| 300 | 280 | 0.13 s | 0 | 2.5 | 13.9 m/s | 0 | 0 | 0 |
| 600 | 680 | 0.39 s | 0 | 6.4 | 12.8 m/s | 0 | 0 | 0 |
| 900 | 880 | 0.87 s | 0 | 9.8 | 11.9 m/s | 24 | 0 | 0 |
| 1200 | 1180 | 1.7 s | 0 | 14.4 | 10.7 m/s | 561 | 0 | 0 |
| 1800 | 1440 | 19.4 s | 13 | 20.3 | 9.3 m/s | 3301 | 0 | 0 |
| 2400 | 1460 | 42.7 s | 45 | 20.7 | 9.2 m/s | 3548 | 0 | 0 |

- Saturation rises from ≈ 900 /h to **≈ 1450 /h**, between the IDM desired-gap flow (1239 /h) and the kinematic capacity (1549 /h), below the admission capacity (1998 /h). Aircraft now leave the origin with their references, so the entry check no longer binds first; the corridor congests instead (travel speed falls from 13.9 to 9.2 m/s).
- No collision and no overlap. Losses of separation (gap below the bare d(v)) grow with density: the IDM lets the gap fall below β·d(v) when the corridor is congested.
- **Performance:** ≈ 380 decision rounds per second with ~2.5 aircraft, ≈ 74 with ~10, ≈ 25 with ~20 (wall time 143 s for 240 s at 1800 /h).

**Jolt (jerk) limit, measured before deciding to remove it** (fraction of aircraft-steps at the limit, ‖Δa‖ ≥ 0.999·j_max·h):

| Scenario | All steps | Steps with a neighbor within d_safe |
|---|---|---|
| X1 (old pilot / new pilot) | 0.2 % / 0.3–0.5 % | — |
| M3 900 /h, 60 s | 6.1 % | 6.6 % |
| M3 1800 /h, 60 s | 10.3 % | 10.5 % |
| X3 until infeasibility | 1.2 % | 3.2 % |

With the stiffer pilot the jolt limit binds in 6–10 % of the steps in traffic, so it shapes interactions. **It was not removed** (open question 12).

### 12.7 Separation, standstill and capacity model (2026-10-17)

**Decisions (S1–S14):** `references/raw/discussions/2026-10-17_separation_and_capacity_model/decision_record.md`; equations: `docs/equations.md` §7, §9, §11. In short:
- one separation function, the **slot** = both bodies + reaction + braking, with the speed floored at v_min (s0 = slot(v_min));
- the reserve R applies to the **count** of aircraft (N_av = ⌊(1 − R)·N_max⌋), never to a gap;
- the operating (cruise) speed is **derived**: slot(v_op) = L/N_av; the admission headway is (L/N_av)/v_op;
- **homogeneous fleet** from a single aircraft profile (configuration key `aircraft`);
- references **brake and wait** at the floor (S14: speed capped so that braking at b_max stops at the floor; a hard backstop for obstacles appearing inside it).

**Verification before the experiments** (`tests/test_separation_model.py`): the slot and its floor; the capacity counts and v_op against an independent bisection; a reference approaching a stopped leader from 5 to 20 m/s, in both update schemes, never enters the floor, stops at slot(v_min) and never brakes harder than b_max; a reference inside the floor freezes; it resumes when the obstacle leaves. An independent review of the first implementation found that the floor was then enforced by an instantaneous stop (≈ 1180 m/s²); the braking cap fixed it (`ee4a01c`).

**Behavior preservation.** Golden master G6 captured at `5c38e1c`: a single aircraft (no leader) is bit-identical to G5; five aircraft change by design.

**Results (criteria unchanged; X3 gained the "obstacle leaves" case, criteria fixed before running):**

| Experiment | Result | Key numbers |
|---|---|---|
| X1 | **pass 7/7** | max e_p 0.39 m; operating speed 6.45 m/s (2 km lane, R = 0.2); the reference now reaches the destination (310.15 s) and the aircraft completes 4 ms earlier |
| X2 `desired_gap` | **pass** | start at v_op spaced at slot(v_op) = 14.29 m; min clearance 10.13 m |
| X2 `sequential` | **pass** | min clearance 33.90 m |
| X3, both schemes | **pass 4/4** | reference stops exactly at slot(v_min) = 11.368 m from the obstacle centre, at rest; aircraft–obstacle clearance ≥ 9.59 m |
| X3, obstacle leaves at 130 s, both schemes | **pass 4/4** | waits at 11.368 m at rest, resumes, mission completed at 349.5 s |

**S-02 is now visible:** at v_op the formation spacing (14.3 m centre to centre) is far inside the pilot's interaction distance (55.3 m surface): the repulsion is active 72 % (`desired_gap`) and 47 % (`sequential`) of the time, and pushes the lead aircraft ahead of its reference by 0.87 m on average (cruise RMS e_p 1.02 m). It stays below the radius, so X2 passes.

**M3 re-run** (500 m lane, R = 0.2: N_max = 43, N_av = 34, s = 14.71 m, v_op = 6.65 m/s, h = 2.21 s; entry capacity 1627 /h, 1588 /h on decision boundaries; flow peak v/slot(v) = 1627 /h at 6.9 m/s). The warm-up was raised to 120 s and the run to 360 s per level, because the traversal time (≈ 78 s at v_op) exceeded the previous 60 s warm-up.

| Demand /h | Throughput /h | Mean depart delay | Still queued | Mean occupancy | Mean travel speed | Min clearance | Losses of separation | Collisions | Overlaps |
|---|---|---|---|---|---|---|---|---|---|
| 300 | 300 | 0.33 s | 0 | 6.0 | 6.46 m/s | 7.40 m | 0 | 0 | 0 |
| 600 | 600 | 0.75 s | 0 | 12.2 | 6.22 m/s | 7.23 m | 0 | 0 | 0 |
| 900 | 930 | 1.9 s | 1 | 19.0 | 5.91 m/s | 7.22 m | 0 | 0 | 0 |
| 1200 | 1170 | 7.1 s | 1 | 25.3 | 5.60 m/s | 7.22 m | 0 | 0 | 0 |
| 1800 | 1185 | 58.8 s | 48 | 26.5 | 5.54 m/s | 7.22 m | 0 | 0 | 0 |
| 2400 | 1185 | 88.6 s | 114 | 26.5 | 5.54 m/s | 7.22 m | 0 | 0 | 0 |

- **Safety:** no collision, no overlap and **no loss of separation at any demand**; the minimum clearance equals the floor's free space (11.37 − 4.16 = 7.21 m).
- **Saturation ≈ 1185 /h**, 73 % of the designed entry capacity, with 26.5 aircraft in the lane instead of N_av = 34 and a speed of 5.5 m/s instead of v_op = 6.65 m/s. Two mechanisms explain it (analysis, not tuned):
  1. **IDM equilibrium below v_op** (risk noted in the decision record): with free speed v₀ = v_op the IDM's equilibrium gap is slot(v)/√(1 − (v/v₀)⁴). Its flow is at most ≈ 1305 /h (at 5 m/s), and ≈ 1156 /h at the measured 5.54 m/s, close to the measured 1185 /h.
  2. **Entry spacing below the floor:** the headway h = s/v_op is designed at v_op, but aircraft enter at v_min, so the spacing at entry is h·v_min = 11.06 m < slot(v_min) = 11.37 m. The entry check then waits; the measured median entry interval in saturation is 3.0 s instead of 2.27 s.
- **Performance:** ≈ 330 s of wall time per 360 s level in saturation (≈ 26 aircraft): ≈ 16 decision rounds per second.

### 12.8 Admission by space and event-maintained leader order (2026-10-17)

**Decisions F5 and F6** (`references/raw/discussions/2026-10-17_separation_and_capacity_model/decision_record.md` §9):
- **F5 — admission by space, not time.** The next aircraft enters when the origin is clear by the design spacing s = L/N_av (14.7 m on the M3 lane). The time headway s/v_op is gone.
- **F6 — leader order maintained by events** (the SUMO `MSLane` pattern). In-transit references are kept ordered by progress: `start_mission` inserts in order, and the floor prevents overtaking. The leader is the next reference ahead or the nearest obstacle ahead (binary search), and lane membership is checked once per reference and step. The old scan stays as the reference implementation. Invariant 6: formation ordered.

**Verification:**
- F6: 40 random lanes (unsorted, equal positions, off-lane references, obstacles at reference positions) give the same leader objects as the scan.
- G6 is bit-identical; 192 tests pass.
- Profiler on the saturated lane (30 aircraft, 10 s): 17.6 s → 7.9 s; leader search 10.1 s → 0.6 s.

**M3 re-run with admission by space** (same lane and seed; X1–X3 do not use admission and are unchanged):

| Demand /h | Throughput /h | Mean depart delay | Still queued | Mean occupancy | Mean travel speed | Min clearance | Losses of separation | Collisions | Overlaps | Floor intrusions |
|---|---|---|---|---|---|---|---|---|---|---|
| 300 | 300 | 0.39 s | 0 | 6.0 | 6.47 m/s | 10.64 m | 0 | 0 | 0 | 0 |
| 600 | 600 | 1.1 s | 0 | 12.1 | 6.24 m/s | 10.62 m | 0 | 0 | 0 | 0 |
| 900 | 930 | 3.1 s | 1 | 18.8 | 5.97 m/s | 10.59 m | 0 | 0 | 0 | 0 |
| 1200 | 1080 | 21.2 s | 7 | 22.6 | 5.83 m/s | 10.60 m | 0 | 0 | 0 | 0 |
| 1800 | 1080 | 70.7 s | 60 | 23.0 | 5.80 m/s | 10.62 m | 0 | 0 | 0 | 0 |
| 2400 | 1080 | 97.3 s | 126 | 23.1 | 5.80 m/s | 10.62 m | 0 | 0 | 0 | 0 |

**Reading:**
- **Saturation ≈ 1080 /h** (66 % of the design flow v_op/s = 1627 /h; 1185 /h with the time headway). Each entry now waits until the previous aircraft is 14.7 m from the origin. Entering at 5 m/s and accelerating, it takes ≈ 3.3 s to get there (3600/3.33 ≈ 1080 /h). The time headway admitted at ≈ 11.4 m.
- The minimum clearance is now ≈ 10.6 m = s − 2r in free flow: at entry, aircraft are never closer than the design spacing. Previously it was 7.2 m, the floor. This is a measured result for this lane and demand, not a bound: a blockage compresses traffic further (§12.9).
- No collision, overlap, loss of separation or floor intrusion at any demand.
- Wall time ≈ 131 s per 360 s level in saturation, ≈ 41 decision rounds per second (was 330 s, ≈ 16).

### 12.9 Third review round: occupancy, geometric intrusion, airspace separation, test categories (2026-10-17)

**Source:** two external reviews of the plan in `references/raw/discussions/2026-10-17_second_external_review/`. Decisions and rejected options are in `decisions.md` (A0–A4, B1–B6, C1).

**A0, blocked-corridor probe (before any change).**
- **Setup:** M3 lane, a hovering non-cooperative aircraft at 480 m, Poisson demand 3600 /h, 240 s.
- **Before A1:** occupancy reached **41** missions on a lane with N_av = 34 (N_max = 43). The compressed traffic freed the entry while the lane was full.
- **After A1 (`fb2e34d`):** occupancy is capped at **34**. There were no collisions, overlaps or floor intrusions, before or after.

**Finding (both runs).** The minimum surface clearance was **1.17 m**, between the lead aircraft and the obstacle at t ≈ 103.6 s:
- the lead's reference was stopped at the floor (468.63 m = 480 − 11.37);
- the aircraft itself was at 474.66 m, 6.03 m (2.9 L) ahead of it, with five neighbours inside d_safe.

The repulsion of the aircraft behind pushes the lead forward (`equations.md` §5: L is a gain scale, not a bound). Under A3 this counts as an airspace loss of separation. It was not "fixed" (§13, item 15): it is a result.

**Implemented:**
- **A1** (`fb2e34d`): admission requires occupancy < N_av and an entry clear by s.
- **A2** (`7d043a4`): floor intrusions are geometric, −(r_i + r_k) < g < slot(v_min). A level obstacle is recorded once and the reference moves on.
- **A3** (`8e71177`): *formation* loss of separation, the operational, speed-dependent slot within one formation, is kept. *Airspace* loss of separation is new: c_ij < c_min over all active pairs, with c_min by default the floor clearance less one tracking length (5.13 m; D-15, after the independent review found the floor clearance itself counted tracking noise in a jam) or a policy value. Collisions are included. Losses are reported as pair-samples and as onset events.
- **A4** (`9ae18e9`): four test categories (`testing.md`).
  - Regression snapshots of the X1–X3 criterion outcomes.
  - Acceptance tests for FR-S1 (blocked lane ≤ N_av) and Q10 (observers leave the state bit-identical).
  - Experiments never gate the suite.

**Unchanged results:**
- G6 is bit-identical after each step.
- X1, X2 and X3 do not use admission and pass as before.
- In M3, occupancy never exceeds 27 < 34, so the cap does not bind and the results of §12.8 stand. In free flow there is no airspace loss: the minimum clearance 10.6 m > c_min = 5.13 m.

## 13. Open questions

Status on 2026-10-17, after the third review round (§12.9). Struck-through items are decided. Each decision is recorded with its motivation, trade-offs and rejected options in `decisions.md`.

1. ~~Should a reference held at the destination lead the references behind it?~~ — **No** (D-10 in `decisions.md`). The lane ends at the destination, Q7 completes the mission when the aircraft crosses L, and F6 keeps held references out of the in-transit order.
2. ~~Admission parameters / R applied twice~~ — **decided** (§12.7, §12.8, A1): R applies only to the count. Admission requires occupancy < N_av **and** an entry clear by s = L/N_av; there is no time headway. Values of v_min and R for real scenarios are **scenario inputs** (the policy under study), not model decisions.
3. ~~Coupling: sequential or simultaneous?~~ — **sequential** (D-11). No defect has been traced to it, and AD-7 says to measure before changing.
4. Split and merge (future): **design choice recorded, not derived** (D-12). Moving the same reference between formations is preferred, because it keeps the reference's state and identity and invariant 3 holds. It does not follow logically from the mission's identity: a mission could also keep its identity with a new reference. Revisit when lane changes are implemented (roadmap step 5).
5. ~~Standstill distance~~ — **decided** (§12.7): s0 = slot(v_min); references stop at the floor and wait.
6. ~~X1 outcome and the value of L~~ — **decided**: entry at v_min, a critically damped attraction (ideal loop), L = r. L is a gain scale, not a bound (`equations.md` §5).
7. ~~Completion when the aircraft arrives before its reference~~ — **decided**: success.
8. ~~S-02~~ — **decided: keep as is.** Compliant aircraft of a formation repel each other at nominal spacing. Measured consequence: in a jam, the summed repulsion pushes the lead aircraft ahead of its stopped reference (§12.9).
9. ~~Corridor saturation~~ — **decided: accepted as the model's answer.** With admission by space (F5), a saturated lane carries ≈ 1080 /h, 66 % of the design flow 1627 /h (§12.8). The design flow is an optimistic estimate.
10. ~~Write discipline is a convention~~ — **kept as a convention, now tested** (D-13): `test_q10_observers_do_not_change_the_state` checks that a run with the recorder attached is bit-identical to one without. Read-only views or copies would cost performance (NFR-1).
11. **Compliant by configuration vs compliant by observation.** Conformance should be measured on trajectories (rules, tolerances, durations), separately from the pilot type. **Open:** roadmap step 4.
12. ~~Jolt limit~~ — **decided: kept** (S1). The physical justification is in `equations.md` §3. The value j_max = 20 m/s³ (τ = a_max/j_max ≈ 0.28 s) is an **explicit experimental hypothesis** (B5).
13. ~~InfeasibleSeparation~~ — **decided:** replaced by detect-only `FloorIntrusion` events, defined geometrically (A2).
14. **Performance (NFR-1)** — **open.** ≈ 41 decision rounds per second with ~23 aircraft (target 300). Next hot spots: reference motion (43 %) and aircraft motion (40 %). Proposed first step: scalar arithmetic on the lane axis (roadmap D2).
15. **Pilot behavior in a jam** (new, §12.9) — **open, deliberately not changed in this round.** The summed repulsion of a compressed formation pushes its lead aircraft into the obstacle's vicinity (1.17 m surface clearance). The review advised not to touch the pilot now; the case is kept as an experiment result for roadmap step 4.

---

## 14. Reference projects

Studied from `references/raw/projects/`:

| Project | What Loom takes from it |
|---|---|
| **dronechase** | Simulation / registry / navigator / task split; held command on the entity. |
| **HighwayEnv** | Road = lanes + vehicles + objects; derived leader and obstacles (`neighbour_vehicles`); act-then-step; arrival by longitudinal coordinate. |
| **SUMO** | Vehicle control as registry; insertion queue; `arrivalPos`; plan-then-execute step order. |
| **MovSim** | Accelerations-then-positions order; ballistic update with stopping rule. |
| **BlueSky** | Slower conflict-resolution timer (multi-rate); performance limits between command and kinematics. |
| **SkyCorridor** | Admission rule (`entry_delay`, headway) and analytical baselines (sustainable rate 1/h(v, R)). |
