# Loom — Simulation Architecture

**Status:** adopted (October 2026). **Implemented for X1** on branch `x1-simulation-core`; implementation notes and the X1 result are in §12.2.
**Scope:** the simulation core: aircraft, references, lanes, corridors, missions, and the time-stepping loop. Reed and any graph orchestration are **out of scope** (§11).

---

## 1. Purpose

Loom simulates aircraft flying structured corridors (UAM).
- Each compliant aircraft is guided by a **virtual reference particle** that moves along a lane according to the Intelligent Driver Model (IDM).
- A **pilot** commands the aircraft to track its reference while avoiding neighbors.
- Non-compliant aircraft fly under the same physics without a reference, and appear to lanes as obstacles.

This document fixes *who exists, who knows whom, who writes what, and in which order things happen*. Equations live in `docs/legacy/flight_dynamics_docs/equations.md` (kept; the rest of that folder describes the superseded design).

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
- Re-using an aircraft for later missions (a pool, as in dronechase's `arm` / `disarm`) is deferred.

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
def decision_interval(scenario, simulation, registry, missions, corridors, cfg):
    scenario.complete_arrived(registry, missions)
    scenario.admit(registry, missions, corridors)
    active = registry.active()
    neighborhood = Neighborhood(active)
    for aircraft in active:
        aircraft.command = aircraft.pilot(aircraft, reference_of(aircraft), neighborhood)
    simulation.step(cfg.decision_dt)      # substeps × (aircraft motion, then reference motion)
```

**Properties:**
- **Decide everything, then move everything.** All commands come from the same snapshot, and all aircraft advance from the same pre-step state, then commit together. The result does not depend on aircraft order.
- **Insertion and removal happen outside the motion phase.** This is the SUMO / MovSim pattern.
- **Coupling is sequential (Lie / Gauss–Seidel):** aircraft first, then references, which see aircraft at t+h. It is first order in h. A simultaneous (Jacobi) scheme is the documented alternative; the choice is still provisional.

---

## 9. Laws and numerical schemes

| Law | Where | Notes |
|---|---|---|
| exact constant-acceleration kinematics | `nodes/aircraft_motion/kinematics.py` | ballistic for aircraft |
| acceleration shaping (a_max, j_max, v_max envelope) | `nodes/aircraft_motion/dynamics.py` | applied between command and kinematics, like BlueSky's performance limits |
| IDM, planned speed v_ref(x) = min(v_acc, v_max, v_cruise, v_brake) | `nodes/reference_motion/lane_dynamics.py` | desired gap s* = β·(v·t_react + v²/2b) + closing term, β = 1/(1−R) |
| compliant pilot (APF) | `models/pilot/compliant.py` | **sums** attraction to the reference and repulsion from neighbors |

- **Reference update, experimental variant (X3).** Ballistic update with a stopping rule, as in MovSim's `Vehicle.updatePositionAndSpeed`:
  - advance = v·h + ½·a·h² if a·h ≥ −v, otherwise −v²/(2a);
  - v ← max(0, v + a·h).

  It gives the correct stopping position. It does not by itself guarantee stopping before the leader; that needs a feasibility criterion, still a hypothesis.
- **Methodology note.** BlueSky *selects* between autopilot and conflict-resolution commands. Loom's compliant pilot *sums* attraction and repulsion. Selection-based pilots and velocity-obstacle methods (ORCA/RVO2) are possible future comparisons.

---

## 10. Module layout

Current folders are kept. New files are marked **new**.

```
src/loom/
├── models/                         state and contracts; never imports nodes/ at runtime
│   ├── aircraft.py                 Aircraft (+ command)
│   ├── pilot/base.py, compliant.py
│   ├── reference_particle.py       (no aircraft pointer)
│   ├── formation.py
│   ├── lane.py                     (no obstacle list)
│   ├── corridor.py                 new
│   ├── mission.py                  new: Mission, reference_of, lane_of
│   └── registry.py                 new: AircraftRegistry
├── config.py                       YAML world configuration: schema, validation, build_simulation, make_aircraft
├── nodes/                          operations on the domain (historical name)
│   ├── aircraft_motion/            advance(active_aircraft, dt); dynamics; kinematics; neighborhood
│   ├── reference_motion/           advance(lane, obstacles, dt); lane_dynamics (IDM)
│   └── piloting/                   new: decide(active_aircraft, missions, neighborhood) → writes aircraft.command
└── simulation/                     new
    ├── simulation.py               Simulation.step(decision_dt): substeps of aircraft then reference motion
    ├── scenario.py                 start_mission, complete_mission, admission, completion
    └── invariants.py               check of §7 invariants
```

**Dependency rules:**
- `models` holds state and contracts.
- `nodes/*` operate on models and never import each other, except that piloting uses `Neighborhood`.
- `simulation/` composes the nodes.
- Laws stay pure.
- Loom imports neither SkyWeaver nor Reed (§1.1).

**Examples and experiments.**
- `examples/x1/` lives inside Loom for now and uses **only the public API**, exactly as an external experiment repository would. It will move to an experiments repository later.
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
| Aircraft pool (re-use) | Deferred | Not needed for the first experiments. |

---

## 12. Migration from the current code

| Current | Target |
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

**Order of work:**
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

### 12.2 Implementation status (2026-10-16)

| Commit | Content |
|---|---|
| `43c2199` | S0: recovery point (previous refactor, V1 fix, this document) |
| `78fa968` | S1–S6: registry, corridor, mission, Scenario operations, invariants, piloting, motion over active aircraft, simulation loop, public API, tests |
| `3183e6d` | S6: fixes from an independent review of the core |
| `a620a06` | S7: X1 experiment, interactive viewer, corridor-flow example |

**Behaviour preservation.** A golden master captured at `43c2199` (n = 1 and 5 aircraft, 60 s, every physics step) is reproduced **bit-identically** by the new implementation, at node level and through the full loop. The IDM, APF, kinematics and dynamics formulas are unchanged.

**Implementation notes (beyond or refining §6):**
- `start_mission(..., progress=0, speed=0)`: optional along-lane initial state, validated (0 ≤ progress < L, speed ≥ 0; starting at rest needs min_speed > 0). It supports analytical steady-state starts (FR-S4).
- `activate` rejects an aircraft that is already registered, even if inactive. Re-use (the pool) stays deferred.
- `Simulation` rejects duplicated corridors and lanes. `decision_interval` rejects missions on corridors outside the simulation. `Corridor` requires its lanes to run along its axis (a lateral offset is allowed).
- **Consumer hooks:**
  - `decision_interval(sim, dispatch=None, on_physics_step=None)` and `run(sim, duration, dispatch, on_interval, on_physics_step)`;
  - `dispatch` is the caller's policy, applied after completions and before decisions;
  - the observers are read-only.
- Obstacles are passed as `()` to reference motion; derived obstacles belong to X3.
- **Configuration files (`loom.config`, YAML).**
  - Loom reads the `world` section: time stepping (exact fractions such as `1/15` allowed), aircraft types, and corridors with their lanes.
  - Any other section (for example `experiment`) is returned untouched for the consumer.
  - Validation is strict: unknown or missing keys and invalid values raise `ConfigError` naming the entry.
  - The X1 world built from `examples/x1/x1.yaml` is bit-identical to the code-built one.
  - Dependency added: `pyyaml` (`types-PyYAML` for mypy). `uv.lock` must be refreshed with `uv lock`.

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

## 13. Open questions

1. Should a reference held at the destination act as a leader for the references behind it?
2. Admission parameters: headway rule (from SkyCorridor's `entry_delay`) and v, R for the first scenarios. When the entry is blocked, aircraft wait in an origin queue (SUMO insertion-queue pattern), and the entry delay is reported.
3. Coupling: keep sequential, or switch to simultaneous?
4. Split and merge (future): move the reference between formations, or create a new one? Invariant 3 must hold either way.
5. Feasibility criterion for stopping behind a leader (hypothesis, X3).
6. **X1 outcome:** what to do about the compliant pilot's transient (gain design, start-up policy, or criteria) is a modelling decision, not a code fix (§12.2).
7. Completion when the aircraft arrives before its reference: confirm the reading of the completion criterion (§12.2).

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
