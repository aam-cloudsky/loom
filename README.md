# Loom
A computational framework for modeling and simulating dynamic airspace systems.

Loom simulates aircraft traffic in structured urban air mobility (UAM) corridors: aircraft entering a corridor, keeping separation, reacting to each other and to aircraft that do not follow the rules, and the resulting flow. It is the domain and world engine of the ecosystem (in the way PyBullet is for robotics): experiment repositories, and later SkyWeaver, import it. Loom depends on neither SkyWeaver nor Reed.


## Scope

It is intended to define the domain entities, interactions, and mechanisms required to construct and simulate these systems. Research experiments, scenario-specific analyses, and study-specific implementations are intentionally kept outside Loom. Each experiment should consume Loom as a dependency rather than become part of the framework itself.

Loom provides **mechanisms**: aircraft registry, corridors and lanes, missions, reference motion, piloting, physics, admission queues, derived obstacles, traffic metrics, YAML world configuration. **Policies** (demand, dispatch schedule, termination, study metrics) belong to the consumers.

**Who this is for.** Researchers who want to run traffic experiments on corridors. You need Python, basic kinematics (position, velocity, acceleration) and, to change the models, some familiarity with car-following models (IDM) and feedback control.


## The core idea in three objects

- **Aircraft:** the physical body (position, velocity, acceleration, limits). It moves under exact constant-acceleration kinematics, with acceleration, jolt and speed limits.
- **Reference particle:** a virtual point that moves along a lane following a car-following model (IDM). It is *where the aircraft should be*: it keeps the separation and the speed profile of the lane.
- **Pilot:** computes the aircraft's acceleration to follow its reference and to avoid neighbors. The aircraft can lag, overshoot or deviate from its reference; that gap is part of what Loom measures.

A **mission** links one aircraft, one corridor and one reference. Aircraft without a mission (non-compliant aircraft) fly under the same physics; while one occupies a lane, the lane's references treat it as an obstacle. Every decision period (1/15 s by default) the pilots compute commands; the physics then advances in smaller steps (1/240 s) with those commands held.


## First run

```bash
uv sync --group examples
```

```python
import numpy as np
import loom

config = loom.config.load("examples/x1/x1.yaml")      # reads the `world` section
sim, corridors = loom.build_simulation(config.world)
corridor = corridors["main"]
aircraft = loom.make_aircraft(config.world, "uav", "uav-1")
mission = loom.start_mission(sim.registry, sim.missions, aircraft, corridor)

for _ in range(6):
    loom.run(sim, 2.0)  # 2 more simulated seconds
    s = corridor.progress(aircraft.position)
    ahead = s - corridor.progress(mission.reference.position)
    speed = np.linalg.norm(aircraft.velocity)
    print(f"t={sim.time:4.1f} s  progress={s:6.1f} m  speed={speed:5.2f} m/s  "
          f"aircraft ahead of reference by {ahead:+.3f} m")
```

Output:

```text
t= 2.0 s  progress=  14.7 m  speed=10.92 m/s  aircraft ahead of reference by -1.025 m
t= 4.0 s  progress=  42.2 m  speed=15.18 m/s  aircraft ahead of reference by -0.653 m
t= 6.0 s  progress=  72.5 m  speed=15.10 m/s  aircraft ahead of reference by -0.103 m
t= 8.0 s  progress= 102.6 m  speed=15.01 m/s  aircraft ahead of reference by -0.010 m
t=10.0 s  progress= 132.6 m  speed=15.00 m/s  aircraft ahead of reference by -0.001 m
t=12.0 s  progress= 162.6 m  speed=15.00 m/s  aircraft ahead of reference by -0.000 m
```

**How to read it.** The aircraft enters the corridor at the lane's minimum speed (5 m/s) and accelerates to the cruise speed (15 m/s). It does not sit exactly on its reference: while the reference accelerates, the aircraft lags by about 1 m (less than its radius, 2.08 m), briefly exceeds the cruise speed to catch up, and then tracks it to the millimetre. The lag is set by the pilot's tracking length, which defaults to the aircraft radius (`docs/equations.md` §5).

```bash
uv run --group examples python examples/x1/view.py   # the same run in the interactive viewer
uv run pytest && uv run mypy && uv run ruff check src tests examples
```


## What exists, what is known not to work, what is planned

| | |
|---|---|
| **Implemented** | one-lane corridors; the compliant (reference-tracking) pilot; non-compliant aircraft as a mechanism (an aircraft without a mission, with a pilot written by the consumer, e.g. the hovering pilot of `examples/x3`); derived obstacles; admission queue at the corridor origin; traffic and safety metrics; overlap detection; YAML configuration; pygame-ce viewer |
| **Known limitations** | a reference stops at an obstacle's centre because the IDM gap has no standstill term, and the compliant aircraft now follows it into contact (X3 fails); speed falls with traffic: ≈ 380 decision rounds per second with ~2 aircraft, ≈ 25 with ~20 (NFR-1 target: 300) |
| **Planned, not implemented** | lane changes, split and merge; two directions; multiple connected corridors; trajectory-based conformance measures |

Details and open questions: `docs/architecture.md` §12–§13.


## Documentation

Start at [`docs/README.md`](docs/README.md): reading order, the status (current, analysis, proposal, historical) of every document, the research question and the roadmap.
