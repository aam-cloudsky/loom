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

A **mission** links one aircraft, one corridor and one reference. Aircraft without a mission (non-compliant aircraft) fly under the same physics; while one occupies a lane, the lane's references treat it as an obstacle. Every decision period (1/15 s by default) the pilots compute commands; the physics then advances in smaller steps (1/60 s by default; the example configurations write 1/240 s) with those commands held.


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
aircraft = loom.make_aircraft(config.world, "uav-1")  # the single aircraft profile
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
t= 2.0 s  progress=  12.1 m  speed= 6.61 m/s  aircraft ahead of reference by -0.171 m
t= 4.0 s  progress=  25.1 m  speed= 6.47 m/s  aircraft ahead of reference by -0.016 m
t= 6.0 s  progress=  38.0 m  speed= 6.45 m/s  aircraft ahead of reference by -0.001 m
t= 8.0 s  progress=  51.0 m  speed= 6.45 m/s  aircraft ahead of reference by -0.000 m
t=10.0 s  progress=  63.9 m  speed= 6.45 m/s  aircraft ahead of reference by -0.000 m
t=12.0 s  progress=  76.8 m  speed= 6.45 m/s  aircraft ahead of reference by -0.000 m
```

**How to read it.** The aircraft enters the corridor at the lane's minimum speed (5 m/s) and accelerates to the lane's **operating speed, 6.45 m/s**. That speed is not configured: it is derived from the lane's capacity and its reserve (R = 0.2 keeps 20 % of the 175 slots of this 2 km lane free, and the remaining 140 aircraft, spread evenly, can fly at 6.45 m/s; `docs/equations.md` §11). The aircraft lags its reference by less than 0.2 m while it accelerates (less than its radius, 2.08 m), then tracks it to the millimetre.

```bash
uv run --group examples python examples/x1/view.py   # the same run in the interactive viewer
uv run pytest && uv run mypy && uv run ruff check src tests examples
```

The same checks run on every push and pull request, on Linux, with the golden masters on macOS (`.github/workflows/ci.yml`; see `docs/testing.md`).



## Many aircraft: the Rust engine

The physics phase also runs in Rust, with the same equations
(`rust/loom_kernel`, decision D-31). Build the extension once:

```bash
uv pip install ./rust/loom_kernel
```

Check that it loads, then run the parity tests with the extension required
(they fail, instead of skipping, if it does not import):

```bash
uv run python -c "import loom_kernel"
```

```bash
LOOM_REQUIRE_KERNEL=1 uv run pytest -q tests/test_engine_parity.py
```

Then choose it per simulation: `SimulationConfig(engine="rust")`. The Python
engine stays the default and the reference; `tests/test_engine_parity.py`
compares the two. The pace bench measures both:

```bash
uv run python benchmarks/pace.py --engine rust --n 1000 --seconds 60 --header
```

## What exists, what is known not to work, what is planned

| | |
|---|---|
| **Implemented** | one-lane corridors; one separation slot (bodies, reaction, braking) with a mandatory floor at the lane minimum speed; lane capacity with a reserve and a derived operating speed; the compliant (reference-tracking) pilot; non-compliant aircraft as a mechanism (an aircraft without a mission, with a pilot written by the consumer, e.g. the hovering pilot of `examples/x3`); derived obstacles; admission queue at the corridor origin; traffic and safety metrics; overlap detection; YAML configuration; pygame-ce viewer |
| **Known limitations** | all aircraft of a simulation are identical (homogeneous fleet, by design); a saturated lane carries ≈ 66 % of its design flow (`docs/architecture.md` §12.8); in a jam, the summed repulsion of compliant aircraft can push the lead aircraft close to an obstacle (1.17 m in the blocked-corridor probe, §12.9; the reference tracking length L is a gain scale, not a bound); speed falls with traffic: ≈ 41 decision rounds per second with ~23 aircraft (NFR-1 target: 300) |
| **Planned, not implemented** | lane changes, split and merge; two directions; multiple connected corridors; trajectory-based conformance measures |

Details and open questions: `docs/architecture.md` §12–§13.


## Loom as a service

Loom can also run as a process of its own. A client describes a network in meters, starts a run and receives the positions of the aircraft over a WebSocket while the run advances:

```bash
uv sync --locked --extra service
uv run python -m loom.service --port 8100
```

The description of a network, the commands and the frames are in [`docs/service.md`](docs/service.md). The service is an optional extra; the core keeps numpy, pyyaml and scipy.

## Documentation

Start at [`docs/README.md`](docs/README.md): reading order, the status (current, analysis, proposal, historical) of every document, the research question and the roadmap.
