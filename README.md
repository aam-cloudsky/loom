# Loom
A computational framework for modeling and simulating dynamic airspace systems.

Loom provides computational models for representing the dynamics of airspace systems, including aircraft motion, traffic interactions, infrastructure, and network-level behavior. It is the domain and world engine of the ecosystem (in the way PyBullet is for robotics): experiment repositories, and later SkyWeaver, import it. Loom depends on neither SkyWeaver nor Reed.


## Scope

It is intended to define the domain entities, interactions, and mechanisms required to construct and simulate these systems. Research experiments, scenario-specific analyses, and study-specific implementations are intentionally kept outside Loom. Each experiment should consume Loom as a dependency rather than become part of the framework itself.

Loom provides mechanisms (aircraft registry, corridors and lanes, missions, reference motion, piloting, physics, admission queues, derived obstacles, traffic metrics, YAML world configuration). Policies (demand, dispatch schedule, termination, study metrics) belong to the consumers.


## Quick start

```python
import loom

config = loom.config.load("examples/x1/x1.yaml")      # reads the `world` section
sim, corridors = loom.build_simulation(config.world)
aircraft = loom.make_aircraft(config.world, "uav", "uav-1")
loom.start_mission(sim.registry, sim.missions, aircraft, corridors["main"])
loom.run(sim, 60.0)
```

```bash
uv sync --group examples
uv run pytest && uv run mypy && uv run ruff check src tests examples
uv run --group examples python examples/x1/view.py   # interactive viewer
```


## Documentation

- `docs/architecture.md`: architecture, contracts, step order, experiment criteria and results (§12).
- `docs/analysis/`: analyses of experiment results.
- `examples/README.md`: the examples (X1, X2, X3, M3 flow) and the viewer.
- `docs/legacy/`: superseded design documents.
