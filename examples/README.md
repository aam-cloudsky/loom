# Loom examples

## `flight_dynamics_viewer`

A minimal, dependency-free validator for `FlightDynamicsFlow`: runs a
small scenario through the flow and writes one self-contained HTML file
you can open by double-clicking, with a canvas player (play/pause, step,
scrub) showing the aircraft move.

Run it from the repository root:

```bash
uv run python examples/flight_dynamics_viewer/run_simulation.py
```

This writes `examples/flight_dynamics_viewer/output.html` — a
three-aircraft convoy, 8 steps, car-following holding every follower
behind its leader with no collision. Open the file in any browser.

To see the collision marker fire (a deliberate, hand-arranged two-aircraft
head-on scenario, one step):

```bash
uv run python examples/flight_dynamics_viewer/run_simulation.py --scenario collision
```

This writes `examples/flight_dynamics_viewer/output_collision.html`.

See `examples/flight_dynamics_viewer/PLAN.md` for the architecture and
`AGENTS.md`/`IMPLEMENTATION_STATE.md` (same directory) for how this
example is developed and governed — a separate track from the core
flow's own `docs/flight_dynamics_docs/`.

**Note:** `examples/` is intentionally outside `pyproject.toml`'s
`ruff` `src = [...]` and pytest `testpaths = [...]` — it is neither
production code nor a test suite, so lint and tests never touch it.
