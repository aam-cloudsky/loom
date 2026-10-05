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

## `aircraft_motion_free_rider`

Interactive sandbox for the multi-rate aircraft-motion flow
(`loom.nodes.aircraft_motion.flow`): one 5 km lane of compliant traffic,
physics at 240 Hz, pilot decisions at 15 Hz, rendering at about 60 FPS, plus
one user-controlled **free rider**. The free rider is a physical aircraft that
compliant pilots see through the `Neighborhood`, but it belongs to no
`Formation`, has no reference particle and no pilot.

```bash
uv run --group examples python examples/aircraft_motion_free_rider/example.py
```

The map is static (the view only jumps when the free rider leaves it).
Controls: arrows/WASD fly (desired velocity; release to hover), Shift slow,
Space hover, `[`/`]` simulation speed, mouse wheel zoom, drag to pan, C centre
on the free rider, R interaction radii, P pause, Esc quit.

Headless run with a scripted free rider (no pygame needed):

```bash
uv run python examples/aircraft_motion_free_rider/example.py --headless --duration 600
```
