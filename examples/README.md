# Loom examples

Every example uses **only Loom's public API** (`import loom`), exactly as an
external experiment repository would. They will move to an experiments
repository later.

Install the example dependencies once (pygame-ce for the viewer; matplotlib
is optional, for the figures):

```bash
uv sync --group examples
uv pip install matplotlib   # optional, figures
```

## Configuration files

Each example reads a YAML file next to it (`x1/x1.yaml`, `x2/x2.yaml`,
`x3/x3.yaml`, `m3_flow/flow.yaml`, `corridor_flow/corridor_flow.yaml`); pass
another one with `--config`.

- `world:` is read by Loom (`loom.config`): time stepping (exact fractions
  such as `1/15` are allowed), the single `aircraft` profile (every aircraft
  is built from it: homogeneous fleet), corridors and lanes. A lane has a
  width, a minimum speed and a capacity reserve R; its operating (cruise)
  speed is derived, not configured. Unknown keys and invalid values are
  rejected with the path of the entry.
- `experiment:` is read by the example: dispatch or demand policy, run
  length, acceptance criteria, viewer settings.

The criteria in `x1.yaml`, `x2.yaml` and `x3.yaml` were fixed before the
experiments (`docs/architecture.md` §12.1, §12.3, §12.4); changing them after
seeing results turns a test into a fit.

| Example | Question | Result (2026-10-17, `docs/architecture.md` §12.7) |
|---|---|---|
| `x1/` | Does one aircraft track its reference? | pass (since the pilot decision; failed before, `docs/analysis/x1_compliant_pilot.md`) |
| `x2/` | Do two compliant aircraft keep separation? | pass (both cases) |
| `x3/` | Does a reference stop behind a hovering aircraft, wait, and resume when it leaves? | pass (stops at slot(v_min) = 11.37 m; both schemes, both cases) |
| `m3_flow/` | How much traffic does the corridor carry? | measurement: saturates near 1140 aircraft/h after D-18 (1080 before), admission by space; no loss of separation of either kind |

**Tests and results are different evidence** (`docs/testing.md`).
`tests/test_examples.py` checks that each example runs and that its
pre-registered outcomes did not change (regression snapshots of X1, both X2
cases, X3 in both schemes and both cases): an unintended change fails the
suite, an intended one updates the snapshot and is recorded in
`docs/decisions.md`. It does not make passing a requirement, and it pins the
pass/fail outcomes only, not the measured values. The results in this table
come from running the examples.

## `x1/` — one aircraft follows its reference

The first experiment of the simulation core (`docs/architecture.md` §12.1).

```bash
uv run --group examples python examples/x1/run.py    # headless: metrics, report, figures
uv run --group examples python examples/x1/run.py --config my_x1.yaml
uv run --group examples python examples/x1/view.py   # interactive viewer
```

`run.py` records every physics step and evaluates the criteria fixed before
the experiment (physical limits, tracking error, cruise RMS, convergence,
overshoot, completion). It writes `examples/x1/output/` (ignored by git):
`x1_report.md`, `x1_metrics.json`, `x1_series.npz` and `fig_*.png`.
A failing criterion is a result, not an error.

## `x2/` — two compliant aircraft keep separation

```bash
uv run --group examples python examples/x2/run.py                    # both cases
uv run --group examples python examples/x2/view.py --case desired_gap
uv run --group examples python examples/x2/view.py --case sequential
```

`desired_gap` starts both aircraft at the lane's operating speed, spaced at
the IDM desired gap (the slot at that speed); `sequential` dispatches them at
v_min 6 s apart. Criterion: the bodies
never touch (surface clearance > 0), physical limits hold, both missions
complete. Tracking errors and the APF repulsion are reported. Writes
`examples/x2/output/` (`x2_report.md`, `x2_metrics.json`, figures).

## `x3/` — a stationary obstacle in the lane

```bash
uv run --group examples python examples/x3/run.py                    # both schemes
uv run --group examples python examples/x3/view.py --scheme ballistic
```

A non-compliant aircraft hovers on the lane axis at 600 m. It is activated
without a mission, so Loom derives it as an obstacle of the lane and the
compliant aircraft's reference treats it as a leader. Each reference update
scheme (`semi_implicit_euler`, `ballistic`) is run separately. Criteria: the
reference never reaches the obstacle, stops at least both radii behind its
centre, at rest; the aircraft keeps a positive clearance. A second case
(`departure` in `x3.yaml`) makes the hovering aircraft leave at 130 s: the
reference must wait at rest, then resume, and the mission must complete.
Writes `examples/x3/output/`.

## `m3_flow/` — demand, admission queue and traffic metrics

```bash
uv run --group examples python examples/m3_flow/run.py               # all demand levels
uv run --group examples python examples/m3_flow/run.py --demand 300 1200
uv run --group examples python examples/m3_flow/view.py --demand 900
```

Aircraft arrive at the corridor origin as a Poisson process (consumer policy)
and wait in a `loom.OriginQueue`; `loom.admit` lets the next one in when the
lane holds fewer than N_av missions and there is space: every aircraft is at
least the design spacing s = L/N_av from the origin (admission by occupancy
and space, not time).
`loom.TrafficRecorder` measures throughput, depart delay, occupancy, speeds,
minimum clearance, collisions, formation losses of separation (operational)
and airspace losses of separation (all active pairs); overlaps are detected
at every physics step (`detect_overlaps: true`). The report compares the
measured throughput with the analytical baselines from `loom.lane_capacity`
(N_max, N_av, spacing, operating speed, entry capacity, and the peak of the
equilibrium flow v/slot(v)). No pass/fail. Writes
`examples/m3_flow/output/` (`m3_report.md`, `m3_metrics.json`,
`fig_m3_throughput.png`). Each level simulates 360 s (120 s warm-up) and takes about 40–340 s of wall
time (more aircraft, slower).

The viewer shows the origin queue length and the mean depart delay.

## `corridor_flow/` — several aircraft dispatched one after another

```bash
uv run --group examples python examples/corridor_flow/view.py
uv run --group examples python examples/corridor_flow/view.py --headway 8 --count 20
```

The dispatch rule (one aircraft every `--headway` seconds) is a *consumer
policy* written in the example; Loom only provides the mechanisms.

## `viewer/` — the interactive frontend

A read-only pygame-ce frontend shared by the examples. It renders any
`loom.Simulation` top-down: an overview strip of the whole corridor, a camera
following the selected aircraft, and a side panel with execution counters
(decisions and physics steps per simulated and per real second, frame rate,
achieved speed), the selected aircraft's speed, acceleration, progress and
tracking error (e_p, e_v), and 30-second strip charts.

| Key | Action |
|---|---|
| SPACE | pause / resume |
| RIGHT | one decision interval (while paused) |
| UP / DOWN | speed ×2 / ÷2 (simulated seconds per real second) |
| TAB | select the next aircraft |
| F | follow the selected aircraft on/off |
| mouse wheel | zoom |
| R | restart · H help · ESC quit |

A failure inside the simulation stops it and is shown on screen (never
hidden). For headless checks: `--frames N --screenshot out.png` (with
`SDL_VIDEODRIVER=dummy`).
