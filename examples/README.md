# Loom examples

Every example uses **only Loom's public API** (`import loom`), exactly as an
external experiment repository would. They will move to an experiments
repository later.

Install the example dependencies once (pygame-ce for the viewer; matplotlib
is optional, for the X1 figures):

```bash
uv sync --group examples
uv pip install matplotlib   # optional, X1 figures
```

## Configuration files

Each example reads a YAML file next to it (`x1/x1.yaml`,
`corridor_flow/corridor_flow.yaml`); pass another one with `--config`.

- `world:` is read by Loom (`loom.config`): time stepping (exact fractions
  such as `1/15` are allowed), aircraft types, corridors and lanes. Unknown
  keys and invalid values are rejected with the path of the entry.
- `experiment:` is read by the example: dispatch policy, run length, X1
  acceptance criteria, viewer speed.

The X1 criteria in `x1.yaml` were fixed before the experiment; changing them
after seeing results turns a test into a fit.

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
