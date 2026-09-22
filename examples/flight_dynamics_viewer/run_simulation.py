"""Step 1 driver + Step 2 viewer generator for the Flight Dynamics example.

Runs a `Scenario` (see `scenario.py`) through a single long-lived Reed
`Session` opened once over `build_flow()` -- not one `flight_dynamics_step`
call per step, which would rebuild a fresh `Flow`/`Session` every step,
defeating the point of `flow.py`'s `Sampled` annotations -- and writes
one self-contained `output.html` with the whole trace embedded inline
and a small canvas player. See `PLAN.md` for the full architecture and
`docs/step-01-architect-results.md`/`docs/step-02-architect-results.md`
for the design decisions this driver and viewer make.

Usage (from the repository root, in a real Terminal where `.venv`'s
binaries actually run -- this file cannot be executed from the
`device_bash` sandbox it was authored in; see
`docs/step-01-validator-results.md`, "Tooling/package validation"):

    uv run python examples/flight_dynamics_viewer/run_simulation.py
    uv run python examples/flight_dynamics_viewer/run_simulation.py --scenario collision

Writes `examples/flight_dynamics_viewer/output.html` for the default
`convoy` scenario, or `output_<scenario>.html` for any other scenario.
Open the file with a double-click -- no server, no build step, no new
runtime dependency beyond what `pyproject.toml` already declares.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType

from reed import Session

from loom.models.aircraft import AircraftId, AircraftStates
from loom.nodes.flight_dynamics.artifacts.events import CollisionEvent, Events
from loom.nodes.flight_dynamics.artifacts.inputs import (
    AircraftFleet,
    DeltaT,
    OperatingConditionsSet,
    PerceptionConfig,
    Pilots,
)
from loom.nodes.flight_dynamics.artifacts.state import NextAircraftStates
from loom.nodes.flight_dynamics.flow import build_flow
from scenario import SCENARIOS, Scenario


@dataclass(frozen=True)
class StepRecord:
    """One simulation step's worth of data for the trace."""

    step: int
    time: float
    positions: dict[AircraftId, tuple[float, float]]
    collisions: list[tuple[AircraftId, AircraftId]]


def run(scenario: Scenario) -> list[StepRecord]:
    """Drive `scenario` through one long-lived `Session`, step by step.

    Opens exactly one `Flow`/`Session` for the whole run and feeds the
    five `Sampled` run-scoped inputs exactly once (`flow.py`'s "Sampled
    inputs" doc section) -- the pattern `flight_dynamics_step`
    deliberately does NOT use (it rebuilds a fresh `Session` every call,
    appropriate for a single-step facade). A multi-step driver like this
    one is exactly what `Sampled` exists for: without it, holding one
    `Session` open across many steps would require re-feeding every
    input on every step for Reed's default `ALL_INPUTS_CHANGED` policy
    to re-fire anything.
    """
    flow = build_flow()
    session: Session = flow.session()

    session.feed(AircraftFleet(by_id=MappingProxyType(dict(scenario.aircraft))))
    session.feed(Pilots(by_aircraft=MappingProxyType(dict(scenario.pilots))))
    session.feed(
        OperatingConditionsSet(
            by_aircraft=MappingProxyType(dict(scenario.operating_conditions))
        )
    )
    session.feed(PerceptionConfig(radius=scenario.radius))
    session.feed(DeltaT(seconds=scenario.delta_t))

    states = scenario.initial_states
    records: list[StepRecord] = []

    for step in range(scenario.num_steps):
        snapshot = session.invoke(states)

        next_states = snapshot[NextAircraftStates]
        events = snapshot[Events]

        collisions = [
            (event.aircraft_ids[0], event.aircraft_ids[1])
            for event in events
            if isinstance(event, CollisionEvent)
        ]

        records.append(
            StepRecord(
                step=step,
                time=(step + 1) * scenario.delta_t,
                positions={
                    s.aircraft_id: (float(s.position[0]), float(s.position[1]))
                    for s in next_states.states
                },
                collisions=collisions,
            )
        )

        # Reed dispatches a fed value by its exact runtime type
        # (`Session._record_input`), so feeding `next_states` (a
        # `NextAircraftStates`) straight back in as next iteration's
        # trigger would find zero consumers -- rewrap into a plain
        # `AircraftStates` first, exactly as `flight_dynamics_step`
        # does (flow.py's own docstring paragraph on this) and as
        # `PLAN.md`'s Phase 1 explicitly calls out.
        states = AircraftStates(states=next_states.states)

    return records


_HTML_TEMPLATE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>Flight Dynamics Viewer</title>
<style>
  :root { color-scheme: light dark; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    margin: 0;
    padding: 16px;
    background: #111318;
    color: #e8e8ec;
  }
  h1 { font-size: 18px; margin: 0 0 4px; }
  p.desc { color: #9aa0ad; margin: 0 0 16px; max-width: 640px; }
  #stage {
    background: #1a1d24;
    border: 1px solid #2a2e38;
    border-radius: 8px;
    display: block;
  }
  #controls {
    display: flex;
    align-items: center;
    gap: 10px;
    margin-top: 12px;
    max-width: 640px;
  }
  button {
    background: #2a2e38;
    color: #e8e8ec;
    border: 1px solid #3a3f4b;
    border-radius: 6px;
    padding: 6px 12px;
    cursor: pointer;
    font-size: 14px;
  }
  button:hover { background: #353a46; }
  input[type=range] { flex: 1; }
  #stepLabel { min-width: 90px; text-align: right; font-variant-numeric: tabular-nums; }
  #legend { margin-top: 10px; display: flex; gap: 16px; flex-wrap: wrap; font-size: 13px; color: #b8bcc6; }
  .swatch { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 6px; vertical-align: middle; }
  #eventLine { margin-top: 8px; min-height: 18px; font-size: 13px; color: #ff6b6b; }
</style>
</head>
<body>
  <h1>Flight Dynamics Viewer</h1>
  <p class="desc">Scenario: <strong id="scenarioName"></strong> -- <span id="scenarioDesc"></span></p>
  <canvas id="stage" width="640" height="480"></canvas>
  <div id="controls">
    <button id="stepBack">&#9664;</button>
    <button id="playPause">Play</button>
    <button id="stepFwd">&#9654;</button>
    <input id="scrub" type="range" min="0" max="0" value="0" step="1" />
    <span id="stepLabel">step 0 / 0</span>
  </div>
  <div id="legend"></div>
  <div id="eventLine"></div>

<script>
const TRACE = __TRACE_JSON__;

const canvas = document.getElementById("stage");
const ctx = canvas.getContext("2d");
const scrub = document.getElementById("scrub");
const stepLabel = document.getElementById("stepLabel");
const playPauseBtn = document.getElementById("playPause");
const eventLine = document.getElementById("eventLine");
const legend = document.getElementById("legend");

document.getElementById("scenarioName").textContent = TRACE.scenario;
document.getElementById("scenarioDesc").textContent = TRACE.description;

const COLORS = ["#5aa9e6", "#f2b134", "#7dd87d", "#e6789a", "#c88bf0", "#f07d4a"];
const aircraftIds = TRACE.aircraft_ids;
const colorOf = {};
aircraftIds.forEach((id, i) => { colorOf[id] = COLORS[i % COLORS.length]; });

legend.innerHTML = aircraftIds
  .map((id) => '<span><span class="swatch" style="background:' + colorOf[id] + '"></span>' + id + "</span>")
  .join("");

// frame 0 is the initial state; frame N is TRACE.steps[N-1]
const numFrames = TRACE.steps.length + 1;
scrub.max = String(numFrames - 1);

function positionsForFrame(frame) {
  if (frame === 0) return TRACE.initial_positions;
  return TRACE.steps[frame - 1].positions;
}

function collisionsForFrame(frame) {
  if (frame === 0) return [];
  return TRACE.steps[frame - 1].collisions;
}

function bounds() {
  const xs = [];
  const ys = [];
  aircraftIds.forEach((id) => {
    const p0 = TRACE.initial_positions[id];
    xs.push(p0[0]); ys.push(p0[1]);
  });
  TRACE.steps.forEach((s) => {
    aircraftIds.forEach((id) => {
      const p = s.positions[id];
      xs.push(p[0]); ys.push(p[1]);
    });
  });
  const pad = 20;
  const minX = Math.min(...xs) - pad, maxX = Math.max(...xs) + pad;
  const minY = Math.min(...ys) - pad, maxY = Math.max(...ys) + pad;
  return { minX, maxX, minY: Math.min(minY, -pad), maxY: Math.max(maxY, pad) };
}

const B = bounds();

function toCanvas(x, y) {
  const w = canvas.width, h = canvas.height;
  const sx = w / Math.max(1e-6, (B.maxX - B.minX));
  const sy = h / Math.max(1e-6, (B.maxY - B.minY));
  const s = Math.min(sx, sy);
  const cx = (x - B.minX) * s;
  const cy = h - (y - B.minY) * s; // flip Y so "up" on screen matches +y
  return [cx, cy];
}

let currentFrame = 0;
let playing = false;
let playTimer = null;

function draw(frame) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  aircraftIds.forEach((id) => {
    ctx.strokeStyle = colorOf[id];
    ctx.globalAlpha = 0.4;
    ctx.beginPath();
    let started = false;
    for (let f = 0; f <= frame; f++) {
      const p = positionsForFrame(f)[id];
      const [cx, cy] = toCanvas(p[0], p[1]);
      if (!started) { ctx.moveTo(cx, cy); started = true; }
      else { ctx.lineTo(cx, cy); }
    }
    ctx.stroke();
    ctx.globalAlpha = 1.0;
  });

  const pos = positionsForFrame(frame);
  aircraftIds.forEach((id) => {
    const [cx, cy] = toCanvas(pos[id][0], pos[id][1]);
    ctx.fillStyle = colorOf[id];
    ctx.beginPath();
    ctx.arc(cx, cy, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#e8e8ec";
    ctx.font = "11px sans-serif";
    ctx.fillText(id, cx + 9, cy - 9);
  });

  const collisions = collisionsForFrame(frame);
  if (collisions.length > 0) {
    collisions.forEach((pair) => {
      const [a, b] = pair;
      const pa = pos[a], pb = pos[b];
      const [cxA, cyA] = toCanvas(pa[0], pa[1]);
      const [cxB, cyB] = toCanvas(pb[0], pb[1]);
      const mx = (cxA + cxB) / 2, my = (cyA + cyB) / 2;
      ctx.strokeStyle = "#ff3b3b";
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(mx - 10, my - 10); ctx.lineTo(mx + 10, my + 10);
      ctx.moveTo(mx + 10, my - 10); ctx.lineTo(mx - 10, my + 10);
      ctx.stroke();
      ctx.lineWidth = 1;
    });
    eventLine.textContent = "Collision at step " + frame + ": " + collisions.map((p) => p.join(" x ")).join(", ");
  } else {
    eventLine.textContent = "";
  }

  scrub.value = String(frame);
  stepLabel.textContent = "step " + frame + " / " + (numFrames - 1);
}

function setFrame(frame) {
  currentFrame = Math.max(0, Math.min(numFrames - 1, frame));
  draw(currentFrame);
}

document.getElementById("stepBack").addEventListener("click", () => { stop(); setFrame(currentFrame - 1); });
document.getElementById("stepFwd").addEventListener("click", () => { stop(); setFrame(currentFrame + 1); });
scrub.addEventListener("input", (e) => { stop(); setFrame(parseInt(e.target.value, 10)); });

function stop() {
  playing = false;
  playPauseBtn.textContent = "Play";
  if (playTimer) { clearInterval(playTimer); playTimer = null; }
}

function play() {
  if (currentFrame >= numFrames - 1) { currentFrame = 0; }
  playing = true;
  playPauseBtn.textContent = "Pause";
  playTimer = setInterval(() => {
    if (currentFrame >= numFrames - 1) { stop(); return; }
    setFrame(currentFrame + 1);
  }, 400);
}

playPauseBtn.addEventListener("click", () => { playing ? stop() : play(); });

draw(0);
</script>
</body>
</html>
"""


def _trace_json(scenario: Scenario, records: list[StepRecord]) -> str:
    """Serialize `scenario` + `records` to a plain JSON-able structure.

    `np.ndarray` values never reach here directly -- `run()` already
    converts every position to a plain `(float, float)` tuple (z is
    locked at 0 for V1, `loom.models.geometry`, so only x/y are kept).
    """
    aircraft_ids = sorted(scenario.aircraft.keys())
    initial = {
        s.aircraft_id: (float(s.position[0]), float(s.position[1]))
        for s in scenario.initial_states.states
    }
    steps = [
        {
            "step": r.step,
            "time": r.time,
            "positions": {aid: list(r.positions[aid]) for aid in aircraft_ids},
            "collisions": [list(pair) for pair in r.collisions],
        }
        for r in records
    ]
    payload = {
        "scenario": scenario.name,
        "description": scenario.description,
        "aircraft_ids": aircraft_ids,
        "initial_positions": {aid: list(initial[aid]) for aid in aircraft_ids},
        "steps": steps,
    }
    return json.dumps(payload)


def render_html(scenario: Scenario, records: list[StepRecord]) -> str:
    """Build the self-contained viewer page for one run's trace."""
    trace_json = _trace_json(scenario, records)
    return _HTML_TEMPLATE.replace("__TRACE_JSON__", trace_json)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run a Flight Dynamics scenario and write a viewer HTML file."
    )
    parser.add_argument(
        "--scenario",
        choices=sorted(SCENARIOS),
        default="convoy",
        help="Which scenario.py scenario to run (default: convoy).",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help=(
            "Output HTML path (default: output.html for the convoy "
            "scenario, output_<scenario>.html otherwise)."
        ),
    )
    args = parser.parse_args()

    scenario = SCENARIOS[args.scenario]()
    records = run(scenario)

    out_path = args.out
    if out_path is None:
        directory = Path(__file__).resolve().parent
        filename = (
            "output.html"
            if args.scenario == "convoy"
            else f"output_{args.scenario}.html"
        )
        out_path = directory / filename

    html = render_html(scenario, records)
    out_path.write_text(html, encoding="utf-8")

    total_collisions = sum(len(r.collisions) for r in records)
    print(
        f"Wrote {out_path} ({scenario.num_steps} steps, "
        f"{total_collisions} collision event(s)). "
        "Open it in a browser -- no server needed."
    )


if __name__ == "__main__":
    main()
