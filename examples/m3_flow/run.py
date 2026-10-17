"""M3 flow: demand, admission queue and traffic metrics on one corridor.

For each demand level of ``flow.yaml`` (Poisson arrivals, a consumer
policy), aircraft request entry at the corridor origin; Loom's admission
mechanism (headway s / v_op from the lane's derived capacity, plus a clear
entry) lets them in, and ``loom.TrafficRecorder`` measures the FR-E1 metrics.
The measured throughput is compared with analytical baselines (FR-E3), all
from the separation slot slot(v) = 2r + v t_react + v^2 / 2b
(``loom.lane_capacity``):

* capacity counts N_max = floor(L / slot(v_min)) and N_av = floor((1 - R) N_max);
* operating speed v_op (slot(v_op) = L / N_av) and admission headway s / v_op;
  the entry capacity 1 / h, also with entries rounded up to decision
  boundaries;
* the peak of the equilibrium flow v / slot(v) (no reserve), at
  v* = max(sqrt(2r 2b), v_min): the lane's physical capacity.

There are no pass/fail criteria: M3 measures.

    uv run --group examples python examples/m3_flow/run.py
    uv run --group examples python examples/m3_flow/run.py --demand 600 1200
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

import loom

HERE = Path(__file__).resolve().parent
OUTPUT = HERE / "output"
DEFAULT_CONFIG = HERE / "flow.yaml"


class PoissonDemand:
    """Consumer dispatch policy: Poisson arrivals into an origin queue."""

    def __init__(
        self,
        world: loom.WorldConfig,
        queue: loom.OriginQueue,
        per_hour: float,
        seed: int,
    ) -> None:
        self.world, self.queue = world, queue
        self.rate = per_hour / 3600.0
        self.rng = np.random.default_rng(seed)
        self.next_arrival = self.rng.exponential(1.0 / self.rate)
        self.count = 0

    def __call__(self, sim: loom.Simulation) -> None:
        while self.next_arrival <= sim.time:
            plane = loom.make_aircraft(self.world, f"uav-{self.count:05d}")
            self.queue.request(plane, self.next_arrival)
            self.count += 1
            self.next_arrival += self.rng.exponential(1.0 / self.rate)
        loom.admit(sim, self.queue)


def build(
    config: loom.LoadedConfig, per_hour: float
) -> tuple[loom.Simulation, PoissonDemand]:
    settings = config.sections["experiment"]
    sim, corridors = loom.build_simulation(config.world)
    queue = loom.OriginQueue(corridors[settings["corridor"]])
    demand = PoissonDemand(config.world, queue, per_hour, int(settings["seed"]))
    return sim, demand


def baselines(config: loom.LoadedConfig) -> dict[str, float]:
    settings = config.sections["experiment"]
    _, corridors = loom.build_simulation(config.world)
    lane = corridors[settings["corridor"]].lanes[0]
    profile = config.world.aircraft.profile
    capacity = lane.capacity(profile)
    h = capacity.headway
    dt = config.world.simulation.decision_dt
    h_rounded = math.ceil(h / dt - 1e-9) * dt
    r, b = profile.radius, profile.b_max
    v_peak = max(math.sqrt(2.0 * r * 2.0 * b), lane.min_speed)
    peak_slot = loom.slot(v_peak, lane.min_speed, profile.t_react, b, r, r)
    return {
        "max_aircraft": capacity.max_aircraft,
        "available_aircraft": capacity.available_aircraft,
        "spacing_m": capacity.spacing,
        "operating_speed_mps": capacity.operating_speed,
        "admission_headway_s": h,
        "entry_capacity_per_hour": 3600.0 / h,
        "entry_capacity_decision_rounded_per_hour": 3600.0 / h_rounded,
        "flow_peak_speed_mps": v_peak,
        "flow_peak_per_hour": 3600.0 * v_peak / peak_slot,
    }


def run_level(config: loom.LoadedConfig, per_hour: float) -> dict[str, Any]:
    settings = config.sections["experiment"]
    sim, demand = build(config, per_hour)
    recorder = loom.TrafficRecorder(sim)
    started = time.perf_counter()
    error = None
    try:
        loom.run(
            sim,
            float(settings["duration"]),
            dispatch=demand,
            on_interval=recorder.on_interval,
        )
    except loom.InfeasibleSeparation as exc:
        error = str(exc)
    delays = [r.depart_delay for r in demand.queue.admitted]
    summary = recorder.summary(warmup=float(settings["warmup"]))
    summary.update(
        {
            "demand_per_hour": per_hour,
            "requested": demand.count,
            "admitted": len(demand.queue.admitted),
            "still_queued": len(demand.queue),
            "mean_depart_delay_s": float(np.mean(delays)) if delays else None,
            "max_depart_delay_s": float(np.max(delays)) if delays else None,
            "overlap_events": len(sim.overlaps),
            "infeasible_separation": error,
            "wall_clock_s": time.perf_counter() - started,
        }
    )
    return summary


def _fmt(x: object) -> str:
    if x is None:
        return "n/a"
    return f"{x:.4g}" if isinstance(x, float) else str(x)


def report(base: dict[str, float], levels: list[dict[str, Any]]) -> str:
    lines = [
        "# M3 flow report: demand, admission and traffic metrics",
        "",
        "Generated by `examples/m3_flow/run.py`. No pass/fail: M3 measures.",
        "",
        "## Analytical baselines (FR-E3)",
        "",
    ]
    lines += [f"- `{k}`: {v:.6g}" for k, v in base.items()]
    lines += [
        "",
        "## Measured (FR-E1)",
        "",
        "| demand /h | throughput /h | mean depart delay (s) | still queued "
        "| mean occupancy | mean travel speed (m/s) | min clearance (m) "
        "| collisions (samples) | overlaps (steps) "
        "| losses of separation (samples) |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in levels:
        lines.append(
            "| "
            + " | ".join(
                _fmt(r[k])
                for k in (
                    "demand_per_hour",
                    "throughput_per_hour",
                    "mean_depart_delay_s",
                    "still_queued",
                    "mean_occupancy",
                    "mean_travel_speed_mps",
                    "min_clearance_m",
                    "collisions",
                    "overlap_events",
                    "losses_of_separation",
                )
            )
            + " |"
        )
    return "\n".join(lines) + "\n"


def figures(base: dict[str, float], levels: list[dict[str, Any]]) -> list[str]:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    blue, muted, grid, surface = "#2a78d6", "#52514e", "#e4e3df", "#fcfcfb"
    plt.rcParams.update(
        {
            "figure.facecolor": surface,
            "axes.facecolor": surface,
            "axes.grid": True,
            "grid.color": grid,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "lines.linewidth": 2,
            "font.size": 10,
        }
    )
    demand = [r["demand_per_hour"] for r in levels]
    flow = [r["throughput_per_hour"] for r in levels]
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(demand, flow, color=blue, marker="o", label="measured throughput")
    top = max(demand + flow)
    ax.plot([0, top], [0, top], color=muted, lw=1, ls=":", label="throughput = demand")
    ax.axhline(
        base["entry_capacity_decision_rounded_per_hour"],
        color=muted,
        ls="--",
        lw=1,
        label="entry capacity s / v_op (decision-rounded)",
    )
    ax.axhline(
        base["flow_peak_per_hour"],
        color=muted,
        ls="-.",
        lw=1,
        label="peak of the equilibrium flow v / slot(v)",
    )
    ax.set_xlabel("demand (aircraft / h)")
    ax.set_ylabel("throughput (aircraft / h)")
    ax.set_title("M3: throughput against demand", loc="left")
    ax.legend(frameon=False)
    fig.tight_layout()
    path = OUTPUT / "fig_m3_throughput.png"
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return [str(path)]


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the M3 flow measurements")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument(
        "--demand",
        type=float,
        nargs="*",
        default=None,
        help="demand levels (aircraft per hour); default: from the file",
    )
    args = parser.parse_args()
    config = loom.config.load(args.config)
    levels_wanted = args.demand or config.sections["experiment"]["demand_per_hour"]
    OUTPUT.mkdir(exist_ok=True)
    base = baselines(config)
    levels = []
    for per_hour in levels_wanted:
        levels.append(run_level(config, float(per_hour)))
        print(
            f"demand {per_hour}/h done in {levels[-1]['wall_clock_s']:.1f} s",
            flush=True,
        )
    (OUTPUT / "m3_metrics.json").write_text(
        json.dumps({"baselines": base, "levels": levels}, indent=2)
    )
    text = report(base, levels)
    (OUTPUT / "m3_report.md").write_text(text)
    for path in figures(base, levels):
        print("figure:", path)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
