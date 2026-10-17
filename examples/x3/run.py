"""X3: a compliant aircraft meets a stationary non-cooperative aircraft.

The hovering aircraft is activated without a mission, so it is a derived
obstacle of the lane (FR-S5). The reference of the compliant aircraft must
stop behind it (FR-R5) or the infeasibility must be reported. Each reference
update scheme from ``x3.yaml`` is run separately. Criteria were fixed before
running (docs/architecture.md section 12.4).

    uv run --group examples python examples/x3/run.py
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np

import loom

HERE = Path(__file__).resolve().parent
OUTPUT = HERE / "output"
DEFAULT_CONFIG = HERE / "x3.yaml"


class HoverPilot:
    """Non-compliant pilot: holds still (zero commanded acceleration)."""

    def __call__(
        self,
        aircraft: loom.Aircraft,
        reference: loom.ReferenceParticle | None,
        neighborhood: loom.Neighborhood,
    ) -> loom.Acceleration:
        return loom.Acceleration(np.zeros_like(aircraft.position))


def build(
    config: loom.LoadedConfig, scheme: str
) -> tuple[loom.Simulation, loom.Mission, loom.Aircraft]:
    settings = config.sections["experiment"]
    world = config.world
    world = dataclasses.replace(
        world, simulation=dataclasses.replace(world.simulation, reference_update=scheme)
    )
    sim, corridors = loom.build_simulation(world)
    corridor = corridors[settings["corridor"]]
    obstacle_spec = settings["obstacle"]
    obstacle = loom.make_aircraft(world, obstacle_spec["id"], pilot=HoverPilot())
    normal = np.cross(np.array([0.0, 0.0, 1.0]), corridor.direction)
    position = (
        corridor.origin
        + corridor.direction * float(obstacle_spec["progress"])
        + normal * float(obstacle_spec["lateral"])
    )
    loom.activate(
        sim.registry, obstacle, loom.Position(position), loom.Velocity(np.zeros(3))
    )
    plane = loom.make_aircraft(world, settings["aircraft_id"])
    mission = loom.start_mission(sim.registry, sim.missions, plane, corridor)
    return sim, mission, obstacle


def run_scheme(
    config: loom.LoadedConfig, scheme: str, leaves_at: float | None = None
) -> dict[str, Any]:
    """Run one scheme; with ``leaves_at`` the obstacle leaves at that time."""

    settings = config.sections["experiment"]
    sim, mission, obstacle = build(config, scheme)
    plane, reference, corridor = mission.aircraft, mission.reference, mission.corridor
    obstacle_start = obstacle.position.copy()
    rows: list[list[float]] = []
    left: list[float] = []
    completed: list[float] = []

    def dispatch(s: loom.Simulation) -> None:
        # Consumer policy: the hovering aircraft leaves (lands) at leaves_at.
        if leaves_at is not None and not left and s.time >= leaves_at - 1e-9:
            loom.deactivate(s.registry, s.missions, obstacle)
            left.append(s.time)
        if plane.id not in s.missions and not completed:
            completed.append(s.time)

    def observe(s: loom.Simulation) -> None:
        gap = corridor.progress(obstacle.position) - corridor.progress(
            reference.position
        )
        clearance = (
            float(np.linalg.norm(plane.position - obstacle.position))
            - plane.radius
            - obstacle.radius
        )
        rows.append(
            [
                s.time,
                gap,
                float(np.linalg.norm(reference.velocity)),
                clearance,
                corridor.progress(plane.position),
                float(np.linalg.norm(plane.velocity)),
            ]
        )

    error: str | None = None
    duration = float(
        settings["duration"] if leaves_at is None else settings["departure"]["duration"]
    )
    try:
        while sim.time < duration - 1e-9 and not completed:
            loom.decision_interval(sim, dispatch, observe)
    except loom.InfeasibleSeparation as exc:
        error = str(exc)

    data = np.asarray(rows)
    t, gap, v_ref, clearance, s_air, v_air = data.T
    bodies = plane.radius + obstacle.radius
    stop_gap = loom.slot(
        0.0,
        corridor.lanes[0].min_speed,
        reference.t_react,
        reference.b_max,
        reference.radius,
        obstacle.radius,
    )
    if leaves_at is not None:
        return _departure_result(
            scheme,
            leaves_at,
            left,
            completed,
            error,
            t,
            gap,
            v_ref,
            clearance,
            float(settings["criteria"]["rest_speed"]),
            stop_gap,
        )
    h = sim.config.physics_dt
    # Feasibility hypothesis (FR-R5 note): s >= s_min + v h + v^2 / 2b (leader at rest).
    margin = gap - (bodies + v_ref * h + v_ref**2 / (2.0 * reference.b_max))
    rest = float(settings["criteria"]["rest_speed"])
    criteria = [
        {
            "name": "reference never reaches or passes the obstacle",
            "value": float(gap.min()),
            "threshold": "gap > 0 and no InfeasibleSeparation",
            "passed": error is None and bool(gap.min() > 0.0),
        },
        {
            "name": "final reference gap to obstacle centre (m)",
            "value": float(gap[-1]),
            "threshold": f">= r_aircraft + r_obstacle = {bodies:.2f}",
            "passed": bool(gap[-1] >= bodies),
        },
        {
            "name": "final reference speed (m/s)",
            "value": float(v_ref[-1]),
            "threshold": f"<= {rest}",
            "passed": bool(v_ref[-1] <= rest),
        },
        {
            "name": "min surface clearance aircraft-obstacle (m)",
            "value": float(clearance.min()),
            "threshold": "> 0",
            "passed": bool(clearance.min() > 0.0),
        },
    ]
    first_negative = np.nonzero(margin < 0.0)[0]
    return {
        "scheme": scheme,
        "criteria": criteria,
        "passed": all(c["passed"] for c in criteria),
        "reported": {
            "infeasible_separation": error,
            "simulated_s": float(t[-1]),
            "obstacle_moved_m": float(
                np.linalg.norm(obstacle.position - obstacle_start)
            ),
            "min_feasibility_margin_m": float(margin.min()),
            "feasibility_margin_negative_from_s": None
            if len(first_negative) == 0
            else float(t[first_negative[0]]),
            "final_aircraft_progress_m": float(s_air[-1]),
            "final_aircraft_speed_mps": float(v_air[-1]),
            "obstacle_progress_m": float(corridor.progress(obstacle.position)),
            "expected_stop_gap_slot_v_min_m": stop_gap,
        },
        "_series": {
            "t": t,
            "gap": gap,
            "v_ref": v_ref,
            "clearance": clearance,
            "margin": margin,
        },
    }


def _departure_result(
    scheme: str,
    leaves_at: float,
    left: list[float],
    completed: list[float],
    error: str | None,
    t: np.ndarray,
    gap: np.ndarray,
    v_ref: np.ndarray,
    clearance: np.ndarray,
    rest: float,
    stop_gap: float,
) -> dict[str, Any]:
    """Criteria of the "obstacle leaves" case (wait, then resume)."""

    present = t < (left[0] if left else np.inf)
    waiting = present & (t >= leaves_at - 1.0)  # the last second before leaving
    criteria = [
        {
            "name": "reference never reaches the obstacle while it is present",
            "value": float(gap[present].min()),
            "threshold": "gap > 0 and no InfeasibleSeparation",
            "passed": error is None and bool(gap[present].min() > 0.0),
        },
        {
            "name": "min surface clearance aircraft-obstacle while present (m)",
            "value": float(clearance[present].min()),
            "threshold": "> 0",
            "passed": bool(clearance[present].min() > 0.0),
        },
        {
            "name": "reference speed in the last second before leaving (m/s)",
            "value": float(v_ref[waiting].max()) if waiting.any() else None,
            "threshold": f"<= {rest} (waiting)",
            "passed": bool(waiting.any() and v_ref[waiting].max() <= rest),
        },
        {
            "name": "mission completed after the obstacle left (s)",
            "value": completed[0] if completed else None,
            "threshold": f"> leave time {leaves_at:g} s, within the run",
            "passed": bool(completed and left and completed[0] > left[0]),
        },
    ]
    return {
        "scheme": f"{scheme}, obstacle leaves at {leaves_at:g} s",
        "criteria": criteria,
        "passed": all(c["passed"] for c in criteria),
        "reported": {
            "infeasible_separation": error,
            "obstacle_left_at_s": left[0] if left else None,
            "gap_while_waiting_m": float(gap[waiting].mean())
            if waiting.any()
            else None,
            "expected_stop_gap_slot_v_min_m": stop_gap,
            "mission_completed_at_s": completed[0] if completed else None,
        },
        "_series": {
            "t": t,
            "gap": np.where(present, gap, np.nan),  # no obstacle after it left
            "v_ref": v_ref,
            "clearance": clearance,
            "margin": gap * np.nan,
        },
    }


def report(results: list[dict[str, Any]]) -> str:
    lines = [
        "# X3 report: compliant aircraft and a stationary obstacle",
        "",
        "Generated by `examples/x3/run.py`. Criteria fixed before the experiment",
        "(`docs/architecture.md` section 12.4); a failure is a result, not a bug.",
        "",
    ]
    for r in results:
        lines += [
            f"## Scheme `{r['scheme']}`: {'PASS' if r['passed'] else 'FAIL'}",
            "",
            "| Criterion | Value | Threshold | Result |",
            "|---|---|---|---|",
        ]
        for c in r["criteria"]:
            value = "n/a" if c["value"] is None else f"{c['value']:.6g}"
            lines.append(
                f"| {c['name']} | {value} | {c['threshold']} | "
                f"{'pass' if c['passed'] else '**FAIL**'} |"
            )
        lines += ["", "Reported (no pass/fail):", ""]
        lines += [f"- `{k}`: {v}" for k, v in r["reported"].items()]
        lines.append("")
    return "\n".join(lines)


def figures(results: list[dict[str, Any]]) -> list[str]:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    palette = ["#2a78d6", "#eb6834", "#1baf7a", "#9b59b6"]
    muted, grid, surface = "#52514e", "#e4e3df", "#fcfcfb"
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
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for color, r in zip(palette, results, strict=False):
        s = r["_series"]
        axes[0].plot(s["t"], s["gap"], color=color, label=r["scheme"])
        axes[1].plot(s["t"], s["v_ref"], color=color, label=r["scheme"])
    axes[0].axhline(4.16, color=muted, ls="--", lw=1)
    stop = results[0]["reported"].get("expected_stop_gap_slot_v_min_m")
    if stop is not None:
        axes[0].axhline(stop, color=muted, ls=":", lw=1)
    axes[0].set_yscale("symlog", linthresh=1.0)
    axes[0].set_ylabel("reference gap to obstacle (m)")
    axes[0].legend(frameon=False)
    axes[0].set_title(
        "X3: reference approaching a hovering aircraft "
        "(dashed: bodies; dotted: slot(v_min))",
        loc="left",
    )
    axes[1].set_ylabel("reference speed (m/s)")
    axes[1].set_xlabel("simulation time (s)")
    fig.tight_layout()
    path = OUTPUT / "fig_x3.png"
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return [str(path)]


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the X3 experiment")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    args = parser.parse_args()
    config = loom.config.load(args.config)
    OUTPUT.mkdir(exist_ok=True)
    settings = config.sections["experiment"]
    results = [run_scheme(config, scheme) for scheme in settings["schemes"]]
    results += [
        run_scheme(config, scheme, float(settings["departure"]["leaves_at"]))
        for scheme in settings["schemes"]
    ]
    clean = [{k: v for k, v in r.items() if k != "_series"} for r in results]
    (OUTPUT / "x3_metrics.json").write_text(json.dumps(clean, indent=2))
    text = report(results)
    (OUTPUT / "x3_report.md").write_text(text)
    for path in figures(results):
        print("figure:", path)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
