"""X2: two compliant aircraft keep separation (headless experiment).

Two cases from ``x2.yaml``: a start at the IDM desired gap and a sequential
dispatch from rest. Criteria were fixed before running
(docs/architecture.md section 12.3). Writes ``examples/x2/output/``:
``x2_report.md``, ``x2_metrics.json`` and figures (if matplotlib is
installed). A failing criterion is a result, not an error.

    uv run --group examples python examples/x2/run.py
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "x1"))

import metrics  # noqa: E402  (X1 metrics, reused for reporting)

import loom  # noqa: E402

OUTPUT = HERE / "output"
DEFAULT_CONFIG = HERE / "x2.yaml"


def desired_gap(speed: float, t_react: float, b_max: float, reserve: float) -> float:
    """IDM desired gap at equal speeds: s* = (v t + v^2 / 2b) / (1 - R)."""

    return (speed * t_react + speed**2 / (2.0 * b_max)) / (1.0 - reserve)


def run_case(config: loom.LoadedConfig, case: dict[str, Any]) -> dict[str, Any]:
    settings = config.sections["experiment"]
    sim, corridors = loom.build_simulation(config.world)
    corridor = corridors[settings["corridor"]]
    lane = corridor.lanes[0]
    planes = [
        loom.make_aircraft(config.world, settings["aircraft_type"], name)
        for name in ("lead", "trail")
    ]
    kind = case["start"]
    if kind == "desired_gap":
        speed = float(case["speed"])
        gap = desired_gap(
            speed, planes[0].t_react, planes[0].b_max, lane.capacity_reserved
        )
        lead_s = float(case["leader_progress"])
        for plane, progress in zip(planes, (lead_s, lead_s - gap), strict=True):
            loom.start_mission(
                sim.registry, sim.missions, plane, corridor, progress, speed
            )
        dispatch = None
    elif kind == "sequential":
        every = round(float(case["headway"]) / sim.config.decision_dt)
        queue = list(planes)

        def dispatch(s: loom.Simulation) -> None:
            if queue and s.decisions % every == 0:
                loom.start_mission(s.registry, s.missions, queue.pop(0), corridor)

    else:
        raise loom.ConfigError(f"unknown start {kind!r}")

    references: dict[str, loom.ReferenceParticle] = {}
    rows: list[list[float]] = []

    def observe(s: loom.Simulation) -> None:
        for mission in s.missions.values():
            references.setdefault(mission.aircraft.id, mission.reference)
        if len(s.missions) == 2:
            a, b = planes
            ra, rb = references["lead"], references["trail"]
            clearance = (
                float(np.linalg.norm(a.position - b.position)) - a.radius - b.radius
            )
            rows.append(
                [
                    s.time,
                    clearance,
                    float(
                        corridor.progress(a.position) - corridor.progress(b.position)
                    ),
                    float(
                        corridor.progress(ra.position) - corridor.progress(rb.position)
                    ),
                    float(np.linalg.norm(b.velocity)),
                    float(
                        corridor.progress(a.position) - corridor.progress(ra.position)
                    ),
                    float(
                        corridor.progress(b.position) - corridor.progress(rb.position)
                    ),
                ]
            )

    record: dict[str, list[np.ndarray]] = {name: [] for name in ("lead", "trail")}

    def observe_all(s: loom.Simulation) -> None:
        observe(s)
        for plane in planes:
            if plane.id in s.missions:
                ref = s.missions[plane.id].reference
                record[plane.id].append(
                    np.concatenate(
                        [
                            [s.time],
                            plane.position,
                            plane.velocity,
                            plane.acceleration,
                            ref.position,
                            ref.velocity,
                        ]
                    )
                )

    completed: dict[str, float] = {}
    while sim.time < float(settings["max_duration"]) and len(completed) < 2:
        boundary = sim.time  # missions are removed at the opening boundary
        for mission in loom.decision_interval(sim, dispatch, observe_all):
            completed[mission.aircraft.id] = boundary

    data = np.asarray(rows)
    t, clearance, gap_a, gap_r, v_trail, elong_lead, elong_trail = data.T
    desired = desired_gap(
        v_trail, planes[1].t_react, planes[1].b_max, lane.capacity_reserved
    )
    d_safe = planes[0].v_max * planes[0].t_react + planes[0].v_max ** 2 / (
        2 * planes[0].b_max
    )

    per_aircraft = {}
    limits_ok = True
    for plane in planes:
        arr = np.asarray(record[plane.id])
        series = metrics.Series(
            t=arr[:, 0],
            p=arr[:, 1:4],
            v=arr[:, 4:7],
            a=arr[:, 7:10],
            pr=arr[:, 10:13],
            vr=arr[:, 13:16],
        )
        result = metrics.evaluate(
            series,
            dt=sim.config.physics_dt,
            v_max=plane.v_max,
            a_max=plane.a_max,
            j_max=plane.j_max,
            direction=corridor.direction,
            cruise_speed=lane.cruise_speed,
            reference_arrival_time=None,
            completion_time=None,
        )
        limits_ok &= bool(result["criteria"][0]["passed"])
        e_long = (series.p - series.pr) @ corridor.direction
        window = metrics.cruise_window(
            series.t, np.linalg.norm(series.vr, axis=1), lane.cruise_speed
        )
        per_aircraft[plane.id] = {
            "max_e_p_m": result["criteria"][1]["value"],
            "cruise_rms_e_p_m": result["criteria"][2]["value"],
            "cruise_rms_e_v_mps": result["criteria"][3]["value"],
            "cruise_mean_e_long_m": None
            if window is None
            else float(e_long[window[0] : window[1]].mean()),
        }

    threshold = float(settings["criteria"]["min_clearance"])
    criteria = [
        {
            "name": "min surface clearance between the aircraft (m)",
            "value": float(clearance.min()),
            "threshold": f"> {threshold}",
            "passed": bool(clearance.min() > threshold),
        },
        {
            "name": "physical limits every step (both aircraft)",
            "value": None,
            "threshold": "|v| <= v_max, |a| <= a_max, |da| <= j_max dt",
            "passed": limits_ok,
        },
        {
            "name": "both missions completed",
            "value": len(completed),
            "threshold": "= 2",
            "passed": len(completed) == 2,
        },
    ]
    return {
        "case": case,
        "criteria": criteria,
        "passed": all(c["passed"] for c in criteria),
        "reported": {
            "min_aircraft_gap_m": float(gap_a.min()),
            "min_reference_gap_m": float(gap_r.min()),
            "min_gap_over_desired": float((gap_a / desired).min()),
            "fraction_of_time_repulsion_active": float(np.mean(clearance <= d_safe)),
            "apf_interaction_distance_m": d_safe,
            "desired_gap_at_cruise_m": desired_gap(
                lane.cruise_speed,
                planes[0].t_react,
                planes[0].b_max,
                lane.capacity_reserved,
            ),
            "completion_times_s": completed,
            "per_aircraft": per_aircraft,
        },
        "_series": {
            "t": t,
            "clearance": clearance,
            "gap_aircraft": gap_a,
            "gap_reference": gap_r,
            "desired_gap": desired,
            "e_long_lead": elong_lead,
            "e_long_trail": elong_trail,
        },
    }


def report(results: dict[str, dict[str, Any]]) -> str:
    lines = [
        "# X2 report: two compliant aircraft keep separation",
        "",
        "Generated by `examples/x2/run.py`. Criteria fixed before the experiment",
        "(`docs/architecture.md` section 12.3); a failure is a result, not a bug.",
        "",
    ]
    for name, result in results.items():
        lines += [
            f"## Case `{name}`: {'PASS' if result['passed'] else 'FAIL'}",
            "",
            "| Criterion | Value | Threshold | Result |",
            "|---|---|---|---|",
        ]
        for c in result["criteria"]:
            value = (
                "n/a"
                if c["value"] is None
                else (
                    f"{c['value']:.6g}"
                    if isinstance(c["value"], float)
                    else str(c["value"])
                )
            )
            lines.append(
                f"| {c['name']} | {value} | {c['threshold']} | "
                f"{'pass' if c['passed'] else '**FAIL**'} |"
            )
        lines += ["", "Reported (no pass/fail):", ""]
        for key, value in result["reported"].items():
            lines.append(f"- `{key}`: {value}")
        lines.append("")
    return "\n".join(lines)


def figures(results: dict[str, dict[str, Any]]) -> list[str]:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    blue, orange, muted, grid, surface = (
        "#2a78d6",
        "#eb6834",
        "#52514e",
        "#e4e3df",
        "#fcfcfb",
    )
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
    paths = []
    for name, result in results.items():
        s = result["_series"]
        fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        axes[0].plot(
            s["t"], s["gap_aircraft"], color=blue, label="aircraft gap (centres)"
        )
        axes[0].plot(s["t"], s["gap_reference"], color=orange, label="reference gap")
        axes[0].plot(
            s["t"],
            s["desired_gap"],
            color=muted,
            ls="--",
            lw=1,
            label="IDM desired gap s*(v)",
        )
        axes[0].set_ylabel("longitudinal gap (m)")
        axes[0].legend(frameon=False)
        axes[0].set_title(f"X2 {name}: separation", loc="left")
        axes[1].plot(s["t"], s["e_long_lead"], color=blue, label="lead")
        axes[1].plot(s["t"], s["e_long_trail"], color=orange, label="trail")
        axes[1].axhline(0.0, color=muted, lw=1)
        axes[1].set_ylabel("e_long = aircraft - reference (m)")
        axes[1].set_xlabel("simulation time (s)")
        axes[1].legend(frameon=False)
        fig.tight_layout()
        path = OUTPUT / f"fig_x2_{name}.png"
        fig.savefig(path, dpi=130)
        plt.close(fig)
        paths.append(str(path))
    return paths


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the X2 experiment")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    args = parser.parse_args()
    config = loom.config.load(args.config)
    OUTPUT.mkdir(exist_ok=True)
    results = {
        name: run_case(config, case)
        for name, case in config.sections["experiment"]["cases"].items()
    }
    clean = {
        name: {k: v for k, v in r.items() if k != "_series"}
        for name, r in results.items()
    }
    (OUTPUT / "x2_metrics.json").write_text(json.dumps(clean, indent=2, default=float))
    text = report(results)
    (OUTPUT / "x2_report.md").write_text(text)
    for path in figures(results):
        print("figure:", path)
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
