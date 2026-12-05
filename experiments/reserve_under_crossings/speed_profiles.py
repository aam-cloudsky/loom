"""Speed profiles of the aircraft in an undisturbed saturated lane.

    uv run python experiments/reserve_under_crossings/speed_profiles.py \
        [--study experiments/reserve_under_crossings/study_500m.yaml] \
        [--reserves 0 0.1 ... 0.9] [--duration 400] [--jobs 2] [--out <folder>]

Runs the lane with saturated demand and no intruder, samples every aircraft
and its reference particle at every decision boundary, and writes:

- ``samples.csv``: time, aircraft, progress and speed of the aircraft and of
  its reference, tracking error, lateral offset;
- ``checks.json``: verification checks of the run against the model
  (``docs/model.md`` Section 2);
- four figures: speed against position with the planned profile v_ref(x)
  (Section 2.1), the time-space diagram colored by speed, speed against time
  for three aircraft, and the tracking error along the lane.

The figures need matplotlib (``uv pip install matplotlib``).
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import numpy as np

import loom
from loom.experiments.processes import SaturatedDemand
from loom.experiments.runner import load_study, world_for

HERE = Path(__file__).resolve().parent


def planned_speed(x: np.ndarray, lane: loom.Lane, plane: loom.Aircraft) -> np.ndarray:
    """Planned speed of Section 2.1.

    v_ref(x) = min(sqrt(v_min^2 + 2 a x), v_op, v_max, sqrt(v_min^2 + 2 b (L - x))).
    """

    v_min, length = lane.min_speed, lane.length
    rise = np.sqrt(v_min**2 + 2.0 * plane.a_max * x)
    fall = np.sqrt(v_min**2 + 2.0 * plane.b_max * np.maximum(length - x, 0.0))
    cap = min(lane.operating_speed, plane.v_max)
    return np.minimum.reduce([rise, np.full_like(x, cap), fall])


def simulate(study: dict[str, Any], reserve: float, duration: float) -> dict[str, Any]:
    config = world_for(study, reserve)
    sim, corridors = loom.build_simulation(config.world)
    corridor = corridors[study["study"].get("corridor", "main")]
    lane = corridor.lanes[0]
    demand = SaturatedDemand(config.world, loom.OriginQueue(corridor))
    rows: list[dict[str, Any]] = []

    def sample(s: loom.Simulation) -> None:
        for name, mission in sorted(s.missions.items()):
            plane, reference = mission.aircraft, mission.reference
            rows.append(
                {
                    "time": s.time,
                    "aircraft": name,
                    "progress": lane.progress(plane.position),
                    "speed": float(np.linalg.norm(plane.velocity)),
                    "reference_progress": lane.progress(reference.position),
                    "reference_speed": float(np.linalg.norm(reference.velocity)),
                    "tracking_error": loom.tracking_error(mission),
                    "lateral_offset": lane.lateral_offset(plane.position),
                }
            )

    loom.run(sim, duration, dispatch=demand, on_interval=sample)
    probe = loom.make_aircraft(config.world, "probe")
    return {"rows": rows, "lane": lane, "probe": probe, "sim": sim}


def by_aircraft(rows: list[dict[str, Any]]) -> dict[str, dict[str, np.ndarray]]:
    tracks: dict[str, dict[str, list[float]]] = {}
    for row in rows:
        track = tracks.setdefault(
            row["aircraft"], {k: [] for k in row if k != "aircraft"}
        )
        for key, value in row.items():
            if key != "aircraft":
                track[key].append(value)
    return {
        name: {key: np.asarray(values) for key, values in track.items()}
        for name, track in tracks.items()
    }


def checks(
    tracks: dict[str, dict[str, np.ndarray]],
    lane: loom.Lane,
    plane: loom.Aircraft,
    dt: float,
) -> dict[str, Any]:
    """Verification of the run against the model, one entry per check."""

    v_min = lane.min_speed
    speeds = np.concatenate([t["speed"] for t in tracks.values()])
    accelerations = np.concatenate(
        [
            np.abs(np.diff(t["speed"])) / dt
            for t in tracks.values()
            if t["speed"].size > 1
        ]
    )
    entry_speeds = np.array([t["speed"][0] for t in tracks.values()])
    first = tracks[min(tracks)]
    planned = planned_speed(first["reference_progress"], lane, plane)
    excess = np.concatenate(
        [
            t["reference_speed"] - planned_speed(t["reference_progress"], lane, plane)
            for t in tracks.values()
        ]
    )
    floor = loom.slot(
        v_min, v_min, plane.t_react, plane.b_max, plane.radius, plane.radius
    )
    gaps: list[float] = []
    times = sorted({float(x) for t in tracks.values() for x in t["time"]})
    index = {
        name: {float(x): k for k, x in enumerate(t["time"])}
        for name, t in tracks.items()
    }
    for time in times[:: max(1, len(times) // 400)]:
        positions = sorted(
            t["reference_progress"][index[name][time]]
            for name, t in tracks.items()
            if time in index[name]
        )
        gaps += list(np.diff(positions))
    cruising = [
        t["reference_speed"][
            (t["reference_progress"] > 0.3 * lane.length)
            & (t["reference_progress"] < 0.6 * lane.length)
        ]
        for t in tracks.values()
    ]
    cruise = np.concatenate([c for c in cruising if c.size])
    return {
        "aircraft_sampled": len(tracks),
        "max_speed_mps": float(speeds.max()),
        "min_speed_mps": float(speeds.min()),
        "min_reference_speed_mps": float(
            min(t["reference_speed"].min() for t in tracks.values())
        ),
        "v_max_mps": plane.v_max,
        "max_speed_change_mps2": float(accelerations.max()),
        "a_max_mps2": plane.a_max,
        "entry_speed_range_mps": [float(entry_speeds.min()), float(entry_speeds.max())],
        "v_min_mps": v_min,
        "operating_speed_mps": float(lane.operating_speed),
        "first_aircraft_max_deviation_from_v_ref_mps": float(
            np.abs(first["reference_speed"] - planned).max()
        ),
        "max_reference_speed_above_v_ref_mps": float(excess.max()),
        "cruise_reference_speed_mean_mps": float(cruise.mean()),
        "min_reference_gap_m": float(min(gaps)) if gaps else None,
        "floor_slot_m": floor,
        "max_tracking_error_m": float(
            max(t["tracking_error"].max() for t in tracks.values())
        ),
        "max_lateral_offset_m": float(
            max(t["lateral_offset"].max() for t in tracks.values())
        ),
        "half_width_minus_radius_m": lane.width / 2.0 - plane.radius,
    }


def figures(
    tracks: dict[str, dict[str, np.ndarray]],
    lane: loom.Lane,
    plane: loom.Aircraft,
    reserve: float,
    out: Path,
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    names = sorted(tracks)
    title = (
        f"lane {lane.length:.0f} m x {lane.width:.0f} m, R = {reserve:g}, no intruder"
    )
    x = np.linspace(0.0, lane.length, 1001)

    fig, axes = plt.subplots(2, 1, figsize=(9, 8), sharex=True)
    for ax, (pos, speed, who) in zip(
        axes,
        (
            ("progress", "speed", "aircraft"),
            ("reference_progress", "reference_speed", "reference particle"),
        ),
        strict=True,
    ):
        for name in names:
            ax.plot(tracks[name][pos], tracks[name][speed], color="0.75", lw=0.6)
        lead = tracks[names[0]]
        ax.plot(lead[pos], lead[speed], color="C0", lw=1.6, label=f"first {who}")
        ax.plot(
            x, planned_speed(x, lane, plane), "k--", lw=1.4, label="planned v_ref(x)"
        )
        ax.axhline(lane.operating_speed, color="C2", lw=0.8, ls=":", label="v_op")
        ax.axhline(lane.min_speed, color="C3", lw=0.8, ls=":", label="v_min")
        ax.set(ylabel=f"{who} speed (m/s)")
        ax.legend(loc="lower center", fontsize=8, ncol=4)
        ax.grid(alpha=0.3)
    axes[0].set_title(f"Speed profiles, every aircraft in gray\n{title}")
    axes[1].set(xlabel="position along the lane (m)")
    fig.tight_layout()
    fig.savefig(out / "speed_vs_position.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 5))
    vmax = max(float(t["speed"].max()) for t in tracks.values())
    norm = plt.Normalize(0.0, vmax)
    window = 150.0
    for name in names:
        t = tracks[name]
        keep = t["time"] <= window
        if keep.sum() < 2:
            continue
        t = {key: value[keep] for key, value in t.items()}
        points = np.column_stack([t["time"], t["progress"]]).reshape(-1, 1, 2)
        segments = np.concatenate([points[:-1], points[1:]], axis=1)
        lines = LineCollection(segments, cmap="viridis", norm=norm, lw=0.9)
        lines.set_array(t["speed"][:-1])
        ax.add_collection(lines)
    ax.autoscale()
    fig.colorbar(lines, ax=ax, label="speed (m/s)")
    ax.set(xlabel="time (s)", ylabel="position along the lane (m)")
    ax.set_title(
        f"Time-space diagram, first {window:.0f} s (one line per aircraft)\n{title}"
    )
    fig.tight_layout()
    fig.savefig(out / "time_space.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 5))
    picks = [names[0], names[len(names) // 2], names[-1]]
    for color, name in zip(("C0", "C1", "C2"), picks, strict=True):
        t = tracks[name]
        ax.plot(t["time"], t["speed"], color=color, lw=1.4, label=f"{name} aircraft")
        ax.plot(
            t["time"],
            t["reference_speed"],
            color=color,
            lw=0.9,
            ls="--",
            label=f"{name} reference",
        )
    ax.axhline(lane.operating_speed, color="0.4", lw=0.8, ls=":", label="v_op")
    ax.set(xlabel="time (s)", ylabel="speed (m/s)")
    ax.set_title(f"Speed against time: aircraft and its reference\n{title}")
    ax.legend(fontsize=7, ncol=2)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "speed_vs_time.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4.5))
    for name in names:
        ax.plot(
            tracks[name]["progress"],
            tracks[name]["tracking_error"],
            color="C0",
            lw=0.6,
            alpha=0.5,
        )
    ax.axhline(plane.radius, color="C3", lw=0.8, ls=":", label="tracking length r")
    ax.set(xlabel="position along the lane (m)", ylabel="aircraft to reference (m)")
    ax.set_title(f"Tracking error along the lane\n{title}")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "tracking_error.png", dpi=150)
    plt.close(fig)


def run_one(
    study_path: str, reserve: float, duration: float, root: str
) -> dict[str, Any]:
    """Simulate one reserve, write samples, checks and figures; return the checks."""

    out = Path(root) / f"R{reserve:.2f}"
    out.mkdir(parents=True, exist_ok=True)
    result = simulate(load_study(Path(study_path)), reserve, duration)
    rows, lane, plane = result["rows"], result["lane"], result["probe"]
    with (out / "samples.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    tracks = by_aircraft(rows)
    report = checks(tracks, lane, plane, result["sim"].config.decision_dt)
    report["reserve"] = reserve
    (out / "checks.json").write_text(json.dumps(report, indent=2))
    figures(tracks, lane, plane, reserve, out)
    return report


def read_tracks(folder: Path) -> dict[str, dict[str, np.ndarray]]:
    with (folder / "samples.csv").open(newline="") as handle:
        rows = [
            {k: (v if k == "aircraft" else float(v)) for k, v in row.items()}
            for row in csv.DictReader(handle)
        ]
    return by_aircraft(rows)


def compare(study_path: str, reserves: list[float], root: Path) -> None:
    """Small multiples of the speed profiles over R and a summary against R."""

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    study = load_study(Path(study_path))
    reports = [
        json.loads((root / f"R{r:.2f}" / "checks.json").read_text()) for r in reserves
    ]
    columns = 5
    rows_n = -(-len(reserves) // columns)
    for key, who, name in (
        ("speed", "aircraft", "speed_vs_position_all_R.png"),
        ("reference_speed", "reference", "reference_speed_vs_position_all_R.png"),
    ):
        fig, axes = plt.subplots(
            rows_n,
            columns,
            figsize=(3.4 * columns, 3.0 * rows_n),
            sharex=True,
            squeeze=False,
        )
        position = "progress" if key == "speed" else "reference_progress"
        for ax, reserve in zip(axes.flat, reserves, strict=False):
            config = world_for(study, reserve)
            _sim, corridors = loom.build_simulation(config.world)
            lane = next(iter(corridors.values())).lanes[0]
            plane = loom.make_aircraft(config.world, "probe")
            tracks = read_tracks(root / f"R{reserve:.2f}")
            for track in tracks.values():
                ax.plot(track[position], track[key], color="0.7", lw=0.5)
            lead = tracks[min(tracks)]
            ax.plot(lead[position], lead[key], color="C0", lw=1.2)
            x = np.linspace(0.0, lane.length, 1001)
            ax.plot(x, planned_speed(x, lane, plane), "k--", lw=1.0)
            ax.axhline(lane.min_speed, color="C3", lw=0.7, ls=":")
            ax.set_title(
                f"R = {reserve:.1f}, v_op = {lane.operating_speed:.2f} m/s", fontsize=9
            )
            ax.set_ylim(0.0, 22.0)
            ax.grid(alpha=0.3)
        for ax in axes.flat[len(reserves) :]:
            ax.axis("off")
        for ax in axes[:, 0]:
            ax.set_ylabel(f"{who} speed (m/s)")
        for ax in axes[-1, :]:
            ax.set_xlabel("position (m)")
        fig.suptitle(
            f"{who.capitalize()} speed against position for each reserve "
            "(gray: every aircraft; blue: the first; dashed: v_ref(x); dotted: v_min)"
        )
        fig.tight_layout()
        fig.savefig(root / name, dpi=140)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4.8))
    rs = [r["reserve"] for r in reports]
    ax.plot(
        rs,
        [r["operating_speed_mps"] for r in reports],
        "k--",
        marker="o",
        label="v_op (design)",
    )
    ax.plot(
        rs,
        [r["cruise_reference_speed_mean_mps"] for r in reports],
        marker="o",
        label="cruise speed of the references (mean, 30 to 60 % of the lane)",
    )
    ax.plot(
        rs,
        [r["max_speed_mps"] for r in reports],
        marker="^",
        label="maximum aircraft speed",
    )
    ax.plot(
        rs,
        [r["min_speed_mps"] for r in reports],
        marker="v",
        label="minimum aircraft speed",
    )
    ax.axhline(reports[0]["v_min_mps"], color="C3", lw=0.8, ls=":", label="v_min")
    ax.set(xlabel="capacity reserve R", ylabel="speed (m/s)")
    ax.set_title("Speeds of the undisturbed lane against the reserve")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(root / "speeds_against_R.png", dpi=140)
    plt.close(fig)
    (root / "checks_all_R.json").write_text(json.dumps(reports, indent=2))


def main() -> int:
    parser = argparse.ArgumentParser(description="Speed profiles without intruders")
    parser.add_argument("--study", default=str(HERE / "study_500m.yaml"))
    parser.add_argument("--reserves", type=float, nargs="+", default=[0.2])
    parser.add_argument("--duration", type=float, default=400.0)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--out", default=str(HERE / "runs" / "speed_profiles"))
    args = parser.parse_args()
    root = Path(args.out)
    if args.jobs > 1:
        from joblib import Parallel, delayed  # type: ignore[import-untyped]

        reports = Parallel(n_jobs=args.jobs)(
            delayed(run_one)(args.study, r, args.duration, str(root))
            for r in args.reserves
        )
    else:
        reports = [
            run_one(args.study, r, args.duration, str(root)) for r in args.reserves
        ]
    for report in reports:
        print(json.dumps(report))
    if len(args.reserves) > 1:
        compare(args.study, list(args.reserves), root)
    print(f"figures in {root}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
