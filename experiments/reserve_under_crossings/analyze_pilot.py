"""Pilot runs: warm-up, horizon, throughput and latency per reserve.

    uv run python experiments/reserve_under_crossings/analyze_pilot.py RUNS OUT

Reads the tables of the undisturbed pilot cells in RUNS (one folder per
reserve) and writes OUT/pilot_summary.json and OUT/pilot.png (needs
matplotlib). Warm-up: MSER-5 truncation on 60 s windows of completions
(White, Simulation 69(6), 1997). Horizon: the time for a 95 % half-width of
2 % of the mean throughput, by batch means with 300 s batches (Law,
Simulation Modeling and Analysis, Chapter 9).
"""

from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path
from typing import Any

import numpy as np

WINDOW_S = 60.0
BATCH_S = 300.0
TARGET = 0.02


def read_table(folder: Path, table: str) -> list[dict[str, str]]:
    rows: list[dict[str, str]] = []
    for path in sorted((folder / "tables" / table).glob("part-*.csv")):
        with path.open(newline="") as handle:
            rows.extend(csv.DictReader(handle))
    return rows


def mser_truncation(rate: np.ndarray) -> int:
    """Index d minimizing var(rate[d:]) / len(rate[d:]), d < len / 2."""

    best, cut = math.inf, 0
    for d in range(len(rate) // 2):
        tail = rate[d:]
        value = float(tail.var()) / len(tail)
        if value < best:
            best, cut = value, d
    return cut


def analyze(folder: Path) -> tuple[dict[str, Any], tuple[np.ndarray, np.ndarray]]:
    manifest = json.loads((folder / "manifest.json").read_text())
    aircraft = read_table(folder, "aircraft")
    exits = np.array(sorted(float(r["exit"]) for r in aircraft))
    entries = np.array([float(r["entry"]) for r in aircraft])
    latency = np.array([float(r["latency"]) for r in aircraft])
    end = float(manifest["simulated_s"])
    edges = np.arange(0.0, end + 1e-9, WINDOW_S)
    counts, _ = np.histogram(exits, edges)
    rate = counts * 3600.0 / WINDOW_S
    warmup = mser_truncation(rate) * WINDOW_S
    batches = int((end - warmup) // BATCH_S)
    starts = warmup + BATCH_S * np.arange(batches)
    per_batch = np.array(
        [np.sum((exits >= t0) & (exits < t0 + BATCH_S)) for t0 in starts]
    ) * (3600.0 / BATCH_S)
    mean = float(per_batch.mean())
    sd = float(per_batch.std(ddof=1))
    after = entries >= warmup
    progress = list(csv.DictReader((folder / "progress.csv").open(newline="")))
    times = np.array([float(r["time_s"]) for r in progress])
    occupancy = np.array([float(r["occupancy"]) for r in progress])
    row = {
        "reserve": manifest["cell"]["reserve"],
        "available_aircraft": manifest["derived"]["available_aircraft"],
        "operating_speed_mps": manifest["derived"]["operating_speed_mps"],
        "warmup_s": warmup,
        "throughput_per_hour": mean,
        "half_width_per_hour": 1.96 * sd / math.sqrt(batches),
        "batches": batches,
        "horizon_for_2pct_s": (1.96 * sd / (TARGET * mean)) ** 2 * BATCH_S,
        "latency_mean_s": float(latency[after].mean()),
        "latency_p95_s": float(np.percentile(latency[after], 95)),
        "mean_occupancy": float(occupancy[times >= warmup].mean()),
    }
    return row, (edges[1:], rate)


def plot(rows: list[dict[str, Any]], series: dict[float, Any], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    reserves = [r["reserve"] for r in rows]
    throughput = [r["throughput_per_hour"] for r in rows]
    latency = [r["latency_mean_s"] for r in rows]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    ax[0].errorbar(
        reserves, throughput, yerr=[r["half_width_per_hour"] for r in rows], marker="o"
    )
    ax[0].set(xlabel="capacity reserve R", ylabel="throughput (aircraft/h)")
    ax[0].set_title("Throughput without intruders")
    ax[1].plot(throughput, latency, marker="o")
    for r in rows:
        ax[1].annotate(
            f"{r['reserve']:.1f}",
            (r["throughput_per_hour"], r["latency_mean_s"]),
            textcoords="offset points",
            xytext=(4, 4),
            fontsize=8,
        )
    ax[1].set(xlabel="throughput (aircraft/h)", ylabel="mean latency in the lane (s)")
    ax[1].set_title("Throughput against latency, one point per R")
    for reserve, (times, rate) in series.items():
        if reserve in (0.0, 0.2, 0.5, 0.8):
            ax[2].plot(times, rate, label=f"R = {reserve:.1f}", lw=1)
    ax[2].set(xlabel="time (s)", ylabel="completions per hour, 60 s windows")
    ax[2].set_title("Transient from the empty lane")
    ax[2].legend(fontsize=8)
    for axis in ax:
        axis.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def main() -> int:
    runs, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    rows, series = [], {}
    for folder in sorted(p for p in runs.iterdir() if (p / "manifest.json").exists()):
        row, curve = analyze(folder)
        rows.append(row)
        series[row["reserve"]] = curve
    rows.sort(key=lambda r: r["reserve"])
    (out / "pilot_summary.json").write_text(json.dumps(rows, indent=2))
    for r in rows:
        print(
            f"R={r['reserve']:.1f} warm-up {r['warmup_s']:.0f} s, "
            f"Q {r['throughput_per_hour']:.0f} +- {r['half_width_per_hour']:.0f} /h, "
            f"latency {r['latency_mean_s']:.1f} s (p95 {r['latency_p95_s']:.1f})"
        )
    plot(rows, series, out / "pilot.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
