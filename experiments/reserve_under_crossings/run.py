"""Reserve under crossings: run one cell, the pilot runs, or the grid.

    uv run python experiments/reserve_under_crossings/run.py cell --reserve 0.2 \
        --duty-cycle 0.1 --speed 10 --seed 0
    uv run python experiments/reserve_under_crossings/run.py pilot --horizon 7200
    uv run python experiments/reserve_under_crossings/run.py grid --jobs 8

Outputs go to experiments/reserve_under_crossings/runs/<cell id>/ (ignored by
git). An interrupted cell resumes from its last checkpoint when run again.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from loom.experiments.callbacks import WallClockStop
from loom.experiments.grid import run_grid
from loom.experiments.runner import Cell, Run, load_study

HERE = Path(__file__).resolve().parent
STUDY = HERE / "study.yaml"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--study", default=str(STUDY))
    parser.add_argument("--runs", default=str(HERE / "runs"))
    sub = parser.add_subparsers(dest="command", required=True)

    one = sub.add_parser("cell", help="run one cell")
    one.add_argument("--reserve", type=float, required=True)
    one.add_argument("--duty-cycle", type=float, default=None)
    one.add_argument("--speed", type=float, default=None)
    one.add_argument("--seed", type=int, default=0)
    one.add_argument("--warmup", type=float, default=None)
    one.add_argument("--horizon", type=float, default=None)
    one.add_argument("--wall-limit", type=float, default=None, help="seconds")

    pilot = sub.add_parser("pilot", help="one long undisturbed run per reserve")
    pilot.add_argument("--horizon", type=float, default=7200.0)
    pilot.add_argument("--jobs", type=int, default=1)
    pilot.add_argument("--reserves", type=float, nargs="*", default=None)

    grid = sub.add_parser("grid", help="every cell of the study grid")
    grid.add_argument("--jobs", type=int, default=1)
    grid.add_argument(
        "--dry-run",
        action="store_true",
        help="build every cell (world, processes, measures) without running it",
    )

    args = parser.parse_args()
    study = load_study(Path(args.study))
    runs = Path(args.runs)
    settings = study["study"]

    if args.command == "cell":
        cell = Cell(
            args.reserve,
            args.duty_cycle,
            args.speed,
            args.seed,
            warmup=settings["warmup_s"] if args.warmup is None else args.warmup,
            horizon=settings["horizon_s"] if args.horizon is None else args.horizon,
        )
        extra = [] if args.wall_limit is None else [WallClockStop(args.wall_limit)]
        summary = Run(study, cell, runs, extra_callbacks=extra).execute()
        print(json.dumps(summary, indent=2, default=str))
    elif args.command == "pilot":
        reserves = args.reserves or settings["grid"]["reserves"]
        # Pilot runs measure the transient from the empty lane: no warm-up.
        cells = [Cell(float(r), warmup=0.0, horizon=args.horizon) for r in reserves]
        run_grid(study, runs / "pilot", jobs=args.jobs, only=cells)
    elif args.dry_run:
        from loom.experiments.grid import cells

        todo = cells(study)
        for cell in todo:
            Run(study, cell, runs / "dry-run", logger_formats=["csv"])
        print(f"{len(todo)} cells built")
    else:
        run_grid(study, runs, jobs=args.jobs)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
