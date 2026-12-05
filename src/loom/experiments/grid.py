"""Grid runner: every cell of a study, in parallel processes.

The ``study.grid`` section lists the levels::

    grid:
      reserves: [0.0, 0.1, ..., 0.9]
      duty_cycles: [0.01, 0.02, 0.05, 0.1, 0.2, 0.3]
      speeds: [2.5, 5.0, ..., 20.0]
      seeds: [0, 1, 2]

The undisturbed cells (no intruder) depend neither on the speed nor on the
seed, so each reserve has exactly one. A cell whose manifest is complete is
skipped; an interrupted cell resumes from its checkpoint.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from loom.experiments.runner import Cell, Run


def cells(study: dict[str, Any]) -> list[Cell]:
    """The cells of the study's grid, undisturbed cells first."""

    settings = study["study"]
    grid = settings["grid"]
    warmup = float(settings["warmup_s"])
    horizon = float(settings["horizon_s"])
    result = [Cell(float(r), warmup=warmup, horizon=horizon) for r in grid["reserves"]]
    for reserve in grid["reserves"]:
        for duty in grid["duty_cycles"]:
            for speed in grid["speeds"]:
                for seed in grid["seeds"]:
                    result.append(
                        Cell(
                            float(reserve),
                            float(duty),
                            float(speed),
                            int(seed),
                            warmup=warmup,
                            horizon=horizon,
                        )
                    )
    return result


def run_cell(study: dict[str, Any], cell: Cell, root: Path) -> dict[str, Any]:
    return Run(study, cell, root, logger_formats=["csv"]).execute()


def run_grid(
    study: dict[str, Any], root: Path, jobs: int = 1, only: list[Cell] | None = None
) -> list[dict[str, Any]]:
    """Run every cell (or ``only``); ``jobs`` > 1 needs the ``experiments`` extra."""

    todo = cells(study) if only is None else only
    if jobs == 1:
        return [run_cell(study, cell, root) for cell in todo]
    from joblib import Parallel, delayed  # type: ignore[import-untyped]

    return list(
        Parallel(n_jobs=jobs)(delayed(run_cell)(study, cell, root) for cell in todo)
    )
