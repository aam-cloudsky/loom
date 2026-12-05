"""Checkpoint (D5), callbacks (D6), runner and grid (D7)."""

import json
from pathlib import Path
from typing import Any

import pytest

from loom.experiments.callbacks import (
    Callback,
    PrecisionStop,
    batch_means_half_width,
)
from loom.experiments.checkpoint import Checkpointer
from loom.experiments.grid import cells, run_grid
from loom.experiments.runner import Cell, Run
from study_world import A_MAX


def study(length: float = 300.0) -> dict[str, Any]:
    return {
        "world": {
            "simulation": {"decision_dt": "1/15", "physics_dt": "1/240"},
            "aircraft": {
                "radius": 2.08,
                "v_max": 20.0,
                "a_max": A_MAX,
                "b_max": A_MAX,
                "j_max": 20.0,
                "t_react": 1.0,
                "pilot": "compliant",
            },
            "corridors": {
                "main": {
                    "origin": [0.0, 0.0, 0.0],
                    "destination": [length, 0.0, 0.0],
                    "lanes": [
                        {"width": 10.0, "min_speed": 5.0, "capacity_reserved": 0.2}
                    ],
                }
            },
        },
        "study": {
            "corridor": "main",
            "crossing": {"at": 0.5, "distance": 75.0},
            "warmup_s": 20.0,
            "horizon_s": 60.0,
            "segment_s": 10.0,
            "log_every_s": 5.0,
            "logger": ["csv"],
            "grid": {
                "reserves": [0.0, 0.5],
                "duty_cycles": [0.2],
                "speeds": [10.0],
                "seeds": [0, 1],
            },
        },
    }


CELL = Cell(0.2, duty_cycle=0.3, speed=10.0, seed=3, warmup=20.0, horizon=60.0)


class InterruptAfter(Callback):
    """Simulates an interruption: stops like a wall-clock limit after k intervals."""

    def __init__(self, intervals: int) -> None:
        self.intervals = intervals
        self.count = 0

    def on_interval(self, run: Run) -> str | None:
        self.count += 1
        return "wall_clock" if self.count >= self.intervals else None


def outputs(folder: Path) -> tuple[dict[str, Any], dict[str, str]]:
    summary = json.loads((folder / "summary.json").read_text())
    manifest = json.loads((folder / "manifest.json").read_text())
    return summary, manifest["table_hashes"]


def test_resumed_run_equals_the_uninterrupted_run(tmp_path: Path) -> None:
    straight = Run(study(), CELL, tmp_path / "a")
    straight.execute()
    expected = outputs(straight.folder)

    first = Run(study(), CELL, tmp_path / "b", extra_callbacks=[InterruptAfter(500)])
    partial = first.execute()
    assert partial["stop_reason"] == "wall_clock"
    assert not (first.folder / "manifest.json").exists()
    resumed = Run(study(), CELL, tmp_path / "b")
    resumed.execute()
    assert resumed.resumed_from is not None
    assert outputs(resumed.folder) == expected
    progress = (resumed.folder / "progress.csv").read_text().splitlines()
    straight_progress = (straight.folder / "progress.csv").read_text().splitlines()
    assert progress == straight_progress


def test_manifest_and_complete_cells_are_not_rerun(tmp_path: Path) -> None:
    run = Run(study(), CELL, tmp_path)
    summary = run.execute()
    manifest = json.loads((run.folder / "manifest.json").read_text())
    assert manifest["complete"] is True
    assert manifest["cell"]["reserve"] == 0.2
    assert manifest["derived"]["blocking_time_s"] == pytest.approx(14.16 / 10.0)
    assert manifest["derived"]["mean_spacing_m"] == pytest.approx(14.16 / 0.3)
    assert set(manifest["table_hashes"]) >= {
        "aircraft",
        "events",
        "passages",
        "intruders",
    }
    hashes = manifest["table_hashes"]
    assert len(set(hashes.values())) == len(hashes)  # one hash per table content
    assert summary["stop_reason"] == "horizon"
    assert summary["intrusions"] > 0
    assert 0.0 < summary["blocked_fraction"] < 1.0
    again = Run(study(), CELL, tmp_path).execute()
    assert again == json.loads((run.folder / "summary.json").read_text())


def test_undisturbed_cell_has_no_intruder_table(tmp_path: Path) -> None:
    run = Run(study(), Cell(0.2, warmup=20.0, horizon=60.0), tmp_path)
    summary = run.execute()
    assert "intrusions" not in summary
    assert not (run.folder / "tables" / "intruders").exists()
    assert summary["throughput_per_hour"] > 0


def test_cell_ids_are_stable_and_distinct() -> None:
    assert CELL.cell_id() == CELL.cell_id()
    assert CELL.cell_id() != Cell(0.2, 0.3, 10.0, 4, 20.0, 60.0).cell_id()
    with pytest.raises(ValueError):
        Cell(0.2, duty_cycle=0.1)


def test_checkpointer_keeps_the_last_and_is_atomic(tmp_path: Path) -> None:
    keeper = Checkpointer(tmp_path, keep=2)
    for index in (1, 2, 3):
        keeper.save(index, {"index": index})
    (tmp_path / "ckpt-00004.tmp").write_bytes(b"partial write")
    assert keeper.indices() == [2, 3]
    assert keeper.latest() == 3
    assert keeper.load(3) == ({"index": 3},)


def test_precision_stop_and_batch_means() -> None:
    mean, half = batch_means_half_width([10] * 30, 300.0)
    assert mean == pytest.approx(120.0) and half == 0.0
    mean, half = batch_means_half_width([9, 11] * 15, 300.0)
    assert half == pytest.approx(1.96 * (12.0 * (30 / 29) ** 0.5) / 30**0.5, rel=1e-6)
    assert PrecisionStop(0.02, 300.0).min_batches == 20


def test_grid_enumerates_the_cells(tmp_path: Path) -> None:
    grid_cells = cells(study())
    assert len(grid_cells) == 2 * (1 + 1 * 1 * 2)
    assert sum(not c.disturbed for c in grid_cells) == 2
    real = json.loads(json.dumps(study()))
    real["study"]["grid"] = {
        "reserves": [r / 10 for r in range(10)],
        "duty_cycles": [0.01, 0.02, 0.05, 0.1, 0.2, 0.3],
        "speeds": [2.5 * k for k in range(1, 9)],
        "seeds": [0, 1, 2],
    }
    assert len(cells(real)) == 1450


@pytest.mark.slow
def test_run_grid_skips_complete_cells(tmp_path: Path) -> None:
    small = study()
    small["study"]["horizon_s"] = 10.0
    first = run_grid(small, tmp_path, jobs=2)
    assert len(first) == 6
    stamps = {p: p.stat().st_mtime for p in tmp_path.glob("*/manifest.json")}
    run_grid(small, tmp_path, jobs=1)
    assert {p: p.stat().st_mtime for p in tmp_path.glob("*/manifest.json")} == stamps


# --- verification follow-up: resume between checkpoints, study identity ------


def tables(run: Run) -> dict[str, list[dict[str, str]]]:
    folder = run.folder / "tables"
    return {p.name: run.store.read(p.name) for p in sorted(folder.iterdir())}


def test_crash_between_checkpoints_resumes_identically(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    straight = Run(study(), CELL, tmp_path / "a")
    straight.execute()

    original = Checkpointer.save
    calls = {"n": 0}

    def crash_on_third(self: Checkpointer, index: int, *objects: Any) -> Path:
        calls["n"] += 1
        if calls["n"] == 3:  # segment 3 is on disk, its checkpoint is not
            raise KeyboardInterrupt
        return original(self, index, *objects)

    monkeypatch.setattr(Checkpointer, "save", crash_on_third)
    crashed = Run(study(), CELL, tmp_path / "b")
    with pytest.raises(KeyboardInterrupt):
        crashed.execute()
    assert (crashed.folder / "tables" / "passages" / "part-00003.csv").exists() or any(
        (crashed.folder / "tables").glob("*/part-00003.csv")
    )
    monkeypatch.setattr(Checkpointer, "save", original)

    resumed = Run(study(), CELL, tmp_path / "b")
    resumed.execute()
    assert resumed.resumed_from == 2
    assert tables(resumed) == tables(straight)
    assert outputs(resumed.folder) == outputs(straight.folder)
    straight_progress = (straight.folder / "progress.csv").read_text()
    assert (resumed.folder / "progress.csv").read_text() == straight_progress


def test_simulated_time_is_warmup_plus_horizon(tmp_path: Path) -> None:
    summary = Run(study(), CELL, tmp_path).execute()
    assert summary["simulated_s"] == pytest.approx(CELL.warmup + CELL.horizon, abs=1e-6)


def test_study_change_gives_another_folder_and_guards_resume(tmp_path: Path) -> None:
    from loom.experiments.runner import study_hash

    other = study()
    other["world"]["corridors"]["main"]["destination"] = [400.0, 0.0, 0.0]
    first, second = Run(study(), CELL, tmp_path), Run(other, CELL, tmp_path)
    assert first.folder != second.folder
    logger_only = study()
    logger_only["study"]["logger"] = ["json"]
    assert study_hash(logger_only) == study_hash(study())

    first.checkpoints.save(1, "not-this-study", None)
    with pytest.raises(ValueError, match="another study"):
        Run(study(), CELL, tmp_path).execute()


def test_callback_order_and_first_reason_wins() -> None:
    from loom.experiments.callbacks import CallbackList

    log: list[str] = []

    class Named(Callback):
        def __init__(self, name: str, reason: str | None) -> None:
            self.name, self.reason = name, reason

        def on_run_start(self, run: Run) -> None:
            log.append(f"start-{self.name}")

        def on_interval(self, run: Run) -> str | None:
            log.append(f"interval-{self.name}")
            return self.reason

        def on_checkpoint(self, run: Run) -> None:
            log.append(f"checkpoint-{self.name}")

        def on_run_end(self, run: Run) -> None:
            log.append(f"end-{self.name}")

    callbacks = CallbackList(
        [Named("a", None), Named("b", "first"), Named("c", "late")]
    )
    callbacks.on_run_start(None)  # type: ignore[arg-type]
    assert callbacks.on_interval(None) == "first"  # type: ignore[arg-type]
    callbacks.on_checkpoint(None)  # type: ignore[arg-type]
    callbacks.on_run_end(None)  # type: ignore[arg-type]
    assert log == [
        "start-a", "start-b", "start-c",
        "interval-a", "interval-b", "interval-c",
        "checkpoint-a", "checkpoint-b", "checkpoint-c",
        "end-a", "end-b", "end-c",
    ]  # fmt: skip


class FakeRun:
    """The attributes the stopping criteria read."""

    def __init__(self, warmup: float) -> None:
        from types import SimpleNamespace

        self.cell = SimpleNamespace(warmup=warmup)
        self.sim = SimpleNamespace(time=0.0)
        self.measures = SimpleNamespace(completions=0)


def test_precision_stop_on_a_synthetic_series() -> None:
    run = FakeRun(warmup=100.0)
    stop = PrecisionStop(relative=0.05, batch_s=60.0, min_batches=20)
    reasons = []
    dt = 1.0
    while run.sim.time < 100.0 + 60.0 * 40:
        run.sim.time += dt
        if run.sim.time > 100.0 and int(run.sim.time) % 3 == 0:
            run.measures.completions += 1  # 20 per batch, no noise
        reasons.append(stop.on_interval(run))  # type: ignore[arg-type]
        if reasons[-1]:
            break
    assert reasons[-1] == "precision"
    assert len(stop.counts) == 20
    assert all(count == 20 for count in stop.counts)


def test_precision_stop_waits_for_precision() -> None:
    run = FakeRun(warmup=0.0)
    stop = PrecisionStop(relative=0.01, batch_s=10.0, min_batches=5)
    counts = [5, 30, 2, 40, 1, 25, 3]
    for batch, count in enumerate(counts, start=1):
        run.measures.completions += count
        run.sim.time = 10.0 * batch + 0.5
        assert stop.on_interval(run) is None  # type: ignore[arg-type]


def test_horizon_stop_counts_from_the_warmup() -> None:
    from loom.experiments.callbacks import HorizonStop

    run = FakeRun(warmup=100.0)
    stop = HorizonStop(50.0)
    run.sim.time = 149.0
    assert stop.on_interval(run) is None  # type: ignore[arg-type]
    run.sim.time = 150.0
    assert stop.on_interval(run) == "horizon"  # type: ignore[arg-type]


def test_wall_clock_stop_resets_at_run_start() -> None:
    import time as clock

    from loom.experiments.callbacks import WallClockStop

    stop = WallClockStop(0.05)
    clock.sleep(0.06)
    stop.on_run_start(None)  # type: ignore[arg-type]
    assert stop.on_interval(None) is None  # type: ignore[arg-type]
    clock.sleep(0.06)
    assert stop.on_interval(None) == "wall_clock"  # type: ignore[arg-type]
