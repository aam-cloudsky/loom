"""Runner: one cell of a study, from its configuration to its tables.

A study file (YAML) has the ``world`` section read by ``loom.config`` and a
``study`` section read here::

    study:
      corridor: main
      crossing: {at: 0.5, distance: 75.0}
      warmup_s: 2000.0
      horizon_s: 3600.0
      segment_s: 600.0          # simulated seconds per segment and checkpoint
      log_every_s: 60.0         # simulated seconds between logger records
      checkpoints_kept: 2
      logger: [csv]             # stdout, csv, json, tensorboard
      precision: null           # e.g. {relative: 0.02, batch_s: 300}
      grid: {...}               # read by loom.experiments.grid

A cell fixes the factor levels: reserve R, duty cycle d (none for the
undisturbed cells), intruder speed and seed. ``Run(study, cell, root).execute()``
runs it in ``root/<cell id>/``, resuming from the latest checkpoint when one
exists, and writes ``manifest.json``, ``summary.json``, ``progress.csv`` and
the tables under ``tables/``.
"""

from __future__ import annotations

import copy
import hashlib
import json
import os
import subprocess
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import yaml

import loom
from loom.config import LoadedConfig, from_mapping
from loom.experiments.callbacks import (
    Callback,
    CallbackList,
    HorizonStop,
    PrecisionStop,
)
from loom.experiments.checkpoint import Checkpointer
from loom.experiments.measures import StudyMeasures
from loom.experiments.processes import Dispatch, IntruderProcess, SaturatedDemand
from loom.experiments.seeds import Seeds
from loom.experiments.sinks import CSVTableStore, configure
from loom.simulation.simulation import decision_interval

TABLES = ("aircraft", "events", "passages")


@dataclass(frozen=True)
class Cell:
    """Factor levels of one run."""

    reserve: float
    duty_cycle: float | None = None
    speed: float | None = None
    seed: int = 0
    warmup: float = 2000.0
    horizon: float = 3600.0

    def __post_init__(self) -> None:
        if (self.duty_cycle is None) != (self.speed is None):
            raise ValueError("duty_cycle and speed are given together or not at all")

    @property
    def disturbed(self) -> bool:
        return self.duty_cycle is not None and self.duty_cycle > 0.0

    def cell_id(self) -> str:
        overrides = json.dumps(asdict(self), sort_keys=True)
        digest = hashlib.sha256(overrides.encode()).hexdigest()[:10]
        if not self.disturbed:
            return f"R{self.reserve:.2f}_nointruder_{digest}"
        levels = f"d{self.duty_cycle:g}_v{self.speed:g}_s{self.seed}"
        return f"R{self.reserve:.2f}_{levels}_{digest}"


def study_hash(study: dict[str, Any]) -> str:
    """Hash of everything in a study file that can change a cell's result.

    The grid (which cells exist) and the logger formats (how progress is
    shown) are left out; the world and every other study setting count.
    """

    settings = {k: v for k, v in study["study"].items() if k not in ("grid", "logger")}
    canonical = json.dumps({"world": study["world"], "study": settings}, sort_keys=True)
    return hashlib.sha256(canonical.encode()).hexdigest()


def load_study(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or "world" not in data or "study" not in data:
        raise ValueError(f"{path}: a study file needs 'world' and 'study' sections")
    return data


def world_for(study: dict[str, Any], reserve: float) -> LoadedConfig:
    """The study's world with the reserve of every lane set to ``reserve``."""

    data = copy.deepcopy(study)
    data.pop("study", None)
    for corridor in data["world"]["corridors"].values():
        for lane in corridor["lanes"]:
            lane["capacity_reserved"] = reserve
    return from_mapping(data)


def git_state(folder: Path) -> dict[str, Any]:
    """Commit and dirty flag of the repository holding ``folder`` (if any)."""

    try:
        sha = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=folder,
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
        dirty = bool(
            subprocess.run(
                ["git", "status", "--porcelain", "--untracked-files=no"],
                cwd=folder,
                capture_output=True,
                text=True,
                check=True,
            ).stdout.strip()
        )
    except (OSError, subprocess.CalledProcessError):
        return {"commit": None, "dirty": None}
    return {"commit": sha, "dirty": dirty}


def _write_atomic(path: Path, text: str) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w") as handle:
        handle.write(text)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, path)


def content_hash(store: CSVTableStore, table: str) -> str:
    """SHA-256 of a table's rows in segment order (independent of file metadata)."""

    digest = hashlib.sha256()
    for row in store.read(table):
        digest.update(json.dumps(row, sort_keys=True).encode())
    return digest.hexdigest()


class Run:
    """Execution of one cell, interruptible and resumable."""

    def __init__(
        self,
        study: dict[str, Any],
        cell: Cell,
        root: Path,
        extra_callbacks: list[Callback] | None = None,
        logger_formats: list[str] | None = None,
    ) -> None:
        self.study = study
        self.settings = study["study"]
        self.cell = cell
        self.study_hash = study_hash(study)
        self.folder = root / f"{cell.cell_id()}_{self.study_hash[:8]}"
        self.folder.mkdir(parents=True, exist_ok=True)
        self.store = CSVTableStore(self.folder / "tables")
        self.checkpoints = Checkpointer(
            self.folder / "checkpoints", int(self.settings.get("checkpoints_kept", 2))
        )
        formats = logger_formats or list(self.settings.get("logger", ["csv"]))
        self.logger = configure(self.folder, formats)
        self.extra_callbacks = extra_callbacks or []
        self.stop_reason: str | None = None
        self.resumed_from: int | None = None
        self._build()

    # -- construction ----------------------------------------------------------

    def _build(self) -> None:
        cell = self.cell
        config = world_for(self.study, cell.reserve)
        self.config = config
        self.sim, corridors = loom.build_simulation(config.world)
        corridor = corridors[self.settings.get("corridor", "main")]
        self.lane = corridor.lanes[0]
        crossing_spec = self.settings.get("crossing", {"at": 0.5, "distance": 75.0})
        self.crossing = loom.Crossing(
            self.lane, float(crossing_spec["at"]), float(crossing_spec["distance"])
        )
        self.seeds = Seeds(cell.seed)
        self.demand = SaturatedDemand(config.world, loom.OriginQueue(corridor))
        policies: list[Any] = [self.demand]
        self.intruders: IntruderProcess | None = None
        if cell.disturbed:
            assert cell.duty_cycle is not None and cell.speed is not None
            radius = config.world.aircraft.radius
            spacing = self.crossing.blocking_length(radius) / cell.duty_cycle
            self.intruders = IntruderProcess(
                config.world,
                self.crossing,
                cell.speed,
                spacing,
                self.seeds.stream("intruders"),
                start=cell.warmup,
            )
            policies.append(self.intruders)
        self.dispatch = Dispatch(policies)
        self.measures = StudyMeasures(
            self.sim,
            self.lane,
            cell.warmup,
            crossing=self.crossing,
            intruders=self.intruders,
        )
        stops: list[Callback] = [HorizonStop(cell.horizon)]
        precision = self.settings.get("precision")
        if precision:
            stops.append(
                PrecisionStop(float(precision["relative"]), float(precision["batch_s"]))
            )
        self.stops = stops
        self.segment = 0
        self.intervals = 0
        self.log_step = 0

    def _state(self) -> tuple[Any, ...]:
        return (
            self.study_hash,
            self.sim,
            self.demand,
            self.intruders,
            self.dispatch,
            self.measures,
            self.seeds,
            self.stops,
            self.segment,
            self.intervals,
            self.log_step,
        )

    def _resume(self) -> None:
        index = self.checkpoints.latest()
        if index is None:
            return
        state = self.checkpoints.load(index)
        if state[0] != self.study_hash:
            raise ValueError(
                f"checkpoint {index} in {self.folder} was written for another study "
                "configuration; remove the folder or use the original study file"
            )
        (
            _,
            self.sim,
            self.demand,
            self.intruders,
            self.dispatch,
            self.measures,
            self.seeds,
            self.stops,
            self.segment,
            self.intervals,
            self.log_step,
        ) = state
        self.lane = self.measures.lane
        self.store.delete_segments_after(index)
        self.logger.truncate_after(self.log_step)
        self.resumed_from = index

    # -- execution ---------------------------------------------------------------

    @property
    def callbacks(self) -> CallbackList:
        return CallbackList([*self.stops, *self.extra_callbacks])

    def execute(self) -> dict[str, Any]:
        """Run (or resume) the cell to a stopping criterion; return the summary."""

        if (self.folder / "manifest.json").exists():
            manifest = json.loads((self.folder / "manifest.json").read_text())
            if manifest.get("complete"):
                return dict(json.loads((self.folder / "summary.json").read_text()))
        self._resume()
        started = time.monotonic()
        callbacks = self.callbacks
        callbacks.on_run_start(self)
        dt = self.sim.config.decision_dt
        segment_steps = round(float(self.settings.get("segment_s", 600.0)) / dt)
        log_steps = max(1, round(float(self.settings.get("log_every_s", 60.0)) / dt))
        while True:
            decision_interval(self.sim, self.dispatch)
            self.measures.on_interval(self.sim)
            self.intervals += 1
            if self.intervals % log_steps == 0:
                self.log_step += 1
                self.logger.record_many(self.measures.scalars(self.sim))
                self.logger.dump(self.log_step)
            reason = callbacks.on_interval(self)
            if reason is not None and reason != "wall_clock":
                self.stop_reason = reason
                break
            if self.intervals % segment_steps == 0:
                self._close_segment()
                callbacks.on_checkpoint(self)
            if reason == "wall_clock":
                self.stop_reason = reason
                self._close_segment()
                callbacks.on_run_end(self)
                return {"stop_reason": "wall_clock", "time_s": self.sim.time}
        self._close_segment(final=True)
        summary = self.measures.summary(self.sim.time)
        summary["stop_reason"] = self.stop_reason
        summary["simulated_s"] = self.sim.time
        (self.folder / "summary.json").write_text(
            json.dumps(summary, indent=2, default=str)
        )
        self._write_manifest(time.monotonic() - started, summary)
        callbacks.on_run_end(self)
        self.logger.close()
        return summary

    def _close_segment(self, final: bool = False) -> None:
        self.segment += 1
        for table, rows in self.measures.drain().items():
            self.store.append(table, rows)
        if final and self.intruders is not None:
            self.store.append("intruders", self.measures.intrusion_rows(self.sim.time))
        self.store.close_segment(self.segment)
        if not final:
            self.checkpoints.save(self.segment, *self._state())

    def _write_manifest(self, wall_s: float, summary: dict[str, Any]) -> None:
        capacity = self.lane.capacity(loom.AircraftProfile.of(self.sample_aircraft()))
        derived: dict[str, Any] = {
            "lane_length_m": self.lane.length,
            "lane_width_m": self.lane.width,
            "available_aircraft": capacity.available_aircraft,
            "operating_speed_mps": capacity.operating_speed,
            "crossing_a": [float(x) for x in self.crossing.a],
            "crossing_b": [float(x) for x in self.crossing.b],
        }
        if self.intruders is not None:
            derived.update(
                {
                    "mean_spacing_m": self.intruders.mean_spacing,
                    "rate_per_s": self.intruders.rate,
                    "blocking_time_s": self.intruders.blocking_time(),
                }
            )
        tables = sorted(path.name for path in (self.folder / "tables").iterdir())
        manifest = {
            "complete": True,
            "cell": asdict(self.cell),
            "cell_id": self.cell.cell_id(),
            "study_hash": self.study_hash,
            "loom": git_state(Path(loom.__file__).parent),
            "study": self.study,
            "derived": derived,
            "stop_reason": self.stop_reason,
            "simulated_s": self.sim.time,
            "resumed_from_checkpoint": self.resumed_from,
            "blocked_fraction": summary.get("blocked_fraction"),
            "wall_s_last_session": wall_s,
            "table_hashes": {
                table: content_hash(self.store, table) for table in tables
            },
        }
        (self.folder / "manifest.json").write_text(
            json.dumps(manifest, indent=2, default=str)
        )

    def sample_aircraft(self) -> loom.Aircraft:
        return loom.make_aircraft(self.config.world, "probe")
