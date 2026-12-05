"""Sinks: where a run writes its data.

Two kinds of output, two interfaces:

- **Scalar logger** (``Logger``): key-value scalars per step (progress,
  throughput so far, occupancy). Writers are pluggable: terminal, CSV, JSON
  lines, TensorBoard. The design follows the Stable-Baselines3 logger
  (``stable_baselines3.common.logger``: ``KVWriter``, ``configure``; MIT
  License, Copyright (c) 2019 Antonin Raffin), already adapted in the
  wildfire_pyro project: Strategy for the writers, Composite for several at
  once. This module is a smaller rewrite of that design, not a copy.
- **Table store** (``TableStore``): rows of record tables (aircraft, events,
  passages, intruders), buffered and written once per segment, with flush and
  fsync at the segment boundary. ``CSVTableStore`` is the first
  implementation; a Parquet store can replace it behind the same protocol.

Both support resumption: a segment index (tables) or a step (logger) after
which everything written is discarded when a run resumes from a checkpoint.
"""

from __future__ import annotations

import csv
import json
import os
import sys
from collections.abc import Iterable
from pathlib import Path
from typing import Any, Protocol, TextIO

Scalars = dict[str, float]


# -- scalar logger -------------------------------------------------------------


class KVWriter(Protocol):
    """Writes one record of scalars at a step."""

    def write(self, values: Scalars, step: int) -> None: ...

    def truncate_after(self, step: int) -> None: ...

    def close(self) -> None: ...


class HumanOutputFormat:
    """One aligned line per record on a text stream (the terminal by default)."""

    def __init__(self, stream: TextIO | None = None) -> None:
        self.stream = sys.stdout if stream is None else stream

    def write(self, values: Scalars, step: int) -> None:
        parts = [f"step={step}"] + [
            f"{key}={value:.6g}" for key, value in values.items()
        ]
        self.stream.write(" | ".join(parts) + "\n")
        self.stream.flush()

    def truncate_after(self, step: int) -> None:
        return None

    def close(self) -> None:
        return None


def _durable(handle: TextIO) -> None:
    handle.flush()
    os.fsync(handle.fileno())


class CSVOutputFormat:
    """``progress.csv``: a header from the first record, one row per step."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.keys: list[str] | None = None
        if path.exists() and path.stat().st_size > 0:
            with path.open(newline="") as handle:
                self.keys = next(csv.reader(handle))[1:]

    def write(self, values: Scalars, step: int) -> None:
        keys = list(values)
        if self.keys is None:
            self.keys = keys
            with self.path.open("w", newline="") as handle:
                csv.writer(handle).writerow(["step", *keys])
        elif keys != self.keys:
            raise ValueError(f"CSV keys changed: {keys} != {self.keys}")
        with self.path.open("a", newline="") as handle:
            csv.writer(handle).writerow([step, *(repr(values[k]) for k in keys)])
            _durable(handle)

    def truncate_after(self, step: int) -> None:
        if not self.path.exists():
            return
        with self.path.open(newline="") as handle:
            rows = list(csv.reader(handle))
        kept = rows[:1] + [row for row in rows[1:] if int(row[0]) <= step]
        with self.path.open("w", newline="") as handle:
            csv.writer(handle).writerows(kept)
            _durable(handle)

    def close(self) -> None:
        return None


class JSONOutputFormat:
    """``progress.jsonl``: one JSON object per line."""

    def __init__(self, path: Path) -> None:
        self.path = path

    def write(self, values: Scalars, step: int) -> None:
        with self.path.open("a") as handle:
            handle.write(json.dumps({"step": step, **values}) + "\n")
            _durable(handle)

    def truncate_after(self, step: int) -> None:
        if not self.path.exists():
            return
        lines = self.path.read_text().splitlines()
        kept = [line for line in lines if json.loads(line)["step"] <= step]
        self.path.write_text("".join(line + "\n" for line in kept))

    def close(self) -> None:
        return None


class TensorBoardOutputFormat:
    """Scalars as TensorBoard events in ``tb/``, written by tensorboardX.

    Needs the ``tensorboard`` extra.

    TensorBoard keeps every event; after a resume it shows the replayed steps
    twice, a known limitation of event files.
    """

    def __init__(self, folder: Path) -> None:
        try:
            from tensorboardX import SummaryWriter  # type: ignore
        except ImportError as error:
            raise ImportError(
                "the TensorBoard writer needs the extra: uv sync --extra tensorboard"
            ) from error
        self.writer = SummaryWriter(log_dir=str(folder))

    def write(self, values: Scalars, step: int) -> None:
        for key, value in values.items():
            self.writer.add_scalar(key, value, step)
        self.writer.flush()

    def truncate_after(self, step: int) -> None:
        return None

    def close(self) -> None:
        self.writer.close()


class Logger:
    """Records scalars and sends them to every writer at ``dump``."""

    def __init__(self, writers: Iterable[KVWriter]) -> None:
        self.writers = list(writers)
        self.values: Scalars = {}

    def record(self, key: str, value: float) -> None:
        self.values[key] = float(value)

    def record_many(self, values: Scalars) -> None:
        for key, value in values.items():
            self.record(key, value)

    def dump(self, step: int) -> None:
        if not self.values:
            return
        for writer in self.writers:
            writer.write(dict(self.values), step)
        self.values.clear()

    def truncate_after(self, step: int) -> None:
        for writer in self.writers:
            writer.truncate_after(step)

    def close(self) -> None:
        for writer in self.writers:
            writer.close()


def configure(folder: Path, formats: Iterable[str] = ("stdout", "csv")) -> Logger:
    """A logger with the writers named in ``formats``.

    Names: ``stdout``, ``csv`` (``progress.csv``), ``json``
    (``progress.jsonl``), ``tensorboard`` (``tb/``).
    """

    folder.mkdir(parents=True, exist_ok=True)
    writers: list[KVWriter] = []
    for name in formats:
        if name == "stdout":
            writers.append(HumanOutputFormat())
        elif name == "csv":
            writers.append(CSVOutputFormat(folder / "progress.csv"))
        elif name == "json":
            writers.append(JSONOutputFormat(folder / "progress.jsonl"))
        elif name == "tensorboard":
            writers.append(TensorBoardOutputFormat(folder / "tb"))
        else:
            raise ValueError(f"unknown logger format {name!r}")
    return Logger(writers)


# -- table store -----------------------------------------------------------------


class TableStore(Protocol):
    """Buffered rows of named tables, written once per segment."""

    def append(self, table: str, rows: Iterable[dict[str, Any]]) -> None: ...

    def close_segment(self, index: int) -> None: ...

    def delete_segments_after(self, index: int) -> None: ...

    def read(self, table: str) -> list[dict[str, str]]: ...


class CSVTableStore:
    """``<root>/<table>/part-NNNNN.csv``: one file per table and segment.

    Columns are fixed by the first row a table receives. A segment file is
    written in full at ``close_segment`` (flush and fsync), so a file on disk
    is always complete; an interruption loses only the open segment.
    """

    def __init__(self, root: Path) -> None:
        self.root = root
        self.root.mkdir(parents=True, exist_ok=True)
        self.buffers: dict[str, list[dict[str, Any]]] = {}
        self.columns: dict[str, list[str]] = {}

    def append(self, table: str, rows: Iterable[dict[str, Any]]) -> None:
        buffer = self.buffers.setdefault(table, [])
        for row in rows:
            if table not in self.columns:
                self.columns[table] = list(row)
            elif list(row) != self.columns[table]:
                raise ValueError(f"columns of {table!r} changed: {list(row)}")
            buffer.append(row)

    def close_segment(self, index: int) -> None:
        for table, rows in self.buffers.items():
            if table not in self.columns:
                continue
            folder = self.root / table
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / f"part-{index:05d}.csv"
            temporary = path.with_suffix(".csv.tmp")
            with temporary.open("w", newline="") as handle:
                writer = csv.DictWriter(handle, fieldnames=self.columns[table])
                writer.writeheader()
                writer.writerows(rows)
                _durable(handle)
            os.replace(temporary, path)
        self.buffers = {table: [] for table in self.buffers}

    def delete_segments_after(self, index: int) -> None:
        for path in self.root.glob("*/part-*.csv*"):
            number = int(path.name.split("-")[1].split(".")[0])
            if number > index or path.suffix == ".tmp":
                path.unlink()
        self.buffers = {table: [] for table in self.buffers}

    def segments(self, table: str) -> list[Path]:
        return sorted((self.root / table).glob("part-*.csv"))

    def read(self, table: str) -> list[dict[str, str]]:
        rows: list[dict[str, str]] = []
        for path in self.segments(table):
            with path.open(newline="") as handle:
                rows.extend(csv.DictReader(handle))
        return rows
