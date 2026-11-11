"""Checkpoints: the whole state of a run, saved atomically at segment ends.

A checkpoint is ``loom.snapshot`` of every mutable object of the run (the
simulation, the processes with their random generators, the measures and
the runner's counters), written to a temporary file, fsynced and renamed
(Memento pattern, Gamma et al., *Design Patterns*, 1994). The rename is
atomic, so an interrupted write leaves the previous checkpoint intact. Each
checkpoint closes one segment of every table (``sinks.CSVTableStore``); on
resume the runner loads the latest checkpoint and deletes the segments
written after it.
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

from loom.simulation.state import restore, snapshot


class Checkpointer:
    """Numbered checkpoints ``ckpt-NNNNN.pkl`` in a folder; keeps the last few."""

    def __init__(self, folder: Path, keep: int = 2) -> None:
        if keep < 1:
            raise ValueError("keep must be >= 1")
        self.folder = folder
        self.keep = keep
        self.folder.mkdir(parents=True, exist_ok=True)

    def path(self, index: int) -> Path:
        return self.folder / f"ckpt-{index:05d}.pkl"

    def save(self, index: int, *objects: Any) -> Path:
        """Write checkpoint ``index`` atomically and prune older ones."""

        target = self.path(index)
        temporary = target.with_suffix(".tmp")
        with temporary.open("wb") as handle:
            handle.write(snapshot(*objects))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, target)
        for old in self.indices()[: -self.keep]:
            self.path(old).unlink()
        return target

    def indices(self) -> list[int]:
        return sorted(int(p.stem.split("-")[1]) for p in self.folder.glob("ckpt-*.pkl"))

    def latest(self) -> int | None:
        indices = self.indices()
        return indices[-1] if indices else None

    def load(self, index: int) -> tuple[Any, ...]:
        return restore(self.path(index).read_bytes())

    def clear(self) -> None:
        for path in self.folder.glob("ckpt-*"):
            path.unlink()
