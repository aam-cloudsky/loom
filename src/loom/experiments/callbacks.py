"""Callbacks and stopping criteria, after the Stable-Baselines3 ``BaseCallback``.

The runner calls every hook of every callback in order (Observer pattern):
``on_run_start``, ``on_interval`` after each decision interval,
``on_checkpoint`` after each checkpoint, ``on_run_end``. A callback stops the
run by returning a reason (a string) from ``on_interval``; the first reason
wins and is written into the manifest.
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from loom.experiments.runner import Run


class Callback:
    """Base class: every hook does nothing."""

    def on_run_start(self, run: Run) -> None:
        return None

    def on_interval(self, run: Run) -> str | None:
        return None

    def on_checkpoint(self, run: Run) -> None:
        return None

    def on_run_end(self, run: Run) -> None:
        return None


class CallbackList(Callback):
    """Several callbacks called in order."""

    def __init__(self, callbacks: list[Callback]) -> None:
        self.callbacks = list(callbacks)

    def on_run_start(self, run: Run) -> None:
        for callback in self.callbacks:
            callback.on_run_start(run)

    def on_interval(self, run: Run) -> str | None:
        reason = None
        for callback in self.callbacks:
            result = callback.on_interval(run)
            reason = reason or result
        return reason

    def on_checkpoint(self, run: Run) -> None:
        for callback in self.callbacks:
            callback.on_checkpoint(run)

    def on_run_end(self, run: Run) -> None:
        for callback in self.callbacks:
            callback.on_run_end(run)


class HorizonStop(Callback):
    """Stop when the simulation time reaches warm-up plus ``horizon`` seconds."""

    def __init__(self, horizon: float) -> None:
        self.horizon = horizon

    def on_interval(self, run: Run) -> str | None:
        if run.sim.time >= run.cell.warmup + self.horizon - 1e-9:
            return "horizon"
        return None


class WallClockStop(Callback):
    """Stop (with a checkpoint) after ``seconds`` of wall time in this process."""

    def __init__(self, seconds: float) -> None:
        self.seconds = seconds
        self.started = time.monotonic()

    def on_run_start(self, run: Run) -> None:
        self.started = time.monotonic()

    def on_interval(self, run: Run) -> str | None:
        if time.monotonic() - self.started >= self.seconds:
            return "wall_clock"
        return None


def batch_means_half_width(counts: list[int], batch_s: float) -> tuple[float, float]:
    """Mean throughput (per hour) and the 95 % half-width by batch means.

    Batches of ``batch_s`` seconds are treated as approximately independent
    (Law, *Simulation Modeling and Analysis*, Chapter 9); the normal quantile
    1.96 stands in for Student's t, adequate from about 20 batches.
    """

    rates = np.asarray(counts, dtype=float) * 3600.0 / batch_s
    if rates.size < 2:
        return float(rates.mean()) if rates.size else 0.0, float("inf")
    return float(rates.mean()), 1.96 * float(rates.std(ddof=1)) / float(
        np.sqrt(rates.size)
    )


class PrecisionStop(Callback):
    """Stop when the throughput's 95 % half-width falls below a fraction of the mean.

    Completions after warm-up are counted in batches of ``batch_s`` seconds;
    the check runs once at least ``min_batches`` batches are complete.
    """

    def __init__(self, relative: float, batch_s: float, min_batches: int = 20) -> None:
        self.relative = relative
        self.batch_s = batch_s
        self.min_batches = min_batches
        self.counts: list[int] = []
        self._seen = 0

    def on_interval(self, run: Run) -> str | None:
        elapsed = run.sim.time - run.cell.warmup
        if elapsed <= 0:
            self._seen = run.measures.completions
            return None
        complete = int(elapsed // self.batch_s)
        if complete > len(self.counts):
            self.counts.append(run.measures.completions - self._seen)
            self._seen = run.measures.completions
            if len(self.counts) >= self.min_batches:
                mean, half = batch_means_half_width(self.counts, self.batch_s)
                if mean > 0 and half <= self.relative * mean:
                    return "precision"
        return None
