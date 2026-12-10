"""Measures of a network run, following the counting rules of P10 (D4b).

The rules were decided by the author on 2026-12-07 and their numbers accepted
on 2026-12-08 (``docs/decisions.md``, D-25):

- Blocking is read from throughput, not counted as events. Arrivals of each
  lane are counted in windows of ``WINDOW_S`` simulated seconds. A window is
  an abrupt drop when the lane delivers less than ``DROP_RATIO`` of the same
  window of a paired run (same demand and seed, no crossing corridor) while
  work waits for the lane. A lane is blocked in a window when it delivers
  nothing during the whole window while work waits at every boundary of it.
  Two crossing lanes blocked in the same window are an interlock.
- Flight time: the delay of a flight is its time from admission to arrival
  minus its free time (lane length over operating speed). The impact of a
  crossing is the share of flights above the 95th percentile of the delays
  of the paired run.
- Collisions are onsets of contact (``Simulation.collisions``), reported per
  thousand passages through the crossing and per flight hour.

``NetworkMeasures`` is a read-only observer of a ``NetworkScene``: call
``observe`` after every ``step``. The functions below it compute the measures
from what it recorded, so a test can check them against a hand computation.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from loom.experiments.network import Leg, NetworkEvent, NetworkScene

WINDOW_S = 60.0
"""Length of a window of throughput, in simulated seconds (D-25)."""

DROP_RATIO = 0.5
"""A window is an abrupt drop below this fraction of the paired window (D-25)."""

DELAY_QUANTILE = 95.0
"""Percentile of the paired delays above which a flight counts (D-25)."""


@dataclass(frozen=True)
class CrossingPoint:
    """Where the axis of a lane crosses another corridor, as progress along it."""

    leg: Leg
    progress: float


@dataclass
class NetworkMeasures:
    """Per-boundary record of a network run, for the measures of P10."""

    scene: NetworkScene
    crossings: tuple[CrossingPoint, ...] = ()
    waiting: dict[Leg, list[int]] = field(default_factory=dict)
    passages: int = 0
    flight_seconds: float = 0.0
    _progress: dict[str, tuple[Leg, float]] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.waiting = {leg: [] for leg in self.scene.corridors}

    @property
    def decision_dt(self) -> float:
        return self.scene.simulation.config.decision_dt

    def observe(self) -> None:
        """Record one decision boundary (after ``NetworkScene.step``)."""

        simulation = self.scene.simulation
        for leg in self.scene.corridors:
            self.waiting[leg].append(self.scene.waiting_on(leg))
        self.flight_seconds += len(simulation.registry.active_ids) * self.decision_dt
        lanes = {id(corridor): leg for leg, corridor in self.scene.corridors.items()}
        current: dict[str, tuple[Leg, float]] = {}
        for aircraft_id, mission in simulation.missions.items():
            found = lanes.get(id(mission.corridor))
            if found is None:
                continue
            leg = found
            progress = mission.corridor.progress(mission.aircraft.position)
            current[aircraft_id] = (leg, progress)
            before = self._progress.get(aircraft_id)
            if before is None or before[0] != leg:
                continue
            for point in self.crossings:
                if point.leg == leg and before[1] < point.progress <= progress:
                    self.passages += 1
        self._progress = current


def window_length(decision_dt: float, window_s: float = WINDOW_S) -> int:
    """Number of decision boundaries in a window."""

    return max(1, round(window_s / decision_dt))


def arrivals_per_window(
    events: list[NetworkEvent], leg: Leg, boundaries: int, length: int
) -> list[int]:
    """Arrivals of ``leg`` in each complete window of ``length`` boundaries."""

    windows = [0] * (boundaries // length)
    for event in events:
        if event.kind == "arrived" and event.leg == leg:
            index = event.tick // length
            if index < len(windows):
                windows[index] += 1
    return windows


def work_waits(waiting: list[int], length: int) -> list[tuple[bool, bool]]:
    """For each complete window: (work waited at some boundary, at every one)."""

    result = []
    for start in range(0, len(waiting) - length + 1, length):
        window = waiting[start : start + length]
        result.append((any(w > 0 for w in window), all(w > 0 for w in window)))
    return result


def abrupt_drops(
    counts: list[int],
    paired: list[int],
    waits: list[tuple[bool, bool]],
    ratio: float = DROP_RATIO,
) -> list[int]:
    """Windows where the lane delivers less than ``ratio`` of the paired run
    while work waits for it."""

    return [
        index
        for index, (count, reference, (some, _)) in enumerate(
            zip(counts, paired, waits, strict=False)
        )
        if some and reference > 0 and count < ratio * reference
    ]


def blocked_windows(counts: list[int], waits: list[tuple[bool, bool]]) -> list[int]:
    """Windows where the lane delivers nothing while work waits at every boundary."""

    return [
        index
        for index, (count, (_, always)) in enumerate(zip(counts, waits, strict=False))
        if always and count == 0
    ]


def interlocks(first: list[int], second: list[int]) -> list[int]:
    """Windows where two crossing lanes are blocked together."""

    return sorted(set(first) & set(second))


def flight_delays(
    events: list[NetworkEvent], free_time: dict[Leg, float], decision_dt: float
) -> list[float]:
    """Delay of every loaded flight: admission to arrival, minus its free time."""

    admitted: dict[tuple[str | None, Leg], int] = {}
    delays = []
    for event in events:
        key = (event.aircraft_id, event.leg)
        if event.kind == "admitted" and event.package_id is not None:
            admitted[key] = event.tick
        elif event.kind == "arrived" and key in admitted:
            flight = (event.tick - admitted.pop(key)) * decision_dt
            delays.append(flight - free_time[event.leg])
    return delays


def share_above(delays: list[float], paired: list[float]) -> float:
    """Share of ``delays`` above the 95th percentile of the paired delays."""

    if not delays or not paired:
        raise ValueError("both runs need at least one delivered flight")
    threshold = float(np.percentile(paired, DELAY_QUANTILE))
    return sum(delay > threshold for delay in delays) / len(delays)


def collision_rates(
    collisions: int, passages: int, flight_seconds: float
) -> dict[str, float]:
    """Collisions per thousand passages and per flight hour."""

    return {
        "per_thousand_passages": 1000.0 * collisions / passages
        if passages
        else float("nan"),
        "per_flight_hour": 3600.0 * collisions / flight_seconds
        if flight_seconds
        else float("nan"),
    }
