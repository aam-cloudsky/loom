"""Scenario processes: demand and non-compliant crossings.

Both are dispatch policies (``loom.DispatchPolicy``): ``loom.run`` calls them
at every decision boundary, after completed missions are removed and before
the pilots decide. A study composes them in a fixed order (admission, then
intruders) with ``Dispatch``.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from loom.config import WorldConfig, make_aircraft
from loom.models.crossing import Crossing
from loom.models.pilot.null import NullPilot
from loom.models.quantities import Position, Velocity
from loom.simulation.admission import OriginQueue, admit
from loom.simulation.scenario import activate, deactivate
from loom.simulation.simulation import DispatchPolicy, Simulation


class SaturatedDemand:
    """The origin queue always holds a waiting aircraft; admission decides entry.

    Under saturated demand admission is the only constraint on entry, so the
    lane's throughput is governed by the reserve (``docs/model.md`` 2.1.4).
    """

    def __init__(
        self, world: WorldConfig, queue: OriginQueue, prefix: str = "uav"
    ) -> None:
        self.world, self.queue, self.prefix = world, queue, prefix
        self.count = 0

    def __call__(self, sim: Simulation) -> None:
        while len(self.queue) < 1:
            plane = make_aircraft(self.world, f"{self.prefix}-{self.count:06d}")
            self.queue.request(plane, sim.time)
            self.count += 1
        admit(sim, self.queue)


@dataclass(frozen=True)
class IntruderRecord:
    """Life of one intruder; times in seconds of simulation time.

    ``lane_entry`` and ``lane_exit`` are exact (constant velocity): the
    instants its body starts and stops overlapping the lane volume.
    ``removed`` is the decision boundary at which it was deactivated, or None
    while it flies.
    """

    id: str
    born: float
    lane_entry: float
    lane_exit: float
    removed: float | None = None


@dataclass(eq=False)
class IntruderProcess:
    """Poisson crossings with mean spacing ``mean_spacing`` along the path.

    All intruders fly the same straight path at the same ``speed``, so none
    reaches another and there is no limit on live intruders. The arrival rate
    is f = speed / D. Each birth instant is drawn exactly (exponential
    inter-arrival times); an intruder born between two boundaries is activated
    at the next boundary at the position it would have reached, so its
    trajectory is the one of the exact birth instant. The duty cycle is
    d = f T_b = B / D, independent of the speed; the measured blocked fraction
    p is the length of the union of the lane-occupancy intervals over a window.
    """

    world: WorldConfig
    crossing: Crossing
    speed: float
    mean_spacing: float
    rng: np.random.Generator
    prefix: str = "intruder"
    start: float = 0.0
    records: list[IntruderRecord] = field(default_factory=list)
    _next_birth: float = field(init=False)
    _live: dict[str, int] = field(default_factory=dict, init=False)
    _count: int = field(default=0, init=False)

    def __post_init__(self) -> None:
        if not self.speed > 0.0:
            raise ValueError(f"speed must be > 0, got {self.speed!r}")
        if not self.mean_spacing > 0.0:
            raise ValueError(f"mean_spacing must be > 0, got {self.mean_spacing!r}")
        self._next_birth = self.start + self._gap()

    @property
    def rate(self) -> float:
        """Arrival rate f = v / D (per second)."""

        return self.speed / self.mean_spacing

    def radius(self) -> float:
        return self.world.aircraft.radius

    def blocking_time(self) -> float:
        return self.crossing.blocking_time(self.speed, self.radius())

    def duty_cycle(self) -> float:
        """d = f T_b = B / D."""

        return self.crossing.blocking_length(self.radius()) / self.mean_spacing

    def _gap(self) -> float:
        return float(self.rng.exponential(1.0 / self.rate))

    def __call__(self, sim: Simulation) -> None:
        now = sim.time
        self._retire(sim, now)
        while self._next_birth <= now:
            self._birth(sim, self._next_birth, now)
            self._next_birth += self._gap()

    def _birth(self, sim: Simulation, born: float, now: float) -> None:
        name = f"{self.prefix}-{self._count:06d}"
        self._count += 1
        direction = self.crossing.direction
        travelled = self.speed * (now - born)
        plane = make_aircraft(self.world, name, pilot=NullPilot())
        activate(
            sim.registry,
            plane,
            Position(self.crossing.a + direction * travelled),
            Velocity(direction * self.speed),
        )
        half = self.crossing.blocking_length(self.radius()) / 2.0
        entry = born + (self.crossing.distance - half) / self.speed
        leave = born + (self.crossing.distance + half) / self.speed
        self._live[name] = len(self.records)
        self.records.append(IntruderRecord(name, born, entry, leave))

    def _retire(self, sim: Simulation, now: float) -> None:
        for name, index in list(self._live.items()):
            plane = sim.registry.aircraft[name]
            lost = sim.registry.is_lost(plane)
            if lost or self.crossing.past_end(plane.position):
                if not lost:
                    deactivate(sim.registry, sim.missions, plane)
                record = self.records[index]
                self.records[index] = IntruderRecord(
                    record.id, record.born, record.lane_entry, record.lane_exit, now
                )
                del self._live[name]

    def blocked_fraction(self, start: float, end: float) -> float:
        """Measured p: fraction of [start, end] with an intruder in the lane."""

        if not end > start:
            raise ValueError("end must be after start")
        intervals = sorted(
            (max(r.lane_entry, start), min(r.lane_exit, end))
            for r in self.records
            if r.lane_exit > start and r.lane_entry < end
        )
        covered, reach = 0.0, start
        for low, high in intervals:
            if high <= reach:
                continue
            covered += high - max(low, reach)
            reach = high
        return covered / (end - start)


@dataclass(eq=False)
class Dispatch:
    """Several dispatch policies applied in order at each boundary."""

    policies: list[DispatchPolicy]

    def __call__(self, sim: Simulation) -> None:
        for policy in self.policies:
            policy(sim)
