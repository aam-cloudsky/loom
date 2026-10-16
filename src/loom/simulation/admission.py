"""Admission at a corridor origin (AD-12, FR-S1).

Dispatched aircraft wait in a queue at the corridor origin and enter only when
the admission rule allows it; entry is retried at every decision boundary (the
insertion-queue pattern of SUMO). The admission rule is SkyCorridor's: entries
are spaced in time by

    h_adm(R) = d(v_min) / v_min / (1 - R),   d(v) = v t_react + v^2 / (2 b)

evaluated at the lane's mandatory entry speed v_min. In addition, the entry
must be clear in space (as SUMO checks at insertion): no active aircraft may be
closer to the corridor origin than d(v_min) plus both radii (surface to
surface). Admitted aircraft start their mission at the corridor origin at
v_min. The waiting time of each
aircraft is recorded (``depart_delay``, as SUMO's departDelay).

Demand (who arrives, and when) is a consumer policy: call ``request`` from a
dispatch policy, then ``admit``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.corridor import Corridor
from loom.models.lane import Lane
from loom.models.mission import Mission
from loom.simulation.scenario import start_mission
from loom.simulation.simulation import Simulation


def separation(
    speed: float, t_react: float, b_max: float, buffer: float = 0.0
) -> float:
    """Physical minimum separation d(v) = v t_react + v^2 / (2 b) + buffer."""

    return speed * t_react + speed**2 / (2.0 * b_max) + buffer


def admission_headway(lane: Lane, aircraft: Aircraft, buffer: float = 0.0) -> float:
    """Return h_adm(R) for an aircraft entering a lane (seconds)."""

    if lane.min_speed <= 0.0:
        raise ValueError("Admission needs a lane with min_speed > 0")

    floor = separation(lane.min_speed, aircraft.t_react, aircraft.b_max, buffer)

    return floor / lane.min_speed / (1.0 - lane.capacity_reserved)


def entry_clear(
    simulation: Simulation, lane: Lane, aircraft: Aircraft, buffer: float = 0.0
) -> bool:
    """Return whether no active aircraft is too close to the lane origin."""

    needed = separation(lane.min_speed, aircraft.t_react, aircraft.b_max, buffer)
    for other in simulation.registry.active():
        distance = float(np.linalg.norm(other.position - lane.origin))
        if distance - other.radius - aircraft.radius < needed:
            return False
    return True


@dataclass(frozen=True)
class AdmissionRecord:
    aircraft_id: AircraftId
    requested_at: float
    entered_at: float

    @property
    def depart_delay(self) -> float:
        return self.entered_at - self.requested_at


@dataclass(eq=False)
class OriginQueue:
    """Aircraft waiting to enter one corridor, in request order (FIFO)."""

    corridor: Corridor
    buffer: float = 0.0
    waiting: deque[tuple[Aircraft, float]] = field(default_factory=deque)
    admitted: list[AdmissionRecord] = field(default_factory=list)
    last_entry: float | None = None

    def request(self, aircraft: Aircraft, time: float) -> None:
        """Add an aircraft that wants to enter at ``time``."""

        self.waiting.append((aircraft, time))

    def __len__(self) -> int:
        return len(self.waiting)


def admit(simulation: Simulation, queue: OriginQueue) -> list[Mission]:
    """Start the missions that the admission rule allows now (FIFO).

    Call it at a decision boundary (inside a dispatch policy).
    """

    lane = queue.corridor.lanes[0]
    now = simulation.time
    started: list[Mission] = []

    while queue.waiting:
        aircraft, requested = queue.waiting[0]
        headway = admission_headway(lane, aircraft, queue.buffer)
        if queue.last_entry is not None and now < queue.last_entry + headway - 1e-9:
            break
        if not entry_clear(simulation, lane, aircraft, queue.buffer):
            break
        queue.waiting.popleft()
        mission = start_mission(
            simulation.registry,
            simulation.missions,
            aircraft,
            queue.corridor,
            0.0,
            lane.min_speed,
        )
        queue.last_entry = now
        queue.admitted.append(AdmissionRecord(aircraft.id, requested, now))
        started.append(mission)

    return started
