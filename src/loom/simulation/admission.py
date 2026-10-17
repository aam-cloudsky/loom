"""Admission at a corridor origin (AD-12, FR-S1).

Dispatched aircraft wait in a queue at the corridor origin and enter only when
the admission rule allows it; entry is retried at every decision boundary (the
insertion-queue pattern of SUMO). The rule is **space, not time** (decision
F5): the next aircraft enters when every active aircraft is at least the
lane's design spacing

    s = L / N_av,   N_av = floor((1 - R) floor(L / slot(v_min)))

from the lane origin, centre to centre (``models/separation.py``). Since
N_av <= N_max, s >= slot(v_min): the floor is respected at entry. Admitted
aircraft start their mission at the corridor origin at v_min. The waiting
time of each aircraft is recorded (``depart_delay``, as SUMO's departDelay).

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
from loom.models.separation import AircraftProfile
from loom.simulation.scenario import start_mission
from loom.simulation.simulation import Simulation


def admission_spacing(lane: Lane, aircraft: Aircraft) -> float:
    """Return the lane's design spacing s = L / N_av (metres, centre to centre)."""

    return lane.capacity(AircraftProfile.of(aircraft)).spacing


def entry_clear(simulation: Simulation, lane: Lane, aircraft: Aircraft) -> bool:
    """Return whether every active aircraft is at least s from the origin."""

    needed = admission_spacing(lane, aircraft)
    return all(
        float(np.linalg.norm(other.position - lane.origin)) >= needed
        for other in simulation.registry.active()
    )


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
    waiting: deque[tuple[Aircraft, float]] = field(default_factory=deque)
    admitted: list[AdmissionRecord] = field(default_factory=list)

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
        if not entry_clear(simulation, lane, aircraft):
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
        queue.admitted.append(AdmissionRecord(aircraft.id, requested, now))
        started.append(mission)

    return started
