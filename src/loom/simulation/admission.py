"""Admission at a corridor origin (AD-12, FR-S1).

Dispatched aircraft wait in a queue at the corridor origin and enter only when
the admission rule allows it; entry is retried at every decision boundary (the
insertion-queue pattern of SUMO). The admission rule follows the lane's
derived capacity (decisions S8-S10): entries are spaced in time by

    h = s / v_op,   s = L / N_av,   N_av = floor((1 - R) floor(L / slot(v_min)))

so that, at the operating speed v_op, the admitted aircraft are spread
uniformly over the available capacity (``models/separation.py``). In
addition, the entry must be clear in space (as SUMO checks at insertion): no
active aircraft may be closer to the lane origin than slot(v_min), centre to
centre. Admitted aircraft start their mission at the corridor origin at
v_min. The waiting time of each aircraft is recorded (``depart_delay``, as
SUMO's departDelay).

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
from loom.models.separation import AircraftProfile, slot
from loom.simulation.scenario import start_mission
from loom.simulation.simulation import Simulation


def admission_headway(lane: Lane, aircraft: Aircraft) -> float:
    """Return the admission headway s / v_op of a lane (seconds)."""

    return lane.capacity(AircraftProfile.of(aircraft)).headway


def entry_clear(simulation: Simulation, lane: Lane, aircraft: Aircraft) -> bool:
    """Return whether no active aircraft is within slot(v_min) of the origin."""

    for other in simulation.registry.active():
        needed = slot(
            lane.min_speed,
            lane.min_speed,
            aircraft.t_react,
            aircraft.b_max,
            aircraft.radius,
            other.radius,
        )
        if float(np.linalg.norm(other.position - lane.origin)) < needed:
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
        headway = admission_headway(lane, aircraft)
        if queue.last_entry is not None and now < queue.last_entry + headway - 1e-9:
            break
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
        queue.last_entry = now
        queue.admitted.append(AdmissionRecord(aircraft.id, requested, now))
        started.append(mission)

    return started
