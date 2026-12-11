"""Admission at a corridor origin (AD-12, FR-S1).

Dispatched aircraft wait in a queue at the corridor origin and enter only when
the admission rule allows it; entry is retried at every decision boundary (the
insertion-queue pattern of SUMO). The rule has two
conditions, checked together (decisions F5 and A1):

1. **Capacity (occupancy):** the lane holds fewer than N_av missions,

       N_av = floor((1 - R) floor(L / slot(v_min))),

   so the reserve R stays free as an operational limit even when traffic
   compresses towards the floor (a blocked lane). This is an occupancy
   constraint, not a separation guarantee.
2. **Entry spacing (space, not time):** the aircraft of the lane are at least
   the lane's design spacing s = L / N_av from the lane origin, centre to
   centre (``models/separation.py``). With ``entry_scope="all"`` (the default,
   the behavior before D-32) every active aircraft counts. Since N_av <= N_max,
   s >= slot(v_min): the floor is respected at entry.

A lane can have capacity but no room at the entry (condition 2), or room at
the entry but no capacity (condition 1, a lane compressed by a blockage). Admitted
aircraft start their mission at the corridor origin at v_min. The waiting
time of each aircraft is recorded (``depart_delay``, as SUMO's departDelay).

Demand (who arrives, and when) is a consumer policy: call ``request`` from a
dispatch policy, then ``admit``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Literal

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.corridor import Corridor
from loom.models.lane import Lane
from loom.models.mission import Mission, lane_of
from loom.models.separation import AircraftProfile
from loom.simulation.scenario import start_mission
from loom.simulation.simulation import Simulation


def admission_spacing(lane: Lane, aircraft: Aircraft) -> float:
    """Return the lane's design spacing s = L / N_av (metres, centre to centre)."""

    return lane.capacity(AircraftProfile.of(aircraft)).spacing


def lane_occupancy(lane: Lane) -> int:
    """Return the number of missions on the lane (references in its formation).

    References held at the destination count until their mission completes:
    their aircraft are still inside the lane.
    """

    return len(lane.formation.in_transit) + len(lane.formation.at_destination)


def lane_has_capacity(lane: Lane, aircraft: Aircraft) -> bool:
    """Return whether the lane holds fewer than N_av missions (decision A1)."""

    available = lane.capacity(AircraftProfile.of(aircraft)).available_aircraft
    return lane_occupancy(lane) < available


EntryScope = Literal["all", "lane"]


def entry_clear(
    simulation: Simulation,
    lane: Lane,
    aircraft: Aircraft,
    scope: EntryScope = "all",
) -> bool:
    """Return whether the aircraft that count are at least s from the origin.

    scope "lane" (F5 as written, D-32): the aircraft whose mission is on this
    lane count. scope "all" (the behavior before D-32, kept as the default):
    every active aircraft counts, so lanes that start at the same point share
    one entry.
    """

    needed = admission_spacing(lane, aircraft)
    if scope == "lane":
        others = [
            m.aircraft for m in simulation.missions.values() if lane_of(m) is lane
        ]
    elif scope == "all":
        others = list(simulation.registry.active())
    else:
        raise ValueError(f"unknown entry scope {scope!r}")
    return all(
        float(np.linalg.norm(other.position - lane.origin)) >= needed
        for other in others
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


def admit(
    simulation: Simulation,
    queue: OriginQueue,
    *,
    reuse_aircraft: bool = False,
    entry_scope: EntryScope = "all",
) -> list[Mission]:
    """Start the missions that the admission rule allows now (FIFO).

    Call it at a decision boundary (inside a dispatch policy).
    """

    lane = queue.corridor.lanes[0]
    now = simulation.time
    started: list[Mission] = []

    while queue.waiting:
        aircraft, requested = queue.waiting[0]
        if not (
            lane_has_capacity(lane, aircraft)
            and entry_clear(simulation, lane, aircraft, entry_scope)
        ):
            break
        mission = start_mission(
            simulation.registry,
            simulation.missions,
            aircraft,
            queue.corridor,
            0.0,
            lane.min_speed,
            reuse_aircraft=reuse_aircraft,
        )
        queue.waiting.popleft()
        queue.admitted.append(AdmissionRecord(aircraft.id, requested, now))
        started.append(mission)

    return started
