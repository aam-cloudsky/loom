"""Mission model.

A mission is the only link between an aircraft (physical world) and its
reference particle (virtual world): this aircraft flies this corridor from
origin to destination, guided by this reference.

The lane of a mission is derived (the corridor lane whose formation holds
the reference); it is not stored.
"""

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.corridor import Corridor
from loom.models.lane import Lane
from loom.models.reference_particle import ReferenceParticle


@dataclass(eq=False)
class Mission:
    """Association of one aircraft, one corridor and one reference."""

    aircraft: Aircraft
    corridor: Corridor
    reference: ReferenceParticle


Missions = dict[AircraftId, Mission]


def reference_of(
    missions: Mapping[AircraftId, Mission],
    aircraft: Aircraft,
) -> ReferenceParticle | None:
    """Return the reference guiding an aircraft, or None without a mission."""

    mission = missions.get(aircraft.id)

    return None if mission is None else mission.reference


def lane_of(mission: Mission) -> Lane:
    """Return the corridor lane whose formation holds the mission reference."""

    lanes = [
        lane
        for lane in mission.corridor.lanes
        if lane.formation.contains(mission.reference)
    ]

    if len(lanes) != 1:
        raise LookupError(
            f"Reference of aircraft {mission.aircraft.id!r} belongs to "
            f"{len(lanes)} lanes of its corridor; expected exactly one"
        )

    return lanes[0]


def tracking_error(mission: Mission) -> float:
    """Distance between the aircraft and its reference particle (compliance)."""

    return float(np.linalg.norm(mission.aircraft.position - mission.reference.position))
