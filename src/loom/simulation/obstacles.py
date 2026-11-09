"""Derived obstacles (FR-S5).

The obstacles of a lane are the active aircraft that occupy the lane's
region and do not belong to its formation. They are derived from the current
aircraft state, never stored or copied.

Occupancy uses the aircraft volume: the aircraft occupies the lane when
0 <= s <= lane length and its lateral distance from the lane axis is at most
width / 2 + radius.
"""

from collections.abc import Collection, Sequence

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.lane import Lane
from loom.models.mission import Missions


def occupies(lane: Lane, aircraft: Aircraft) -> bool:
    """Return whether an aircraft's volume overlaps the lane region."""

    displacement = aircraft.position - lane.origin
    longitudinal = float(np.dot(displacement, lane.direction))

    if not 0.0 <= longitudinal <= lane.length:
        return False

    lateral = float(np.linalg.norm(displacement - lane.direction * longitudinal))

    return lateral <= lane.width / 2.0 + aircraft.radius


def formation_members(lane: Lane, missions: Missions) -> set[AircraftId]:
    """Return the ids of the aircraft whose mission reference is in the lane."""

    return {
        aircraft_id
        for aircraft_id, mission in missions.items()
        if lane.formation.contains(mission.reference)
    }


def lane_obstacles(
    lane: Lane,
    active: Sequence[Aircraft],
    members: Collection[AircraftId],
) -> list[Aircraft]:
    """Return the active aircraft that occupy the lane without belonging to it."""

    return [
        aircraft
        for aircraft in active
        if aircraft.id not in members and occupies(lane, aircraft)
    ]
