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


def all_formation_members(
    lanes: Sequence[Lane], owners: dict[int, AircraftId]
) -> dict[int, set[AircraftId]]:
    """``formation_members`` of every lane at once, keyed by ``id(lane)``.

    ``owners`` maps ``id(mission.reference)`` to the aircraft id. One pass over
    the formations: the same sets as calling ``formation_members`` per lane.
    """

    return {
        id(lane): {
            owners[id(reference)]
            for reference in (
                *lane.formation.in_transit,
                *lane.formation.at_destination,
            )
            if id(reference) in owners
        }
        for lane in lanes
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


# Margin (m) of the vectorized pre-filter; the exact test ``occupies`` decides.
PREFILTER_MARGIN = 1e-6


class ObstacleIndex:
    """The positions of the active aircraft at one physics step, as one array.

    ``lane_obstacles`` tests every active aircraft against a lane in Python;
    with many lanes and aircraft this test dominates the physics step. The
    index first rejects, for all aircraft at once, those whose box is clearly
    outside the lane, then applies the exact test ``occupies`` to the rest.
    The result is the list ``lane_obstacles`` returns, in the same order.
    """

    def __init__(self, active: Sequence[Aircraft]) -> None:
        self.active = active
        self._positions = (
            np.array([aircraft.position for aircraft in active], dtype=float)
            if active
            else np.empty((0, 3))
        )
        self._radii = np.array([aircraft.radius for aircraft in active], dtype=float)

    def obstacles(self, lane: Lane, members: Collection[AircraftId]) -> list[Aircraft]:
        """Return the active aircraft that occupy the lane without belonging to it."""

        if not self.active:
            return []
        displacement = self._positions - lane.origin
        longitudinal = displacement @ lane.direction
        lateral = displacement - np.outer(longitudinal, lane.direction)
        reach = lane.width / 2.0 + self._radii + PREFILTER_MARGIN
        candidate = (
            (longitudinal >= -PREFILTER_MARGIN)
            & (longitudinal <= lane.length + PREFILTER_MARGIN)
            & (np.einsum("ij,ij->i", lateral, lateral) <= reach * reach)
        )
        return [
            aircraft
            for index in np.flatnonzero(candidate)
            if (aircraft := self.active[int(index)]).id not in members
            and occupies(lane, aircraft)
        ]
