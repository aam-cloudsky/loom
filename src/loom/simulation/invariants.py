"""Invariants of the simulation state (architecture section 7)."""

from collections.abc import Sequence
from itertools import pairwise

import numpy as np

from loom.models.corridor import Corridor
from loom.models.mission import Missions
from loom.models.registry import AircraftRegistry


class InvariantViolation(AssertionError):
    """Raised when the simulation state breaks an invariant."""


def check_invariants(
    registry: AircraftRegistry,
    missions: Missions,
    corridors: Sequence[Corridor],
) -> None:
    """Raise ``InvariantViolation`` if any invariant does not hold.

    1. Every registry key is the id of its aircraft; every active id is
       registered; every active aircraft has a held command.
    2. Every mission's aircraft is registered and active (active aircraft
       without a mission are allowed: non-cooperative).
    3. Every mission's corridor is simulated, and its reference appears
       exactly once across all formations of all simulated corridors, in a
       lane of the mission's corridor.
    4. At most one mission per aircraft and per reference; missions are
       keyed by their aircraft id.
    5. Every reference held by a formation belongs to a mission.
    6. The in-transit references of every lane are ordered by progress
       along the lane (decision F6).
    """

    for key, aircraft in registry.aircraft.items():
        if aircraft.id != key:
            raise InvariantViolation(
                f"Registry key {key!r} holds aircraft {aircraft.id!r}"
            )

    for aircraft_id in registry.active_ids:
        if aircraft_id not in registry.aircraft:
            raise InvariantViolation(f"Active id {aircraft_id!r} is not registered")

        if registry.aircraft[aircraft_id].command is None:
            raise InvariantViolation(f"Active aircraft {aircraft_id!r} has no command")

    holders: list[tuple[object, Corridor]] = [
        (reference, corridor)
        for corridor in corridors
        for lane in corridor.lanes
        for reference in lane.formation.references
    ]

    owned: list[object] = []

    for aircraft_id, mission in missions.items():
        if mission.aircraft.id != aircraft_id:
            raise InvariantViolation(
                f"Mission keyed {aircraft_id!r} belongs to {mission.aircraft.id!r}"
            )

        if registry.aircraft.get(aircraft_id) is not mission.aircraft:
            raise InvariantViolation(f"Mission aircraft {aircraft_id!r} not registered")

        if aircraft_id not in registry.active_ids:
            raise InvariantViolation(f"Mission aircraft {aircraft_id!r} is not active")

        if not any(corridor is mission.corridor for corridor in corridors):
            raise InvariantViolation(
                f"Corridor of mission {aircraft_id!r} is not simulated"
            )

        places = [
            corridor
            for reference, corridor in holders
            if reference is mission.reference
        ]

        if len(places) != 1 or places[0] is not mission.corridor:
            raise InvariantViolation(
                f"Reference of {aircraft_id!r} appears {len(places)} times in "
                "formations, or outside its corridor"
            )

        if any(reference is mission.reference for reference in owned):
            raise InvariantViolation(f"Reference of {aircraft_id!r} is shared")

        owned.append(mission.reference)

    for reference, _ in holders:
        if not any(reference is mine for mine in owned):
            raise InvariantViolation("A formation holds a reference without a mission")

    for corridor in corridors:
        for lane in corridor.lanes:
            progress = [
                float(np.dot(reference.position - lane.origin, lane.direction))
                for reference in lane.formation.in_transit
            ]
            if any(b < a for a, b in pairwise(progress)):
                raise InvariantViolation(
                    "In-transit references of a lane are not ordered by progress"
                )
