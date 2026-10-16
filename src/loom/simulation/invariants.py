"""Invariants of the simulation state (architecture section 7)."""

from collections.abc import Sequence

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

    1. Every active aircraft is registered.
    2. Every mission's aircraft is active (active aircraft without a
       mission are allowed: non-cooperative).
    3. Every mission's reference belongs to exactly one lane of the
       mission's corridor.
    4. At most one mission per aircraft and per reference; missions are
       keyed by their aircraft id.
    5. Every reference held by a lane formation belongs to a mission.
    """

    for aircraft_id in registry.active_ids:
        if aircraft_id not in registry.aircraft:
            raise InvariantViolation(f"Active id {aircraft_id!r} is not registered")

    seen_references: list[object] = []

    for aircraft_id, mission in missions.items():
        if mission.aircraft.id != aircraft_id:
            raise InvariantViolation(
                f"Mission keyed {aircraft_id!r} belongs to {mission.aircraft.id!r}"
            )

        if registry.aircraft.get(aircraft_id) is not mission.aircraft:
            raise InvariantViolation(f"Mission aircraft {aircraft_id!r} not registered")

        if aircraft_id not in registry.active_ids:
            raise InvariantViolation(f"Mission aircraft {aircraft_id!r} is not active")

        holders = [
            lane
            for lane in mission.corridor.lanes
            if lane.formation.contains(mission.reference)
        ]

        if len(holders) != 1:
            raise InvariantViolation(
                f"Reference of {aircraft_id!r} is in {len(holders)} corridor lanes"
            )

        if any(reference is mission.reference for reference in seen_references):
            raise InvariantViolation(f"Reference of {aircraft_id!r} is shared")

        seen_references.append(mission.reference)

    for corridor in corridors:
        for lane in corridor.lanes:
            for reference in lane.formation.references:
                if not any(reference is owned for owned in seen_references):
                    raise InvariantViolation("A lane holds a reference without mission")
