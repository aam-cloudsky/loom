"""Aircraft registry.

The registry is the only source of existence (which aircraft exist) and of
the active status (which aircraft take part in physics). Aircraft exist
independently of lanes and missions.
"""

from dataclasses import dataclass, field

from loom.models.aircraft import Aircraft, AircraftId


@dataclass(eq=False)
class AircraftRegistry:
    """Registered aircraft and the ids of the active ones."""

    aircraft: dict[AircraftId, Aircraft] = field(default_factory=dict)
    active_ids: set[AircraftId] = field(default_factory=set)
    lost_ids: set[AircraftId] = field(default_factory=set)
    """Aircraft removed from the flight by a collision (COL-LOSS): they stay
    registered, are never active again and cannot be reused."""

    def active(self) -> list[Aircraft]:
        """Return the active aircraft in a stable order.

        The order is the lexicographic order of the ids (for example
        ``a1 < a10 < a2``): deterministic, not natural.
        """

        return [self.aircraft[aircraft_id] for aircraft_id in sorted(self.active_ids)]

    def is_lost(self, aircraft: Aircraft) -> bool:
        """Return whether an aircraft was lost in a collision."""

        return aircraft.id in self.lost_ids

    def is_active(self, aircraft: Aircraft) -> bool:
        """Return whether an aircraft is active."""

        return aircraft.id in self.active_ids
