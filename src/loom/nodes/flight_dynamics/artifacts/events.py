"""Event artifacts produced during flight-dynamics propagation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from loom.models.aircraft import AircraftId


class FlightEvent(Protocol):
    """Marker protocol for events produced during a simulation step."""

    ...


@dataclass(frozen=True)
class CollisionEvent:
    """Collision detected between two aircraft."""

    aircraft_ids: tuple[AircraftId, AircraftId]
    time_offset: float


@dataclass(frozen=True)
class Events:
    """Events produced during one simulation step."""

    values: tuple[FlightEvent, ...]

    def __iter__(self):
        return iter(self.values)

    def __len__(self) -> int:
        return len(self.values)
