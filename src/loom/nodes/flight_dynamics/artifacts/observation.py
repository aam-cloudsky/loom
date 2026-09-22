"""Observation artifacts produced by the Perception stage."""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass

from loom.models.aircraft import AircraftId, AircraftState
from loom.models.operating_conditions import OperatingConditions


@dataclass(frozen=True)
class Observation:
    """World information made available to one pilot."""

    own_state: AircraftState
    neighbors: tuple[AircraftState, ...]
    operating_conditions: OperatingConditions


@dataclass(frozen=True)
class Observations:
    """Observations indexed by aircraft."""

    by_aircraft: Mapping[AircraftId, Observation]

    def __getitem__(self, aircraft_id: AircraftId) -> Observation:
        return self.by_aircraft[aircraft_id]

    def __iter__(self) -> Iterator[Observation]:
        return iter(self.by_aircraft.values())

    def __len__(self) -> int:
        return len(self.by_aircraft)
