"""Input artifacts for the Flight Dynamics flow."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.operating_conditions import OperatingConditions
from loom.pilots import Pilot


@dataclass(frozen=True)
class AircraftFleet:
    """Physical aircraft participating in the simulation."""

    by_id: Mapping[AircraftId, Aircraft]


@dataclass(frozen=True)
class Pilots:
    """Pilot assigned to each aircraft."""

    by_aircraft: Mapping[AircraftId, Pilot]


@dataclass(frozen=True)
class OperatingConditionsSet:
    """Operating conditions associated with each aircraft."""

    by_aircraft: Mapping[AircraftId, OperatingConditions]


@dataclass(frozen=True)
class PerceptionConfig:
    """Configuration controlling the construction of observations."""

    radius: float

    def __post_init__(self) -> None:
        if self.radius < 0:
            raise ValueError("radius must be non-negative")


@dataclass(frozen=True)
class DeltaT:
    """Duration of one simulation step, in seconds."""

    seconds: float

    def __post_init__(self) -> None:
        if self.seconds <= 0:
            raise ValueError("delta_t must be positive")
