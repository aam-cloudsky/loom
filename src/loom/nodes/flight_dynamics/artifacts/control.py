"""Control artifacts produced by pilots."""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from loom.models.aircraft import AircraftId
from loom.models.geometry import require_planar


@dataclass(frozen=True)
class ControlCommand:
    """Control command issued for one aircraft."""

    aircraft_id: AircraftId
    acceleration: NDArray[np.float64]

    def __post_init__(self) -> None:
        require_planar("acceleration", self.acceleration)


@dataclass(frozen=True)
class ControlCommands:
    """Control commands indexed by aircraft."""

    by_aircraft: Mapping[AircraftId, ControlCommand]

    def __getitem__(self, aircraft_id: AircraftId) -> ControlCommand:
        return self.by_aircraft[aircraft_id]

    def __iter__(self) -> Iterator[ControlCommand]:
        return iter(self.by_aircraft.values())

    def __len__(self) -> int:
        return len(self.by_aircraft)
