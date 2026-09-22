"""Trajectory artifacts produced by the Kinematics stage."""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from loom.models.aircraft import AircraftId


@dataclass(frozen=True)
class Trajectory:
    """Motion of one aircraft during a simulation step."""

    aircraft_id: AircraftId

    initial_position: NDArray[np.float64]
    initial_velocity: NDArray[np.float64]

    final_position: NDArray[np.float64]
    final_velocity: NDArray[np.float64]


@dataclass(frozen=True)
class Trajectories:
    """Trajectories indexed by aircraft."""

    by_aircraft: Mapping[AircraftId, Trajectory]

    def __getitem__(self, aircraft_id: AircraftId) -> Trajectory:
        return self.by_aircraft[aircraft_id]

    def __iter__(self) -> Iterator[Trajectory]:
        return iter(self.by_aircraft.values())

    def __len__(self) -> int:
        return len(self.by_aircraft)
