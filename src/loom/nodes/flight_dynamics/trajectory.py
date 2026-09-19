"""`Trajectory`: the evolution needed to connect two states over one step.

Taxonomy: "representation of an aircraft's evolution over the current
interval sufficient for final-state construction and supported event
detection. It is not merely the global state at t+delta_t." Populated by
Slice 5 (kinematics); consumed by Slices 6 (final state) and 7 (event
detection).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np

from loom.models.aircraft import AircraftId


@dataclass(frozen=True)
class Trajectory:
    aircraft_id: AircraftId
    initial_position: np.ndarray
    initial_velocity: np.ndarray
    final_position: np.ndarray
    final_velocity: np.ndarray


Trajectories = Mapping[AircraftId, Trajectory]
