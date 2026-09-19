from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Trajectory:
    aircraft_id: str
    initial_position: np.ndarray
    initial_velocity: np.ndarray
    final_position: np.ndarray
    final_velocity: np.ndarray


def apply_trajectory(
    state: AircraftState,
    trajectory: Trajectory,
) -> AircraftState:
    return replace(
        state,
        position=trajectory.final_position,
        velocity=trajectory.final_velocity,
    )
