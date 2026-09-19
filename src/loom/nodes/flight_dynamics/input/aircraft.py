from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Aircraft:
    id: str
    v_max: float
    a_max: float
    b_max: float


@dataclass(frozen=True)
class AircraftState:
    aircraft_id: str
    position: np.ndarray
    velocity: np.ndarray
