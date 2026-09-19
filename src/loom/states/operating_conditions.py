from dataclasses import dataclass

import numpy as np


@dataclass
class OperatingConditions:
    aircraft_id: str

    origin: np.ndarray
    destination: np.ndarray

    v_min: float
    longitudinal_separation: float
