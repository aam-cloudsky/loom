from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from loom.legacy.mission import Mission


class FlightPhase(Enum):
    STATIONARY = "stationary"
    TAKING_OFF = "taking_off"
    ACCELERATING = "accelerating"
    CRUISING = "cruising"
    DECELERATING = "decelerating"
    LANDING = "landing"


@dataclass
class Aircraft:
    id: str

    position: np.ndarray
    velocity: np.ndarray

    v_max: float
    a_max: float
    b_max: float

    home_droneport_id: str
    current_droneport_id: str | None
    current_mission: Mission | None = None
