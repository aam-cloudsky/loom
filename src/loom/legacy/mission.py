from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from loom.legacy.payload import Payload


class MissionType(Enum):
    DELIVERY = "delivery"
    REPOSITIONING = "repositioning"


class MissionStatus(Enum):
    PENDING = "pending"
    ACTIVE = "active"
    COMPLETED = "completed"


@dataclass
class Mission:
    id: str

    aircraft_id: str
    lane_id: str

    origin: np.ndarray
    destination: np.ndarray

    v_min: float
    longitudinal_separation: float

    type: MissionType
    payload: Payload | None = None

    status: MissionStatus = MissionStatus.PENDING
