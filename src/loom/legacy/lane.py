from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, auto
from functools import cached_property
from typing import TYPE_CHECKING

import numpy as np

from loom.legacy.mission import MissionType

if TYPE_CHECKING:
    from loom.legacy.aircraft import Aircraft


class LaneStatus(Enum):
    ACTIVE = auto()
    DEACTIVATING = auto()
    INACTIVE = auto()


@dataclass
class Lane:
    start: np.ndarray
    end: np.ndarray

    v_min: float
    capacity_reserve: float = 0.0

    status: LaneStatus = LaneStatus.ACTIVE
    active_aircrafts: list[Aircraft] = field(default_factory=list)

    @cached_property
    def length(self) -> float:
        return float(np.linalg.norm(self.end - self.start))

    @cached_property
    def direction(self) -> np.ndarray:
        return (self.end - self.start) / self.length

    @property
    def usage_imbalance(self) -> int:
        """Return the imbalance between loaded and empty lane usage.

        Positive values indicate a predominance of delivery aircraft,
        negative values indicate a predominance of repositioning aircraft,
        and zero indicates balanced usage.
        """
        missions = []

        for aircraft in self.active_aircrafts:
            if aircraft.current_mission is None:
                raise ValueError(
                    "Aircraft occupying a lane must have an active mission."
                )

            missions.append(aircraft.current_mission)

        loaded = sum(
            mission.type == MissionType.DELIVERY
            for mission in missions
        )
        empty = sum(
            mission.type == MissionType.REPOSITIONING
            for mission in missions
        )

        return loaded - empty
