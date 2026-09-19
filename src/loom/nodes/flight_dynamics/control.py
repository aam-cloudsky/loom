"""`Pilot` and `ControlCommand`: the control stage's contract.

Taxonomy: "`Pilot`: control policy that maps an observation to an
action/control command. It does not propagate physics. It is not owned by
`Aircraft`." The car-following policy equations (research proposal, Eq. 3,
7-13) are implemented by Slice 4, which completes `CarFollowingPilot.act`
below.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from loom.models.geometry import require_planar
from loom.nodes.flight_dynamics.observation import Observation


@dataclass(frozen=True)
class ControlCommand:
    """The action requested by a pilot: a commanded acceleration (V1)."""

    acceleration: np.ndarray

    def __post_init__(self) -> None:
        require_planar("acceleration", self.acceleration)


class Pilot(Protocol):
    def act(self, observation: Observation, delta_t: float) -> ControlCommand: ...


class CarFollowingPilot:
    """Car-following policy (research proposal §4.3.1). Implemented in Slice 4."""

    def act(self, observation: Observation, delta_t: float) -> ControlCommand:
        raise NotImplementedError("CarFollowingPilot.act is completed in Slice 4")
