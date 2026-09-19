"""Per-aircraft operating input to `FlightDynamicsFlow` for one step.

Named after the research proposal's own terminology (Introduction: "the
performance characteristics of the aircraft operating within it and... the
operating conditions adopted... aircraft velocity and longitudinal
separation"). This is external input the flow consumes, not part of the
mission/routing domain the flow explicitly does not own
(flight_dynamics_flow_architecture.md, "Ownership boundary").

`priority` was added on the project owner's request to give the pilot the
package's priority class (research proposal, Introduction: "a priority
package", "honoring a high-priority request"). In V1 it is informational
context passed through to `Observation`; the proposal's own model ties
priority to the *admission* gate (outside this flow's scope), not to
in-lane car-following, so no V1 equation reads it yet.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import numpy as np

from loom.models.geometry import require_planar


class PackagePriority(Enum):
    """Priority class of the package carried by a particle (research
    proposal §1: "a priority package... its only privilege is at the
    admission gate")."""

    NORMAL = "normal"
    HIGH = "high"


@dataclass(frozen=True)
class OperatingConditions:
    aircraft_id: str

    origin: np.ndarray
    destination: np.ndarray

    v_min: float
    longitudinal_separation: float

    priority: PackagePriority = PackagePriority.NORMAL

    def __post_init__(self) -> None:
        require_planar("origin", self.origin)
        require_planar("destination", self.destination)
