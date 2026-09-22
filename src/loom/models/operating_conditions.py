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

`separation_gain` is the proposal's beta_l (equations.md, Eq. 4-5): a
dimensionless gain >= 1 on the kinematic minimum separation d(v), "imposed
by the operating regime of the lane... external to the particle model."
Renamed in Slice 4 from the pre-decomposition code's `longitudinal_
separation`, which treated this quantity as a competing absolute distance
(`max(d(v), longitudinal_separation)`) rather than the paper's
multiplicative gain -- see equations.md section 4 for the full resolution.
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
    separation_gain: float = 1.0

    priority: PackagePriority = PackagePriority.NORMAL

    def __post_init__(self) -> None:
        require_planar("origin", self.origin)
        require_planar("destination", self.destination)
        if self.separation_gain < 1.0:
            raise ValueError(
                "separation_gain (beta_l) must be >= 1.0 "
                f"(1.0 is the physical minimum), got {self.separation_gain!r}"
            )
