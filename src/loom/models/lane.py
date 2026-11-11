"""Lane model.

A lane defines a unidirectional path, its operating conditions,
and the formation of reference particles propagating along it.
A lane reserves volume; it does not own aircraft or store obstacles.

Reference particles are organized into in-transit and
at-destination collections.
"""

import math
from dataclasses import dataclass
from functools import cached_property

import numpy as np

from loom.models.formation import Formation
from loom.models.quantities import Position, Speed
from loom.models.separation import AircraftProfile, LaneCapacity, lane_capacity

NO_SPEED_CAP = Speed(math.inf)


@dataclass(eq=False)
class Lane:
    """Unidirectional path and operating conditions for a formation.

    ``capacity_reserved`` (R) is the fraction of the lane's spatial capacity
    (counted in aircraft) kept unavailable to traffic; it never multiplies a
    gap. ``operating_speed`` is the lane's cruise speed, **derived** from the
    capacity and the reserve by ``capacity`` (``models/separation.py``); the
    world builder (``loom.build_simulation``) sets it. A lane built by hand
    must set it to ``capacity(profile).operating_speed`` itself, otherwise
    references are not capped while admission still spaces entries for the
    derived speed. It caps the planned speed of the references.
    """

    origin: Position
    destiny: Position
    width: float
    min_speed: Speed
    capacity_reserved: float
    formation: Formation
    operating_speed: Speed = NO_SPEED_CAP

    def __post_init__(self) -> None:
        if not self.min_speed > 0.0:
            raise ValueError(f"min_speed must be > 0, got {self.min_speed!r}")

        if not 0.0 <= self.capacity_reserved < 1.0:
            raise ValueError(
                "capacity_reserved must satisfy 0 <= capacity_reserved < 1"
            )

        if not self.operating_speed >= self.min_speed:
            raise ValueError(
                "operating_speed must be at least min_speed"
            )

        if self.length == 0.0:
            raise ValueError(
                "Lane origin and destiny must be different"
            )

    @cached_property
    def length(self) -> float:
        """Return the longitudinal length of the lane."""

        return float(
            np.linalg.norm(
                self.destiny - self.origin
            )
        )

    @cached_property
    def direction(self) -> np.ndarray:
        """Return the unit vector pointing from origin to destiny."""

        return (
            self.destiny - self.origin
        ) / self.length

    def progress(self, position: np.ndarray) -> float:
        """Longitudinal coordinate of a point along the axis, from the origin."""

        return float(np.dot(position - self.origin, self.direction))

    def lateral_offset(self, position: np.ndarray) -> float:
        """Distance of a point from the lane axis (perpendicular)."""

        displacement = position - self.origin
        along = float(np.dot(displacement, self.direction))
        return float(np.linalg.norm(displacement - self.direction * along))

    def contains_body(self, position: np.ndarray, radius: float) -> bool:
        """Whether a body of ``radius`` centered at ``position`` lies entirely
        inside the lane's lateral extent (lane containment)."""

        return self.lateral_offset(position) + radius <= self.width / 2.0

    def capacity(self, profile: AircraftProfile) -> LaneCapacity:
        """Return the lane's derived capacity for the simulation's aircraft."""

        return lane_capacity(
            self.length, self.min_speed, self.capacity_reserved, profile
        )
