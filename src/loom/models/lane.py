"""Lane model.

A lane defines a unidirectional path, its operating conditions,
and the reference particles propagating along it.

Reference particles are organized into in-transit and
at-destination collections.
"""

import math
from dataclasses import dataclass, field
from functools import cached_property

from loom.models.formation import Formation
from loom.models.reference_particle import ReferenceParticle
import numpy as np

from loom.models.quantities import Position, Speed

NO_CRUISE_CAP = Speed(math.inf)


@dataclass
class Lane:
    """Unidirectional path and operating conditions for a formation."""

    origin: Position
    destiny: Position
    width: float
    min_speed: Speed
    capacity_reserved: float
    formation: Formation
    obstacles: list[ReferenceParticle] = field(default_factory=list)
    cruise_speed: Speed = NO_CRUISE_CAP

    def __post_init__(self) -> None:
        if not 0.0 <= self.capacity_reserved < 1.0:
            raise ValueError(
                "capacity_reserved must satisfy 0 <= capacity_reserved < 1"
            )

        if not self.cruise_speed > self.min_speed:
            raise ValueError(
                "cruise_speed must be greater than min_speed"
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

    @property
    def separation_gain(self) -> float:
        """Return the separation gain induced by capacity reserve."""

        return 1.0 / (
            1.0 - self.capacity_reserved
        )
