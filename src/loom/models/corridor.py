"""Corridor model.

A corridor is a directional route from an origin to a destination. It holds
the lanes that organize traffic along it. Missions belong to corridors, and
the arrival criterion is measured along the corridor axis.

The corridor is built from plain data (positions and lanes), so a corridor
network planned elsewhere (for example by SkyWeaver) can be loaded without
geographic types.
"""

from dataclasses import dataclass, field
from functools import cached_property

import numpy as np

from loom.models.lane import Lane
from loom.models.quantities import Position

GEOMETRY_TOLERANCE = 1e-9


@dataclass(eq=False)
class Corridor:
    """Directional route from origin to destination with its lanes."""

    origin: Position
    destination: Position
    lanes: list[Lane] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.length == 0.0:
            raise ValueError("Corridor origin and destination must be different")

        if not self.lanes:
            raise ValueError("A corridor must have at least one lane")

        for lane in self.lanes:
            aligned = (
                np.allclose(lane.direction, self.direction, atol=GEOMETRY_TOLERANCE)
                and abs(lane.length - self.length) <= GEOMETRY_TOLERANCE
                and abs(self.progress(lane.origin)) <= GEOMETRY_TOLERANCE
            )

            if not aligned:
                raise ValueError(
                    "Every lane must run along the corridor axis, from the "
                    "corridor origin to its destination (lateral offset allowed)"
                )

    @cached_property
    def length(self) -> float:
        """Return the length L of the corridor axis."""

        return float(np.linalg.norm(self.destination - self.origin))

    @cached_property
    def direction(self) -> np.ndarray:
        """Return the unit vector d from origin to destination."""

        return (self.destination - self.origin) / self.length

    def progress(self, position: Position) -> float:
        """Return the longitudinal progress s = (p - O) . d of a position."""

        return float(np.dot(position - self.origin, self.direction))

    def has_arrived(self, position: Position) -> bool:
        """Return whether a position has crossed the end of the corridor.

        Modelling hypothesis: only the longitudinal progress counts
        (s >= L); lateral and vertical offsets are ignored.
        """

        return self.progress(position) >= self.length
