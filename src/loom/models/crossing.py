"""Crossing: the straight path of a non-compliant aircraft across a lane.

The path is horizontal and orthogonal to the lane axis at the axis point
``at · L``. It runs from A to B, each ``distance`` from the axis. An aircraft
of radius r flying along it occupies the lane volume (Section 5 of
``docs/architecture.md``: body overlapping a volume of half-width w/2 around
the axis) over a blocking length B = w + 2r, so at speed v it blocks the lane
for B / v.

A crossing is geometry only. Who flies it, when and how fast is a policy of
the experiment (``loom.experiments``).
"""

from dataclasses import dataclass
from functools import cached_property

import numpy as np

from loom.models.lane import Lane
from loom.models.quantities import Position

_VERTICAL = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True, eq=False)
class Crossing:
    """Orthogonal crossing path of a lane at fraction ``at`` of its length."""

    lane: Lane
    at: float
    distance: float

    def __post_init__(self) -> None:
        if not 0.0 < self.at < 1.0:
            raise ValueError(f"at must satisfy 0 < at < 1, got {self.at!r}")
        if not self.distance > self.lane.width / 2.0:
            raise ValueError(
                f"distance must exceed the lane half-width {self.lane.width / 2.0}, "
                f"got {self.distance!r}"
            )
        horizontal = np.cross(_VERTICAL, self.lane.direction)
        if np.linalg.norm(horizontal) < 1e-12:
            raise ValueError("a vertical lane has no horizontal crossing direction")

    @cached_property
    def point(self) -> Position:
        """Axis point where the path crosses the lane."""

        return Position(
            self.lane.origin + self.lane.direction * self.at * self.lane.length
        )

    @cached_property
    def direction(self) -> np.ndarray:
        """Unit horizontal vector from A to B, orthogonal to the lane axis."""

        horizontal = np.cross(_VERTICAL, self.lane.direction)
        return horizontal / np.linalg.norm(horizontal)

    @cached_property
    def a(self) -> Position:
        """Start of the path."""

        return Position(self.point - self.direction * self.distance)

    @cached_property
    def b(self) -> Position:
        """End of the path."""

        return Position(self.point + self.direction * self.distance)

    @property
    def path_length(self) -> float:
        """Length of the path from A to B."""

        return 2.0 * self.distance

    def blocking_length(self, radius: float) -> float:
        """Length of the path over which a body of ``radius`` occupies the lane."""

        return self.lane.width + 2.0 * radius

    def blocking_time(self, speed: float, radius: float) -> float:
        """Time a body of ``radius`` at ``speed`` occupies the lane per crossing."""

        if not speed > 0.0:
            raise ValueError(f"speed must be > 0, got {speed!r}")
        return self.blocking_length(radius) / speed

    def beyond_perception(self, d_safe: float, radius: float) -> bool:
        """Whether A and B lie beyond the perception distance of every aircraft
        inside the lane: centre distance d_safe + 2r from an aircraft at the
        lane edge."""

        return self.distance > d_safe + 2.0 * radius + self.lane.width / 2.0

    def past_end(self, position: np.ndarray) -> bool:
        """Whether ``position`` lies beyond B along the path."""

        return float(np.dot(position - self.point, self.direction)) > self.distance
