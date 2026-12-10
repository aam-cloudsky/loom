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

from loom.models.formation import Formation
from loom.models.lane import NO_SPEED_CAP, Lane
from loom.models.quantities import Position, Speed

GEOMETRY_TOLERANCE = 1e-9
_VERTICAL = np.array([0.0, 0.0, 1.0])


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

    def has_arrived(self, position: Position, radius: float = 0.0) -> bool:
        """Return whether a position has crossed the end of the corridor, or lies
        within ``radius`` of the destination point (the landing circle, D-25).

        Modelling hypothesis: only the longitudinal progress counts
        (s >= L); lateral and vertical offsets are ignored.
        """

        if self.progress(position) >= self.length:
            return True
        if radius > 0.0:
            d = np.asarray(position, dtype=float) - np.asarray(
                self.destination, dtype=float
            )
            return float(d @ d) <= radius * radius
        return False


def right_of(direction: np.ndarray) -> np.ndarray:
    """Unit horizontal vector to the right of a direction of travel."""

    right = np.cross(direction, _VERTICAL)
    norm = float(np.linalg.norm(right))
    if norm < GEOMETRY_TOLERANCE:
        raise ValueError("a vertical axis has no horizontal right side")
    return right / norm


def lane_side_offset(corridor: Corridor, lane: Lane) -> float:
    """Signed lateral offset of a lane from the corridor axis (right positive)."""

    return float(np.dot(lane.origin - corridor.origin, right_of(corridor.direction)))


def two_way_corridors(
    a: Position,
    b: Position,
    *,
    width: float,
    min_speed: float,
    capacity_reserved: float,
    operating_speed: float = NO_SPEED_CAP,
) -> tuple[Corridor, Corridor]:
    """The two directed corridors of the reference line from ``a`` to ``b`` (D2-ADJ).

    Each direction has one lane, of ``width``, whose axis runs half a lane
    width to the right of the reference line in its direction of travel. The
    two lanes are adjacent: their axes are one lane width apart, and their
    volumes touch without overlapping. The caller gives the reference line and
    the lane parameters; Loom places the lanes.
    """

    if not width > 0.0:
        raise ValueError(f"width must be > 0, got {width!r}")
    start = np.array(a, dtype=float)
    end = np.array(b, dtype=float)
    corridors = []
    for origin, destination in ((start, end), (end, start)):
        span = destination - origin
        length = float(np.linalg.norm(span))
        if length == 0.0:
            raise ValueError("Corridor origin and destination must be different")
        shift = right_of(span / length) * (width / 2.0)
        lane = Lane(
            origin=Position(origin + shift),
            destiny=Position(destination + shift),
            width=width,
            min_speed=Speed(min_speed),
            capacity_reserved=capacity_reserved,
            formation=Formation(),
            operating_speed=Speed(operating_speed),
        )
        corridors.append(
            Corridor(Position(origin.copy()), Position(destination.copy()), [lane])
        )
    return corridors[0], corridors[1]
