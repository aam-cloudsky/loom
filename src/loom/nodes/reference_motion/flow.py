"""Reference motion flow.

Advances the reference particles of a lane using the Intelligent
Driver Model (IDM).

The lane provides the formation and motion constraints. Obstacles are
aircraft occupying the lane without belonging to its formation; they are
read, never moved.

This module updates reference particle states only. Aircraft motion,
pilot execution, missions and obstacle derivation are handled separately.
"""

from collections.abc import Sequence

from loom.models.aircraft import Aircraft
from loom.models.lane import Lane
from loom.models.quantities import Time
from loom.nodes.reference_motion.lane_dynamics import (
    SEMI_IMPLICIT_EULER,
    LaneDynamics,
)


def advance(
    lane: Lane,
    obstacles: Sequence[Aircraft],
    delta_t: Time,
    scheme: str = SEMI_IMPLICIT_EULER,
) -> None:
    """Advance the reference particles belonging to a lane."""

    LaneDynamics.advance(
        lane=lane,
        obstacles=obstacles,
        dt=delta_t,
        scheme=scheme,
    )
