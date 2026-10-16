"""Reference motion flow.

Advances the reference particles of a lane using the Intelligent
Driver Model (IDM).

The lane provides the formation, obstacles, and motion constraints.

This module updates reference particle states only. Aircraft motion,
pilot execution, formation membership, and obstacle management are
handled separately.
"""

from loom.models.lane import Lane
from loom.models.quantities import Time
from loom.nodes.reference_motion.lane_dynamics import LaneDynamics


def advance(
    lane: Lane,
    delta_t: Time,
) -> None:
    """Advance the reference particles belonging to a lane."""
    LaneDynamics.advance(
        lane=lane,
        dt=delta_t,
    )
