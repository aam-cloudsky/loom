"""Reference particle model."""

from dataclasses import dataclass

from loom.models.quantities import Position, Velocity


@dataclass(eq=False)
class ReferenceParticle:
    """Virtual motion reference moved along a lane by reference motion.

    The particle does not know any aircraft; a ``Mission`` links it to the
    aircraft it guides.

    ``v_max``, ``a_max``, ``b_max`` and ``t_react`` are the **constant**
    kinematic parameters of the motion profile, and ``radius`` the body size
    it represents in the separation slot. They are copied from the guided
    aircraft when the mission starts and never change afterwards
    (decision D1). ``position`` and ``velocity`` are the evolving state,
    owned by reference motion.
    """

    position: Position
    velocity: Velocity
    v_max: float
    a_max: float
    b_max: float
    t_react: float
    radius: float
