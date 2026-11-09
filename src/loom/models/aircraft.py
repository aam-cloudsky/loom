"""Aircraft model: a reduced-order point-mass aircraft and its pilot."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from loom.models.quantities import Acceleration, Position, Velocity

if TYPE_CHECKING:
    from loom.models.pilot.base import Pilot

AircraftId = str


@dataclass(eq=False)
class Aircraft:
    """Physical aircraft: identity, limits, pilot, state and held command.

    The state (position, velocity, acceleration) is initialized by
    ``activate`` and evolved only by aircraft motion. The held command is
    initialized by ``activate`` and evolved only by piloting.
    """

    id: AircraftId
    pilot: Pilot
    # Physical properties
    radius: float

    # Physical limits: the actuator bounds the command by a_max in every
    # direction (a multirotor accelerates and brakes by tilting).
    v_max: float
    a_max: float
    # Planning deceleration: the braking the reference speed law, the IDM,
    # the slot and d_safe assume. Invariant b_max <= a_max.
    b_max: float
    # Physical limit
    j_max: float

    # Dynamic state
    position: Position
    velocity: Velocity
    acceleration: Acceleration

    t_react: float = 0.0

    # Held command (zero-order hold): initialized by activation, evolved by
    # piloting at decision boundaries, read by aircraft motion.
    command: Acceleration | None = None

    def __post_init__(self) -> None:
        if not self.b_max <= self.a_max:
            raise ValueError(
                f"b_max must be <= a_max, got b_max={self.b_max!r} "
                f"and a_max={self.a_max!r}"
            )
