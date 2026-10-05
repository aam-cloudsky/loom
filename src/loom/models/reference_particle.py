from dataclasses import dataclass


from loom.models.aircraft import Aircraft
from loom.models.quantities import Position, Velocity


@dataclass(eq=False)
class ReferenceParticle:
    """Reference associated with an aircraft."""

    position: Position
    velocity: Velocity
    aircraft: Aircraft
