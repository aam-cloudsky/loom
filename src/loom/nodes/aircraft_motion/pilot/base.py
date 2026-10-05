from typing import Protocol

from loom.models.quantities import Acceleration
from loom.models.aircraft import Aircraft
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.aircraft_motion.neighborhood import Neighborhood


class Pilot(Protocol):
    """Behavioral policy for an aircraft."""

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        """Return the commanded acceleration for an aircraft."""
        ...
