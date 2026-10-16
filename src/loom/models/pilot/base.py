"""Pilot interface."""

from typing import Protocol

from loom.models.aircraft import Aircraft
from loom.models.quantities import Acceleration
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.aircraft_motion.neighborhood import Neighborhood


class Pilot(Protocol):
    """Behavioral policy for an aircraft.

    A compliant pilot tracks the reference of its aircraft's mission. A
    non-compliant pilot ignores references and receives ``None``.
    Computing a command must not change any aircraft or reference state.
    """

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        """Return the commanded acceleration for an aircraft."""
        ...
