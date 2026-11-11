"""Null pilot: a non-compliant pilot that commands zero acceleration."""

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.quantities import Acceleration
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.aircraft_motion.neighborhood import Neighborhood


class NullPilot:
    """Commands zero acceleration, whatever the reference or the neighbors.

    The integrator preserves velocity under zero acceleration, so an aircraft
    activated at rest hovers (a stationary obstacle) and one activated with a
    velocity keeps it (a crossing intruder). It ignores every other aircraft.
    """

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        return Acceleration(np.zeros_like(aircraft.position))
