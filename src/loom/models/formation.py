
from dataclasses import dataclass, field
from loom.models.reference_particle import ReferenceParticle


@dataclass
class Formation:
    """Reference particles associated with aircraft participating in a lane."""

    in_transit: list[ReferenceParticle] = field(default_factory=list)
    at_destination: list[ReferenceParticle] = field(default_factory=list)

    @property
    def references(self) -> list[ReferenceParticle]:
        return self.in_transit + self.at_destination
