"""Formation model."""

from bisect import insort
from collections.abc import Callable
from dataclasses import dataclass, field

from loom.models.reference_particle import ReferenceParticle


@dataclass(eq=False)
class Formation:
    """Reference particles organized by a lane.

    ``in_transit`` references are propagated by reference motion and are
    kept **ordered by progress along the lane** (back first): ``insert`` keeps
    the order, and references never overtake each other (the floor), so the
    order only changes at events (decision F6). ``at_destination``
    references are held at the lane destination until their mission
    completes. The two lists are disjoint.
    """

    in_transit: list[ReferenceParticle] = field(default_factory=list)
    at_destination: list[ReferenceParticle] = field(default_factory=list)

    @property
    def references(self) -> list[ReferenceParticle]:
        """Return all references: in transit first, then at destination."""
        return self.in_transit + self.at_destination

    def insert(
        self,
        reference: ReferenceParticle,
        progress: Callable[[ReferenceParticle], float],
    ) -> None:
        """Insert an in-transit reference, keeping the progress order."""

        insort(self.in_transit, reference, key=progress)

    def contains(self, reference: ReferenceParticle) -> bool:
        """Return whether a reference belongs to this formation (by identity)."""

        return any(
            member is reference
            for member in (*self.in_transit, *self.at_destination)
        )

    def remove(self, reference: ReferenceParticle) -> None:
        """Remove a reference, wherever it is in the formation."""

        for members in (self.in_transit, self.at_destination):
            for index, member in enumerate(members):
                if member is reference:
                    del members[index]
                    return

        raise ValueError("Reference does not belong to this formation")
