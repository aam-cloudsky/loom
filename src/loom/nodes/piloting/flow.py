"""Piloting flow.

At a decision boundary, every active aircraft's pilot computes a commanded
acceleration from the same snapshot of the world. The commands are then
stored on the aircraft (``aircraft.command``) and held until the next
decision (zero-order hold).

Pilots only read state; this module is the only writer of
``aircraft.command`` during the run.
"""

from collections.abc import Mapping, Sequence

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.mission import Mission, reference_of
from loom.models.quantities import Acceleration
from loom.nodes.aircraft_motion.neighborhood import Neighborhood


def decide(
    aircrafts: Sequence[Aircraft],
    missions: Mapping[AircraftId, Mission],
    neighborhood: Neighborhood,
) -> None:
    """Compute and hold the command of every given (active) aircraft."""

    commands: list[tuple[Aircraft, Acceleration]] = [
        (
            aircraft,
            aircraft.pilot(
                aircraft,
                reference_of(missions, aircraft),
                neighborhood,
            ),
        )
        for aircraft in aircrafts
    ]

    for aircraft, command in commands:
        aircraft.command = command
