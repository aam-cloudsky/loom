from dataclasses import dataclass

from loom.states.aircraft import Aircraft
from loom.states.operating_conditions import OperatingConditions


@dataclass
class AircraftDynamicsInput:
    aircraft: Aircraft
    conditions: OperatingConditions
    leader: Aircraft | None
    delta_t: float


def dynamics_preparation(
    aircrafts: list[Aircraft],
    conditions: list[OperatingConditions],
    time: float,
) -> list[AircraftDynamicsInput]:
    ...
