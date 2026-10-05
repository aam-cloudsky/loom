"""`Aircraft` and `AircraftState`: the taxonomy's stable/time-varying split.

`Aircraft` is "relatively stable physical description/identity... including
physical limits needed by propagation. It is not the time-varying flight
state and does not own a pilot" (flight_dynamics_taxonomy.md). `AircraftState`
is "time-varying physical state of one aircraft at a simulation instant...
a snapshot, not a trajectory or policy."

This is the V1 winner over the pre-existing, superseded `Aircraft` god-object
now quarantined at `loom.legacy.aircraft.Aircraft` (Slice 1, decision D1.1):
that definition mixed stable identity, time-varying state and mission
ownership in one mutable class, violating the taxonomy on both counts.
"""

from __future__ import annotations


from dataclasses import dataclass
from loom.models.quantities import Position, Velocity, Acceleration

AircraftId = str


@dataclass(eq=False)
class Aircraft:
    id: AircraftId

    # Physical properties
    radius: float

    # Physical limits
    v_max: float
    a_max: float
    b_max: float
    j_max: float

    # Dynamic state
    position: Position
    velocity: Velocity
    acceleration: Acceleration

    t_react: float = 0


@dataclass
class AircraftNeighborhood:
    neighborhood: list[Aircraft]
