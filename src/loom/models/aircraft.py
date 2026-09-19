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

from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from functools import cached_property
from types import MappingProxyType

import numpy as np

from loom.models.geometry import require_planar

AircraftId = str


@dataclass(frozen=True)
class Aircraft:
    """Stable identity and physical limits. Never mutated once created."""

    id: AircraftId
    v_max: float
    a_max: float
    b_max: float


@dataclass(frozen=True)
class AircraftState:
    """One aircraft's position and velocity at a simulation instant.

    Position and velocity are 3-vectors with z locked at 0 for V1 (see
    `loom.models.geometry`).
    """

    aircraft_id: AircraftId
    position: np.ndarray
    velocity: np.ndarray

    def __post_init__(self) -> None:
        require_planar("position", self.position)
        require_planar("velocity", self.velocity)


@dataclass(frozen=True)
class AircraftStates:
    """Immutable snapshot (X_t) of every aircraft state in one flow step.

    All decisions in one step observe the same snapshot
    (flight_dynamics_taxonomy.md, invariant I1 in not_to_do.md). This type is
    the enforcement point: it is constructed once per step and never mutated.
    """

    states: tuple[AircraftState, ...]

    @cached_property
    def by_id(self) -> Mapping[AircraftId, AircraftState]:
        return MappingProxyType({s.aircraft_id: s for s in self.states})

    def __iter__(self) -> Iterator[AircraftState]:
        return iter(self.states)

    def __len__(self) -> int:
        return len(self.states)
