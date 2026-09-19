"""`FlightEvent` and event detection: read-only facts about the interval.

Taxonomy: "Event Detection: evaluation of trajectories/interactions to
produce events. It must not alter the pilot decision or mutate the final
state." `detect_events` is completed in Slice 7.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from loom.models.aircraft import AircraftId
from loom.nodes.flight_dynamics.trajectory import Trajectory


class FlightEvent(Protocol): ...


@dataclass(frozen=True)
class CollisionEvent:
    aircraft_ids: tuple[AircraftId, AircraftId]
    time_offset: float


def detect_events(
    trajectories: tuple[Trajectory, ...],
    delta_t: float,
) -> tuple[FlightEvent, ...]:
    raise NotImplementedError("detect_events is completed in Slice 7")
