"""`Perception`: global snapshot -> one `Observation` per aircraft.

Taxonomy: "transformation from the available global snapshot to
aircraft-specific observations. It formulates what is visible to a pilot;
it does not decide an action." V1 (flight_dynamics_flow_architecture.md,
step 1): own state + neighbors within a configurable radius, all derived
from exactly the same `AircraftStates` snapshot (invariant I1).

Design decisions this slice fixes, per
flight_dynamics_implementation_plan.md's Slice 3 question list:

* metric: Euclidean distance in the (planar) position vector.
* self-exclusion: by identity (`aircraft_id`), not by distance — two
  aircraft at the same position must never appear as each other's
  neighbor.
* radius boundary: inclusive (`distance <= radius`). A neighbor sitting
  exactly at the configured radius is visible; this is the more
  conservative reading for a safety-relevant perception radius.
* ordering: neighbors are returned in the same order as
  `AircraftStates.states`, which is fixed once per step and never
  re-sorted — so perception is deterministic and does not depend on
  `dict` iteration order.

Perception does not select a leader among the neighbors: that is a
policy decision (research proposal §4.3.1, "each particle interacts only
with its immediate leader"), made by the pilot in Slice 4
(docs/implementation/slice-01-architect-results.md, D1.8).
"""

from __future__ import annotations

from collections.abc import Mapping
from types import MappingProxyType

import numpy as np

from loom.models.aircraft import AircraftId, AircraftStates
from loom.nodes.flight_dynamics.observation import Observation, Observations
from loom.nodes.flight_dynamics.operating_conditions import OperatingConditions


def perceive(
    aircraft_id: AircraftId,
    states: AircraftStates,
    operating_conditions: Mapping[AircraftId, OperatingConditions],
    radius: float,
) -> Observation:
    """Build one aircraft's `Observation` from the common snapshot `states`."""
    own_state = states.by_id[aircraft_id]
    neighbors = tuple(
        state
        for state in states
        if state.aircraft_id != aircraft_id
        and float(np.linalg.norm(state.position - own_state.position)) <= radius
    )
    return Observation(
        own_state=own_state,
        neighbors=neighbors,
        operating_conditions=operating_conditions[aircraft_id],
    )


def perceive_all(
    states: AircraftStates,
    operating_conditions: Mapping[AircraftId, OperatingConditions],
    radius: float,
) -> Observations:
    """Build every aircraft's `Observation` from the same common snapshot."""
    return Observations(
        by_aircraft=MappingProxyType(
            {
                state.aircraft_id: perceive(
                    state.aircraft_id, states, operating_conditions, radius
                )
                for state in states
            }
        )
    )
