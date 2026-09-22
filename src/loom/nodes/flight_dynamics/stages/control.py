"""`Control`: per-aircraft `Observation` -> `ControlCommand`, via each pilot.

Taxonomy: "decision that converts an aircraft's observation into a control
command." Control itself makes no policy decisions -- each aircraft's
assigned `Pilot` (`loom.pilots`) does; this stage only dispatches each
`Observation` to that aircraft's `Pilot.act`.

`decide_all` (Slice 8) is the fleet-wide counterpart to `decide`, added for
Reed flow composition (`flow.py`), mirroring `perceive_all`/`propagate_all`/
`apply_trajectories_all`.
"""

from __future__ import annotations

from collections.abc import Mapping
from types import MappingProxyType

from loom.models.aircraft import AircraftId
from loom.nodes.flight_dynamics.artifacts.control import ControlCommand, ControlCommands
from loom.nodes.flight_dynamics.artifacts.observation import Observations
from loom.pilots import Pilot


def decide(
    aircraft_id: AircraftId,
    observations: Observations,
    pilots: Mapping[AircraftId, Pilot],
    delta_t: float,
) -> ControlCommand:
    """Evaluate `aircraft_id`'s assigned `Pilot` against its `Observation`."""
    return pilots[aircraft_id].act(observations[aircraft_id], delta_t)


def decide_all(
    observations: Observations,
    pilots: Mapping[AircraftId, Pilot],
    delta_t: float,
) -> ControlCommands:
    """Evaluate every aircraft's assigned `Pilot` (Slice 8)."""
    return ControlCommands(
        by_aircraft=MappingProxyType(
            {
                aircraft_id: decide(aircraft_id, observations, pilots, delta_t)
                for aircraft_id in pilots
            }
        )
    )
