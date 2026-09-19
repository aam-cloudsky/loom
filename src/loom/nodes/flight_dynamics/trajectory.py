"""`Trajectory`: the evolution needed to connect two states over one step.

Taxonomy: "representation of an aircraft's evolution over the current
interval sufficient for final-state construction and supported event
detection. It is not merely the global state at t+delta_t." Populated by
Slice 5 (kinematics); consumed by Slices 6 (final state) and 7 (event
detection).

`Trajectories` (Slice 8) wraps the fleet-wide `Mapping[AircraftId,
Trajectory]` in its own frozen dataclass, replacing the bare `Mapping`
alias this module used before Slice 8. Reed
(`reed.composition.flow.artifact_dependency_graph.ArtifactDependencyGraph`)
routes flow artifacts by `type(value)`; a bare `dict` return value gives
every `Mapping`-shaped artifact (`Observations`, `ControlCommands`,
`Trajectories`) the same runtime type, so Reed could not tell them apart.
See `observation.py`'s module docstring and `flow.py`'s for the full
account -- this is the same fix applied there, for the same reason.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass

import numpy as np

from loom.models.aircraft import AircraftId


@dataclass(frozen=True)
class Trajectory:
    aircraft_id: AircraftId
    initial_position: np.ndarray
    initial_velocity: np.ndarray
    final_position: np.ndarray
    final_velocity: np.ndarray


@dataclass(frozen=True)
class Trajectories:
    """Fleet-wide `Trajectory` collection produced by `propagate_all` (Slice 8).

    A distinct runtime type (not a bare `Mapping`) so Reed's
    `ArtifactDependencyGraph` can route it independently of every other
    fleet-wide collection artifact -- see this module's docstring.
    """

    by_aircraft: Mapping[AircraftId, Trajectory]

    def __getitem__(self, aircraft_id: AircraftId) -> Trajectory:
        return self.by_aircraft[aircraft_id]

    def __iter__(self) -> Iterator[Trajectory]:
        return iter(self.by_aircraft.values())

    def __len__(self) -> int:
        return len(self.by_aircraft)
