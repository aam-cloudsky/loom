"""`Observation`: the pilot-facing view derived from one snapshot.

V1 per flight_dynamics_taxonomy.md: "own state + neighboring states within a
selected radius." Extended on the project owner's request to also carry the
aircraft's own operating conditions (origin, destination, priority) and the
lane direction, "to give the pilot more context... so it knows where it has
to go." This stays within the taxonomy's boundary for `Observation` --
"pilot-facing representation of the state relevant to one aircraft" -- because
every added field is still per-aircraft, already-scoped information (the
`OperatingConditions` that Slice 1 established as this flow's own external
input), not arbitrary global state (not_to_do.md: `Observation` is not "a
copy of arbitrary Loom internals").

`lane_direction` is deliberately a derived property, not a stored field: it
is fully determined by `operating_conditions.origin/destination`, and storing
it independently would let it silently disagree with them.

`Observations` (Slice 8) wraps the fleet-wide `Mapping[AircraftId,
Observation]` in its own frozen dataclass rather than exposing the bare
`Mapping` an earlier version of this module aliased it to. This is required
by Reed (`reed.composition.flow.artifact_dependency_graph`), which routes
every artifact by `type(value)`: two different flow artifacts both
represented as a plain `dict` at runtime -- as `Observations` and Slice 8's
new `ControlCommands`/`Trajectories` would otherwise be -- are indistinguishable
to Reed's `ArtifactDependencyGraph`, which would then be unable to tell one
fleet-wide collection from another. See `flow.py`'s module docstring for the
full account of this constraint and the parallel fix applied to
`Trajectories`.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from functools import cached_property

import numpy as np

from loom.models.aircraft import AircraftId, AircraftState
from loom.nodes.flight_dynamics.operating_conditions import OperatingConditions


@dataclass(frozen=True)
class Observation:
    own_state: AircraftState
    neighbors: tuple[AircraftState, ...]
    operating_conditions: OperatingConditions

    @cached_property
    def lane_direction(self) -> np.ndarray:
        """Unit vector from the mission origin to the mission destination."""
        displacement = (
            self.operating_conditions.destination - self.operating_conditions.origin
        )
        length = float(np.linalg.norm(displacement))
        if length == 0:
            raise ValueError("origin and destination must be different")
        return displacement / length


@dataclass(frozen=True)
class Observations:
    """Fleet-wide `Observation` collection produced by `perceive_all` (Slice 8).

    A distinct runtime type (not a bare `Mapping`) so Reed's
    `ArtifactDependencyGraph` can route it independently of every other
    fleet-wide collection artifact -- see this module's docstring.
    """

    by_aircraft: Mapping[AircraftId, Observation]

    def __getitem__(self, aircraft_id: AircraftId) -> Observation:
        return self.by_aircraft[aircraft_id]

    def __iter__(self) -> Iterator[Observation]:
        return iter(self.by_aircraft.values())

    def __len__(self) -> int:
        return len(self.by_aircraft)
