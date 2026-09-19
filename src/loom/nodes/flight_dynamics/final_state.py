"""`Final State`: (AircraftState(t), Trajectory) -> AircraftState(t + delta_t).

Taxonomy: "transformation that materializes AircraftState(t + delta_t) from
the previous state and propagation result. It preserves state fields
outside kinematics' responsibility." `AircraftState` (loom.models.aircraft)
has exactly the two fields kinematics owns -- `position`, `velocity` -- plus
the identity field `aircraft_id`, which this stage preserves by construction
(`dataclasses.replace`) rather than by copying it explicitly.

`apply_trajectory`'s body is unchanged from the pre-decomposition sketch at
`nodes/flight_dynamics/kinematics/trajectory.py` (recoverable at
``git show f20d1d5:src/loom/nodes/flight_dynamics/kinematics/trajectory.py``)
-- it was already correct, only unimportable for lack of two names. Slice 6
adds one defensive check: the trajectory must actually belong to the state
it is applied to, which the original sketch had no way to express since it
imported neither `AircraftState` nor `replace`.
"""

from __future__ import annotations

from dataclasses import replace

from loom.models.aircraft import AircraftState
from loom.nodes.flight_dynamics.trajectory import Trajectory


def apply_trajectory(state: AircraftState, trajectory: Trajectory) -> AircraftState:
    """Materialize the next `AircraftState` from `state` and its `Trajectory`.

    Does not mutate `state` (invariant I6): `dataclasses.replace` on a frozen
    dataclass always returns a new instance.
    """
    if state.aircraft_id != trajectory.aircraft_id:
        raise ValueError(
            f"trajectory for {trajectory.aircraft_id!r} applied to state "
            f"{state.aircraft_id!r}"
        )
    return replace(
        state,
        position=trajectory.final_position,
        velocity=trajectory.final_velocity,
    )
