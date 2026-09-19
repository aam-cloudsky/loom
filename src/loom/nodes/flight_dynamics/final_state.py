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

`NextAircraftStates` and `apply_trajectories_all` (Slice 8) are the
fleet-wide counterpart, added for Reed flow composition (`flow.py`).
`NextAircraftStates` is a **required** distinct subtype of `AircraftStates`,
not a stylistic choice: Reed's own signature parser
(`reed.composition.node.domain_signature.DomainNodeSignatureParser.
_validate_self_flow`) rejects, at `Flow.add(...)` time, any node whose
produced type is also one of its own consumed types ("self-flow",
architectural_invariants.md #11) -- and Final State's flow-level function
must consume `AircraftStates` (the common X_t snapshot,
flight_dynamics_flow_architecture.md: "The same AircraftStates snapshot
must feed both Perception and Final State") while producing the next
snapshot. Reusing `AircraftStates` as the produced type is therefore not
merely ambiguous, it is a `TypeError` Reed raises itself. `NextAircraftStates`
resolves this the same way the math already does (X_t and X_{t+delta_t}
are already distinct symbols): it is a trivial subclass adding no fields,
so it inherits `by_id`/`__iter__`/`__len__` unchanged, but is a distinct
runtime type for Reed's `ArtifactDependencyGraph` to key on -- and,
correctly, is a pure terminal output within this Flow: nothing here
consumes it, so `Run.publish(...)`'s automatic cascade does not loop the
simulation forward on its own (`flow.py`'s module docstring has the full
account; multi-step orchestration is explicitly not owned by this flow,
flight_dynamics_flow_architecture.md, "Ownership boundary").
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from loom.models.aircraft import AircraftState, AircraftStates
from loom.nodes.flight_dynamics.trajectory import Trajectories, Trajectory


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


@dataclass(frozen=True)
class NextAircraftStates(AircraftStates):
    """`AircraftStates(t + delta_t)`: a distinct type from `AircraftStates`.

    See this module's docstring for why this subtype is required, not
    optional. Adds no fields; inherits `AircraftStates.by_id`/`__iter__`/
    `__len__` unchanged.
    """


def apply_trajectories_all(
    states: AircraftStates, trajectories: Trajectories
) -> NextAircraftStates:
    """Materialize every aircraft's next state (Slice 8).

    Preserves `states`' original ordering (not `trajectories`' internal
    mapping order), matching `AircraftStates`' own invariant that the
    order of `.states` is fixed once per step.
    """
    return NextAircraftStates(
        states=tuple(
            apply_trajectory(state, trajectories[state.aircraft_id]) for state in states
        )
    )
