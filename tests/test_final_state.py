"""Slice 6 — final state tests."""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import AircraftState
from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectory
from loom.nodes.flight_dynamics.stages.final_state import apply_trajectory


def test_apply_trajectory_materializes_next_state() -> None:
    state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([1.0, 0.0, 0.0]),
    )
    trajectory = Trajectory(
        aircraft_id="a1",
        initial_position=state.position,
        initial_velocity=state.velocity,
        final_position=np.array([10.0, 0.0, 0.0]),
        final_velocity=np.array([3.0, 0.0, 0.0]),
    )
    next_state = apply_trajectory(state, trajectory)
    assert next_state.aircraft_id == "a1"
    assert np.allclose(next_state.position, [10.0, 0.0, 0.0])
    assert np.allclose(next_state.velocity, [3.0, 0.0, 0.0])


def test_apply_trajectory_does_not_mutate_the_snapshot() -> None:
    """Invariant I6: the previous AircraftState is untouched."""
    state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([1.0, 0.0, 0.0]),
    )
    trajectory = Trajectory(
        aircraft_id="a1",
        initial_position=state.position,
        initial_velocity=state.velocity,
        final_position=np.array([10.0, 0.0, 0.0]),
        final_velocity=np.array([3.0, 0.0, 0.0]),
    )
    apply_trajectory(state, trajectory)
    assert np.allclose(state.position, [0.0, 0.0, 0.0])
    assert np.allclose(state.velocity, [1.0, 0.0, 0.0])


def test_apply_trajectory_rejects_mismatched_aircraft_id() -> None:
    state = AircraftState(aircraft_id="a1", position=np.zeros(3), velocity=np.zeros(3))
    trajectory = Trajectory(
        aircraft_id="a2",
        initial_position=np.zeros(3),
        initial_velocity=np.zeros(3),
        final_position=np.zeros(3),
        final_velocity=np.zeros(3),
    )
    with pytest.raises(ValueError, match="a2"):
        apply_trajectory(state, trajectory)


def test_apply_trajectories_all_preserves_snapshot_order() -> None:
    """`apply_trajectories_all` (Slice 8) must preserve `states`' own
    ordering, matching `AircraftStates`' invariant that `.states` order is
    fixed once per step -- not `trajectories`' internal mapping order.
    """
    from loom.models.aircraft import AircraftStates
    from loom.nodes.flight_dynamics.artifacts.state import NextAircraftStates
    from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectories
    from loom.nodes.flight_dynamics.stages.final_state import apply_trajectories_all

    state_a = AircraftState(
        aircraft_id="a1", position=np.zeros(3), velocity=np.array([1.0, 0.0, 0.0])
    )
    state_b = AircraftState(
        aircraft_id="a2", position=np.array([10.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    states = AircraftStates(states=(state_a, state_b))

    trajectory_a = Trajectory(
        aircraft_id="a1",
        initial_position=state_a.position,
        initial_velocity=state_a.velocity,
        final_position=np.array([1.0, 0.0, 0.0]),
        final_velocity=np.array([1.0, 0.0, 0.0]),
    )
    trajectory_b = Trajectory(
        aircraft_id="a2",
        initial_position=state_b.position,
        initial_velocity=state_b.velocity,
        final_position=np.array([10.0, 0.0, 0.0]),
        final_velocity=np.array([0.0, 0.0, 0.0]),
    )
    # Constructed out of `states`' order to prove ordering is not borrowed
    # from `trajectories`' own mapping order.
    trajectories = Trajectories(by_aircraft={"a2": trajectory_b, "a1": trajectory_a})

    next_states = apply_trajectories_all(states, trajectories)

    assert isinstance(next_states, NextAircraftStates)
    assert [s.aircraft_id for s in next_states] == ["a1", "a2"]


def test_next_aircraft_states_is_a_distinct_type_from_aircraft_states() -> None:
    """Required by Reed's self-flow rule, not a stylistic choice -- see
    stages/final_state.py's module docstring.
    """
    from loom.models.aircraft import AircraftStates
    from loom.nodes.flight_dynamics.artifacts.state import NextAircraftStates

    next_states = NextAircraftStates(states=())
    assert isinstance(next_states, AircraftStates)
    assert type(next_states) is not AircraftStates
