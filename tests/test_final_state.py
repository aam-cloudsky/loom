"""Slice 6 — final state tests."""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import AircraftState
from loom.nodes.flight_dynamics.final_state import apply_trajectory
from loom.nodes.flight_dynamics.trajectory import Trajectory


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
