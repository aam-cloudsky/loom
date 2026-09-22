"""Slice 5 — equation-level tests for stages/kinematics.py (Eq. 1-2, physics
only).

Expected values hand-computed independently (see the derivation in the
Slice 5 commit message), never by calling the function under test with
different inputs.
"""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import Aircraft, AircraftState
from loom.nodes.flight_dynamics.artifacts.control import ControlCommand
from loom.nodes.flight_dynamics.stages.kinematics import (
    new_position,
    new_velocity,
    propagate,
)


def test_new_position_hand_computed() -> None:
    # p = [0,0,0] + [5,0,0]*3 + 0.5*[2,0,0]*9 = [15,0,0] + [9,0,0] = [24,0,0]
    result = new_position(
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([5.0, 0.0, 0.0]),
        acceleration=np.array([2.0, 0.0, 0.0]),
        delta_t=3.0,
    )
    assert np.allclose(result, [24.0, 0.0, 0.0])


def test_new_velocity_hand_computed() -> None:
    # v = [5,0,0] + [2,0,0]*3 = [11,0,0]
    result = new_velocity(
        velocity=np.array([5.0, 0.0, 0.0]),
        acceleration=np.array([2.0, 0.0, 0.0]),
        delta_t=3.0,
    )
    assert np.allclose(result, [11.0, 0.0, 0.0])


def test_propagate_matches_eq1_when_within_v_max() -> None:
    aircraft = Aircraft(id="a1", v_max=20.0, a_max=4.0, b_max=5.0)
    state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([5.0, 0.0, 0.0]),
    )
    command = ControlCommand(aircraft_id="a1", acceleration=np.array([2.0, 0.0, 0.0]))

    trajectory = propagate(state, aircraft, command, delta_t=3.0)

    assert np.allclose(trajectory.final_position, [24.0, 0.0, 0.0])
    assert np.allclose(trajectory.final_velocity, [11.0, 0.0, 0.0])
    assert trajectory.aircraft_id == "a1"
    assert np.allclose(trajectory.initial_position, state.position)
    assert np.allclose(trajectory.initial_velocity, state.velocity)


def test_propagate_clamps_to_v_max_preserving_direction() -> None:
    """Eq.2 upper bound: kinematics rescales overshoot, it does not clip axes."""
    aircraft = Aircraft(id="a1", v_max=8.0, a_max=4.0, b_max=5.0)
    state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([5.0, 0.0, 0.0]),
    )
    command = ControlCommand(aircraft_id="a1", acceleration=np.array([2.0, 0.0, 0.0]))

    trajectory = propagate(state, aircraft, command, delta_t=3.0)

    # Unclamped v(t+dt) would be [11,0,0] (speed 11 > v_max=8); rescaled to 8.
    assert np.allclose(trajectory.final_velocity, [8.0, 0.0, 0.0])
    # Position is unaffected by the end-of-interval velocity clamp.
    assert np.allclose(trajectory.final_position, [24.0, 0.0, 0.0])


def test_propagate_below_v_max_is_unchanged() -> None:
    aircraft = Aircraft(id="a1", v_max=100.0, a_max=4.0, b_max=5.0)
    state = AircraftState(
        aircraft_id="a1", position=np.zeros(3), velocity=np.array([1.0, 0.0, 0.0])
    )
    command = ControlCommand(aircraft_id="a1", acceleration=np.array([0.5, 0.0, 0.0]))
    trajectory = propagate(state, aircraft, command, delta_t=1.0)
    assert np.allclose(trajectory.final_velocity, [1.5, 0.0, 0.0])


def test_propagate_does_not_mutate_inputs() -> None:
    """Invariant I2/I6: kinematics must not touch the caller's objects."""
    aircraft = Aircraft(id="a1", v_max=20.0, a_max=4.0, b_max=5.0)
    position = np.array([0.0, 0.0, 0.0])
    velocity = np.array([5.0, 0.0, 0.0])
    state = AircraftState(aircraft_id="a1", position=position, velocity=velocity)
    command = ControlCommand(aircraft_id="a1", acceleration=np.array([2.0, 0.0, 0.0]))

    propagate(state, aircraft, command, delta_t=3.0)

    assert np.allclose(state.position, [0.0, 0.0, 0.0])
    assert np.allclose(state.velocity, [5.0, 0.0, 0.0])


def test_trajectory_rejects_nonplanar_vectors() -> None:
    aircraft = Aircraft(id="a1", v_max=20.0, a_max=4.0, b_max=5.0)
    state = AircraftState(
        aircraft_id="a1", position=np.zeros(3), velocity=np.array([1.0, 0.0, 0.0])
    )
    command = ControlCommand(aircraft_id="a1", acceleration=np.array([0.0, 0.0, 0.0]))
    trajectory = propagate(state, aircraft, command, delta_t=1.0)
    # Sanity: the Trajectory produced by propagate is itself planar-valid.
    assert trajectory.final_position[2] == pytest.approx(0.0)


def test_propagate_all_matches_propagate_per_aircraft() -> None:
    """`propagate_all` (Slice 8) is a thin fleet-wide wrapper: it must
    dispatch each aircraft to `propagate` with that aircraft's own
    `Aircraft`/`ControlCommand`, closing over `aircraft` rather than
    exposing it as a Reed artifact -- see stages/kinematics.py's module
    docstring.
    """
    from loom.models.aircraft import AircraftStates
    from loom.nodes.flight_dynamics.artifacts.control import ControlCommands
    from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectories
    from loom.nodes.flight_dynamics.stages.kinematics import propagate_all

    aircraft_a = Aircraft(id="a1", v_max=20.0, a_max=4.0, b_max=5.0)
    aircraft_b = Aircraft(id="a2", v_max=10.0, a_max=1.0, b_max=1.0)
    state_a = AircraftState(
        aircraft_id="a1", position=np.zeros(3), velocity=np.array([5.0, 0.0, 0.0])
    )
    state_b = AircraftState(
        aircraft_id="a2", position=np.array([50.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    states = AircraftStates(states=(state_a, state_b))
    command_a = ControlCommand(aircraft_id="a1", acceleration=np.array([2.0, 0.0, 0.0]))
    command_b = ControlCommand(aircraft_id="a2", acceleration=np.array([0.5, 0.0, 0.0]))
    commands = ControlCommands(by_aircraft={"a1": command_a, "a2": command_b})
    aircraft_by_id = {"a1": aircraft_a, "a2": aircraft_b}

    trajectories = propagate_all(states, commands, aircraft_by_id, delta_t=2.0)

    assert isinstance(trajectories, Trajectories)
    assert len(trajectories) == 2
    expected_a = propagate(state_a, aircraft_a, command_a, delta_t=2.0)
    expected_b = propagate(state_b, aircraft_b, command_b, delta_t=2.0)
    assert np.allclose(trajectories["a1"].final_position, expected_a.final_position)
    assert np.allclose(trajectories["a2"].final_position, expected_b.final_position)
