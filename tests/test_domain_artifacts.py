"""Contract tests for the Slice 2 domain artifacts.

Covers: the planarity invariant (Z locked at 0 for V1, project owner's
decision), `AircraftStates` snapshot lookup, `Observation.lane_direction`
as a derived value, and that the three completed-but-incomplete stages
(`CarFollowingPilot.act`, `detect_events`) fail loudly rather than
silently returning ``None``.
"""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import Aircraft, AircraftState, AircraftStates
from loom.models.geometry import require_planar
from loom.nodes.flight_dynamics.control import CarFollowingPilot, ControlCommand
from loom.nodes.flight_dynamics.event_detection import detect_events
from loom.nodes.flight_dynamics.observation import Observation
from loom.nodes.flight_dynamics.operating_conditions import (
    OperatingConditions,
    PackagePriority,
)


def test_require_planar_accepts_zero_z() -> None:
    require_planar("x", np.array([1.0, 2.0, 0.0]))


def test_require_planar_rejects_nonzero_z() -> None:
    with pytest.raises(ValueError, match="z=0 plane"):
        require_planar("x", np.array([1.0, 2.0, 0.5]))


def test_require_planar_rejects_wrong_shape() -> None:
    with pytest.raises(ValueError, match="3-vector"):
        require_planar("x", np.array([1.0, 2.0]))


def test_aircraft_state_enforces_planarity() -> None:
    with pytest.raises(ValueError):
        AircraftState(
            aircraft_id="a1",
            position=np.array([0.0, 0.0, 1.0]),
            velocity=np.array([1.0, 0.0, 0.0]),
        )


def test_control_command_enforces_planarity() -> None:
    with pytest.raises(ValueError):
        ControlCommand(acceleration=np.array([0.0, 0.0, 1.0]))


def _state(aircraft_id: str, x: float) -> AircraftState:
    return AircraftState(
        aircraft_id=aircraft_id,
        position=np.array([x, 0.0, 0.0]),
        velocity=np.array([1.0, 0.0, 0.0]),
    )


def test_aircraft_states_by_id_lookup() -> None:
    states = AircraftStates(states=(_state("a1", 0.0), _state("a2", 10.0)))
    assert states.by_id["a2"].position[0] == 10.0
    assert len(states) == 2
    assert [s.aircraft_id for s in states] == ["a1", "a2"]


def test_observation_lane_direction_is_derived() -> None:
    conditions = OperatingConditions(
        aircraft_id="a1",
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([10.0, 0.0, 0.0]),
        v_min=1.0,
        longitudinal_separation=5.0,
    )
    observation = Observation(
        own_state=_state("a1", 0.0),
        neighbors=(),
        operating_conditions=conditions,
    )
    assert np.allclose(observation.lane_direction, [1.0, 0.0, 0.0])
    assert observation.operating_conditions.priority == PackagePriority.NORMAL


def test_pilot_and_event_detection_stubs_fail_loudly() -> None:
    """Incomplete stages raise NotImplementedError, never silently return None.

    This is the Slice 2 equivalent of Slice 0's self-expiring sketch test:
    when Slice 4 completes `CarFollowingPilot.act`, or Slice 7 completes
    `detect_events`, this test starts failing and forces itself to be
    updated in the same change.
    """
    conditions = OperatingConditions(
        aircraft_id="a1",
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([10.0, 0.0, 0.0]),
        v_min=1.0,
        longitudinal_separation=5.0,
    )
    observation = Observation(
        own_state=_state("a1", 0.0), neighbors=(), operating_conditions=conditions
    )
    with pytest.raises(NotImplementedError):
        CarFollowingPilot().act(observation, delta_t=1.0)
    with pytest.raises(NotImplementedError):
        detect_events((), delta_t=1.0)


def test_aircraft_is_stable_identity_only() -> None:
    """`Aircraft` carries no time-varying field (taxonomy boundary)."""
    aircraft = Aircraft(id="a1", v_max=30.0, a_max=2.0, b_max=3.0)
    assert not hasattr(aircraft, "position")
    assert not hasattr(aircraft, "velocity")
