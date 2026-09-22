"""Contract tests for the Slice 2 domain artifacts.

Covers: the planarity invariant (Z locked at 0 for V1, project owner's
decision) and `AircraftStates` snapshot lookup.

`CarFollowingPilot.act` and `detect_events` were originally self-expiring
stubs here (raising `NotImplementedError`); both are now fully implemented
and tested in tests/test_car_following.py and tests/test_event_detection.py
respectively.

Slice 10 note: the pre-refactor `Observation` had a derived
`lane_direction` property (computed from `operating_conditions.origin`/
`.destination`); the current `Observation`
(`nodes/flight_dynamics/artifacts/observation.py`) does not carry it --
that computation now lives as `longitudinal_direction` in
`pilots/car_following.py`, the one place that actually needs it, rather
than as a convenience on every `Observation`. This test file no longer
asserts a `lane_direction` property for that reason (not an oversight);
`longitudinal_direction` itself is covered by
`test_longitudinal_direction_rejects_coincident_endpoints` in
test_car_following.py.
"""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import Aircraft, AircraftState, AircraftStates
from loom.models.geometry import require_planar
from loom.models.operating_conditions import OperatingConditions, PackagePriority
from loom.nodes.flight_dynamics.artifacts.control import ControlCommand
from loom.nodes.flight_dynamics.artifacts.observation import Observation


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
        ControlCommand(aircraft_id="a1", acceleration=np.array([0.0, 0.0, 1.0]))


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


def test_operating_conditions_priority_defaults_to_normal() -> None:
    conditions = OperatingConditions(
        aircraft_id="a1",
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([10.0, 0.0, 0.0]),
        v_min=1.0,
        separation_gain=1.2,
    )
    observation = Observation(
        own_state=_state("a1", 0.0),
        neighbors=(),
        operating_conditions=conditions,
    )
    assert observation.operating_conditions.priority == PackagePriority.NORMAL


def test_aircraft_is_stable_identity_only() -> None:
    """`Aircraft` carries no time-varying field (taxonomy boundary)."""
    aircraft = Aircraft(id="a1", v_max=30.0, a_max=2.0, b_max=3.0)
    assert not hasattr(aircraft, "position")
    assert not hasattr(aircraft, "velocity")
