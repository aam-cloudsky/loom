"""Slice 4/10 -- equation-level tests for pilots/car_following.py.

Every expected value below was hand-computed independently (see the
Slice 4 commit message / docs/implementation/slice-04-*.md for the
derivation), never by calling the function under test with different
inputs, per not_to_do.md: "tests that merely reproduce implementation
logic" must be avoided. Renamed from test_control.py (Slice 10): the
equations moved from the deleted flat control.py into
loom.pilots.car_following, following the artifacts/stages/pilots
layout -- the math is unchanged.
"""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import Aircraft, AircraftState
from loom.models.operating_conditions import OperatingConditions
from loom.nodes.flight_dynamics.artifacts.observation import Observation
from loom.pilots.car_following import (
    CarFollowingPilot,
    dynamic_interaction_separation,
    follower_acceleration,
    free_flow_acceleration,
    longitudinal_direction,
    longitudinal_gap,
    minimum_longitudinal_separation,
    select_leader,
    velocity_in_acceleration,
    velocity_in_braking,
    velocity_reference,
)


def _pilot(aircraft: Aircraft, reaction_time: float = 1.0) -> CarFollowingPilot:
    """Build a `CarFollowingPilot` from an `Aircraft`'s own limits.

    `CarFollowingPilot` no longer owns a whole `Aircraft` (Slice 10) --
    see its docstring -- so tests that used to write
    `CarFollowingPilot(aircraft=aircraft)` now go through this helper.
    """
    return CarFollowingPilot(
        max_acceleration=aircraft.a_max,
        max_deceleration=aircraft.b_max,
        max_velocity=aircraft.v_max,
        reaction_time=reaction_time,
    )


def test_minimum_longitudinal_separation_hand_computed() -> None:
    # d(10) = 10*1.5 + 10^2/(2*5) = 15 + 10 = 25.0
    assert minimum_longitudinal_separation(
        10.0, b_max=5.0, reaction_time=1.5
    ) == pytest.approx(25.0)


def test_velocity_reference_boundary_matches_v_min_at_both_ends() -> None:
    """Eq. 9's terminal condition: v_ref(0) = v_ref(l) = v_min exactly."""
    v_min, v_max, a_max, b_max = 2.0, 20.0, 4.0, 5.0
    length = 100.0
    assert velocity_reference(0.0, length, v_min, v_max, a_max, b_max) == pytest.approx(
        v_min
    )
    assert velocity_reference(length, 0.0, v_min, v_max, a_max, b_max) == pytest.approx(
        v_min
    )


def test_velocity_in_acceleration_hand_computed() -> None:
    # sqrt(2^2 + 2*4*18) = sqrt(148) = 12.165525060596439
    assert velocity_in_acceleration(18.0, v_min=2.0, a_max=4.0) == pytest.approx(
        12.165525060596439
    )


def test_velocity_in_braking_at_lane_end_equals_v_min() -> None:
    assert velocity_in_braking(0.0, v_min=2.0, b_max=5.0) == pytest.approx(2.0)


def test_longitudinal_gap_sign_convention() -> None:
    """Eq. 10: positive when the leader is ahead of the follower."""
    direction = np.array([1.0, 0.0, 0.0])
    gap = longitudinal_gap(
        follower_position=np.array([0.0, 0.0, 0.0]),
        leader_position=np.array([15.0, 0.0, 0.0]),
        direction=direction,
    )
    assert gap == pytest.approx(15.0)


def test_dynamic_interaction_separation_hand_computed() -> None:
    # d(10)=25, d_beta=1.2*25=30; margin = 10*5/(2*sqrt(4*5)) = 5.590169943749474
    # s* = 35.59016994374947
    s_star = dynamic_interaction_separation(
        v_follower=10.0,
        v_leader=5.0,
        b_max=5.0,
        a_max=4.0,
        reaction_time=1.5,
        separation_gain=1.2,
    )
    assert s_star == pytest.approx(35.59016994374947)


def test_dynamic_interaction_separation_no_closing_speed_equals_base() -> None:
    """When the follower isn't closing (dv <= 0), s* collapses to d_beta(v)."""
    s_star = dynamic_interaction_separation(
        v_follower=10.0,
        v_leader=10.0,
        b_max=5.0,
        a_max=4.0,
        reaction_time=1.5,
        separation_gain=1.2,
    )
    assert s_star == pytest.approx(30.0)


def test_follower_acceleration_hand_computed() -> None:
    # raw = 4*(1 - (10/15)^4 - (35.59016994374947/40)^2) = 0.04322605164745541
    a = follower_acceleration(
        v_follower=10.0,
        v_leader=5.0,
        v_reference=15.0,
        gap=40.0,
        a_max=4.0,
        b_max=5.0,
        reaction_time=1.5,
        separation_gain=1.2,
    )
    assert a == pytest.approx(0.04322605164745541)


def test_follower_acceleration_collision_guard_zero_gap() -> None:
    """gap <= 0: full braking, no division by zero (equations.md section 10)."""
    a = follower_acceleration(
        v_follower=10.0,
        v_leader=5.0,
        v_reference=15.0,
        gap=0.0,
        a_max=4.0,
        b_max=5.0,
        reaction_time=1.5,
        separation_gain=1.2,
    )
    assert a == pytest.approx(-5.0)


def test_follower_acceleration_collision_guard_negative_gap() -> None:
    a = follower_acceleration(
        v_follower=10.0,
        v_leader=5.0,
        v_reference=15.0,
        gap=-3.0,
        a_max=4.0,
        b_max=5.0,
        reaction_time=1.5,
        separation_gain=1.2,
    )
    assert a == pytest.approx(-5.0)


def test_follower_acceleration_never_exceeds_bounds() -> None:
    """Saturation: an extreme gap deficit must clamp to -b_max, not diverge."""
    a = follower_acceleration(
        v_follower=10.0,
        v_leader=0.0,
        v_reference=15.0,
        gap=0.001,
        a_max=4.0,
        b_max=5.0,
        reaction_time=1.5,
        separation_gain=1.2,
    )
    assert a == pytest.approx(-5.0)


def test_free_flow_acceleration_is_zero_at_reference_speed() -> None:
    """Equilibrium: at v = v_ref, the free-flow term is exactly zero."""
    assert free_flow_acceleration(
        v_follower=15.0, v_reference=15.0, a_max=4.0
    ) == pytest.approx(0.0)


def test_free_flow_acceleration_saturates_at_a_max_when_far_below_reference() -> None:
    assert free_flow_acceleration(
        v_follower=0.0, v_reference=15.0, a_max=4.0
    ) == pytest.approx(4.0)


def test_select_leader_picks_nearest_ahead() -> None:
    direction = np.array([1.0, 0.0, 0.0])
    own = AircraftState(
        aircraft_id="f", position=np.array([0.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    near = AircraftState(
        aircraft_id="near", position=np.array([10.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    far = AircraftState(
        aircraft_id="far", position=np.array([25.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    behind = AircraftState(
        aircraft_id="behind", position=np.array([-5.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    leader = select_leader(own, (far, near, behind), direction)
    assert leader is not None
    assert leader.aircraft_id == "near"


def test_select_leader_none_when_no_one_ahead() -> None:
    direction = np.array([1.0, 0.0, 0.0])
    own = AircraftState(
        aircraft_id="f", position=np.array([0.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    behind = AircraftState(
        aircraft_id="behind", position=np.array([-5.0, 0.0, 0.0]), velocity=np.zeros(3)
    )
    assert select_leader(own, (behind,), direction) is None


def test_car_following_pilot_free_flow_end_to_end() -> None:
    """No neighbors: the pilot must match `free_flow_acceleration` exactly."""
    aircraft = Aircraft(id="a1", v_max=20.0, a_max=4.0, b_max=5.0)
    conditions = OperatingConditions(
        aircraft_id="a1",
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([100.0, 0.0, 0.0]),
        v_min=2.0,
    )
    own_state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([2.0, 0.0, 0.0]),
    )
    observation = Observation(
        own_state=own_state, neighbors=(), operating_conditions=conditions
    )

    command = _pilot(aircraft).act(observation, delta_t=1.0)

    v_reference = velocity_reference(0.0, 100.0, 2.0, 20.0, 4.0, 5.0)
    expected = free_flow_acceleration(2.0, v_reference, 4.0)
    assert command.aircraft_id == "a1"
    assert command.acceleration[0] == pytest.approx(expected)
    assert command.acceleration[1] == pytest.approx(0.0)
    assert command.acceleration[2] == pytest.approx(0.0)


def test_car_following_pilot_acceleration_is_planar() -> None:
    aircraft = Aircraft(id="a1", v_max=20.0, a_max=4.0, b_max=5.0)
    conditions = OperatingConditions(
        aircraft_id="a1",
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([100.0, 0.0, 0.0]),
        v_min=2.0,
    )
    own_state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([2.0, 0.0, 0.0]),
    )
    observation = Observation(
        own_state=own_state, neighbors=(), operating_conditions=conditions
    )
    command = _pilot(aircraft).act(observation, delta_t=1.0)
    assert command.acceleration[2] == pytest.approx(0.0)


def test_longitudinal_direction_rejects_coincident_endpoints() -> None:
    with pytest.raises(ValueError):
        longitudinal_direction(np.zeros(3), np.zeros(3))


def test_pilot_rejects_nonpositive_limits() -> None:
    """Slice 10: `CarFollowingPilot`'s own `__post_init__` guards, mirroring
    the pre-refactor `Aircraft`-based constructor's implicit guarantee that
    `a_max`/`b_max`/`v_max` are positive.
    """
    with pytest.raises(ValueError, match="max_acceleration"):
        CarFollowingPilot(max_acceleration=0.0, max_deceleration=5.0, max_velocity=20.0)
    with pytest.raises(ValueError, match="max_deceleration"):
        CarFollowingPilot(max_acceleration=4.0, max_deceleration=0.0, max_velocity=20.0)
    with pytest.raises(ValueError, match="max_velocity"):
        CarFollowingPilot(max_acceleration=4.0, max_deceleration=5.0, max_velocity=0.0)


def test_decide_all_dispatches_each_aircraft_to_its_own_pilot() -> None:
    """`decide_all` (Slice 8) is a thin fleet-wide wrapper: it must route
    each aircraft's `Observation` to the `Pilot` assigned to that same
    aircraft_id, closing over `pilots` rather than exposing it as a Reed
    artifact -- see stages/control.py's module docstring.
    """
    from loom.nodes.flight_dynamics.artifacts.observation import Observations
    from loom.nodes.flight_dynamics.stages.control import decide_all

    aircraft = Aircraft(id="a1", v_max=30.0, a_max=2.0, b_max=3.0)
    conditions = OperatingConditions(
        aircraft_id="a1",
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([1000.0, 0.0, 0.0]),
        v_min=1.0,
    )
    observation = Observation(
        own_state=AircraftState(
            aircraft_id="a1",
            position=np.array([0.0, 0.0, 0.0]),
            velocity=np.array([5.0, 0.0, 0.0]),
        ),
        neighbors=(),
        operating_conditions=conditions,
    )
    observations = Observations(by_aircraft={"a1": observation})
    pilot = _pilot(aircraft)

    commands = decide_all(observations, pilots={"a1": pilot}, delta_t=1.0)

    assert len(commands) == 1
    assert np.allclose(
        commands["a1"].acceleration,
        pilot.act(observation, delta_t=1.0).acceleration,
    )
