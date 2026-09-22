"""Scenarios for the Flight Dynamics viewer driver (Step 1).

Both scenarios below reuse aircraft/operating-condition numbers already
hand-verified against the car-following equations by the core flow's own
test suite, rather than inventing new numbers -- `PLAN.md`, Phase 1 ("a
small, deterministic scenario... reuse the three-aircraft convoy numbers
from... test_end_to_end.py -- already hand-verified"). This is the same
evidence-reuse discipline Slice 10 used when porting `control.py`'s
equations verbatim rather than re-deriving them.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass

import numpy as np

from loom.models.aircraft import (
    Aircraft,
    AircraftId,
    AircraftState,
    AircraftStates,
)
from loom.models.operating_conditions import OperatingConditions
from loom.pilots import Pilot
from loom.pilots.car_following import CarFollowingPilot


@dataclass(frozen=True)
class Scenario:
    """Everything `run_simulation.py` needs to drive one `Session` end to end."""

    name: str
    description: str
    aircraft: Mapping[AircraftId, Aircraft]
    pilots: Mapping[AircraftId, Pilot]
    operating_conditions: Mapping[AircraftId, OperatingConditions]
    initial_states: AircraftStates
    radius: float
    delta_t: float
    num_steps: int


def convoy_scenario() -> Scenario:
    """Three-aircraft convoy, collision-free over 8 steps.

    Numbers reused verbatim from `tests/test_end_to_end.py::
    test_three_aircraft_convoy_stays_collision_free_over_multiple_steps`
    (a3 starts faster than a2, which starts faster than a1, with gaps
    small enough that the interaction term dominates the free-flow term
    at first -- deliberately chosen there to exercise car-following, not
    invented here). This is the viewer's default scenario: the one meant
    to show a follower actually holding a gap behind its leader.
    """
    ids = ("a1", "a2", "a3")
    aircraft = {
        aid: Aircraft(id=aid, v_max=20.0, a_max=2.0, b_max=3.0) for aid in ids
    }
    pilots: dict[AircraftId, Pilot] = {
        aid: CarFollowingPilot(
            max_acceleration=aircraft[aid].a_max,
            max_deceleration=aircraft[aid].b_max,
            max_velocity=aircraft[aid].v_max,
        )
        for aid in ids
    }
    operating_conditions = {
        aid: OperatingConditions(
            aircraft_id=aid,
            origin=np.array([0.0, 0.0, 0.0]),
            destination=np.array([2000.0, 0.0, 0.0]),
            v_min=5.0,
            separation_gain=1.2,
        )
        for aid in ids
    }
    initial_states = AircraftStates(
        states=(
            AircraftState(
                aircraft_id="a1",
                position=np.array([60.0, 0.0, 0.0]),
                velocity=np.array([10.0, 0.0, 0.0]),
            ),
            AircraftState(
                aircraft_id="a2",
                position=np.array([30.0, 0.0, 0.0]),
                velocity=np.array([8.0, 0.0, 0.0]),
            ),
            AircraftState(
                aircraft_id="a3",
                position=np.array([0.0, 0.0, 0.0]),
                velocity=np.array([12.0, 0.0, 0.0]),
            ),
        )
    )
    return Scenario(
        name="convoy",
        description=(
            "Three-aircraft convoy (a1 leads, a2 middle, a3 follows). "
            "Car-following should hold every follower behind its leader "
            "with no collision over 8 steps."
        ),
        aircraft=aircraft,
        pilots=pilots,
        operating_conditions=operating_conditions,
        initial_states=initial_states,
        radius=200.0,
        delta_t=1.0,
        num_steps=8,
    )


def head_on_collision_scenario() -> Scenario:
    """Two aircraft on perpendicular, colliding paths, one step.

    Numbers reused verbatim from `tests/test_flow.py::
    test_flow_detects_a_genuine_collision_end_to_end`: matched
    v_min/v_max/v so `CarFollowingPilot` commands exactly zero
    acceleration, `radius=0.0` so neither perceives the other
    (perception and event detection are independent stages -- I3/I10),
    positions/velocities hand-arranged to meet exactly at the origin at
    t = delta_t. This is the viewer's negative control: it exists
    specifically to confirm the collision marker fires when a collision
    genuinely happens, and -- by contrast with `convoy_scenario` -- does
    not fire when it doesn't.
    """
    aircraft = {
        "x": Aircraft(id="x", v_max=10.0, a_max=2.0, b_max=3.0),
        "y": Aircraft(id="y", v_max=10.0, a_max=2.0, b_max=3.0),
    }
    pilots: dict[AircraftId, Pilot] = {
        aid: CarFollowingPilot(
            max_acceleration=aircraft[aid].a_max,
            max_deceleration=aircraft[aid].b_max,
            max_velocity=aircraft[aid].v_max,
        )
        for aid in aircraft
    }
    state_x = AircraftState(
        aircraft_id="x",
        position=np.array([-10.0, 0.0, 0.0]),
        velocity=np.array([10.0, 0.0, 0.0]),
    )
    state_y = AircraftState(
        aircraft_id="y",
        position=np.array([0.0, -10.0, 0.0]),
        velocity=np.array([0.0, 10.0, 0.0]),
    )
    operating_conditions = {
        "x": OperatingConditions(
            aircraft_id="x",
            origin=state_x.position,
            destination=np.array([1000.0, 0.0, 0.0]),
            v_min=10.0,
        ),
        "y": OperatingConditions(
            aircraft_id="y",
            origin=state_y.position,
            destination=np.array([0.0, 1000.0, 0.0]),
            v_min=10.0,
        ),
    }
    return Scenario(
        name="collision",
        description=(
            "Two aircraft on perpendicular collision paths, meeting "
            "exactly at the origin at t = delta_t. Negative control for "
            "the viewer's collision marker."
        ),
        aircraft=aircraft,
        pilots=pilots,
        operating_conditions=operating_conditions,
        initial_states=AircraftStates(states=(state_x, state_y)),
        radius=0.0,
        delta_t=1.0,
        num_steps=1,
    )


SCENARIOS: Mapping[str, Callable[[], Scenario]] = {
    "convoy": convoy_scenario,
    "collision": head_on_collision_scenario,
}
