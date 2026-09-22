"""Slice 9/10 -- end-to-end scenario with multiple aircraft, run over
several simulation steps by chaining `flight_dynamics_step` calls
(feeding each step's returned states directly into the next, per
flow.py's own documented contract for that).

This is the capstone the implementation plan's Slice 9 asks for: not a
new equation or wiring behavior (Slices 3-8 already cover those in
isolation and via test_flow.py's single-step integration tests), but
confirmation that the complete V1 flow behaves sensibly across a
realistic multi-step, multi-aircraft convoy scenario -- the research
proposal's own car-following model (equations.md, Eq. 3-13) exists
specifically to keep a faster follower from running into a slower leader,
and this test's numbers are deliberately chosen to exercise exactly that
(a3 starts faster than a2, which starts faster than a1, with gaps small
enough that the interaction term dominates the free-flow term at first).
"""

from __future__ import annotations

import numpy as np

from loom.models.aircraft import Aircraft, AircraftState, AircraftStates
from loom.models.operating_conditions import OperatingConditions
from loom.nodes.flight_dynamics.flow import flight_dynamics_step
from loom.pilots.car_following import CarFollowingPilot


def test_three_aircraft_convoy_stays_collision_free_over_multiple_steps() -> None:
    ids = ("a1", "a2", "a3")  # a1 leads, a2 middle, a3 follows
    aircraft = {aid: Aircraft(id=aid, v_max=20.0, a_max=2.0, b_max=3.0) for aid in ids}
    pilots = {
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
    states = AircraftStates(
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

    for _step in range(8):
        states, events = flight_dynamics_step(
            states,
            aircraft=aircraft,
            pilots=pilots,
            operating_conditions=operating_conditions,
            radius=200.0,
            delta_t=1.0,
        )

        assert isinstance(states, AircraftStates)
        assert len(events) == 0, "the convoy must stay collision-free"

        positions = {s.aircraft_id: float(s.position[0]) for s in states}
        # Overtaking is excluded from the model (research proposal
        # Sec. 4.3.1): the admission ordering a1 > a2 > a3 must hold at
        # every step, not just at the end.
        assert positions["a1"] > positions["a2"] > positions["a3"]
