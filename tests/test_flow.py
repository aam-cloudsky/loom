"""Slice 8/10 — Reed flow composition tests for `flow.py`.

These are integration tests for the *wiring*, not the physics (Slices
3-7's own test suites already cover every equation and stage in
isolation with independently hand-computed values). The wiring is
checked by cross-comparing `flight_dynamics_step`'s Reed-driven result
against the same computation assembled by directly calling the
already-tested pure stage functions in sequence, bypassing Reed
entirely -- the standard way to validate a composition layer: if Reed's
`Flow`/`Session`/`push` cascade dispatched the wrong value to the wrong
node, or silently dropped/duplicated a firing, the two paths would
disagree.

Slice 10 note: `CarFollowingPilot` no longer takes a whole `Aircraft`
(see its docstring in `pilots/car_following.py`); every scenario below
passes `aircraft.a_max`/`.b_max`/`.v_max` through directly. `build_flow()`
also no longer takes scenario arguments (it is now a pure,
scenario-independent graph; the scenario is fed to a `Session` instead,
by `flight_dynamics_step`) -- `test_flow_topology_matches_the_architecture
_diagram` below reflects that.
"""

from __future__ import annotations

import numpy as np

from loom.models.aircraft import Aircraft, AircraftState, AircraftStates
from loom.models.operating_conditions import OperatingConditions
from loom.nodes.flight_dynamics.artifacts.events import Events
from loom.nodes.flight_dynamics.artifacts.state import NextAircraftStates
from loom.nodes.flight_dynamics.flow import build_flow, flight_dynamics_step
from loom.nodes.flight_dynamics.stages.control import decide_all
from loom.nodes.flight_dynamics.stages.event_detection import (
    detect_events_from_trajectories,
)
from loom.nodes.flight_dynamics.stages.final_state import apply_trajectories_all
from loom.nodes.flight_dynamics.stages.kinematics import propagate_all
from loom.nodes.flight_dynamics.stages.perception import perceive_all
from loom.pilots.car_following import CarFollowingPilot


def _pilot(aircraft: Aircraft) -> CarFollowingPilot:
    return CarFollowingPilot(
        max_acceleration=aircraft.a_max,
        max_deceleration=aircraft.b_max,
        max_velocity=aircraft.v_max,
    )


def _conditions(
    aircraft_id: str, origin: float, destination: float
) -> OperatingConditions:
    return OperatingConditions(
        aircraft_id=aircraft_id,
        origin=np.array([origin, 0.0, 0.0]),
        destination=np.array([destination, 0.0, 0.0]),
        v_min=1.0,
    )


def _reference_step(
    states: AircraftStates,
    aircraft: dict,
    pilots: dict,
    operating_conditions: dict,
    radius: float,
    delta_t: float,
) -> tuple[NextAircraftStates, Events]:
    """The same computation as `flight_dynamics_step`, composed directly
    (no Reed) from the already-tested fleet-wide stage functions.
    """
    observations = perceive_all(states, operating_conditions, radius)
    commands = decide_all(observations, pilots, delta_t)
    trajectories = propagate_all(states, commands, aircraft, delta_t)
    next_states = apply_trajectories_all(states, trajectories)
    events = detect_events_from_trajectories(trajectories, delta_t)
    return next_states, events


def test_single_aircraft_step_matches_direct_composition() -> None:
    aircraft = {"a1": Aircraft(id="a1", v_max=30.0, a_max=2.0, b_max=3.0)}
    state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([5.0, 0.0, 0.0]),
    )
    states = AircraftStates(states=(state,))
    operating_conditions = {"a1": _conditions("a1", 0.0, 1000.0)}
    pilots = {"a1": _pilot(aircraft["a1"])}

    next_states, events = flight_dynamics_step(
        states,
        aircraft=aircraft,
        pilots=pilots,
        operating_conditions=operating_conditions,
        radius=100.0,
        delta_t=1.0,
    )
    expected_states, expected_events = _reference_step(
        states, aircraft, pilots, operating_conditions, radius=100.0, delta_t=1.0
    )

    assert isinstance(next_states, AircraftStates)
    assert type(next_states) is AircraftStates  # not the internal NextAircraftStates
    assert isinstance(events, Events)
    assert len(next_states) == len(expected_states) == 1
    assert np.allclose(
        next_states.by_id["a1"].position, expected_states.by_id["a1"].position
    )
    assert np.allclose(
        next_states.by_id["a1"].velocity, expected_states.by_id["a1"].velocity
    )
    assert list(events) == list(expected_events)


def test_two_aircraft_step_matches_direct_composition_and_shares_snapshot() -> None:
    """Also the "same snapshot" / "no hidden sequential update" acceptance
    criteria: `_reference_step` derives `commands` for BOTH aircraft from
    one `observations` built from one `states`, exactly like the Reed
    cascade must (`AircraftStates` has no producer inside this Flow, so
    Perception can only ever see the externally fed X_t -- see flow.py's
    module docstring). If Reed instead let the follower observe a state
    some other node had already advanced, this equality would fail.
    """
    aircraft = {
        "leader": Aircraft(id="leader", v_max=20.0, a_max=2.0, b_max=3.0),
        "follower": Aircraft(id="follower", v_max=20.0, a_max=2.0, b_max=3.0),
    }
    leader_state = AircraftState(
        aircraft_id="leader",
        position=np.array([50.0, 0.0, 0.0]),
        velocity=np.array([5.0, 0.0, 0.0]),
    )
    follower_state = AircraftState(
        aircraft_id="follower",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([8.0, 0.0, 0.0]),
    )
    states = AircraftStates(states=(leader_state, follower_state))
    operating_conditions = {
        "leader": _conditions("leader", 0.0, 1000.0),
        "follower": _conditions("follower", 0.0, 1000.0),
    }
    pilots = {
        "leader": _pilot(aircraft["leader"]),
        "follower": _pilot(aircraft["follower"]),
    }

    next_states, events = flight_dynamics_step(
        states,
        aircraft=aircraft,
        pilots=pilots,
        operating_conditions=operating_conditions,
        radius=200.0,
        delta_t=1.0,
    )
    expected_states, expected_events = _reference_step(
        states, aircraft, pilots, operating_conditions, radius=200.0, delta_t=1.0
    )

    assert [s.aircraft_id for s in next_states] == [
        s.aircraft_id for s in expected_states
    ]
    for aircraft_id in ("leader", "follower"):
        assert np.allclose(
            next_states.by_id[aircraft_id].position,
            expected_states.by_id[aircraft_id].position,
        )
        assert np.allclose(
            next_states.by_id[aircraft_id].velocity,
            expected_states.by_id[aircraft_id].velocity,
        )
    assert list(events) == list(expected_events)


def test_flow_topology_matches_the_architecture_diagram() -> None:
    """node/artifact ownership follows Reed conventions (Slice 8
    acceptance criterion): confirms the exact producer/consumer wiring
    flight_dynamics_flow_architecture.md's diagram calls for, and -- just
    as importantly -- that `NextAircraftStates`/`Events` have NO
    consumers within this Flow, which is what keeps `Session.push()`'s
    automatic cascade from looping the simulation forward on its own
    (flow.py's module docstring, point 1).

    Slice 10: `build_flow()` takes no arguments any more -- the graph's
    topology never depended on scenario data (the old `aircraft={},
    pilots={}, ...` placeholders below were always just empty stand-ins
    for values this test never inspects), only on the node functions'
    own type hints.
    """
    from loom.models.aircraft import AircraftStates
    from loom.nodes.flight_dynamics.artifacts.control import ControlCommands
    from loom.nodes.flight_dynamics.artifacts.observation import Observations
    from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectories

    flow = build_flow()
    graph = flow.dependency_graph

    assert (
        len(graph.consumers_of(AircraftStates)) == 3
    )  # Perception, Kinematics, Final State
    assert graph.producer_of(AircraftStates) is None  # externally fed only

    assert graph.producer_of(Observations) is not None
    assert len(graph.consumers_of(Observations)) == 1  # Control

    assert graph.producer_of(ControlCommands) is not None
    assert len(graph.consumers_of(ControlCommands)) == 1  # Kinematics

    assert graph.producer_of(Trajectories) is not None
    assert len(graph.consumers_of(Trajectories)) == 2  # Final State, Event Detection

    assert graph.producer_of(NextAircraftStates) is not None
    assert graph.consumers_of(NextAircraftStates) == frozenset()

    assert graph.producer_of(Events) is not None
    assert graph.consumers_of(Events) == frozenset()


def test_returned_states_can_be_fed_back_in_directly() -> None:
    """Regression test (found by running an actual multi-step scenario
    during Slice 9): `flight_dynamics_step`'s returned states must be
    directly re-feedable as the next step's `states` argument.

    Reed's `Session.feed(...)` dispatches by the exact runtime
    `type(value)`, not `isinstance`. Returning the internal
    `NextAircraftStates` directly would mean feeding it on the next
    call finds zero consumers (Perception only consumes `AircraftStates`)
    and the step silently produces nothing -- see flow.py's module
    docstring and `flight_dynamics_step`'s own docstring for the full
    account.
    """
    aircraft = {"a1": Aircraft(id="a1", v_max=30.0, a_max=2.0, b_max=3.0)}
    state = AircraftState(
        aircraft_id="a1",
        position=np.array([0.0, 0.0, 0.0]),
        velocity=np.array([5.0, 0.0, 0.0]),
    )
    states = AircraftStates(states=(state,))
    operating_conditions = {"a1": _conditions("a1", 0.0, 1000.0)}
    pilots = {"a1": _pilot(aircraft["a1"])}

    for _ in range(3):
        states, _events = flight_dynamics_step(
            states,
            aircraft=aircraft,
            pilots=pilots,
            operating_conditions=operating_conditions,
            radius=100.0,
            delta_t=1.0,
        )
    assert states.by_id["a1"].position[0] > 0.0


def test_flow_detects_a_genuine_collision_end_to_end() -> None:
    """Two aircraft on straight, perpendicular, colliding paths, with
    matched v_min/v_max/v so `CarFollowingPilot` commands exactly zero
    acceleration (free-flow, v == v_ref == v_max, and `radius=0.0` so
    neither perceives the other -- perception and event detection are
    independent stages, invariant I3/I10). Their trajectories are then
    exact constant-velocity straight lines, hand-arranged to meet exactly
    at the origin at t = delta_t, so event detection's CPA check should
    report a collision with distance 0 through the full pipeline, not
    only against directly-constructed `Trajectory` objects (already
    covered by test_event_detection.py).
    """
    aircraft = {
        "x": Aircraft(id="x", v_max=10.0, a_max=2.0, b_max=3.0),
        "y": Aircraft(id="y", v_max=10.0, a_max=2.0, b_max=3.0),
    }
    pilots = {aid: _pilot(aircraft[aid]) for aid in aircraft}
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
    states = AircraftStates(states=(state_x, state_y))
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

    next_states, events = flight_dynamics_step(
        states,
        aircraft=aircraft,
        pilots=pilots,
        operating_conditions=operating_conditions,
        radius=0.0,
        delta_t=1.0,
    )

    assert np.allclose(next_states.by_id["x"].position, [0.0, 0.0, 0.0])
    assert np.allclose(next_states.by_id["y"].position, [0.0, 0.0, 0.0])
    assert len(events) == 1
    from loom.nodes.flight_dynamics.artifacts.events import CollisionEvent

    event = next(iter(events))
    assert isinstance(event, CollisionEvent)
    assert event.aircraft_ids == ("x", "y")
