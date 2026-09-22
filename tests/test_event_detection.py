"""Slice 7 — event detection tests.

Expected values hand-computed independently for the closed-form CPA
formula (see the Slice 7 commit message for the derivation).
"""

from __future__ import annotations

import numpy as np
import pytest

from loom.nodes.flight_dynamics.artifacts.events import CollisionEvent
from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectory
from loom.nodes.flight_dynamics.stages.event_detection import detect_events


def _trajectory(aircraft_id: str, p0, p1) -> Trajectory:
    return Trajectory(
        aircraft_id=aircraft_id,
        initial_position=np.array(p0, dtype=float),
        initial_velocity=np.zeros(3),
        final_position=np.array(p1, dtype=float),
        final_velocity=np.zeros(3),
    )


def test_head_on_crossing_detected_at_midpoint() -> None:
    # A: (0,0,0)->(10,0,0); B: (10,0,0)->(0,0,0). Hand-computed CPA: s*=0.5,
    # meeting exactly at (5,0,0) (well, relative position (0,0,0)) -> distance 0.
    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    b = _trajectory("b", [10, 0, 0], [0, 0, 0])

    events = detect_events((a, b), delta_t=2.0)

    assert len(events) == 1
    event = events[0]
    assert isinstance(event, CollisionEvent)
    assert event.aircraft_ids == ("a", "b")
    assert event.time_offset == pytest.approx(1.0)  # s*=0.5 * delta_t=2.0


def test_parallel_constant_separation_no_collision() -> None:
    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    b = _trajectory("b", [0, 5, 0], [10, 5, 0])
    assert detect_events((a, b), delta_t=1.0) == ()


def test_endpoints_far_but_paths_cross_still_detected() -> None:
    """The whole point of CPA over endpoints: paths can cross mid-interval."""
    # A moves along x from -10 to 10; B moves along y from -10 to 10; they
    # cross at the origin at s=0.5 for both (by symmetry).
    a = _trajectory("a", [-10, 0, 0], [10, 0, 0])
    b = _trajectory("b", [0, -10, 0], [0, 10, 0])
    events = detect_events((a, b), delta_t=4.0)
    assert len(events) == 1
    event = events[0]
    assert isinstance(event, CollisionEvent)
    assert event.time_offset == pytest.approx(2.0)


def test_no_relative_motion_uses_constant_separation() -> None:
    """relative_delta == 0: both aircraft move in lockstep, separation constant."""
    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    b = _trajectory("b", [0, 3, 0], [10, 3, 0])
    assert detect_events((a, b), delta_t=1.0) == ()

    b_coincident = _trajectory("b2", [0, 0, 0], [10, 0, 0])
    events = detect_events((a, b_coincident), delta_t=1.0)
    assert len(events) == 1
    event = events[0]
    assert isinstance(event, CollisionEvent)
    assert event.time_offset == pytest.approx(0.0)


def test_no_duplicate_events_for_same_pair() -> None:
    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    b = _trajectory("b", [10, 0, 0], [0, 0, 0])
    events = detect_events((a, b), delta_t=1.0)
    assert len(events) == 1


def test_three_aircraft_only_colliding_pair_reported() -> None:
    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    b = _trajectory("b", [10, 0, 0], [0, 0, 0])
    c = _trajectory("c", [0, 100, 0], [10, 100, 0])
    events = detect_events((a, b, c), delta_t=1.0)
    assert len(events) == 1
    event = events[0]
    assert isinstance(event, CollisionEvent)
    assert event.aircraft_ids == ("a", "b")


def test_empty_trajectories_no_events() -> None:
    assert detect_events((), delta_t=1.0) == ()


def test_single_trajectory_no_events() -> None:
    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    assert detect_events((a,), delta_t=1.0) == ()


def test_detect_events_from_trajectories_wraps_detect_events() -> None:
    """`detect_events_from_trajectories` (Slice 8) must unwrap `Trajectories`
    into the same tuple `detect_events` already expects and wrap the result
    into `Events` -- reusing the head-on-crossing scenario from
    `test_head_on_crossing_detected_at_midpoint` above, whose expected
    values are already hand-computed there.
    """
    from loom.nodes.flight_dynamics.artifacts.events import Events
    from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectories
    from loom.nodes.flight_dynamics.stages.event_detection import (
        detect_events_from_trajectories,
    )

    a = _trajectory("a", [0, 0, 0], [10, 0, 0])
    b = _trajectory("b", [10, 0, 0], [0, 0, 0])
    trajectories = Trajectories(by_aircraft={"a": a, "b": b})

    events = detect_events_from_trajectories(trajectories, delta_t=2.0)

    assert isinstance(events, Events)
    assert len(events) == 1
    event = next(iter(events))
    assert isinstance(event, CollisionEvent)
    assert event.aircraft_ids == ("a", "b")
    assert event.time_offset == pytest.approx(1.0)
