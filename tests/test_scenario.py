"""Scenario operations: activation, missions and invariants."""

import numpy as np
import pytest

from helpers import aircraft, simulation, vec
from loom import (
    InvariantViolation,
    Position,
    Simulation,
    Velocity,
    activate,
    check_invariants,
    complete_arrived,
    complete_mission,
    deactivate,
    start_mission,
)


def test_start_mission_activates_and_creates_reference() -> None:
    sim = simulation()
    plane = aircraft("a")
    mission = start_mission(
        sim.registry, sim.missions, plane, sim.corridors[0], 100.0, 12.0
    )

    assert sim.registry.is_active(plane)
    assert sim.missions["a"] is mission
    assert np.array_equal(plane.position, vec(100.0))
    assert np.array_equal(plane.velocity, vec(12.0))
    assert plane.command is not None
    assert np.array_equal(plane.command, vec(0.0))
    reference = mission.reference
    assert np.array_equal(reference.position, plane.position)
    assert reference.position is not plane.position
    assert (reference.v_max, reference.a_max, reference.b_max, reference.t_react) == (
        plane.v_max,
        plane.a_max,
        plane.b_max,
        plane.t_react,
    )
    assert sim.corridors[0].lanes[0].formation.contains(reference)
    check_invariants(sim.registry, sim.missions, sim.corridors)


def test_complete_mission_removes_reference_and_deactivates() -> None:
    sim = simulation()
    plane = aircraft("a")
    mission = start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    complete_mission(sim.registry, sim.missions, plane)

    assert not sim.registry.is_active(plane)
    assert sim.registry.aircraft["a"] is plane  # kept for metrics
    assert "a" not in sim.missions
    assert not sim.corridors[0].lanes[0].formation.contains(mission.reference)
    check_invariants(sim.registry, sim.missions, sim.corridors)


def test_non_cooperative_activation_without_mission() -> None:
    sim = simulation()
    plane = aircraft("free")
    activate(sim.registry, plane, Position(vec(50.0, 5.0)), Velocity(vec(3.0)))
    assert sim.registry.is_active(plane)
    assert reference_count(sim) == 0
    check_invariants(sim.registry, sim.missions, sim.corridors)
    deactivate(sim.registry, sim.missions, plane)
    assert not sim.registry.is_active(plane)


def test_operations_reject_inconsistent_requests() -> None:
    sim = simulation()
    plane = aircraft("a")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    with pytest.raises(ValueError):
        start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    with pytest.raises(ValueError):
        deactivate(sim.registry, sim.missions, plane)
    with pytest.raises(ValueError):
        activate(sim.registry, aircraft("a"), Position(vec(0.0)), Velocity(vec(0.0)))
    with pytest.raises(ValueError):
        complete_mission(sim.registry, sim.missions, aircraft("nobody"))


def test_complete_arrived_uses_longitudinal_progress() -> None:
    sim = simulation(length=1000.0)
    early, late = aircraft("early"), aircraft("late")
    start_mission(sim.registry, sim.missions, early, sim.corridors[0], 990.0)
    start_mission(sim.registry, sim.missions, late, sim.corridors[0], 500.0)
    early.position = Position(vec(1000.0, 30.0))  # lateral offset ignored
    done = complete_arrived(sim.registry, sim.missions)
    assert [m.aircraft.id for m in done] == ["early"]
    assert sim.registry.is_active(late)
    check_invariants(sim.registry, sim.missions, sim.corridors)


@pytest.mark.parametrize("breakage", ["inactive", "orphan_reference", "unregistered"])
def test_invariant_violations_are_detected(breakage: str) -> None:
    sim = simulation()
    plane = aircraft("a")
    mission = start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    if breakage == "inactive":
        sim.registry.active_ids.discard("a")
    elif breakage == "orphan_reference":
        del sim.missions["a"]
    else:
        sim.registry.active_ids.add("ghost")
    with pytest.raises(InvariantViolation):
        check_invariants(sim.registry, sim.missions, sim.corridors)
    assert mission.reference is not None


def reference_count(sim: Simulation) -> int:
    return sum(
        len(lane.formation.references) for c in sim.corridors for lane in c.lanes
    )
