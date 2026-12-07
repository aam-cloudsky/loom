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
    assert sim.corridors[0].lanes[0].formation.contains(mission.reference)


def reference_count(sim: Simulation) -> int:
    return sum(
        len(lane.formation.references) for c in sim.corridors for lane in c.lanes
    )


def test_deactivated_aircraft_cannot_be_reactivated() -> None:
    sim = simulation()
    plane = aircraft("a")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    complete_mission(sim.registry, sim.missions, plane)
    with pytest.raises(ValueError, match="already registered"):
        start_mission(sim.registry, sim.missions, plane, sim.corridors[0])


def test_reuse_is_explicit_and_only_for_an_inactive_aircraft() -> None:
    sim = simulation()
    plane = aircraft("a")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    with pytest.raises(ValueError, match="already registered"):
        activate(
            sim.registry,
            plane,
            Position(vec(0.0)),
            Velocity(vec(0.0)),
            reuse_aircraft=True,
        )
    complete_mission(sim.registry, sim.missions, plane)
    mission = start_mission(
        sim.registry, sim.missions, plane, sim.corridors[0], reuse_aircraft=True
    )
    assert mission.aircraft is plane
    assert sim.registry.is_active(plane)
    assert sim.registry.aircraft["a"] is plane
    other = aircraft("a")
    complete_mission(sim.registry, sim.missions, plane)
    with pytest.raises(ValueError, match="Another aircraft"):
        start_mission(
            sim.registry, sim.missions, other, sim.corridors[0], reuse_aircraft=True
        )


def test_activate_is_atomic_on_invalid_input() -> None:
    sim = simulation()
    plane = aircraft("a", vec(7.0))
    with pytest.raises(ValueError):
        activate(
            sim.registry, plane, Position(vec(1.0)), Velocity(np.array([1.0, 2.0]))
        )
    with pytest.raises(ValueError):
        activate(sim.registry, plane, Position(vec(np.nan)), Velocity(vec(0.0)))
    assert np.array_equal(plane.position, vec(7.0))
    assert "a" not in sim.registry.aircraft


@pytest.mark.parametrize(
    ("progress", "speed"), [(-10.0, 5.0), (2000.0, 5.0), (10.0, -1.0)]
)
def test_start_mission_rejects_invalid_initial_state(
    progress: float, speed: float
) -> None:
    sim = simulation()
    with pytest.raises(ValueError):
        start_mission(
            sim.registry, sim.missions, aircraft("a"), sim.corridors[0], progress, speed
        )
    assert sim.missions == {} and sim.registry.aircraft == {}


def test_complete_mission_requires_the_same_aircraft_object() -> None:
    sim = simulation()
    start_mission(sim.registry, sim.missions, aircraft("a"), sim.corridors[0])
    with pytest.raises(ValueError):
        complete_mission(sim.registry, sim.missions, aircraft("a"))


def test_invariants_catch_a_reference_held_twice() -> None:
    sim = simulation()
    mission = start_mission(sim.registry, sim.missions, aircraft("a"), sim.corridors[0])
    sim.corridors[0].lanes[0].formation.at_destination.append(mission.reference)
    with pytest.raises(InvariantViolation):
        check_invariants(sim.registry, sim.missions, sim.corridors)


def test_invariants_catch_a_corridor_outside_the_simulation() -> None:
    sim = simulation()
    other = simulation()
    start_mission(sim.registry, sim.missions, aircraft("a"), other.corridors[0])
    with pytest.raises(InvariantViolation):
        check_invariants(sim.registry, sim.missions, sim.corridors)


def test_invariants_catch_a_mismatched_registry_key() -> None:
    sim = simulation()
    sim.registry.aircraft["b"] = aircraft("a")
    with pytest.raises(InvariantViolation):
        check_invariants(sim.registry, sim.missions, sim.corridors)


# --- B1: coincident references are rejected ---------------------------------


def _floor() -> float:
    """slot(v_min) of the default helper aircraft on the helper lane."""

    from helpers import A_MAX

    return 2 * 2.08 + 5.0 * 1.0 + 25.0 / (2.0 * A_MAX)


def test_start_mission_rejects_a_reference_at_the_same_progress() -> None:
    sim = simulation()
    start_mission(sim.registry, sim.missions, aircraft("a"), sim.corridors[0], 100.0)
    second = aircraft("b")
    with pytest.raises(ValueError, match="closer than slot"):
        start_mission(sim.registry, sim.missions, second, sim.corridors[0], 100.0)
    assert "b" not in sim.missions
    assert "b" not in sim.registry.aircraft  # atomic: nothing changed


def test_start_mission_rejects_inside_the_floor_ahead_and_behind() -> None:
    sim = simulation()
    start_mission(sim.registry, sim.missions, aircraft("a"), sim.corridors[0], 100.0)
    floor = _floor()
    for name, progress in (
        ("ahead", 100.0 + floor - 1e-6),
        ("behind", 100.0 - floor + 1e-6),
    ):
        with pytest.raises(ValueError, match="closer than slot"):
            start_mission(
                sim.registry, sim.missions, aircraft(name), sim.corridors[0], progress
            )


def test_start_mission_accepts_exactly_the_floor() -> None:
    sim = simulation()
    start_mission(sim.registry, sim.missions, aircraft("a"), sim.corridors[0], 100.0)
    floor = _floor()
    start_mission(
        sim.registry, sim.missions, aircraft("b"), sim.corridors[0], 100.0 + floor
    )
    start_mission(
        sim.registry, sim.missions, aircraft("c"), sim.corridors[0], 100.0 - floor
    )
    assert {"a", "b", "c"} <= set(sim.missions)


def test_floor_uses_the_follower_reaction_and_braking() -> None:
    """The follower's t_react and b_max set the floor, ahead and behind."""

    from helpers import A_MAX

    sim = simulation()
    start_mission(sim.registry, sim.missions, aircraft("lead"), sim.corridors[0], 100.0)
    default_floor = _floor()
    slow = aircraft("slow")
    slow.t_react = 3.0  # floor 2r + 3 v_min + v_min^2 / 2b = 21.37 m behind
    with pytest.raises(ValueError, match="closer than slot"):
        start_mission(
            sim.registry, sim.missions, slow, sim.corridors[0], 100.0 - default_floor
        )
    ahead = aircraft("ahead")
    ahead.t_react = 3.0  # ahead: the existing aircraft follows, its floor holds
    start_mission(
        sim.registry, sim.missions, ahead, sim.corridors[0], 100.0 + default_floor
    )
    assert default_floor < 2 * 2.08 + 3.0 * 5.0 + 25.0 / (2.0 * A_MAX)
