"""Separation slot, lane capacity and the stopping behavior (S6-S14)."""

import math

import numpy as np
import pytest

from helpers import A_MAX, aircraft, corridor, simulation, vec
from loom import (
    Acceleration,
    Aircraft,
    AircraftProfile,
    Neighborhood,
    Position,
    ReferenceParticle,
    Time,
    Velocity,
    activate,
    lane_capacity,
    run,
    slot,
    speed_for_slot,
    start_mission,
)
from loom.nodes.reference_motion import flow as reference_motion

DT = Time(1.0 / 240.0)
R = 2.08
PROFILE = AircraftProfile(
    radius=R, v_max=20.0, a_max=A_MAX, b_max=A_MAX, j_max=20.0, t_react=1.0
)
FLOOR = 2 * R + 5.0 + 25.0 / (2.0 * A_MAX)  # slot(v_min), 11.3676 m


def test_slot_has_bodies_reaction_braking_and_a_floor() -> None:
    assert slot(10.0, 5.0, 1.0, 5.0, 1.0, 2.0) == pytest.approx(3.0 + 10.0 + 10.0)
    assert slot(0.0, 5.0, 1.0, A_MAX, R, R) == pytest.approx(FLOOR)
    assert slot(3.0, 5.0, 1.0, A_MAX, R, R) == slot(5.0, 5.0, 1.0, A_MAX, R, R)


@pytest.mark.parametrize("speed", [0.0, 5.0, 6.6, 12.0, 20.0])
def test_speed_for_slot_inverts_the_slot(speed: float) -> None:
    spacing = slot(speed, 0.0, 1.0, A_MAX, R, R)
    assert speed_for_slot(spacing, 1.0, A_MAX, R, R) == pytest.approx(speed, abs=1e-9)


def test_lane_capacity_counts_slots_and_derives_the_operating_speed() -> None:
    cap = lane_capacity(500.0, 5.0, 0.2, PROFILE)
    assert cap.max_aircraft == math.floor(500.0 / FLOOR) == 43
    assert cap.available_aircraft == math.floor(0.8 * 43) == 34
    assert cap.spacing == pytest.approx(500.0 / 34)
    # independent numeric solve of slot(v) = spacing (bisection)
    lo, hi = 0.0, 20.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if slot(mid, 0.0, 1.0, A_MAX, R, R) < cap.spacing:
            lo = mid
        else:
            hi = mid
    assert cap.operating_speed == pytest.approx(lo, abs=1e-9)
    assert cap.headway == pytest.approx(cap.spacing / cap.operating_speed)


def test_operating_speed_is_capped_and_floored() -> None:
    assert lane_capacity(500.0, 5.0, 0.8, PROFILE).operating_speed == 20.0
    assert lane_capacity(500.0, 5.0, 0.0, PROFILE).operating_speed >= 5.0


@pytest.mark.parametrize(
    ("length", "reserve", "message"),
    [(10.0, 0.2, "shorter than one slot"), (500.0, 0.99, "no available slot")],
)
def test_lanes_without_an_available_slot_are_rejected(
    length: float, reserve: float, message: str
) -> None:
    with pytest.raises(ValueError, match=message):
        lane_capacity(length, 5.0, reserve, PROFILE)


def approach(
    speed: float, gap: float, scheme: str, seconds: float = 90.0
) -> tuple[float, float, float, float]:
    """Reference behind a stopped aircraft.

    Returns (final gap, min gap, final speed, largest deceleration).
    """

    lane = corridor(cruise=1e9).lanes[0]
    reference = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(speed)), 20.0, A_MAX, A_MAX, 1.0, R
    )
    lane.formation.in_transit.append(reference)
    obstacle = aircraft("obstacle", vec(100.0 + gap))
    smallest, braking = np.inf, 0.0
    for _ in range(round(seconds / DT)):
        before = float(reference.velocity[0])
        reference_motion.advance(lane, [obstacle], DT, scheme)
        braking = max(braking, (before - float(reference.velocity[0])) / DT)
        smallest = min(smallest, obstacle.position[0] - reference.position[0])
    final = obstacle.position[0] - reference.position[0]
    return final, smallest, float(reference.velocity[0]), braking


@pytest.mark.parametrize("scheme", ["semi_implicit_euler", "ballistic"])
@pytest.mark.parametrize("speed", [5.0, 10.0, 15.0, 20.0])
def test_a_reference_stops_at_the_floor_behind_a_stopped_leader(
    scheme: str, speed: float
) -> None:
    gap = 2.0 * (slot(speed, 5.0, 1.0, A_MAX, R, R) + speed**2 / (2.0 * A_MAX))
    final, smallest, final_speed, braking = approach(speed, gap, scheme)
    assert smallest >= FLOOR - 1e-9  # never inside the lane's mandatory minimum
    assert final == pytest.approx(FLOOR, abs=1e-3)
    assert final_speed == pytest.approx(0.0, abs=1e-6)
    assert braking <= A_MAX * (1.0 + 1e-9)  # a real stop: never harder than b_max


@pytest.mark.parametrize("scheme", ["semi_implicit_euler", "ballistic"])
def test_an_obstacle_inside_the_floor_freezes_the_reference(scheme: str) -> None:
    final, smallest, final_speed, _ = approach(10.0, 6.0, scheme, seconds=5.0)
    assert final == pytest.approx(6.0)  # stops and stays where it is
    assert smallest == pytest.approx(6.0)
    assert final_speed == 0.0


def test_the_reference_resumes_when_the_obstacle_leaves() -> None:
    lane = corridor(cruise=1e9).lanes[0]
    reference = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(0.0)), 20.0, A_MAX, A_MAX, 1.0, R
    )
    lane.formation.in_transit.append(reference)
    obstacle = aircraft("obstacle", vec(100.0 + FLOOR))
    for _ in range(240):
        reference_motion.advance(lane, [obstacle], DT)
    assert reference.position[0] == pytest.approx(100.0)
    for _ in range(240):
        reference_motion.advance(lane, [], DT)  # the obstacle has left
    assert reference.velocity[0] > 1.0


class HoverPilot:
    """Non-compliant pilot holding still."""

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        return Acceleration(np.zeros(3))


def test_an_obstacle_appearing_inside_the_floor_is_recorded_once() -> None:
    sim = simulation()
    plane = aircraft("a")
    mission = start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 100.0)
    run(sim, 2.0)
    assert sim.floor_intrusions == []
    x = float(mission.reference.position[0])
    intruder = aircraft("intruder", pilot=HoverPilot())
    activate(sim.registry, intruder, Position(vec(x + 6.0)), Velocity(vec(0.0)))
    run(sim, 2.0)
    assert len(sim.floor_intrusions) == 1  # onset only, not every step
    event = sim.floor_intrusions[0]
    assert (event.aircraft, event.leader) == ("a", "intruder")
    assert event.floor == pytest.approx(FLOOR)
    assert event.gap < event.floor
    assert float(mission.reference.position[0]) == pytest.approx(x, abs=0.2)
    assert float(mission.reference.velocity[0]) == 0.0


def _intrusions_with_obstacle_at(offset: float) -> list[object]:
    """Intrusions of a resting reference at x = 100 m, obstacle at 100 + offset."""

    lane = corridor(cruise=1e9).lanes[0]
    reference = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(0.0)), 20.0, A_MAX, A_MAX, 1.0, R
    )
    lane.formation.in_transit.append(reference)
    obstacle = aircraft("obstacle", vec(100.0 + offset))
    return list(reference_motion.advance(lane, [obstacle], DT))


@pytest.mark.parametrize(
    ("offset", "intrudes"),
    [
        (FLOOR + 0.01, False),  # ahead, outside the floor: the leader, no breach
        (FLOOR - 0.5, True),  # ahead, inside the floor (the leader)
        (0.0, True),  # level: never a leader, still an intrusion (A2)
        (-2.0 * R + 0.01, True),  # behind, bodies overlapping along the axis
        (-2.0 * R - 0.01, False),  # behind, bodies clear
    ],
)
def test_intrusion_is_geometric_not_tied_to_the_leader(
    offset: float, intrudes: bool
) -> None:
    """A2: -(r_i + r_k) < g < slot(v_min) is an intrusion, whoever leads."""

    found = _intrusions_with_obstacle_at(offset)
    assert len(found) == int(intrudes)  # one record, never two for the leader


def test_intrusion_search_matches_brute_force_with_mixed_obstacles() -> None:
    """A2: the bisect window and early exit agree with a direct evaluation."""

    rng = np.random.default_rng(11)
    for _ in range(200):
        lane = corridor(cruise=1e9).lanes[0]
        reference = ReferenceParticle(
            Position(vec(500.0)), Velocity(vec(0.0)), 20.0, A_MAX, A_MAX, 1.0, R
        )
        lane.formation.in_transit.append(reference)
        obstacles = []
        for index in range(int(rng.integers(1, 6))):
            body = aircraft(f"o{index}", vec(500.0 + rng.uniform(-30.0, 40.0)))
            object.__setattr__(body, "radius", float(rng.uniform(0.3, 12.0)))
            obstacles.append(body)
        events = reference_motion.advance(lane, obstacles, DT)
        found = {e.leader.id for e in events if isinstance(e.leader, Aircraft)}
        assert len(found) == len(events)
        reached = float(reference.position[0])  # at rest or frozen: unchanged
        expected = {
            o.id
            for o in obstacles
            if -(R + o.radius)
            < float(o.position[0]) - reached
            < slot(0.0, 5.0, 1.0, A_MAX, R, o.radius) - 1e-6
        }
        assert found == expected


def test_a_level_obstacle_is_recorded_once_and_the_reference_moves_on() -> None:
    sim = simulation()
    plane = aircraft("a")
    mission = start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 100.0)
    run(sim, 2.0)
    x = float(mission.reference.position[0])
    level = aircraft("level", pilot=HoverPilot())
    activate(sim.registry, level, Position(vec(x)), Velocity(vec(0.0)))
    run(sim, 2.0)
    assert [(e.aircraft, e.leader) for e in sim.floor_intrusions] == [("a", "level")]
    assert sim.floor_intrusions[0].gap <= 0.0
    assert float(mission.reference.position[0]) > x  # not its leader: not frozen
