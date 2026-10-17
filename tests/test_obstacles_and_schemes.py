"""Derived obstacles (FR-S5), infeasible separation (FR-R5), update schemes."""

import numpy as np
import pytest

from helpers import A_MAX, aircraft, corridor, simulation, vec
from loom import (
    Acceleration,
    Aircraft,
    Neighborhood,
    Position,
    ReferenceParticle,
    SimulationConfig,
    Time,
    Velocity,
    activate,
    decision_interval,
    lane_obstacles,
    occupies,
    start_mission,
)
from loom.nodes.reference_motion import flow as reference_motion
from loom.nodes.reference_motion.lane_dynamics import LaneDynamics
from loom.simulation.obstacles import formation_members

DT = Time(1.0 / 240.0)


class HoverPilot:
    """Non-compliant pilot holding still."""

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        return Acceleration(np.zeros(3))


def test_occupancy_uses_the_aircraft_volume() -> None:
    lane = corridor().lanes[0]  # width 50 m
    inside = aircraft("in", vec(100.0, 25.0 + 2.0))  # centre outside, body inside
    outside = aircraft("out", vec(100.0, 25.0 + 2.2))
    behind = aircraft("behind", vec(-5.0))
    assert occupies(lane, inside)
    assert not occupies(lane, outside)
    assert not occupies(lane, behind)


def test_formation_members_are_not_obstacles_of_their_lane() -> None:
    sim = simulation()
    guided = aircraft("guided")
    start_mission(sim.registry, sim.missions, guided, sim.corridors[0], 100.0, 10.0)
    free = aircraft("free")
    activate(sim.registry, free, Position(vec(300.0)), Velocity(vec(0.0)))
    lane = sim.corridors[0].lanes[0]
    members = formation_members(lane, sim.missions)
    assert members == {"guided"}
    assert lane_obstacles(lane, sim.registry.active(), members) == [free]


def test_a_hovering_aircraft_becomes_the_leader_of_a_reference() -> None:
    sim = simulation()
    guided = aircraft("guided")
    mission = start_mission(
        sim.registry, sim.missions, guided, sim.corridors[0], 100.0, 15.0
    )
    free_lane_reference = mission.reference.velocity.copy()
    obstacle = aircraft("free", pilot=HoverPilot())
    activate(sim.registry, obstacle, Position(vec(160.0)), Velocity(vec(0.0)))
    for _ in range(15):
        decision_interval(sim)
    assert np.linalg.norm(mission.reference.velocity) < np.linalg.norm(
        free_lane_reference
    )
    assert np.array_equal(obstacle.position, vec(160.0))  # never moved by references


def test_an_obstacle_appearing_at_the_reference_freezes_it() -> None:
    """S11/S14: never advance inside the floor; never pass the leader."""

    lane = corridor().lanes[0]
    reference = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(15.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    lane.formation.in_transit.append(reference)
    obstacle = aircraft("free", vec(100.01))
    reference_motion.advance(lane, [obstacle], DT)
    assert np.array_equal(reference.position, vec(100.0))
    assert np.array_equal(reference.velocity, vec(0.0))


def test_ballistic_update_stops_without_negative_speed() -> None:
    lane = corridor().lanes[0]
    reference = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(0.01)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    position, velocity = LaneDynamics._integrate_ballistic(
        particle=reference,
        lane=lane,
        position=100.0,
        speed=0.01,
        acceleration=-5.0,
        dt=Time(0.1),
    )
    assert velocity[0] == 0.0
    assert position[0] == pytest.approx(100.0 + 0.01**2 / (2 * 5.0))


def test_ballistic_update_matches_constant_acceleration_kinematics() -> None:
    lane = corridor().lanes[0]
    reference = ReferenceParticle(
        Position(vec(0.0)), Velocity(vec(10.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    position, velocity = LaneDynamics._integrate_ballistic(
        particle=reference,
        lane=lane,
        position=0.0,
        speed=10.0,
        acceleration=2.0,
        dt=Time(0.5),
    )
    assert position[0] == pytest.approx(10.0 * 0.5 + 0.5 * 2.0 * 0.25)
    assert velocity[0] == pytest.approx(11.0)


def test_reference_update_scheme_is_validated() -> None:
    with pytest.raises(ValueError):
        SimulationConfig(reference_update="rk4")
    assert (
        SimulationConfig(reference_update="ballistic").reference_update == "ballistic"
    )
