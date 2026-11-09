"""Piloting, aircraft motion and reference motion."""

import numpy as np
import pytest

from helpers import A_MAX, aircraft, corridor, simulation, vec
from loom import (
    Acceleration,
    Aircraft,
    Mission,
    Neighborhood,
    Position,
    ReferenceParticle,
    Simulation,
    Time,
    Velocity,
    activate,
    start_mission,
)
from loom.nodes.aircraft_motion import flow as aircraft_motion
from loom.nodes.piloting import flow as piloting
from loom.nodes.reference_motion import flow as reference_motion
from loom.nodes.reference_motion.lane_dynamics import LaneDynamics

DT = Time(1.0 / 240.0)


class ConstantPilot:
    """Non-compliant pilot: ignores references, commands a constant vector."""

    def __init__(self, command: np.ndarray) -> None:
        self.command = command
        self.seen: list[ReferenceParticle | None] = []

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        self.seen.append(reference)
        return Acceleration(self.command.copy())


def convoy_simulation() -> tuple[Simulation, list[Aircraft]]:
    sim = simulation()
    planes = [aircraft(f"a{i}") for i in range(3)]
    for i, plane in enumerate(planes):
        start_mission(
            sim.registry, sim.missions, plane, sim.corridors[0], 400.0 - 60 * i, 14.0
        )
    return sim, planes


def test_decide_writes_only_commands() -> None:
    sim, planes = convoy_simulation()
    before = [(p.position.copy(), p.velocity.copy()) for p in planes]
    refs = [m.reference.position.copy() for m in sim.missions.values()]
    active = sim.registry.active()
    piloting.decide(active, sim.missions, Neighborhood(active))
    for (p0, v0), plane in zip(before, planes, strict=True):
        assert np.array_equal(p0, plane.position) and np.array_equal(v0, plane.velocity)
        assert plane.command is not None
    for r0, mission in zip(refs, sim.missions.values(), strict=True):
        assert np.array_equal(r0, mission.reference.position)


def test_non_compliant_pilot_receives_no_reference_and_moves() -> None:
    sim = simulation()
    pilot = ConstantPilot(vec(0.0, -3.0))
    rider = aircraft("free", pilot=pilot)
    activate(sim.registry, rider, Position(vec(900.0, 60.0)), Velocity(vec(0.0)))
    active = sim.registry.active()
    piloting.decide(active, sim.missions, Neighborhood(active))
    for _ in range(240):
        aircraft_motion.advance(active, DT)
    assert pilot.seen == [None]
    assert rider.position[1] < 60.0
    assert np.linalg.norm(rider.acceleration) <= rider.a_max + 1e-12


def test_compliant_pilot_without_reference_is_an_error() -> None:
    plane = aircraft("a")
    with pytest.raises(ValueError, match="no reference"):
        plane.pilot(plane, None, Neighborhood([plane]))


def test_missing_held_command_is_an_error() -> None:
    with pytest.raises(RuntimeError, match="No held command"):
        aircraft_motion.advance([aircraft("a")], DT)


def test_motion_is_independent_of_aircraft_order() -> None:
    results = []
    for order in ([0, 1, 2], [2, 1, 0], [1, 2, 0]):
        sim, planes = convoy_simulation()
        everyone = [planes[i] for i in order]
        for k in range(160):
            if k % 16 == 0:
                piloting.decide(everyone, sim.missions, Neighborhood(planes))
            aircraft_motion.advance(everyone, DT)
        results.append([(p.position.copy(), p.velocity.copy()) for p in planes])
    for other in results[1:]:
        for (p, v), (q, w) in zip(results[0], other, strict=True):
            assert np.array_equal(p, q) and np.array_equal(v, w)


def test_compliant_pilots_repel_a_neighbor_ahead() -> None:
    def command(with_neighbor: bool) -> np.ndarray:
        sim = simulation()
        plane = aircraft("a")
        start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 1000.0, 15.0)
        if with_neighbor:
            other = aircraft("z", pilot=ConstantPilot(vec(0.0)))
            activate(
                sim.registry, other, Position(vec(1020.0, 1.0)), Velocity(vec(0.0))
            )
        active = sim.registry.active()
        piloting.decide(active, sim.missions, Neighborhood(active))
        assert plane.command is not None
        return np.asarray(plane.command)

    assert (command(True) - command(False))[0] < -1.0


def test_obstacle_is_a_leader_and_is_not_moved() -> None:
    c = corridor()
    lane = c.lanes[0]
    reference = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(15.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    lane.formation.in_transit.append(reference)
    obstacle = aircraft("obstacle", vec(200.0), vec(0.0))
    before = obstacle.position.copy()
    free = ReferenceParticle(
        Position(vec(100.0)), Velocity(vec(15.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    free_lane = corridor().lanes[0]
    free_lane.formation.in_transit.append(free)
    for _ in range(240):
        reference_motion.advance(lane, [obstacle], DT)
        reference_motion.advance(free_lane, [], DT)
    assert np.array_equal(obstacle.position, before)
    assert reference.velocity[0] < free.velocity[0]


def test_lane_operating_speed_caps_reference_speed() -> None:
    reference = ReferenceParticle(
        Position(vec(1000.0)), Velocity(vec(15.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    capped = corridor(cruise=15.0).lanes[0]
    assert (
        LaneDynamics._reference_speed(particle=reference, lane=capped, position=1000.0)
        == 15.0
    )
    uncapped = corridor(cruise=1e9).lanes[0]
    assert (
        LaneDynamics._reference_speed(
            particle=reference, lane=uncapped, position=1000.0
        )
        == 20.0
    )


def test_reference_reaching_destination_is_held() -> None:
    c = corridor(length=200.0)
    lane = c.lanes[0]
    reference = ReferenceParticle(
        Position(vec(199.0)), Velocity(vec(5.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )
    lane.formation.in_transit.append(reference)
    for _ in range(240):
        reference_motion.advance(lane, [], DT)
    assert lane.formation.at_destination == [reference]
    assert np.array_equal(reference.position, vec(200.0))
    assert np.array_equal(reference.velocity, vec(5.0))


def test_neighborhood_matches_brute_force() -> None:
    rng = np.random.default_rng(1)
    for _ in range(50):
        planes = [
            aircraft(str(i), rng.uniform(-200, 200, 3))
            for i in range(int(rng.integers(2, 30)))
        ]
        nb = Neighborhood(planes)
        for p in planes:
            d = float(rng.uniform(0, 150))
            expected = {
                q.id
                for q in planes
                if q is not p
                and np.linalg.norm(p.position - q.position) - p.radius - q.radius <= d
            }
            assert {q.id for q in nb.nearby(d, p)} == expected


def test_empty_neighborhood() -> None:
    assert Neighborhood([]).nearby(100.0, aircraft("a")) == []


def test_mission_links_without_pointers() -> None:
    sim, _ = convoy_simulation()
    mission = sim.missions["a0"]
    assert isinstance(mission, Mission)
    assert not hasattr(mission.reference, "aircraft")
