"""Independent geometric and set membership checks for SP."""

import math
import re
from pathlib import Path

import numpy as np
import pytest

from helpers import aircraft, corridor, lane, vec
from loom import Simulation, SimulationConfig, run, start_mission
from loom.simulation.obstacles import (
    ObstacleIndex,
    all_formation_members,
    formation_members,
    lane_obstacles,
)
from test_landing import converging


def test_defaults_and_examples():
    c = SimulationConfig()
    assert (c.engine, c.physics_dt, c.substeps) == ("python", 1 / 60, 4)
    files = list((Path(__file__).resolve().parents[2] / "examples").rglob("*.yaml"))
    assert files
    for path in files:
        assert re.search(r"(?m)^\s*physics_dt:\s*1/240\b", path.read_text()), path


@pytest.mark.parametrize("engine", ["python", "rust"])
@pytest.mark.parametrize(
    ("gap", "side", "lands"), [(4.15, 0, True), (4.17, 0, False), (0, 50, True)]
)
def test_first_step(engine, gap, side, lands):
    route = corridor(100)
    sim = Simulation([route], SimulationConfig(engine=engine))
    a = aircraft("a")
    start_mission(sim.registry, sim.missions, a, route, 0.0, 0.0)
    # At 6 m/s the first step advances 10 cm.
    a.position = vec(100 - gap - 0.1, side)
    a.velocity = vec(6)
    a.command = vec(0)
    seen = []

    def observe(s):
        seen.append(a.id in s._landed)
        if lands:
            assert not ObstacleIndex(s.registry.active()).obstacles(
                route.lanes[0], {"visitor"}
            )
            if len(seen) == 1:
                other = aircraft("visitor", a.position)
                other.command = vec(0)
                s.registry.aircraft[other.id] = other
                s.registry.active_ids.add(other.id)

    sim.step(observe)
    assert seen[0] is lands
    if lands:
        assert all(seen) and sim.registry.active_ids == {"visitor"}
        assert not sim.collisions


@pytest.mark.parametrize("engine", ["python", "rust"])
def test_contact_precedes_arrival(engine):
    route = corridor(100)
    sim = Simulation([route], SimulationConfig(engine=engine))
    a = aircraft("a")
    start_mission(sim.registry, sim.missions, a, route, 0.0, 0.0)
    a.position = vec(95.6)
    a.velocity = vec(6)
    a.command = vec(0)
    b = aircraft("b", vec(96))
    b.command = vec(0)
    sim.registry.aircraft[b.id] = b
    sim.registry.active_ids.add(b.id)
    sim.step()
    assert a.position[0] > 95.84 and sim._doomed == {"a", "b"}
    assert not sim._landed and len(sim.collisions) == 1


def test_negative_landing():
    sim = converging(False)
    run(sim, duration=120.0)
    assert len(sim.collisions) == 1


def test_boundary_and_roundoff():
    road = lane(100)
    road.width = 11.84
    reach = 8.0
    points = [vec(0), vec(100), vec(50, reach), vec(50, 0, -reach), vec(50, 0, reach)]
    points.extend(
        vec(50, reach * math.cos(i / 100), reach * math.sin(i / 100))
        for i in range(500)
    )
    bodies = [aircraft(str(i), p) for i, p in enumerate(points)]
    expected = lane_obstacles(road, bodies, set())
    assert [a.id for a in expected[:5]] == list("01234")
    assert ObstacleIndex(bodies).obstacles(road, set()) == expected
    assert ObstacleIndex([]).obstacles(road, set()) == []


def test_random_geometry_and_members():
    for seed in range(220, 440):
        rng = np.random.default_rng(seed)
        route = corridor(100)
        road = route.lanes[0]
        sim = Simulation([route])
        for i in range(4):
            start_mission(
                sim.registry, sim.missions, aircraft(str(i)), route, float(i * 20), 0.0
            )
        form = road.formation
        form.at_destination.append(form.in_transit.pop())
        detached = form.in_transit.pop()
        owners = {id(m.reference): k for k, m in sim.missions.items()}
        expected = set(sim.missions) - {owners[id(detached)]}
        empty = lane()
        groups = all_formation_members([road, empty], owners)
        assert groups[id(road)] == formation_members(road, sim.missions) == expected
        assert groups[id(empty)] == set()
        bodies = [
            aircraft(str(i), p)
            for i, p in enumerate(rng.uniform([-5, -30, -30], [105, 30, 30], (25, 3)))
        ]
        rng.shuffle(bodies)
        selected = [
            a
            for a in bodies
            if a.id not in expected
            and 0 <= a.position[0] <= 100
            and math.hypot(*a.position[1:]) <= 25 + a.radius
        ]
        assert ObstacleIndex(bodies).obstacles(road, expected) == selected
        assert lane_obstacles(road, bodies, expected) == selected
