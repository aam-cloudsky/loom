"""The vectorized obstacle index returns what lane_obstacles returns (item SP)."""

import numpy as np

from helpers import aircraft
from loom import Corridor, Position, two_way_corridors
from loom.simulation.obstacles import ObstacleIndex, lane_obstacles


def test_index_matches_lane_obstacles_on_random_states() -> None:
    rng = np.random.default_rng(3)
    lanes = []
    for angle in np.linspace(0.0, np.pi, 7):
        a = np.array([0.0, 0.0, 50.0])
        b = a + 400.0 * np.array([np.cos(angle), np.sin(angle), 0.0])
        for corridor in two_way_corridors(
            Position(a), Position(b), width=10.0, min_speed=5.0, capacity_reserved=0.0
        ):
            lanes += corridor.lanes
    for trial in range(40):
        planes = []
        for k in range(rng.integers(0, 60)):
            plane = aircraft(f"a{k}")
            plane.position = Position(
                np.array([*rng.uniform(-450.0, 450.0, 2), 50.0 + rng.normal(0, 3)])
            )
            planes.append(plane)
        # Some aircraft exactly on a lane boundary: the exact test decides.
        if planes:
            lane = lanes[trial % len(lanes)]
            side = np.cross(lane.direction, [0.0, 0.0, 1.0])
            planes[0].position = Position(
                lane.origin
                + lane.direction * 10.0
                + side * (lane.width / 2 + planes[0].radius)
            )
        members = {p.id for p in planes[::5]}
        index = ObstacleIndex(planes)
        for lane in lanes:
            assert index.obstacles(lane, members) == lane_obstacles(
                lane, planes, members
            )


def test_negative_a_wrong_margin_would_be_caught() -> None:
    # An aircraft just inside the lane edge must be found by both.
    a = np.array([0.0, 0.0, 50.0])
    forward, _ = two_way_corridors(
        Position(a),
        Position(a + np.array([100.0, 0.0, 0.0])),
        width=10.0,
        min_speed=5.0,
        capacity_reserved=0.0,
    )
    lane = forward.lanes[0]
    plane = aircraft("edge")
    side = np.cross(lane.direction, [0.0, 0.0, 1.0])
    plane.position = Position(
        lane.origin
        + lane.direction * 50.0
        + side * (lane.width / 2 + plane.radius - 1e-9)
    )
    assert (
        ObstacleIndex([plane]).obstacles(lane, set())
        == [plane]
        == lane_obstacles(lane, [plane], set())
    )


def test_all_formation_members_matches_formation_members() -> None:
    from loom import Simulation, SimulationConfig
    from loom.simulation.obstacles import all_formation_members, formation_members
    from loom.simulation.scenario import start_mission

    corridors: list[Corridor] = []
    for k in range(3):
        a = np.array([0.0, 100.0 * k, 50.0])
        corridors += two_way_corridors(
            Position(a),
            Position(a + np.array([3000.0, 0.0, 0.0])),
            width=10.0,
            min_speed=5.0,
            capacity_reserved=0.0,
        )
    sim = Simulation(corridors, SimulationConfig())
    n = 0
    for corridor in corridors:
        for j in range(5):
            start_mission(
                sim.registry,
                sim.missions,
                aircraft(f"a{n}"),
                corridor,
                progress=100.0 * j,
            )
            n += 1
    lanes = [lane for corridor in corridors for lane in corridor.lanes]
    owners = {id(m.reference): i for i, m in sim.missions.items()}
    every = all_formation_members(lanes, owners)
    for lane in lanes:
        assert every[id(lane)] == formation_members(lane, sim.missions)
