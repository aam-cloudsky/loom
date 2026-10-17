"""Consumer test: use Loom only through its public API (``import loom``).

An external experiment repository builds and runs a world exactly like this.
If the public API drifts, this test fails (lesson from SkyWeaver, where
examples drifted from the core API).
"""

import math

import numpy as np

import loom


def test_build_and_run_a_world_through_the_public_api() -> None:
    a_max = 9.80665 * math.tan(math.radians(30.0))
    lane = loom.Lane(
        origin=loom.Position(np.zeros(3)),
        destiny=loom.Position(np.array([1500.0, 0.0, 0.0])),
        width=50.0,
        min_speed=loom.Speed(5.0),
        capacity_reserved=0.2,
        formation=loom.Formation(),
        operating_speed=loom.Speed(15.0),
    )
    corridor = loom.Corridor(
        origin=loom.Position(np.zeros(3)),
        destination=loom.Position(np.array([1500.0, 0.0, 0.0])),
        lanes=[lane],
    )
    sim = loom.Simulation(
        corridors=[corridor], config=loom.SimulationConfig(check_invariants=True)
    )
    plane = loom.Aircraft(
        id="uav-1",
        pilot=loom.CompliantPilot(),
        radius=2.08,
        v_max=20.0,
        a_max=a_max,
        b_max=a_max,
        j_max=20.0,
        position=loom.Position(np.zeros(3)),
        velocity=loom.Velocity(np.zeros(3)),
        acceleration=loom.Acceleration(np.zeros(3)),
        t_react=1.0,
    )
    mission = loom.start_mission(sim.registry, sim.missions, plane, corridor)
    assert loom.reference_of(sim.missions, plane) is mission.reference
    assert loom.lane_of(mission) is lane

    completed = loom.run(sim, duration=150.0)

    assert completed == [mission]
    assert not sim.registry.is_active(plane)
    loom.check_invariants(sim.registry, sim.missions, sim.corridors)


def test_public_api_names_are_importable() -> None:
    for name in loom.__all__:
        assert hasattr(loom, name), name
