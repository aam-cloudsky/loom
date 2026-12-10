"""Landing at a droneport (D-25).

An aircraft that has flown the whole corridor (s >= L), or whose centre comes
within one aircraft size (2r) of the destination point, is absorbed in that
physics step.

Two lanes of different corridors that end at the same droneport, each with one
aircraft arriving at the same moment: with landing, no contact is recorded; with
the older completion at the decision boundary only, the two aircraft touch at
the droneport.
"""

from helpers import aircraft, vec
from loom import (
    Corridor,
    Formation,
    Lane,
    Position,
    Simulation,
    SimulationConfig,
    Speed,
    run,
    start_mission,
)


def lane_between(a, b, cruise=15.0) -> Lane:
    return Lane(
        origin=Position(a),
        destiny=Position(b),
        width=10.0,
        min_speed=Speed(5.0),
        capacity_reserved=0.2,
        formation=Formation(),
        operating_speed=Speed(cruise),
    )


def converging(landing: bool) -> Simulation:
    port = vec(0.0, 0.0)
    west, south = vec(-600.0, 0.0), vec(0.0, -600.0)
    corridors = [
        Corridor(
            origin=Position(west),
            destination=Position(port),
            lanes=[lane_between(west, port)],
        ),
        Corridor(
            origin=Position(south),
            destination=Position(port),
            lanes=[lane_between(south, port)],
        ),
    ]
    sim = Simulation(
        corridors=corridors,
        config=SimulationConfig(check_invariants=True, landing=landing),
    )
    start_mission(
        sim.registry, sim.missions, aircraft("w", position=west), corridors[0], 0.0, 0.0
    )
    start_mission(
        sim.registry,
        sim.missions,
        aircraft("s", position=south),
        corridors[1],
        0.0,
        0.0,
    )
    return sim


def test_two_aircraft_landing_at_one_droneport_do_not_touch() -> None:
    sim = converging(landing=True)
    completed = run(sim, duration=120.0)
    assert sorted(m.aircraft.id for m in completed) == ["s", "w"]
    assert sim.collisions == []
    assert not sim.registry.active_ids


def test_without_landing_the_same_arrivals_touch_at_the_droneport() -> None:
    """Negative check: completion at the boundary leaves both in the air at the port."""
    sim = converging(landing=False)
    run(sim, duration=120.0)
    assert len(sim.collisions) == 1
    assert {sim.collisions[0].first, sim.collisions[0].second} == {"s", "w"}


def test_landing_happens_within_one_aircraft_size_of_the_port() -> None:
    sim = converging(landing=True)
    seen = {}

    def observe(s: Simulation) -> None:
        for a in s.registry.aircraft.values():
            if a.id not in s.registry.active_ids and a.id not in seen:
                d = float(((a.position - vec(0.0, 0.0)) ** 2).sum() ** 0.5)
                seen[a.id] = d

    from loom import decision_interval

    while sim.time < 120.0 and len(seen) < 2:
        decision_interval(sim, on_physics_step=observe)
    assert set(seen) == {"s", "w"}
    for d in seen.values():
        assert d <= 2.0 * 2.08 + 1e-9
