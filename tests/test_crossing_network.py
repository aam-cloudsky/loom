"""D4b: two corridors crossing at right angles in one simulation.

AB runs east and CD runs north; their reference lines cross at (120, 0).
Each is a two-way corridor of adjacent lanes of 10 m (D2-ADJ). The fixture
inputs (lengths, reserve 0.2, the dispatch offsets) are verification inputs,
not study values.
"""

import numpy as np
import pytest

from helpers import aircraft, lane, vec
from loom import Corridor, Position, Simulation, SimulationConfig, two_way_corridors
from loom.experiments.network import Leg, NetworkEvent, NetworkScene, Package
from loom.simulation.obstacles import occupies

PORTS = {"A": (0.0, 0.0), "B": (240.0, 0.0), "C": (120.0, -120.0), "D": (120.0, 120.0)}
AB, CD = ("A", "B"), ("C", "D")
CRUISE = 15.0


def crossing_scene() -> NetworkScene:
    template = lane(length=240.0, cruise=CRUISE)
    corridors: dict[Leg, Corridor] = {}
    for start, end in (AB, CD):
        forward, backward = two_way_corridors(
            Position(vec(*PORTS[start])),
            Position(vec(*PORTS[end])),
            width=10.0,
            min_speed=template.min_speed,
            capacity_reserved=0.2,
            operating_speed=template.operating_speed,
        )
        corridors[start, end] = forward
        corridors[end, start] = backward
    simulation = Simulation(
        list(corridors.values()),
        SimulationConfig(check_invariants=True),
    )
    return NetworkScene(simulation, corridors)


def check_balance(network: NetworkScene) -> None:
    c = network.counts
    assert c.released == c.waiting + c.in_flight + c.delivered + c.lost


def run_crossing(
    offset: int, with_cd: bool = True
) -> tuple[NetworkScene, list[NetworkEvent], dict[str, float]]:
    """Dispatch c1 on CD and, ``offset`` decisions later, a1 on AB.

    A negative offset dispatches a1 first. Returns the scene, its events, and
    the lowest speed of a1 while c1 is inside the volume of the AB lane and
    after it (keys ``during`` and ``after``).
    """

    network = crossing_scene()
    network.add_aircraft(AB, aircraft("a1"))
    if with_cd:
        network.add_aircraft(CD, aircraft("c1"))
    feeds = [("p2", CD), ("p1", AB)] if offset >= 0 else [("p1", AB), ("p2", CD)]
    if not with_cd:
        feeds = [("p1", AB)]
    network.feed(Package(feeds[0][0], feeds[0][1]))
    for _ in range(abs(offset)):
        network.step()
    for name, leg in feeds[1:]:
        network.feed(Package(name, leg))
    ab_lane = network.corridors[AB].lanes[0]
    lowest = {"during": np.inf, "after": np.inf}
    seen_inside = False
    expected = len(feeds)
    for _ in range(1_500):
        network.step()
        check_balance(network)
        registry = network.simulation.registry
        if "a1" in registry.active_ids:
            speed = float(np.linalg.norm(registry.aircraft["a1"].velocity))
            inside = "c1" in registry.active_ids and occupies(
                ab_lane, registry.aircraft["c1"]
            )
            seen_inside = seen_inside or inside
            if inside:
                lowest["during"] = min(lowest["during"], speed)
            elif seen_inside:
                lowest["after"] = min(lowest["after"], speed)
        counts = network.counts
        if counts.delivered + counts.lost == expected:
            break
    return network, network.events, lowest


def arrival(events: list[NetworkEvent], aircraft_id: str) -> int:
    return next(
        e.tick for e in events if e.kind == "arrived" and e.aircraft_id == aircraft_id
    )


def test_ab_yields_to_a_cd_aircraft_and_resumes() -> None:
    """F1. c1 enters first; a1 slows while c1 is in its lane, then arrives.

    Written before the run: no contact and no loss; a1 slower than its cruise
    while c1 is inside the AB lane; a1 arrives at B later than when it flies
    alone; c1 delivers too.
    """

    network, events, lowest = run_crossing(4)
    _, alone_events, _ = run_crossing(0, with_cd=False)
    assert not network.simulation.collisions
    assert network.counts.delivered == 2 and network.counts.lost == 0
    assert lowest["during"] < CRUISE
    assert arrival(events, "a1") > arrival(alone_events, "a1")
    # Resumes: a1 completes its leg after the slowdown.
    assert min(lowest.values()) < 0.5 * CRUISE


def test_simultaneous_arrival_at_the_crossing_is_a_contact_and_a_loss() -> None:
    """F2. a1 leaves 10 decisions before c1; both reach the crossing together.

    Each enters the volume of the other's lane at the same boundary, too late
    to stop: one contact, both aircraft lost at the next boundary, both
    packages lost, the balance held throughout.
    """

    network, events, _ = run_crossing(-10)
    (collision,) = network.simulation.collisions
    assert (collision.first, collision.second) == ("a1", "c1")
    assert collision.clearance < 0.0
    assert network.simulation.registry.lost_ids == {"a1", "c1"}
    assert network.counts.lost == 2 and network.counts.delivered == 0
    lost = [(e.kind, e.leg, e.package_id) for e in events if e.kind == "lost"]
    assert sorted(lost) == [("lost", AB, "p1"), ("lost", CD, "p2")]


@pytest.mark.parametrize("offset", [4, -10], ids=["yield", "contact"])
def test_crossing_traces_repeat(offset: int) -> None:
    _, first, _ = run_crossing(offset)
    _, second, _ = run_crossing(offset)
    assert first == second
