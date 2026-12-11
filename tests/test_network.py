"""Deterministic fixtures for the network dispatch policy."""

from dataclasses import replace

import pytest

from helpers import aircraft, lane, vec
from loom import (
    Corridor,
    NullPilot,
    Position,
    Simulation,
    SimulationConfig,
    TrafficRecorder,
    Velocity,
    activate,
    flight_key,
    two_way_corridors,
)
from loom.experiments.network import (
    Leg,
    NetworkEvent,
    NetworkScene,
    Package,
    PackageCounts,
)
from loom.simulation.admission import EntryScope, entry_clear, lane_has_capacity
from loom.simulation.obstacles import occupies
from loom.simulation.scenario import start_mission

AB = ("A", "B")
BA = ("B", "A")
BC = ("B", "C")
CB = ("C", "B")
PACKAGE = Package("p1", ("A", "B", "C"))


# Width of the lane of the crossing study (D-20).
STUDY_WIDTH = 10.0
PORTS = {"A": 0.0, "B": 120.0, "C": 240.0}


def scene(
    reserve: float = 0.85, width: float = STUDY_WIDTH, entry_scope: EntryScope = "all"
) -> NetworkScene:
    """A and B, B and C joined by two-way corridors of adjacent lanes (D2-ADJ)."""

    template = lane(length=120.0)
    corridors: dict[Leg, Corridor] = {}
    for start, end in (AB, BC):
        forward, backward = two_way_corridors(
            Position(vec(PORTS[start])),
            Position(vec(PORTS[end])),
            width=width,
            min_speed=template.min_speed,
            capacity_reserved=reserve,
            operating_speed=template.operating_speed,
        )
        corridors[start, end] = forward
        corridors[end, start] = backward
    simulation = Simulation(
        list(corridors.values()), SimulationConfig(check_invariants=True)
    )
    return NetworkScene(simulation, corridors, entry_scope=entry_scope)


def hand_placed(offsets: dict[Leg, float]) -> dict[Leg, Corridor]:
    """Corridors whose lanes are placed by hand (the layout before D2-ADJ)."""

    corridors: dict[Leg, Corridor] = {}
    for start, end in (AB, BA, BC, CB):
        x0, x1 = PORTS[start], PORTS[end]
        corridor_lane = replace(
            lane(length=120.0),
            origin=Position(vec(x0, offsets[start, end])),
            destiny=Position(vec(x1, offsets[start, end])),
        )
        corridors[start, end] = Corridor(
            Position(vec(x0)), Position(vec(x1)), [corridor_lane]
        )
    return corridors


def test_scene_pairs_distinct_lanes_on_one_clock() -> None:
    network = scene()
    assert network.ports == ("A", "B", "C")
    assert tuple(network.corridors) == (AB, BA, BC, CB)
    assert network.corridor_pairs == (AB, BC)
    assert len({c.lanes[0] for c in network.corridors.values()}) == 4
    for _ in range(3):
        network.step()
    assert network.simulation.decisions == 3
    assert network.simulation.time == pytest.approx(
        3 * network.simulation.config.decision_dt
    )
    assert PACKAGE.route == ("A", "B", "C")


def occupy(network: NetworkScene, leg: Leg, progress: float = 20.0) -> None:
    """Put a blocker on the lane of ``leg``, ``progress`` m past its entry.

    The blocker takes the only slot of the lane (reserve 0.85) without going
    through admission, so the fixture controls when the lane is full.
    """

    corridor = network.corridors[leg]
    start_mission(
        network.simulation.registry,
        network.simulation.missions,
        aircraft("blocker"),
        corridor,
        progress,
        corridor.lanes[0].min_speed,
    )


def test_package_stays_queued_until_real_admission() -> None:
    network = scene()
    carrier = aircraft("a1")
    network.add_aircraft(AB, carrier)
    occupy(network, AB)
    network.feed(PACKAGE)

    assert not lane_has_capacity(network.corridors[AB].lanes[0], carrier)
    network.step()
    assert network.counts == PackageCounts(1, 1, 0, 0)
    assert [event.kind for event in network.events] == ["queued", "requested"]
    for _ in range(600):
        network.step()
        if network.counts.in_flight:
            break
        assert network.counts == PackageCounts(1, 1, 0, 0)
    assert network.counts == PackageCounts(1, 0, 1, 0)
    assert network.simulation.missions["a1"].aircraft is carrier
    assert network.events[-1].tick > network.events[-2].tick


def test_feed_validates_entire_itinerary_before_release() -> None:
    network = scene()
    with pytest.raises(ValueError, match="Invalid itinerary"):
        network.feed(Package("p1", ("A", "B", "missing")))
    assert network.counts == PackageCounts(0, 0, 0, 0)
    network.feed(PACKAGE)
    with pytest.raises(ValueError, match="already released"):
        network.feed(PACKAGE)
    assert network.counts == PackageCounts(1, 1, 0, 0)


def check_balance(network: NetworkScene) -> None:
    counts = network.counts
    assert counts.released == (
        counts.waiting + counts.in_flight + counts.delivered + counts.lost
    ), (
        network.simulation.decisions,
        counts,
        network.events[-4:],
    )


def test_transfer_uses_intermediate_ports_fleet() -> None:
    network = scene()
    network.add_aircraft(AB, aircraft("a1"))
    network.add_aircraft(BC, aircraft("b1"))
    network.feed(PACKAGE)
    for _ in range(900):
        network.step()
        check_balance(network)
        if network.counts.delivered:
            break
    assert network.counts == PackageCounts(1, 0, 0, 1)
    assert [
        (event.kind, event.leg, event.aircraft_id)
        for event in network.events
        if event.package_id == PACKAGE.id
    ] == [
        ("queued", AB, None),
        ("requested", AB, "a1"),
        ("admitted", AB, "a1"),
        ("arrived", AB, "a1"),
        ("queued", BC, None),
        ("requested", BC, "b1"),
        ("admitted", BC, "b1"),
        ("arrived", BC, "b1"),
        ("delivered", BC, "b1"),
    ]


def test_empty_return_has_priority_over_loaded_departure_on_the_same_leg() -> None:
    network = scene()
    a1 = aircraft("a1")
    b1 = aircraft("b1")
    network.add_aircraft(AB, a1)
    network.add_aircraft(BA, b1)
    network.feed(Package("outbound", AB))
    network.step()
    for _ in range(600):
        if network.corridors[AB].has_arrived(a1.position):
            break
        network.step()
    assert network.corridors[AB].has_arrived(a1.position)

    network.feed(Package("competing", BA))
    network.step()
    # Both aircraft can take BA at this boundary, but only one slot is free.
    assert network.simulation.missions["a1"].aircraft is a1
    assert "b1" not in network.simulation.missions
    assert network.counts == PackageCounts(2, 1, 0, 1)
    assert [
        (event.aircraft_id, event.package_id)
        for event in network.events
        if event.leg == BA and event.kind == "admitted"
    ] == [("a1", None)]

    for _ in range(900):
        network.step()
        check_balance(network)
        if network.counts.delivered == 2 and not network.simulation.missions:
            break
    assert network.counts == PackageCounts(2, 0, 0, 2)
    assert [
        event.aircraft_id for event in network.events if event.kind == "returned"
    ] == ["a1", "b1"]


def run_transfer(block_bc: bool) -> tuple[list[NetworkEvent], int]:
    network = scene()
    a1, b1 = aircraft("a1"), aircraft("b1")
    network.add_aircraft(AB, a1)
    network.add_aircraft(BC, b1)
    network.feed(PACKAGE)
    check_balance(network)
    blocker_added = False
    blocked_boundaries = 0

    for _ in range(1_800):
        if (
            block_bc
            and not blocker_added
            and network.corridors[AB].has_arrived(a1.position)
        ):
            occupy(network, BC)
            blocker_added = True

        network.step()
        check_balance(network)
        if (
            any(event.kind == "queued" and event.leg == BC for event in network.events)
            and network.counts.waiting
        ):
            assert network.counts == PackageCounts(1, 1, 0, 0)
            assert "b1" not in network.simulation.missions
            blocked_boundaries += 1

        if sum(event.kind == "returned" for event in network.events) == 2:
            break

    assert network.counts == PackageCounts(1, 0, 0, 1)
    assert not network.simulation.missions
    assert not network.simulation.registry.active_ids
    assert network.simulation.registry.aircraft["a1"] is a1
    assert network.simulation.registry.aircraft["b1"] is b1
    return network.events, blocked_boundaries


@pytest.mark.parametrize("block_bc", [False, True], ids=["nominal", "controlled-wait"])
def test_complete_network_trace_is_reproducible(block_bc: bool) -> None:
    events, blocked = run_transfer(block_bc)
    assert (events, blocked) == run_transfer(block_bc)

    assert [
        (event.kind, event.leg, event.aircraft_id)
        for event in events
        if event.package_id == PACKAGE.id
    ] == [
        ("queued", AB, None),
        ("requested", AB, "a1"),
        ("admitted", AB, "a1"),
        ("arrived", AB, "a1"),
        ("queued", BC, None),
        ("requested", BC, "b1"),
        ("admitted", BC, "b1"),
        ("arrived", BC, "b1"),
        ("delivered", BC, "b1"),
    ]
    for outbound, homeward, aircraft_id in ((AB, BA, "a1"), (BC, CB, "b1")):
        arrives = next(
            i
            for i, event in enumerate(events)
            if event.kind == "arrived" and event.leg == outbound
        )
        returns = [
            (i, event.kind, event.leg, event.aircraft_id)
            for i, event in enumerate(events)
            if event.package_id is None and event.aircraft_id == aircraft_id
        ]
        assert [(kind, leg, identifier) for _, kind, leg, identifier in returns] == [
            ("requested", homeward, aircraft_id),
            ("admitted", homeward, aircraft_id),
            ("returned", homeward, aircraft_id),
        ]
        request, admit_return, returned = (i for i, *_ in returns)
        assert arrives < request < admit_return < returned

    bc_request = next(e.tick for e in events if e.leg == BC and e.kind == "requested")
    bc_entry = next(e.tick for e in events if e.leg == BC and e.kind == "admitted")
    assert bc_entry - bc_request == blocked
    # Empty returns are admitted first (N14): a1 leaves B on BA before b1
    # enters BC. With adjacent lanes the port is shared, and entry_clear
    # counts every active aircraft near the entry of BC, so b1 waits for a1
    # even in the nominal case; the blocker adds to that wait.
    ba_entry = next(e.tick for e in events if e.leg == BA and e.kind == "admitted")
    assert ba_entry <= bc_entry
    assert blocked > 0


def test_a_full_lane_lengthens_the_wait_at_the_intermediate_port() -> None:
    _, nominal = run_transfer(False)
    _, controlled = run_transfer(True)
    assert controlled > nominal


def test_recorder_counts_every_flight_of_a_reused_aircraft() -> None:
    network = scene()
    network.add_aircraft(AB, aircraft("a1"))
    network.add_aircraft(BC, aircraft("b1"))
    network.feed(PACKAGE)
    recorder = TrafficRecorder(network.simulation)
    for _ in range(1_800):
        network.step()
        recorder.on_interval(network.simulation)
        if sum(event.kind == "returned" for event in network.events) == 2:
            break
    # Arrival and the next admission fall in the same decision interval, so
    # the aircraft never leaves sim.missions between two samples.
    assert sum(event.kind == "admitted" for event in network.events) == 4
    keys = {"a1", flight_key("a1", 2), "b1", flight_key("b1", 2)}
    assert set(recorder.entered) == keys
    assert set(recorder.completed) == keys
    assert recorder.flights == {"a1": 2, "b1": 2}
    assert recorder.completed["a1"] == recorder.entered[flight_key("a1", 2)]
    for key in keys:
        assert recorder.completed[key] > recorder.entered[key]
    assert recorder.summary()["arrivals"] == 4


def test_flight_key_keeps_the_id_of_a_first_flight() -> None:
    assert flight_key("a1", 1) == "a1"
    assert flight_key("a1", 3) == "a1#3"
    with pytest.raises(ValueError):
        flight_key("a1", 0)


def run_both_ways(network: NetworkScene) -> int:
    fleet = {AB: ("a1", "a2"), BA: ("x1", "x2"), BC: ("b1", "b2"), CB: ("c1", "c2")}
    for leg, identifiers in fleet.items():
        for identifier in identifiers:
            network.add_aircraft(leg, aircraft(identifier))
    packages = [Package(f"f{i}", ("A", "B", "C")) for i in range(6)]
    packages += [Package(f"r{i}", ("C", "B", "A")) for i in range(6)]
    for package in packages:
        network.feed(package)
    for _ in range(3_000):
        network.step()
        check_balance(network)
        done = network.counts.delivered == len(packages)
        if done and not network.simulation.missions:
            break
    return network.counts.delivered


def test_shared_port_with_adjacent_lanes_carries_traffic_both_ways() -> None:
    network = scene(reserve=0.2)
    assert run_both_ways(network) == 12
    assert not network.simulation.overlaps


def test_lanes_placed_by_hand_are_rejected() -> None:
    """Opposite lanes that overlap faced each other head-on and stopped
    (2b9dad0); D2-ADJ removes the case: only adjacent lanes are accepted."""

    corridors = hand_placed({AB: 0.0, BA: -15.0, BC: 0.0, CB: -15.0})
    simulation = Simulation(list(corridors.values()))
    with pytest.raises(ValueError, match="D2-ADJ"):
        NetworkScene(simulation, corridors)


def test_single_package_crosses_a_shared_port() -> None:
    network = scene()
    network.add_aircraft(AB, aircraft("a1"))
    network.add_aircraft(BC, aircraft("b1"))
    network.feed(PACKAGE)
    for _ in range(1_800):
        network.step()
        check_balance(network)
        if network.counts.delivered and not network.simulation.missions:
            break
    assert network.counts == PackageCounts(1, 0, 0, 1)


def test_two_way_corridors_place_adjacent_lanes_on_the_right() -> None:
    forward, backward = two_way_corridors(
        Position(vec(0.0)),
        Position(vec(0.0, 100.0)),
        width=10.0,
        min_speed=5.0,
        capacity_reserved=0.2,
        operating_speed=15.0,
    )
    go, back = forward.lanes[0], backward.lanes[0]
    # Travelling north, the right is east (+x); travelling south, west (-x).
    assert go.origin == pytest.approx(vec(5.0, 0.0))
    assert go.destiny == pytest.approx(vec(5.0, 100.0))
    assert back.origin == pytest.approx(vec(-5.0, 100.0))
    assert back.destiny == pytest.approx(vec(-5.0, 0.0))
    assert go is not back and go.formation is not back.formation
    assert go.length == back.length == pytest.approx(100.0)
    # Adjacent, not overlapping: a body at the axis of one lane is outside
    # the volume of the other.
    center = aircraft("probe", vec(5.0, 50.0))
    assert occupies(go, center)
    assert not occupies(back, center)
    with pytest.raises(ValueError, match="vertical"):
        two_way_corridors(
            Position(vec(0.0)),
            Position(vec(0.0, 0.0, 50.0)),
            width=10.0,
            min_speed=5.0,
            capacity_reserved=0.2,
        )


def intruder_on(network: NetworkScene, leg: Leg, at: float, speed: float) -> None:
    """A NullPilot aircraft flying head-on along the axis of the lane of ``leg``."""

    lane_ = network.corridors[leg].lanes[0]
    activate(
        network.simulation.registry,
        aircraft("intruder", pilot=NullPilot()),
        Position(lane_.origin + lane_.direction * at),
        Velocity(-lane_.direction * speed),
    )


def test_a_package_on_a_lost_carrier_is_lost_and_the_fleet_shrinks() -> None:
    network = scene()
    network.add_aircraft(AB, aircraft("a1"))
    network.feed(PACKAGE)
    network.step()
    assert network.counts == PackageCounts(1, 0, 1, 0)
    intruder_on(network, AB, at=100.0, speed=15.0)
    for _ in range(300):
        network.step()
        check_balance(network)
        if network.counts.lost:
            break
    assert network.counts == PackageCounts(1, 0, 0, 0, 1)
    assert network.lost_aircraft == ["a1"]
    assert network.simulation.registry.lost_ids == {"a1", "intruder"}
    assert [(e.kind, e.leg, e.package_id, e.aircraft_id) for e in network.events][
        -1
    ] == ("lost", AB, "p1", "a1")
    # The home port of a1 has no aircraft left: a new package waits forever.
    network.feed(Package("p2", ("A", "B")))
    for _ in range(300):
        network.step()
        check_balance(network)
    assert network.counts == PackageCounts(2, 1, 0, 0, 1)
    requests = [e for e in network.events if e.kind == "requested"]
    assert not any(e.package_id == "p2" for e in requests)


def _entry_wait(entry_scope: EntryScope) -> tuple[int, int]:
    """Decisions b1 waits to enter BC, and the decision a1 enters BA, at port B."""

    network = scene(entry_scope=entry_scope)
    network.add_aircraft(AB, aircraft("a1"))
    network.add_aircraft(BC, aircraft("b1"))
    network.feed(PACKAGE)
    for _ in range(1_800):
        network.step()
        if any(e.kind == "admitted" and e.leg == BC for e in network.events):
            break
    events = network.events
    request = next(e.tick for e in events if e.leg == BC and e.kind == "requested")
    entry = next(e.tick for e in events if e.leg == BC and e.kind == "admitted")
    ba = next(e.tick for e in events if e.leg == BA and e.kind == "admitted")
    return entry - request, ba


def test_admission_by_lane_ignores_the_return_on_the_adjacent_lane() -> None:
    # D-32: with entry_scope "lane" only the aircraft of BC count at its entry
    # (F5 as written), so b1 no longer waits for a1 leaving B on BA.
    shared, _ = _entry_wait("all")
    by_lane, _ = _entry_wait("lane")
    assert shared > 0
    assert by_lane < shared


def test_admission_by_lane_still_waits_for_its_own_lane() -> None:
    network = scene(entry_scope="lane")
    simulation = network.simulation
    corridor = network.corridors[BC]
    lane_bc = corridor.lanes[0]
    first = aircraft("x1")
    speed = lane_bc.min_speed
    start_mission(simulation.registry, simulation.missions, first, corridor, 0.0, speed)
    assert not entry_clear(simulation, lane_bc, aircraft("x2"), "lane")
    assert not entry_clear(simulation, lane_bc, aircraft("x2"), "all")
    other = network.corridors[BA]
    assert entry_clear(simulation, other.lanes[0], aircraft("x3"), "lane")
    with pytest.raises(ValueError):
        entry_clear(simulation, lane_bc, aircraft("x2"), "node")  # type: ignore[arg-type]
