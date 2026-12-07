"""Deterministic fixtures for the network dispatch policy."""

from dataclasses import replace

import pytest

from helpers import aircraft, lane, vec
from loom import (
    Corridor,
    Position,
    Simulation,
    SimulationConfig,
    TrafficRecorder,
    flight_key,
)
from loom.experiments.network import (
    Leg,
    NetworkEvent,
    NetworkScene,
    Package,
    PackageCounts,
)
from loom.simulation.admission import OriginQueue, admit, lane_has_capacity

AB = ("A", "B")
BA = ("B", "A")
BC = ("B", "C")
CB = ("C", "B")
PACKAGE = Package("p1", ("A", "B", "C"))


# Lateral offsets of the fixture lanes (m). They keep the four lanes far apart
# so that one blocked lane cannot gate another: this checks the dispatch
# policy, not the geometry of the ports.
FIXTURE_OFFSETS = {AB: 0.0, BA: -150.0, BC: 150.0, CB: 300.0}
# Two lanes of a corridor 15 m apart, both corridors meeting at B.
SHARED_PORT_OFFSETS = {AB: 0.0, BA: -15.0, BC: 0.0, CB: -15.0}
# Width of the lane of the crossing study (D-20), narrower than the spacing.
STUDY_WIDTH = 10.0


def scene(
    offsets: dict[Leg, float] = FIXTURE_OFFSETS,
    reserve: float = 0.85,
    width: float | None = None,
) -> NetworkScene:
    ports = {"A": 0.0, "B": 120.0, "C": 240.0}
    corridors: dict[Leg, Corridor] = {}
    for start, end in (CB, BC, BA, AB):
        x0, x1 = ports[start], ports[end]
        offset = offsets[start, end]
        corridor_lane = replace(
            lane(length=120.0),
            origin=Position(vec(x0, offset)),
            destiny=Position(vec(x1, offset)),
            capacity_reserved=reserve,
        )
        if width is not None:
            corridor_lane = replace(corridor_lane, width=width)
        corridors[start, end] = Corridor(
            Position(vec(x0)), Position(vec(x1)), [corridor_lane]
        )
    simulation = Simulation(
        list(corridors.values()), SimulationConfig(check_invariants=True)
    )
    return NetworkScene(simulation, corridors)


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


def occupy(network: NetworkScene, leg: Leg) -> None:
    queue = OriginQueue(network.corridors[leg])
    queue.request(aircraft("blocker"), network.simulation.time)
    assert len(admit(network.simulation, queue)) == 1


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
    assert counts.released == counts.waiting + counts.in_flight + counts.delivered, (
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
            assert not lane_has_capacity(network.corridors[BC].lanes[0], b1)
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
    assert (blocked > 0) == block_bc
    if not block_bc:
        ba_entry = next(e.tick for e in events if e.leg == BA and e.kind == "admitted")
        assert ba_entry == bc_entry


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


def test_shared_port_with_separate_lanes_carries_traffic_both_ways() -> None:
    network = scene(SHARED_PORT_OFFSETS, reserve=0.2, width=STUDY_WIDTH)
    assert run_both_ways(network) == 12
    assert not network.simulation.overlaps


def test_overlapping_opposite_lanes_block_each_other() -> None:
    """Two opposite lanes whose volumes overlap face each other head-on.

    With the 50 m lane of the test helpers 15 m apart, each lane holds the
    aircraft of the other as obstacles (derived obstacles, D1 of 2026-10-20)
    and no package is delivered. This is the model behaving as specified;
    the rule it implies (opposite lanes must not overlap) is open on D4b.
    """

    network = scene(SHARED_PORT_OFFSETS, reserve=0.2)
    assert run_both_ways(network) == 0


def test_single_package_crosses_a_shared_port() -> None:
    network = scene(SHARED_PORT_OFFSETS)
    network.add_aircraft(AB, aircraft("a1"))
    network.add_aircraft(BC, aircraft("b1"))
    network.feed(PACKAGE)
    for _ in range(1_800):
        network.step()
        check_balance(network)
        if network.counts.delivered and not network.simulation.missions:
            break
    assert network.counts == PackageCounts(1, 0, 0, 1)
