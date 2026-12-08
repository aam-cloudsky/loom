"""D4b, S6: blocking, interlock and the measures of P10 (D-23)."""

import pytest

from helpers import aircraft, vec
from loom import NullPilot, Position, Velocity, activate, deactivate
from loom.experiments.network import NetworkEvent, NetworkScene, Package
from loom.experiments.network_measures import (
    CrossingPoint,
    NetworkMeasures,
    abrupt_drops,
    arrivals_per_window,
    blocked_windows,
    collision_rates,
    flight_delays,
    interlocks,
    share_above,
    window_length,
    work_waits,
)
from test_crossing_network import AB, CD, crossing_scene, run_crossing

# --- The measures against hand computations --------------------------------


def test_window_measures_match_a_hand_computation() -> None:
    events = [
        NetworkEvent(3, "arrived", AB, "p1", "a1"),
        NetworkEvent(4, "arrived", AB, "p2", "a2"),
        NetworkEvent(9, "arrived", AB, "p3", "a1"),
        NetworkEvent(9, "arrived", CD, "p4", "c1"),
        NetworkEvent(12, "arrived", AB, "p5", "a1"),
    ]
    # 12 boundaries, windows of 4: [0, 4), [4, 8), [8, 12); tick 12 is past.
    counts = arrivals_per_window(events, AB, 12, 4)
    assert counts == [1, 1, 1]
    waiting = [1, 1, 1, 1, 0, 2, 2, 0, 3, 3, 3, 3]
    waits = work_waits(waiting, 4)
    assert waits == [(True, True), (True, False), (True, True)]
    assert blocked_windows([0, 0, 1], waits) == [0]
    assert blocked_windows([0, 0, 0], waits) == [0, 2]
    # Paired windows deliver 4, 1, 3: window 0 (1 < 2) and 2 (1 < 1.5) drop.
    assert abrupt_drops([1, 1, 1], [4, 1, 3], waits) == [0, 2]
    assert interlocks([0, 2, 5], [2, 3, 5]) == [2, 5]


def test_delays_share_and_rates_match_a_hand_computation() -> None:
    events = [
        NetworkEvent(0, "admitted", AB, "p1", "a1"),
        NetworkEvent(15, "arrived", AB, "p1", "a1"),
        NetworkEvent(15, "admitted", ("B", "A"), None, "a1"),
        NetworkEvent(30, "arrived", ("B", "A"), None, "a1"),
        NetworkEvent(30, "admitted", AB, "p2", "a1"),
        NetworkEvent(60, "arrived", AB, "p2", "a1"),
    ]
    # dt 0.1 s: flights of 1.5 s and 3.0 s; free time 1.0 s; returns ignored.
    delays = flight_delays(events, {AB: 1.0}, 0.1)
    assert delays == pytest.approx([0.5, 2.0])
    # Paired delays 0, 1, ..., 19: the 95th percentile is 18.05.
    paired = [float(k) for k in range(20)]
    assert share_above([0.5, 19.0, 18.1, 5.0], paired) == pytest.approx(0.5)
    rates = collision_rates(3, 6000, 200 * 3600.0)
    assert rates["per_thousand_passages"] == pytest.approx(0.5)
    assert rates["per_flight_hour"] == pytest.approx(0.015)
    assert window_length(1.0 / 15.0) == 900


# --- Integrated runs -----------------------------------------------------------

HOLD_S = 150.0
RUN_S = 300.0
CROSSINGS = (CrossingPoint(AB, 120.0), CrossingPoint(CD, 120.0))


def held_run(
    where: tuple[float, float] | None, legs: tuple[tuple[str, str], ...]
) -> tuple[NetworkScene, NetworkMeasures]:
    """Six packages on each leg of ``legs``, two aircraft each, and an aircraft
    hovering at ``where`` for ``HOLD_S`` seconds (None: no obstacle)."""

    network = crossing_scene()
    for leg in legs:
        for k in range(2):
            network.add_aircraft(leg, aircraft(f"{leg[0]}{leg[1]}{k}".lower()))
        for k in range(6):
            network.feed(Package(f"{leg[0]}{leg[1]}-{k}", leg))
    obstacle = None
    if where is not None:
        obstacle = aircraft("hover", pilot=NullPilot())
        activate(
            network.simulation.registry,
            obstacle,
            Position(vec(*where)),
            Velocity(vec(0.0)),
        )
    measures = NetworkMeasures(network, CROSSINGS)
    dt = network.simulation.config.decision_dt
    for step in range(round(RUN_S / dt)):
        if obstacle is not None and step == round(HOLD_S / dt):
            deactivate(
                network.simulation.registry, network.simulation.missions, obstacle
            )
        network.step()
        measures.observe()
    return network, measures


def blocked(
    network: NetworkScene, measures: NetworkMeasures, leg: tuple[str, str]
) -> list[int]:
    length = window_length(measures.decision_dt)
    boundaries = len(measures.waiting[leg])
    counts = arrivals_per_window(network.events, leg, boundaries, length)
    return blocked_windows(counts, work_waits(measures.waiting[leg], length))


def test_an_aircraft_held_in_the_ab_lane_blocks_it_and_ab_recovers() -> None:
    """F3. Written before the run: AB is blocked in windows 0 and 1 (0 to 120
    s); the obstacle leaves at 150 s and AB delivers again in window 2 or 3; CD
    is never blocked; the paired run without the obstacle is never blocked;
    no contact."""

    network, measures = held_run((60.0, -5.0), (AB, CD))
    paired, paired_measures = held_run(None, (AB, CD))
    ab = blocked(network, measures, AB)
    assert ab[:2] == [0, 1] and 3 not in ab
    assert not blocked(network, measures, CD)
    assert not blocked(paired, paired_measures, AB)
    assert not network.simulation.collisions
    length = window_length(measures.decision_dt)
    boundaries = len(measures.waiting[AB])
    counts = arrivals_per_window(network.events, AB, boundaries, length)
    reference = arrivals_per_window(paired.events, AB, boundaries, length)
    drops = abrupt_drops(counts, reference, work_waits(measures.waiting[AB], length))
    assert drops[:2] == [0, 1]
    assert sum(counts[2:]) > 0


def test_an_aircraft_held_at_the_crossing_interlocks_ab_and_cd() -> None:
    """F4. Held where the AB and CD lanes overlap: both are blocked in windows 0
    and 1 while work waits for both, an interlock."""

    network, measures = held_run((125.0, -5.0), (AB, CD))
    ab, cd = blocked(network, measures, AB), blocked(network, measures, CD)
    assert interlocks(ab, cd)[:2] == [0, 1]
    assert not [c for c in network.simulation.collisions if c.time < HOLD_S]


@pytest.mark.xfail(
    strict=True,
    reason=(
        "Open finding of D4b, for the author: compliant aircraft released "
        "together at a crossing touch (two contacts at 152 s and 155 s), so "
        "both lanes lose their fleets and do not recover."
    ),
)
def test_after_an_interlock_both_lanes_recover_without_contact() -> None:
    """F4, expectation written before the run: after the obstacle leaves at
    150 s, AB and CD deliver again and no aircraft touches."""

    network, _ = held_run((125.0, -5.0), (AB, CD))
    assert not network.simulation.collisions
    after = round(HOLD_S / network.simulation.config.decision_dt)
    delivered = {
        e.leg for e in network.events if e.kind == "arrived" and e.tick > after
    }
    assert {AB, CD} <= delivered


def test_passages_and_rates_of_the_crossing_runs() -> None:
    network, events, _ = run_crossing(-10)
    assert len(network.simulation.collisions) == 1
    # Recorded through the observer on a fresh run of the same case.
    scene = crossing_scene()
    scene.add_aircraft(AB, aircraft("a1"))
    scene.add_aircraft(CD, aircraft("c1"))
    measures = NetworkMeasures(scene, CROSSINGS)
    scene.feed(Package("p1", AB))
    for _ in range(10):
        scene.step()
        measures.observe()
    scene.feed(Package("p2", CD))
    for _ in range(200):
        scene.step()
        measures.observe()
    assert scene.events == events
    # a1 passed progress 120 on AB before the contact; c1 did not on CD.
    assert measures.passages == 1
    rates = collision_rates(
        len(scene.simulation.collisions), measures.passages, measures.flight_seconds
    )
    assert rates["per_thousand_passages"] == pytest.approx(1000.0)
    assert rates["per_flight_hour"] == pytest.approx(3600.0 / measures.flight_seconds)
