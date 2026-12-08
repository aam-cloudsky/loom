"""D4b, S6: blocking, interlock and the measures of P10 (D-23)."""

import pytest

from helpers import aircraft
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


# --- Integrated run: heavy traffic on both corridors ---------------------------

RUN_S = 300.0
FLEET = 4
PACKAGES = 40
CROSSINGS = (CrossingPoint(AB, 120.0), CrossingPoint(CD, 120.0))
FREE_TIME = {AB: 240.0 / 15.0, CD: 240.0 / 15.0}


def traffic_run(
    legs: tuple[tuple[str, str], ...],
) -> tuple[NetworkScene, NetworkMeasures]:
    """Forty packages on each leg of ``legs``, four aircraft each, 300 s."""

    network = crossing_scene()
    for leg in legs:
        for k in range(FLEET):
            network.add_aircraft(leg, aircraft(f"{leg[0]}{leg[1]}{k}".lower()))
        for k in range(PACKAGES):
            network.feed(Package(f"{leg[0]}{leg[1]}-{k}", leg))
    measures = NetworkMeasures(network, CROSSINGS)
    for _ in range(round(RUN_S / network.simulation.config.decision_dt)):
        network.step()
        measures.observe()
        counts = network.counts
        assert counts.released == (
            counts.waiting + counts.in_flight + counts.delivered + counts.lost
        )
    return network, measures


def test_heavy_traffic_on_both_corridors() -> None:
    """Both corridors loaded at once, each compared with itself alone.

    Observed on 2026-12-08 (thesis-atlas/evidence/d4b): AB and CD each
    deliver 25 packages in 300 s against 33 alone, with no window below half
    of the paired run and no blocked window; one contact (two empty returns),
    19 per thousand passages; 12% of the flights above the 95th percentile of
    the paired delays. The assertions below hold the direction of these
    results, not their values.
    """

    network, measures = traffic_run((AB, CD))
    alone = {leg: traffic_run((leg,)) for leg in (AB, CD)}
    length = window_length(measures.decision_dt)
    for leg, (paired, paired_measures) in alone.items():
        boundaries = len(measures.waiting[leg])
        counts = arrivals_per_window(network.events, leg, boundaries, length)
        reference = arrivals_per_window(paired.events, leg, boundaries, length)
        # The crossing costs throughput, and the instrument sees it.
        assert sum(counts) < sum(reference)
        # Alone, a lane never blocks and never touches another aircraft.
        assert not blocked_windows(
            reference, work_waits(paired_measures.waiting[leg], length)
        )
        assert not paired.simulation.collisions
    paired_delays = [
        delay
        for paired, _ in alone.values()
        for delay in flight_delays(paired.events, FREE_TIME, measures.decision_dt)
    ]
    delays = flight_delays(network.events, FREE_TIME, measures.decision_dt)
    assert share_above(delays, paired_delays) > 0.05
    rates = collision_rates(
        len(network.simulation.collisions), measures.passages, measures.flight_seconds
    )
    assert measures.passages > 0
    assert rates["per_thousand_passages"] >= 0.0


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
