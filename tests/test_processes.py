"""Scenario processes (D2): saturated demand and Poisson crossings."""

import math

import numpy as np
import pytest

import loom
from loom.experiments.processes import Dispatch, IntruderProcess, SaturatedDemand
from loom.experiments.seeds import Seeds
from study_world import world


def setup(
    length: float = 5000.0, speed: float = 5.0, spacing: float = 142.0, seed: int = 1
):
    w = world(length=length)
    sim, corridors = loom.build_simulation(w)
    lane = corridors["main"].lanes[0]
    crossing = loom.Crossing(lane, at=0.5, distance=75.0)
    intruders = IntruderProcess(
        w, crossing, speed, spacing, Seeds(seed).stream("intruders")
    )
    return w, sim, corridors, crossing, intruders


def test_saturated_demand_keeps_the_queue_non_empty() -> None:
    w = world(length=600.0)
    sim, corridors = loom.build_simulation(w)
    queue = loom.OriginQueue(corridors["main"])
    demand = SaturatedDemand(w, queue)
    waiting: list[int] = []

    def watch(s: loom.Simulation) -> None:
        before = len(s.missions)
        demand(s)
        admitted = len(s.missions) - before
        waiting.append(len(queue) + admitted)  # requests present at admission

    loom.run(sim, 60.0, dispatch=watch)
    assert min(waiting) >= 1
    assert demand.count == len(sim.registry.aircraft) + len(queue)
    assert len(sim.missions) > 1


def test_rate_duty_cycle_and_blocking_time() -> None:
    _, _, _, _, intruders = setup(speed=5.0, spacing=142.0)
    assert intruders.rate == pytest.approx(5.0 / 142.0)
    assert intruders.blocking_time() == pytest.approx(14.16 / 5.0)
    assert intruders.duty_cycle() == pytest.approx(14.16 / 142.0)
    _, _, _, _, fast = setup(speed=20.0, spacing=142.0)
    assert fast.duty_cycle() == pytest.approx(intruders.duty_cycle())  # d = B / D


def test_single_intrusion_on_an_empty_lane() -> None:
    _, sim, corridors, crossing, intruders = setup(length=600.0, speed=5.0, spacing=1e9)
    crossing = loom.Crossing(corridors["main"].lanes[0], at=0.5, distance=75.0)
    intruders.crossing = crossing
    intruders._next_birth = 1.0
    blocked: list[float] = []
    recorder = loom.TrafficRecorder(sim)

    def observe(s: loom.Simulation) -> None:
        recorder.on_interval(s)
        lane = s.corridors[0].lanes[0]
        if any(loom.occupies(lane, a) for a in s.registry.active()):
            blocked.append(s.time)

    loom.run(sim, 40.0, dispatch=intruders, on_interval=observe)
    assert len(intruders.records) == 1
    record = intruders.records[0]
    assert record.born == 1.0
    assert record.removed is not None and record.removed <= 1.0 + 30.0 + 2 / 15
    span = blocked[-1] - blocked[0]
    assert span == pytest.approx(intruders.blocking_time(), abs=2 / 15)
    assert recorder.events == []
    assert sim.registry.aircraft[record.id].id not in sim.registry.active_ids


def test_intruder_is_a_lane_obstacle_exactly_while_inside() -> None:
    _, sim, corridors, crossing, intruders = setup(length=600.0, spacing=1e9)
    crossing = loom.Crossing(corridors["main"].lanes[0], at=0.5, distance=75.0)
    intruders.crossing = crossing
    intruders._next_birth = 0.5
    lane = corridors["main"].lanes[0]
    checks: list[tuple[bool, bool]] = []

    def observe(s: loom.Simulation) -> None:
        for plane in s.registry.active():
            inside = abs(plane.position[1]) <= lane.width / 2 + plane.radius
            obstacle = plane in loom.lane_obstacles(lane, s.registry.active(), set())
            checks.append((inside, obstacle))

    loom.run(sim, 32.0, dispatch=intruders, on_interval=observe)
    assert checks and all(inside == obstacle for inside, obstacle in checks)
    assert any(inside for inside, _ in checks)


@pytest.mark.slow
def test_measured_blocked_fraction_matches_poisson() -> None:
    # Fast check of the process alone: births and intervals, no physics.
    _, _, _, _, intruders = setup(speed=5.0, spacing=47.2)  # d = 0.3
    t, horizon = 0.0, 200_000.0
    half = intruders.crossing.blocking_length(intruders.radius()) / 2.0
    from loom.experiments.processes import IntruderRecord

    while t < horizon:
        t += intruders._gap()
        entry = t + (75.0 - half) / 5.0
        intruders.records.append(
            IntruderRecord(
                f"i{len(intruders.records)}", t, entry, entry + 2 * half / 5.0
            )
        )
    p = intruders.blocked_fraction(1000.0, horizon)
    d = intruders.duty_cycle()
    assert p == pytest.approx(1.0 - math.exp(-d), rel=0.10)


def test_births_are_reproduced_from_the_seed() -> None:
    def births(seed: int) -> list[float]:
        _, sim, _, _, intruders = setup(
            length=600.0, speed=10.0, spacing=200.0, seed=seed
        )
        loom.run(sim, 120.0, dispatch=intruders)
        return [r.born for r in intruders.records]

    assert births(3) == births(3)
    assert births(3) != births(4)
    assert len(births(3)) > 0


def test_dispatch_applies_policies_in_order() -> None:
    order: list[str] = []
    dispatch = Dispatch([lambda s: order.append("a"), lambda s: order.append("b")])
    dispatch(None)  # type: ignore[arg-type]
    assert order == ["a", "b"]


def test_blocked_fraction_union_of_overlapping_intervals() -> None:
    from loom.experiments.processes import IntruderRecord

    _, _, _, _, intruders = setup()
    intruders.records[:] = [
        IntruderRecord("a", 0.0, 1.0, 3.0),
        IntruderRecord("b", 0.0, 2.0, 4.0),
        IntruderRecord("c", 0.0, 6.0, 7.0),
    ]
    assert intruders.blocked_fraction(0.0, 10.0) == pytest.approx(0.4)
    assert intruders.blocked_fraction(2.5, 6.5) == pytest.approx(2.0 / 4.0)
    assert np.isfinite(intruders.blocked_fraction(0.0, 1.0))


def test_recorded_lane_times_match_the_observed_occupancy() -> None:
    _, sim, corridors, _, intruders = setup(length=600.0, speed=7.5, spacing=1e9)
    crossing = loom.Crossing(corridors["main"].lanes[0], at=0.5, distance=75.0)
    intruders.crossing = crossing
    intruders._next_birth = 1.03  # between two boundaries
    lane = corridors["main"].lanes[0]
    inside: list[float] = []
    positions: dict[float, np.ndarray] = {}

    def observe(s: loom.Simulation) -> None:
        for plane in s.registry.active():
            positions.setdefault(s.time, plane.position.copy())
            if loom.occupies(lane, plane):
                inside.append(s.time)

    loom.run(sim, 30.0, dispatch=intruders, on_interval=observe)
    record = intruders.records[0]
    dt = sim.config.decision_dt
    assert record.lane_entry == pytest.approx(1.03 + (75.0 - 14.16 / 2) / 7.5)
    assert record.lane_exit == pytest.approx(1.03 + (75.0 + 14.16 / 2) / 7.5)
    assert inside[0] == pytest.approx(record.lane_entry, abs=dt)
    assert inside[-1] == pytest.approx(record.lane_exit, abs=dt)
    # Exact birth: at any sample t, y = -75 + v (t - born).
    t, position = next(iter(positions.items()))
    assert position[1] == pytest.approx(-75.0 + 7.5 * (t - 1.03), abs=1e-9)
