"""Admission (FR-S1, AD-12), traffic metrics (FR-E1/E5), overlaps (FR-W5)."""

import math

import numpy as np
import pytest

from helpers import A_MAX, aircraft, corridor, simulation, vec
from loom import (
    Acceleration,
    Aircraft,
    Neighborhood,
    OriginQueue,
    Position,
    ReferenceParticle,
    Simulation,
    SimulationConfig,
    TrafficRecorder,
    Velocity,
    activate,
    admission_headway,
    admit,
    decision_interval,
    entry_clear,
    run,
    separation,
    start_mission,
)


class HoverPilot:
    """Non-compliant pilot holding still."""

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        return Acceleration(np.zeros(3))


def test_separation_and_admission_headway_follow_skycorridor() -> None:
    assert separation(10.0, 1.0, 5.0) == pytest.approx(10.0 + 100.0 / 10.0)
    assert separation(10.0, 1.0, 5.0, buffer=2.0) == pytest.approx(22.0)
    lane = corridor().lanes[0]  # v_min 5, R 0.2
    plane = aircraft("a")
    d = 5.0 * 1.0 + 25.0 / (2.0 * A_MAX)
    assert admission_headway(lane, plane) == pytest.approx(d / 5.0 / 0.8)


def test_admission_needs_a_positive_entry_speed() -> None:
    lane = corridor().lanes[0]
    object.__setattr__(lane, "min_speed", 0.0)
    with pytest.raises(ValueError):
        admission_headway(lane, aircraft("a"))


def test_queue_is_fifo_and_respects_the_headway() -> None:
    sim = simulation()
    queue = OriginQueue(sim.corridors[0])
    first, second = aircraft("b-first"), aircraft("a-second")
    queue.request(first, 0.0)
    queue.request(second, 0.0)
    started = admit(sim, queue)
    assert [m.aircraft.id for m in started] == ["b-first"]  # request order, not id
    assert len(queue) == 1
    assert admit(sim, queue) == []  # same instant: headway not elapsed

    headway = admission_headway(sim.corridors[0].lanes[0], second)

    def admit_all(s: Simulation) -> None:
        admit(s, queue)

    while not queue.admitted[1:]:
        decision_interval(sim, dispatch=admit_all)
        assert sim.time < headway + 5.0
    record = queue.admitted[1]
    assert record.aircraft_id == "a-second"
    assert record.entered_at >= headway - 1e-9
    assert record.depart_delay == pytest.approx(record.entered_at)
    assert queue.admitted[0].depart_delay == 0.0


def test_entry_is_blocked_while_the_origin_is_occupied() -> None:
    sim = simulation()
    lane = sim.corridors[0].lanes[0]
    plane = aircraft("new")
    blocker = aircraft("blocker", pilot=HoverPilot())
    activate(sim.registry, blocker, Position(vec(10.0)), Velocity(vec(0.0)))
    assert not entry_clear(sim, lane, plane)

    queue = OriginQueue(sim.corridors[0])
    queue.request(plane, 0.0)
    assert admit(sim, queue) == []
    assert len(queue) == 1
    assert plane not in sim.registry.active()

    far = simulation()
    other = aircraft("far", pilot=HoverPilot())
    needed = separation(lane.min_speed, plane.t_react, plane.b_max)
    activate(
        far.registry,
        other,
        Position(vec(needed + 2 * 2.08 + 0.01)),
        Velocity(vec(0.0)),
    )
    assert entry_clear(far, far.corridors[0].lanes[0], plane)


def test_recorder_counts_losses_of_separation_and_clearance() -> None:
    sim = simulation()
    leader, follower = aircraft("lead"), aircraft("follow")
    start_mission(sim.registry, sim.missions, leader, sim.corridors[0], 105.0, 10.0)
    start_mission(sim.registry, sim.missions, follower, sim.corridors[0], 100.0, 10.0)
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.losses_of_separation == 1  # gap 0.84 m < d(10 m/s)
    assert recorder.collisions == 0
    assert recorder.min_clearance == pytest.approx(5.0 - 2 * 2.08)
    summary = recorder.summary()
    assert summary["max_occupancy"] == 2
    assert summary["mean_instant_speed_mps"] == pytest.approx(10.0)


def test_recorder_counts_collisions_and_arrivals() -> None:
    sim = simulation(length=60.0)
    plane = aircraft("p")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 40.0, 10.0)
    recorder = TrafficRecorder(sim)
    run(sim, 10.0, on_interval=recorder.on_interval)
    assert "p" in recorder.completed
    summary = recorder.summary()
    assert summary["arrivals"] == 1
    assert summary["throughput_per_hour"] == pytest.approx(3600.0 / sim.time)
    assert summary["mean_traversal_time_s"] is not None

    crowded = simulation()
    for name, x in (("x", 300.0), ("y", 303.0)):
        activate(
            crowded.registry,
            aircraft(name, pilot=HoverPilot()),
            Position(vec(x)),
            Velocity(vec(0.0)),
        )
    collide = TrafficRecorder(crowded)
    collide.on_interval(crowded)
    assert collide.collisions == 1
    assert collide.min_clearance == pytest.approx(3.0 - 2 * 2.08)


@pytest.mark.parametrize("detect", [True, False])
def test_overlaps_are_detected_every_physics_step_when_enabled(detect: bool) -> None:
    sim = Simulation(
        corridors=[corridor()], config=SimulationConfig(detect_overlaps=detect)
    )
    for name, x in (("x", 300.0), ("y", 303.0)):
        activate(
            sim.registry,
            aircraft(name, pilot=HoverPilot()),
            Position(vec(x)),
            Velocity(vec(0.0)),
        )
    decision_interval(sim)
    if not detect:
        assert sim.overlaps == []
        return
    assert len(sim.overlaps) == sim.physics_steps
    event = sim.overlaps[0]
    assert (event.first, event.second) == ("x", "y")
    assert event.clearance == pytest.approx(3.0 - 2 * 2.08)
    assert math.isclose(event.time, sim.config.physics_dt)
