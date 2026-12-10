"""Per-aircraft lane data (C5): progress, lateral offset, containment,
tracking error, and lane entry and exit times from the recorder."""

import numpy as np
import pytest

from helpers import aircraft, simulation, vec
from loom import TrafficRecorder, run, start_mission, tracking_error


def test_progress_and_lateral_offset() -> None:
    lane = simulation().corridors[0].lanes[0]  # along x from the origin
    point = vec(120.0, 3.0, -4.0)
    assert lane.progress(point) == pytest.approx(120.0)
    assert lane.lateral_offset(point) == pytest.approx(5.0)
    assert lane.lateral_offset(vec(500.0)) == 0.0


def test_containment_of_a_body() -> None:
    lane = simulation().corridors[0].lanes[0]
    half = lane.width / 2.0
    radius = 2.08
    assert lane.contains_body(vec(10.0, half - radius), radius)
    assert not lane.contains_body(vec(10.0, half - radius + 1e-9), radius)


def test_tracking_error_is_the_aircraft_to_reference_distance() -> None:
    sim = simulation()
    plane = aircraft("p")
    mission = start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 100.0)
    assert tracking_error(mission) == 0.0
    plane.position = plane.position + vec(0.0, 3.0, 4.0)
    assert tracking_error(mission) == pytest.approx(5.0)


def test_lane_entry_and_exit_times_give_the_latency() -> None:
    sim = simulation(length=600.0)
    plane = aircraft("p")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    recorder = TrafficRecorder(sim)
    run(sim, 200.0, on_interval=recorder.on_interval)
    latency = recorder.completed["p"] - recorder.entered["p"]
    assert recorder.entered["p"] == 0.0
    assert latency == pytest.approx(recorder.summary()["mean_traversal_time_s"])
    # Oracle: integrate the reference speed profile v_ref(x) of Section 2.1
    # (acceleration from v_min, cruise, braking to v_min) over the lane.
    lane = sim.corridors[0].lanes[0]
    a, v_min, v_op, length = plane.a_max, lane.min_speed, lane.operating_speed, 600.0
    # The aircraft lands one aircraft size before the end (D-23): integrate to L - 2r.
    x = np.linspace(0.0, length - 2.0 * plane.radius, 600_001)
    v_ref = np.minimum.reduce(
        [
            np.sqrt(v_min**2 + 2 * a * x),
            np.full_like(x, v_op),
            np.sqrt(v_min**2 + 2 * plane.b_max * (length - x)),
        ]
    )
    ideal = float(np.trapezoid(1.0 / v_ref, x))
    # The IDM approaches v_ref from below and the arrival is sampled at
    # decision boundaries, so the latency is at least the ideal and close.
    assert ideal <= latency <= ideal * 1.05
