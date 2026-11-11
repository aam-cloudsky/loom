"""Study measures (D3)."""

import numpy as np
import pytest

import loom
from loom.experiments.measures import StudyMeasures, default_thresholds, recovery_time
from loom.experiments.processes import IntruderProcess, IntruderRecord
from loom.experiments.seeds import Seeds
from study_world import world


def build(length: float = 2000.0, width: float = 10.0):
    w = world(length=length, width=width)
    sim, corridors = loom.build_simulation(w)
    lane = corridors["main"].lanes[0]
    crossing = loom.Crossing(lane, at=0.5, distance=75.0)
    intruders = IntruderProcess(w, crossing, 5.0, 1e12, Seeds(0).stream("intruders"))
    measures = StudyMeasures(
        sim, lane, warmup=0.0, crossing=crossing, intruders=intruders
    )
    return w, sim, corridors, lane, crossing, intruders, measures


def test_thresholds_of_the_default_aircraft() -> None:
    _, _, _, lane, _, _, _ = build()
    thresholds = default_thresholds(lane, 2.08, 1.0, 5.6618720173484425)
    assert thresholds["collision"] == 0.0
    assert thresholds["c_min"] == pytest.approx(5.1278, abs=1e-4)
    assert thresholds["floor"] == pytest.approx(7.2078, abs=1e-4)


def test_latency_row_equals_the_recorder() -> None:
    w, sim, corridors, _lane, _, _, measures = build(length=600.0)
    plane = loom.make_aircraft(w, "p")
    loom.start_mission(sim.registry, sim.missions, plane, corridors["main"])
    recorder = loom.TrafficRecorder(sim)

    def observe(s: loom.Simulation) -> None:
        recorder.on_interval(s)
        measures.on_interval(s)

    loom.run(sim, 200.0, on_interval=observe)
    rows = measures.drain()["aircraft"]
    assert len(rows) == 1
    assert rows[0]["latency"] == recorder.completed["p"] - recorder.entered["p"]
    assert rows[0]["outside_s"] == 0.0
    assert rows[0]["braked_behind_intruder"] is False
    summary = measures.summary(200.0)
    assert summary["latency_s"]["all"]["count"] == 1
    assert len(measures.passage_times) == 1


def test_braking_behind_an_active_intrusion_is_attributed() -> None:
    w, sim, corridors, _lane, _crossing, intruders, measures = build()
    plane = loom.make_aircraft(w, "p")
    mission = loom.start_mission(
        sim.registry, sim.missions, plane, corridors["main"], 900.0
    )
    other = loom.make_aircraft(w, "q")
    ahead = loom.start_mission(
        sim.registry, sim.missions, other, corridors["main"], 1100.0
    )
    intruders.records.append(IntruderRecord("intruder-x", -10.0, -5.0, 0.0))
    mission.reference.velocity = loom.Velocity(np.array([1.0, 0.0, 0.0]))
    ahead.reference.velocity = loom.Velocity(
        np.array([1.0, 0.0, 0.0])
    )  # ahead of the crossing
    measures.on_interval(sim)
    assert measures.flights["p"].braked is True
    assert measures.flights["q"].braked is False


def test_safety_events_are_classified() -> None:
    w, sim, corridors, _lane, crossing, intruders, measures = build()
    a, b = loom.make_aircraft(w, "a"), loom.make_aircraft(w, "b")
    loom.start_mission(sim.registry, sim.missions, a, corridors["main"], 300.0)
    mission = loom.start_mission(
        sim.registry, sim.missions, b, corridors["main"], 330.0
    )
    b.position = loom.Position(np.array([305.0, 0.0, 0.0]))  # clearance 0.84 m
    mission.reference.position = loom.Position(np.array([305.0, 0.0, 0.0]))
    intruder = loom.make_aircraft(w, "intruder-000000", pilot=loom.NullPilot())
    loom.activate(
        sim.registry,
        intruder,
        loom.Position(crossing.point + np.array([0, 3.0, 0])),
        loom.Velocity(np.zeros(3)),
    )
    near = loom.make_aircraft(w, "c")
    loom.start_mission(sim.registry, sim.missions, near, corridors["main"], 997.0)
    intruders._live["intruder-000000"] = 0
    measures.on_interval(sim)
    measures.on_interval(sim)  # persistent breaches: no new onsets
    events = measures.drain()["events"]
    keys = sorted((e["kind"], e["class"], e["location"]) for e in events)
    assert keys == [
        ("c_min", "compliant", "elsewhere"),
        ("c_min", "intruder", "crossing"),
        ("floor", "compliant", "elsewhere"),
        ("floor", "intruder", "crossing"),
    ]


def test_body_outside_the_lane_is_timed() -> None:
    w, sim, corridors, _lane, _, _, measures = build()
    plane = loom.make_aircraft(w, "p")
    loom.start_mission(sim.registry, sim.missions, plane, corridors["main"], 100.0)
    plane.position = loom.Position(np.array([100.0, 3.0, 0.0]))  # 3 + 2.08 > 5
    measures.on_interval(sim)
    assert measures.flights["p"].outside_s == pytest.approx(sim.config.decision_dt)
    assert measures.flights["p"].max_lateral == pytest.approx(3.0)


def test_recovery_rule_on_synthetic_headways() -> None:
    steady = [2.0 * k for k in range(10)]  # headway 2 s up to t = 18
    gap = [30.0]  # blocked: one passage after a long gap
    resumed = [30.0 + 2.0 * k for k in range(1, 10)]
    recovered = recovery_time(steady + gap + resumed, lane_entry=19.0, lane_exit=25.0)
    assert recovered is not None and recovered > 0.0
    # The last five headways are all 2 s again at t = 30 + 2*5 = 40.
    assert recovered == pytest.approx(40.0 - 25.0)
    assert recovery_time(steady + gap, 19.0, 25.0) is None  # never recovers
    assert recovery_time([0.0, 2.0], 19.0, 25.0) is None  # no reference headways


def test_recovery_reference_uses_the_last_k_headways_before_entry() -> None:
    # Headways 4 s long ago, then five headways of 2 s before the entry.
    early = [0.0, 4.0, 8.0, 12.0]
    recent = [14.0, 16.0, 18.0, 20.0, 22.0]
    after = [40.0 + 2.0 * k for k in range(8)]
    recovered = recovery_time(early + recent + after, lane_entry=23.0, lane_exit=30.0)
    # Reference 2 s (not the 4 s of the early part): recovery at t = 50.
    assert recovered == pytest.approx(50.0 - 30.0)


def test_threshold_is_strict() -> None:
    w, sim, corridors, _lane, _crossing, _intruders, measures = build()
    a, b = loom.make_aircraft(w, "a"), loom.make_aircraft(w, "b")
    loom.start_mission(sim.registry, sim.missions, a, corridors["main"], 300.0)
    mission = loom.start_mission(
        sim.registry, sim.missions, b, corridors["main"], 330.0
    )
    assert measures.on_interval(sim) is None
    floor = measures.thresholds["floor"]
    gap = floor + 2 * 2.08  # clearance exactly at the floor threshold
    b.position = loom.Position(np.array([300.0 + gap, 0.0, 0.0]))
    mission.reference.position = loom.Position(np.array([300.0 + gap, 0.0, 0.0]))
    measures.drain()
    measures.on_interval(sim)
    kinds = {e["kind"] for e in measures.drain()["events"]}
    assert "floor" not in kinds


def test_intrusion_rows_count_affected_aircraft() -> None:
    w, sim, corridors, _lane, _crossing, intruders, measures = build()
    plane = loom.make_aircraft(w, "p")
    mission = loom.start_mission(
        sim.registry, sim.missions, plane, corridors["main"], 900.0
    )
    intruders.records.append(IntruderRecord("intruder-x", -10.0, -5.0, 0.0))
    mission.reference.velocity = loom.Velocity(np.array([1.0, 0.0, 0.0]))
    measures.on_interval(sim)
    rows = measures.intrusion_rows(end=sim.time)
    assert [(r["intruder"], r["affected"]) for r in rows] == [("intruder-x", 1)]
