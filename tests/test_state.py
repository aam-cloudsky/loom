"""State save and restore (C6): a resumed run equals the uninterrupted run."""

from pathlib import Path

import numpy as np
import pytest

import loom
from golden import SaturatedDemand

ROOT = Path(__file__).resolve().parents[1]


def build() -> tuple[loom.Simulation, SaturatedDemand, loom.TrafficRecorder]:
    """M3 saturated, with a hovering obstacle in the lane so that safety
    events, floor intrusions and overlaps occur and are compared."""

    config = loom.config.load(ROOT / "examples" / "m3_flow" / "flow.yaml")
    sim, corridors = loom.build_simulation(config.world)
    obstacle = loom.make_aircraft(config.world, "obstacle", pilot=loom.NullPilot())
    loom.activate(
        sim.registry,
        obstacle,
        loom.Position(np.array([150.0, 0.0, 0.0])),
        loom.Velocity(np.zeros(3)),
    )
    demand = SaturatedDemand(config.world, loom.OriginQueue(corridors["main"]))
    return sim, demand, loom.TrafficRecorder(sim)


def state_of(sim: loom.Simulation) -> list[tuple[str, bytes, bytes]]:
    rows = [
        (a.id, np.asarray(a.position).tobytes(), np.asarray(a.velocity).tobytes())
        for a in sim.registry.active()
    ]
    rows += [
        (f"ref-{i}", m.reference.position.tobytes(), m.reference.velocity.tobytes())
        for i, m in sorted(sim.missions.items())
    ]
    return rows


def outcome(sim: loom.Simulation, recorder: loom.TrafficRecorder) -> tuple:
    return (
        state_of(sim),
        recorder.summary(),
        recorder.events,
        sim.floor_intrusions,
        sim.overlaps,
        sim.time,
    )


def advance(
    sim: loom.Simulation, demand: SaturatedDemand, recorder: loom.TrafficRecorder
) -> None:
    loom.run(sim, 60.0, dispatch=demand, on_interval=recorder.on_interval)


def test_resumed_run_is_bit_identical() -> None:
    sim, demand, recorder = build()
    advance(sim, demand, recorder)
    saved = loom.snapshot(sim, demand, recorder)

    advance(sim, demand, recorder)
    straight = outcome(sim, recorder)
    assert recorder.events, "the comparison must include safety events"
    assert sim.floor_intrusions or recorder.airspace_loss_events

    sim2, demand2, recorder2 = loom.restore(saved)
    assert recorder2.simulation is sim2  # shared references stay shared
    assert demand2.queue.corridor is sim2.corridors[0]
    advance(sim2, demand2, recorder2)
    assert outcome(sim2, recorder2) == straight


def test_event_records_match_the_summary_counts() -> None:
    sim, demand, recorder = build()
    loom.run(sim, 120.0, dispatch=demand, on_interval=recorder.on_interval)
    kinds = [e.kind for e in recorder.events]
    assert kinds.count("airspace_loss") == recorder.airspace_loss_events
    assert kinds.count("formation_loss") == recorder.formation_loss_events
    assert kinds.count("collision") == recorder.collision_events
    assert recorder.events


def test_snapshot_round_trip_and_version() -> None:
    sim, demand, recorder = build()
    data = loom.snapshot(sim, demand, recorder)
    restored = loom.restore(data)
    assert len(restored) == 3
    assert state_of(restored[0]) == state_of(sim)

    import pickle

    with pytest.raises(ValueError, match="format"):
        loom.restore(pickle.dumps((99, ())))


def test_simulation_state_methods() -> None:
    sim, _, _ = build()
    loom.run(sim, 5.0)
    again = loom.Simulation.from_state(sim.state())
    assert state_of(again) == state_of(sim)
    loom.run(sim, 5.0)
    loom.run(again, 5.0)
    assert state_of(again) == state_of(sim)
    with pytest.raises(TypeError):
        loom.Simulation.from_state(loom.snapshot(sim, sim))
