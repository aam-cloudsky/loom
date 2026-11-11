"""State save and restore (C6): a resumed run equals the uninterrupted run."""

from pathlib import Path

import numpy as np

import loom
from golden import SaturatedDemand

ROOT = Path(__file__).resolve().parents[1]


def build() -> tuple[loom.Simulation, SaturatedDemand, loom.TrafficRecorder]:
    config = loom.config.load(ROOT / "examples" / "m3_flow" / "flow.yaml")
    sim, corridors = loom.build_simulation(config.world)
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


def advance(
    sim: loom.Simulation, demand: SaturatedDemand, recorder: loom.TrafficRecorder
) -> None:
    loom.run(sim, 30.0, dispatch=demand, on_interval=recorder.on_interval)


def test_resumed_run_is_bit_identical() -> None:
    sim, demand, recorder = build()
    advance(sim, demand, recorder)
    saved = loom.snapshot(sim, demand, recorder)

    advance(sim, demand, recorder)
    straight = (state_of(sim), recorder.summary(), recorder.events, sim.time)

    sim2, demand2, recorder2 = loom.restore(saved)
    assert recorder2.simulation is sim2  # shared references stay shared
    assert demand2.queue.corridor is sim2.corridors[0]
    advance(sim2, demand2, recorder2)
    resumed = (state_of(sim2), recorder2.summary(), recorder2.events, sim2.time)

    assert straight == resumed


def test_snapshot_round_trip_and_version() -> None:
    sim, demand, recorder = build()
    data = loom.snapshot(sim, demand, recorder)
    restored = loom.restore(data)
    assert len(restored) == 3
    assert state_of(restored[0]) == state_of(sim)

    import pickle

    import pytest

    with pytest.raises(ValueError, match="format"):
        loom.restore(pickle.dumps((99, ())))
