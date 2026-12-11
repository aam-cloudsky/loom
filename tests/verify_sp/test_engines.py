"""Compare complete event records and vector norms at successive boundaries."""

import dataclasses
import hashlib
import os
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest
from benchmarks import pace

import golden
from helpers import aircraft, vec
from loom import Simulation, SimulationConfig, decision_interval
from loom.simulation import kernel


def scene(n=12, engine="python"):
    return pace.build(n, "grid", 1000.0, 0.5, 60.0, 4, engine)


def snapshot(s):
    keys = sorted(s.registry.aircraft)
    refs = sorted(s.missions)
    objects = [s.registry.aircraft[k] for k in keys] + [
        s.missions[k].reference for k in refs
    ]
    state = np.array([[a.position, a.velocity] for a in objects]).reshape(-1, 3)
    events = (
        s.physics_steps,
        keys,
        refs,
        sorted(s.registry.active_ids),
        sorted(s.registry.lost_ids),
        sorted(s._landed),
        sorted(s._doomed),
        tuple(s.collisions),
        tuple(s.floor_intrusions),
        tuple(s.overlaps),
    )
    return events, state


def compare(left, right):
    assert left[0] == right[0]
    delta = np.linalg.norm(left[1] - right[1], axis=1)
    assert delta.max(initial=0.0) <= 0.001
    return delta.max(initial=0.0)


@pytest.mark.slow
def test_grid():
    a, b = scene(160), scene(160, "rust")
    peak = 0.0
    landed = set()
    for _ in range(1800):
        for s in (a, b):
            decision_interval(s)
        peak = max(peak, compare(snapshot(a), snapshot(b)))
        landed.update(a._landed)
    print(
        "grid",
        peak,
        len(a.collisions),
        len(a.floor_intrusions),
        len(a.registry.lost_ids),
        len(landed),
    )
    assert a.collisions and a.floor_intrusions and landed


@pytest.mark.slow
@pytest.mark.parametrize("name", list(golden.SCENARIOS))
def test_scenario(name):
    original = Simulation.step
    traces = []
    for engine in ("python", "rust"):
        trace = []

        def capture(self, on_physics_step=None, selected=engine, output=trace):
            # Exercise the native path even for the overlap-enabled M3 example.
            self.config = dataclasses.replace(
                self.config, engine=selected, detect_overlaps=False
            )
            original(self, on_physics_step)
            output.append(snapshot(self))

        with patch.object(Simulation, "step", capture):
            golden.SCENARIOS[name]()
        traces.append(trace)
    assert traces[0]
    print(
        name, len(traces[0]), max(compare(a, b) for a, b in zip(*traces, strict=True))
    )


@pytest.mark.parametrize(
    "case", ["empty", "vacant", "mixed", "observer", "ballistic", "fine", "fallback"]
)
def test_extended(case, monkeypatch):
    if case == "fallback":
        monkeypatch.setattr(kernel, "loom_kernel", None)
    traces = []
    for engine in ("python", "rust"):
        s = Simulation([]) if case == "empty" else scene(0 if case == "vacant" else 32)
        s.config = dataclasses.replace(
            s.config,
            engine=engine,
            physics_dt=1 / 240 if case == "fine" else 1 / 60,
            reference_update="ballistic"
            if case == "ballistic"
            else "semi_implicit_euler",
            detect_overlaps=case == "fallback",
        )
        road = s.corridors[0].lanes[0] if s.corridors else None
        if case == "mixed":
            road.formation.in_transit.reverse()
            a = s.registry.active()[0]
            a.v_max = 24.0
            a.a_max = 4.0
            a.radius = 2.5
            b = aircraft("visitor", road.origin + vec(10, -1), vec(0, 6))
            s.registry.aircraft[b.id] = b
            s.registry.active_ids.add(b.id)
        for a in s.registry.active():
            a.command = vec(-2, 1)
        trace = []

        def observe(sim, output=trace):
            output.append(snapshot(sim))

        for _ in range(10):
            s.step(observe if case == "observer" else None)
            if case != "observer":
                observe(s)
        assert len(trace) == (40 if case == "observer" else 10)
        traces.append(trace)
    for left, right in zip(*traces, strict=True):
        compare(left, right)


def test_errors(monkeypatch):
    with pytest.raises(ValueError):
        SimulationConfig(engine="gpu")
    for engine in ("python", "rust"):
        s = scene(1, engine)
        a = s.registry.active()[0]
        a.command = None
        with pytest.raises(RuntimeError, match="held command"):
            s.step()
        a.command = vec(0)
        a.velocity = vec(100)
        with pytest.raises(RuntimeError, match="infeasible"):
            s.step()
    monkeypatch.setattr(kernel, "loom_kernel", None)
    with pytest.raises(RuntimeError, match=r"uv pip install \./rust/loom_kernel"):
        scene(1, "rust").step()


def digest():
    s = scene(160, "rust")
    h = hashlib.sha256()
    states = hashlib.sha256()
    for _ in range(600):
        decision_interval(s)
        events, state = snapshot(s)
        h.update(repr(events).encode())
        states.update(state.tobytes())
    assert s.collisions
    return h.hexdigest(), states.hexdigest()


def test_repeat():
    expected = digest()
    assert digest() == expected


def test_hash_seed_order():
    outputs = []
    for seed in ("13", "987"):
        paths = [
            str(Path(__file__).resolve().parents[i] / folder)
            for i, folder in [(1, "."), (2, ".")]
        ]
        paths.append(os.environ.get("PYTHONPATH", ""))
        result = subprocess.check_output(
            [sys.executable, __file__],
            env=dict(
                os.environ, PYTHONHASHSEED=seed, PYTHONPATH=os.pathsep.join(paths)
            ),
            text=True,
        )
        outputs.append(result.splitlines())
    assert outputs[0]
    assert sorted(outputs[0]) == sorted(outputs[1])
    assert outputs[0] == outputs[1]


if __name__ == "__main__":
    crossing = scene(160, "rust")
    decision_interval(crossing)
    for intrusion in crossing.floor_intrusions:
        print(intrusion)


@pytest.mark.parametrize("engine", ["python", "rust"])
def test_extended_constant_acceleration(engine):
    s = Simulation([], SimulationConfig(engine=engine))
    body = aircraft("free", vec(0), vec(1))
    body.command = vec(2)
    body.acceleration = vec(2)
    s.registry.aircraft[body.id] = body
    s.registry.active_ids.add(body.id)
    for _ in range(60):
        s.step()
    # Four seconds under 2 m/s² from 1 m/s give 20 m and 9 m/s.
    np.testing.assert_allclose(body.position, vec(20), atol=1e-3, rtol=0)
    np.testing.assert_allclose(body.velocity, vec(9), atol=1e-3, rtol=0)
