"""Simulation loop: time stepping, order, completion, determinism."""

import ast
from pathlib import Path

import numpy as np
import pytest

from helpers import aircraft, simulation
from loom import (
    Acceleration,
    Aircraft,
    Neighborhood,
    ReferenceParticle,
    Simulation,
    SimulationConfig,
    decision_interval,
    run,
    start_mission,
)
from loom.models.pilot.compliant import CompliantPilot

SRC = Path(__file__).resolve().parents[1] / "src" / "loom"


class CountingPilot(CompliantPilot):
    def __init__(self) -> None:
        self.calls = 0

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        self.calls += 1
        return super().__call__(aircraft, reference, neighborhood)


def test_config_rejects_non_integer_ratio() -> None:
    with pytest.raises(ValueError):
        SimulationConfig(decision_dt=0.1, physics_dt=0.03)
    with pytest.raises(ValueError):
        SimulationConfig(decision_dt=0.0)
    assert SimulationConfig().substeps == 16


def test_commands_are_held_for_sixteen_physics_steps() -> None:
    sim = simulation()
    pilot = CountingPilot()
    start_mission(
        sim.registry,
        sim.missions,
        aircraft("a", pilot=pilot),
        sim.corridors[0],
        100.0,
        10.0,
    )
    run(sim, duration=60.0)
    assert sim.decisions == 900 and pilot.calls == 900
    assert sim.physics_steps / sim.decisions == 16
    assert sim.time == pytest.approx(60.0)


def test_mission_completes_when_the_aircraft_passes_the_end() -> None:
    sim = simulation(length=300.0, cruise=15.0)
    plane = aircraft("a")
    mission = start_mission(
        sim.registry, sim.missions, plane, sim.corridors[0], 0.0, 0.0
    )
    completed = run(sim, duration=60.0)
    assert completed == [mission]
    assert not sim.registry.is_active(plane)
    assert sim.corridors[0].lanes[0].formation.references == []
    assert sim.corridors[0].progress(plane.position) >= 300.0


def test_dispatch_policy_runs_at_the_decision_boundary() -> None:
    sim = simulation()
    planes = iter([aircraft(f"a{i}") for i in range(3)])

    def every_ten_seconds(s: Simulation) -> None:
        if s.decisions % 150 == 0:
            plane = next(planes, None)
            if plane is not None:
                start_mission(s.registry, s.missions, plane, s.corridors[0])

    run(sim, duration=40.0, dispatch=every_ten_seconds)
    assert sorted(sim.missions) == ["a0", "a1", "a2"]


def trajectories() -> np.ndarray:
    sim = simulation()
    planes = [aircraft(f"a{i}") for i in range(4)]
    for i, plane in enumerate(planes):
        start_mission(
            sim.registry, sim.missions, plane, sim.corridors[0], 300.0 - 70 * i, 12.0
        )
    rows = []
    for _ in range(300):
        decision_interval(sim)
        rows.append(
            np.concatenate([np.concatenate([p.position, p.velocity]) for p in planes])
        )
    return np.asarray(rows)


def test_runs_are_deterministic() -> None:
    assert np.array_equal(trajectories(), trajectories())


def test_invariants_hold_over_a_long_run_with_arrivals() -> None:
    sim = simulation(length=800.0)  # check_invariants=True in helpers
    planes = iter([aircraft(f"a{i:02d}") for i in range(8)])

    def dispatch(s: Simulation) -> None:
        if s.decisions % 180 == 0:
            plane = next(planes, None)
            if plane is not None:
                start_mission(s.registry, s.missions, plane, s.corridors[0])

    completed = run(sim, duration=300.0, dispatch=dispatch)
    assert len(completed) >= 4


def test_models_never_import_nodes_or_simulation_at_runtime() -> None:
    for path in (SRC / "models").rglob("*.py"):
        if path.parent.name == "pilot":
            continue  # V2: pilots use Neighborhood (documented exception)
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.If)
                and getattr(node.test, "id", "") == "TYPE_CHECKING"
            ):
                for child in ast.walk(node):
                    child._typing_only = True  # type: ignore[attr-defined]
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and not getattr(
                node, "_typing_only", False
            ):
                module = node.module or ""
                assert not module.startswith(("loom.nodes", "loom.simulation")), (
                    path,
                    module,
                )


def test_nodes_do_not_import_each_other() -> None:
    allowed = {("piloting", "loom.nodes.aircraft_motion.neighborhood")}
    for package in ("aircraft_motion", "reference_motion", "piloting"):
        for path in (SRC / "nodes" / package).rglob("*.py"):
            for node in ast.walk(ast.parse(path.read_text())):
                if (
                    isinstance(node, ast.ImportFrom)
                    and node.module
                    and node.module.startswith("loom.nodes.")
                ):
                    other = node.module.split(".")[2]
                    if other != package:
                        assert (package, node.module) in allowed, (path, node.module)
