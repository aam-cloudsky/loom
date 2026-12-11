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
        super().__init__()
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
    assert SimulationConfig().substeps == 4  # 60 Hz physics, 15 Hz decisions (D-30)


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
    # Landing (D-29): s >= L, or within one aircraft size of the destination point.
    assert sim.corridors[0].has_arrived(plane.position, 2.0 * plane.radius)


def test_dispatch_happens_after_completion_and_before_decisions() -> None:
    sim = simulation()
    pilots: list[CountingPilot] = []
    calls_at_dispatch: list[int] = []

    def every_ten_seconds(s: Simulation) -> None:
        if s.decisions % 150 == 0 and len(pilots) < 3:
            pilot = CountingPilot()
            pilots.append(pilot)
            plane = aircraft(f"a{len(pilots) - 1}", pilot=pilot)
            start_mission(s.registry, s.missions, plane, s.corridors[0])
            calls_at_dispatch.append(s.decisions)

    run(sim, duration=40.0, dispatch=every_ten_seconds)
    assert sorted(sim.missions) == ["a0", "a1", "a2"]
    # Each dispatched pilot decides in the very interval it was dispatched.
    for pilot, decided_at in zip(pilots, calls_at_dispatch, strict=True):
        assert pilot.calls == sim.decisions - decided_at


def test_run_rejects_durations_that_are_not_whole_intervals() -> None:
    with pytest.raises(ValueError):
        run(simulation(), duration=0.03)
    with pytest.raises(ValueError):
        run(simulation(), duration=-1.0)


def test_simulation_rejects_duplicated_corridors_and_lanes() -> None:
    c = simulation().corridors[0]
    with pytest.raises(ValueError):
        Simulation(corridors=[c, c])


def test_mission_on_a_foreign_corridor_is_an_error() -> None:
    sim = Simulation(corridors=simulation().corridors)  # invariant checks off
    foreign = simulation().corridors[0]
    start_mission(sim.registry, sim.missions, aircraft("a"), foreign)
    with pytest.raises(ValueError, match="not part of this simulation"):
        decision_interval(sim)


def trajectories(order: list[int]) -> np.ndarray:
    sim = simulation()
    planes = [aircraft(f"a{i}") for i in range(4)]
    for i in order:  # insertion order must not matter
        start_mission(
            sim.registry,
            sim.missions,
            planes[i],
            sim.corridors[0],
            300.0 - 70 * i,
            12.0,
        )
    rows = []
    for _ in range(300):
        decision_interval(sim)
        rows.append(
            np.concatenate([np.concatenate([p.position, p.velocity]) for p in planes])
        )
    return np.asarray(rows)


def test_runs_are_deterministic_and_insertion_order_independent() -> None:
    reference = trajectories([0, 1, 2, 3])
    assert np.array_equal(reference, trajectories([0, 1, 2, 3]))
    # References enter the formation in a different order; aircraft are
    # still iterated by id, so the physics must be identical.
    assert np.array_equal(reference, trajectories([3, 1, 0, 2]))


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


def runtime_imports(path: Path) -> list[str]:
    """Return modules imported at runtime (outside ``if TYPE_CHECKING:``)."""

    tree = ast.parse(path.read_text())
    typing_only: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.If) and getattr(node.test, "id", "") == "TYPE_CHECKING":
            typing_only.update(id(child) for child in ast.walk(node))
    modules: list[str] = []
    for node in ast.walk(tree):
        if id(node) in typing_only:
            continue
        if isinstance(node, ast.ImportFrom) and node.module:
            modules.append(node.module)
        elif isinstance(node, ast.Import):
            modules.extend(alias.name for alias in node.names)
    return modules


def test_models_never_import_nodes_or_simulation_at_runtime() -> None:
    allowed = {"loom.nodes.aircraft_motion.neighborhood"}  # V2: pilots only
    for path in (SRC / "models").rglob("*.py"):
        for module in runtime_imports(path):
            if not module.startswith(("loom.nodes", "loom.simulation")):
                continue
            assert path.parent.name == "pilot" and module in allowed, (path, module)


def test_nodes_do_not_import_each_other_or_the_simulation() -> None:
    allowed = {("piloting", "loom.nodes.aircraft_motion.neighborhood")}
    for package in ("aircraft_motion", "reference_motion", "piloting"):
        for path in (SRC / "nodes" / package).rglob("*.py"):
            for module in runtime_imports(path):
                assert not module.startswith("loom.simulation"), (path, module)
                if module.startswith("loom.nodes.") and module.split(".")[2] != package:
                    assert (package, module) in allowed, (path, module)
