"""The Rust engine runs the same physics as the Python engine (item SP, D-31).

Every golden scenario and two scenes of the pace bench run with both engines.
Expected: the same aircraft at the same decision boundaries, the same event
lists (times and ids), and positions within 1 mm and speeds within 1 mm/s.
"""

import dataclasses
import os
import sys
from pathlib import Path

import numpy as np
import pytest

import golden
from loom import decision_interval
from loom.simulation import kernel
from loom.simulation import simulation as simulation_module

if os.environ.get("LOOM_REQUIRE_KERNEL") and not kernel.available():
    raise RuntimeError("LOOM_REQUIRE_KERNEL is set but loom_kernel does not import")
pytestmark = pytest.mark.skipif(
    not kernel.available(), reason="loom_kernel is not built"
)

ROOT = Path(__file__).resolve().parents[1]
TOLERANCE = 1e-3


def record_with(engine: str, name: str) -> golden.Arrays:
    original = simulation_module.Simulation.__post_init__

    def post_init(self: simulation_module.Simulation) -> None:
        original(self)
        self.config = dataclasses.replace(self.config, engine=engine)

    simulation_module.Simulation.__post_init__ = post_init  # type: ignore[method-assign]
    try:
        return golden.record(name)
    finally:
        simulation_module.Simulation.__post_init__ = original  # type: ignore[method-assign]


def assert_same(a: golden.Arrays, b: golden.Arrays) -> None:
    np.testing.assert_array_equal(a["time"], b["time"])
    np.testing.assert_array_equal(a["offsets"], b["offsets"])
    np.testing.assert_array_equal(a["ids"], b["ids"])
    np.testing.assert_array_equal(a["kind"], b["kind"])
    assert np.max(np.abs(a["pos"] - b["pos"]), initial=0.0) < TOLERANCE
    assert np.max(np.abs(a["vel"] - b["vel"]), initial=0.0) < TOLERANCE
    for key in (
        "intrusion_aircraft",
        "intrusion_leader",
        "overlap_first",
        "overlap_second",
    ):
        np.testing.assert_array_equal(a[key], b[key])
    np.testing.assert_allclose(a["intrusion_time"], b["intrusion_time"], atol=1e-12)


@pytest.mark.slow
@pytest.mark.parametrize("scenario", list(golden.SCENARIOS))
def test_golden_scenarios_match(scenario: str) -> None:
    assert_same(record_with("python", scenario), record_with("rust", scenario))


def bench_run(engine: str, n: int, seconds: float, length: float = 5000.0):
    sys.path.insert(0, str(ROOT / "benchmarks"))
    import pace  # type: ignore[import-not-found]

    simulation = pace.build(n, "grid", length, 0.5, 60.0, 4)
    simulation.config = dataclasses.replace(simulation.config, engine=engine)
    for _ in range(round(seconds * 15)):
        decision_interval(simulation)
    return simulation


@pytest.mark.slow
def test_crossing_grid_with_contacts_and_landings_matches() -> None:
    # 4 x 4 crossing corridors of 1 km, 160 aircraft for 120 s: every aircraft
    # lands or is lost; intrusions and contacts at the crossings.
    py, rs = (
        bench_run("python", 160, 120.0, 1000.0),
        bench_run("rust", 160, 120.0, 1000.0),
    )
    assert py.collisions and py.floor_intrusions
    assert py.registry.lost_ids == rs.registry.lost_ids
    assert [(c.time, c.first, c.second) for c in py.collisions] == [
        (c.time, c.first, c.second) for c in rs.collisions
    ]
    assert [(e.time, e.aircraft, e.leader) for e in py.floor_intrusions] == [
        (e.time, e.aircraft, e.leader) for e in rs.floor_intrusions
    ]
    assert py.registry.active_ids == rs.registry.active_ids
    assert py._landed == rs._landed
    for aircraft_id in py.registry.active_ids:
        a, b = py.registry.aircraft[aircraft_id], rs.registry.aircraft[aircraft_id]
        assert np.max(np.abs(a.position - b.position)) < TOLERANCE
        assert np.max(np.abs(a.velocity - b.velocity)) < TOLERANCE
    for lane_py, lane_rs in zip(
        [lane for c in py.corridors for lane in c.lanes],
        [lane for c in rs.corridors for lane in c.lanes],
        strict=True,
    ):
        assert len(lane_py.formation.in_transit) == len(lane_rs.formation.in_transit)
        assert len(lane_py.formation.at_destination) == len(
            lane_rs.formation.at_destination
        )


def test_negative_a_changed_equation_is_caught() -> None:
    # A wrong engine must fail the comparison: shift one aircraft by 1 cm.
    a = record_with("python", "x1")
    b = {key: value.copy() for key, value in a.items()}
    b["pos"][len(b["pos"]) // 2, 0] += 0.01
    with pytest.raises(AssertionError):
        assert_same(a, b)
