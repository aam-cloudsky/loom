"""Examples stay in sync with the public API (they are part of the gates)."""

import importlib.util
import os
import sys
from pathlib import Path
from types import ModuleType

import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def load(path: Path, name: str) -> ModuleType:
    sys.path.insert(0, str(path.parent))
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def test_x1_runs_and_reports_every_criterion() -> None:
    run = load(EXAMPLES / "x1" / "run.py", "x1_run")
    scenario = sys.modules["scenario"]
    outcome = run.simulate(scenario.load())
    result = outcome["result"]
    names = [c["name"] for c in result["criteria"]]
    assert len(names) == 7
    assert result["reported"]["completion_time_s"] is not None
    assert all(c["passed"] in (True, False, None) for c in result["criteria"])


def test_x1_metrics_on_known_signals() -> None:
    import numpy as np

    metrics = load(EXAMPLES / "x1" / "metrics.py", "x1_metrics")
    e_long = np.array([0.0, -10.0, -4.0, 2.0, 0.5, 0.0])
    ratio, largest = metrics.overshoot_ratio(e_long)
    assert largest == 10.0 and ratio == pytest.approx(0.2)
    t = np.arange(0.0, 30.0, 1.0)
    speed = np.where(t >= 5.0, 15.0, 10.0)
    assert metrics.cruise_window(t, speed, 15.0) == (15, 30)


def test_viewer_runs_headless() -> None:
    pytest.importorskip("pygame")
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
    import loom

    view = load(EXAMPLES / "corridor_flow" / "view.py", "corridor_flow_view")
    viewer = sys.modules["viewer"]
    config = loom.config.load(view.DEFAULT_CONFIG)
    app = viewer.Viewer(view.make_builder(config, 4.0, 3), "test", speed=16.0)
    app.loop(max_frames=60)
    assert app.error is None
    assert app.sim.decisions > 0


def test_x2_and_x3_run_and_report_their_criteria() -> None:
    import loom

    x2 = load(EXAMPLES / "x2" / "run.py", "x2_run")
    config = loom.config.load(x2.DEFAULT_CONFIG)
    result = x2.run_case(config, config.sections["experiment"]["cases"]["sequential"])
    assert len(result["criteria"]) == 3
    x3 = load(EXAMPLES / "x3" / "run.py", "x3_run")
    config3 = loom.config.load(x3.DEFAULT_CONFIG)
    outcome = x3.run_scheme(config3, "ballistic")
    assert len(outcome["criteria"]) == 4
    assert outcome["reported"]["obstacle_moved_m"] == 0.0
    assert outcome["reported"]["floor_intrusions"] == 0
    leaves = x3.run_scheme(config3, "ballistic", leaves_at=130.0)
    assert len(leaves["criteria"]) == 4
    assert leaves["reported"]["obstacle_left_at_s"] is not None


def test_m3_flow_runs_a_short_demand_level() -> None:
    import loom

    m3 = load(EXAMPLES / "m3_flow" / "run.py", "m3_run")
    config = loom.config.load(m3.DEFAULT_CONFIG)
    config.sections["experiment"]["duration"] = 20.0
    config.sections["experiment"]["warmup"] = 0.0
    base = m3.baselines(config)
    assert base["entry_capacity_per_hour"] > 0.0
    result = m3.run_level(config, 900.0)
    assert result["admitted"] >= 1
    assert result["collisions"] == 0
    assert result["floor_intrusions"] == 0
    assert "| demand /h |" in m3.report(base, [result])
