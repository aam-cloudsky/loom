"""Examples stay in sync with the public API (they are part of the gates).

Test categories (decision A4, ``docs/testing.md``): these tests check that the
experiments *run* and that their pre-registered outcomes did not change
(**regression**). They do not require the experiments to pass: an
experiment may legitimately fail its criteria (a physically infeasible
scenario is a result, not a bug). When an intentional model change alters an
outcome, update the snapshot below and record why in ``docs/decisions.md``.
"""

import importlib.util
import os
import sys
from pathlib import Path
from types import ModuleType
from typing import Any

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


# Regression snapshots: pre-registered criterion -> outcome at commit 8e71177.
X1_OUTCOMES = {
    "physical limits every step": True,
    "max e_p (m)": True,
    "cruise RMS e_p (m)": True,
    "cruise RMS e_v (m/s)": True,
    "cruise convergence e_p(end) - e_p(start) (m)": True,
    "longitudinal overshoot ratio": True,
    "mission completion time (s)": True,
}
X2_SEQUENTIAL_OUTCOMES = {
    "min surface clearance between the aircraft (m)": True,
    "physical limits every step (both aircraft)": True,
    "both missions completed": True,
}
X3_OUTCOMES = {
    "reference never reaches or passes the obstacle": True,
    "final reference gap to obstacle centre (m)": True,
    "final reference speed (m/s)": True,
    "min surface clearance aircraft-obstacle (m)": True,
}
X2_DESIRED_GAP_OUTCOMES = dict.fromkeys(X2_SEQUENTIAL_OUTCOMES, True)
X3_DEPARTURE_OUTCOMES = {
    "reference never reaches the obstacle while it is present": True,
    "min surface clearance aircraft-obstacle while present (m)": True,
    "reference speed in the last second before leaving (m/s)": True,
    "mission completed after the obstacle left (s)": True,
}


def outcomes(criteria: list[dict[str, object]]) -> dict[str, object]:
    return {str(c["name"]): c["passed"] for c in criteria}


@pytest.mark.regression
def test_x1_runs_and_reports_every_criterion() -> None:
    run = load(EXAMPLES / "x1" / "run.py", "x1_run")
    scenario = sys.modules["scenario"]
    outcome = run.simulate(scenario.load())
    result = outcome["result"]
    names = [c["name"] for c in result["criteria"]]
    assert len(names) == 7
    assert result["reported"]["completion_time_s"] is not None
    assert outcomes(result["criteria"]) == X1_OUTCOMES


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


@pytest.mark.slow
@pytest.mark.regression
def test_x2_and_x3_run_and_report_their_criteria() -> None:
    import loom

    x2 = load(EXAMPLES / "x2" / "run.py", "x2_run")
    config = loom.config.load(x2.DEFAULT_CONFIG)
    result = x2.run_case(config, config.sections["experiment"]["cases"]["sequential"])
    assert outcomes(result["criteria"]) == X2_SEQUENTIAL_OUTCOMES
    gap = x2.run_case(config, config.sections["experiment"]["cases"]["desired_gap"])
    assert outcomes(gap["criteria"]) == X2_DESIRED_GAP_OUTCOMES
    x3 = load(EXAMPLES / "x3" / "run.py", "x3_run")
    config3 = loom.config.load(x3.DEFAULT_CONFIG)
    outcome = x3.run_scheme(config3, "ballistic")
    assert outcomes(outcome["criteria"]) == X3_OUTCOMES
    assert outcome["reported"]["obstacle_moved_m"] == 0.0
    assert outcome["reported"]["floor_intrusions"] == 0
    leaves = x3.run_scheme(config3, "ballistic", leaves_at=130.0)
    assert outcomes(leaves["criteria"]) == X3_DEPARTURE_OUTCOMES
    for leaves_at, expected in ((None, X3_OUTCOMES), (130.0, X3_DEPARTURE_OUTCOMES)):
        default = x3.run_scheme(config3, "semi_implicit_euler", leaves_at=leaves_at)
        assert outcomes(default["criteria"]) == expected
    assert leaves["reported"]["obstacle_left_at_s"] is not None


def m3_short_level() -> tuple[dict[str, float], dict[str, Any], str]:
    import loom

    m3 = load(EXAMPLES / "m3_flow" / "run.py", "m3_run")
    config = loom.config.load(m3.DEFAULT_CONFIG)
    config.sections["experiment"]["duration"] = 20.0
    config.sections["experiment"]["warmup"] = 0.0
    base = m3.baselines(config)
    result = m3.run_level(config, 900.0)
    return base, result, m3.report(base, [result])


def test_m3_flow_runs_a_short_demand_level() -> None:
    base, result, report = m3_short_level()
    assert base["design_flow_per_hour"] > 0.0
    assert result["admitted"] >= 1
    assert "| demand /h |" in report


# Regression snapshot: recorded outcomes of the short M3 level at commit
# 60a490f (experiment outcomes, not requirements: they may change for a
# documented reason).
M3_SHORT_LEVEL_OUTCOMES = {"collisions": 0, "floor_intrusions": 0}


@pytest.mark.regression
def test_m3_flow_short_demand_level_outcomes() -> None:
    _, result, _ = m3_short_level()
    recorded = {key: result[key] for key in M3_SHORT_LEVEL_OUTCOMES}
    assert recorded == M3_SHORT_LEVEL_OUTCOMES
