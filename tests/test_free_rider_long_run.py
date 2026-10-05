"""Long headless run of the interactive example with a scripted free rider."""

import math

import pytest

from helpers import load_example


@pytest.mark.slow
def test_600_s_scripted_free_rider_run() -> None:
    example = load_example()
    # Lighter traffic than the interactive default (spacing 125 m) keeps the
    # run within a few minutes; rates, physics and maneuvers are unchanged.
    result = example.run_headless(600.0, example.Scenario(spacing=250.0))
    assert result["simulated_s"] >= 600.0 - 1e-6
    assert result["ratio"] == pytest.approx(16.0, abs=1.0 / result["pilot_executions"])
    assert result["max_speed_ratio"] <= 1.0 + 1e-9
    assert result["arrivals"] > 0
    assert math.isfinite(result["min_free_rider_clearance_m"])
