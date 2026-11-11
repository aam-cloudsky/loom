"""The numbers of docs/model.md are the numbers the code computes.

Each quantity is computed through Loom's own functions from the default
aircraft profile (examples/m3_flow/flow.yaml) and the lane of the experiment
(Section 3.2: L = 5000 m, w = 10 m), rounded to the precision the document
prints, and the printed text must appear in docs/model.md. A change of a
default or of an equation that moves a printed number fails here.
"""

import math
from pathlib import Path

import loom

ROOT = Path(__file__).resolve().parents[1]
MODEL = (ROOT / "docs" / "model.md").read_text()
CONFIG = loom.config.load(ROOT / "examples" / "m3_flow" / "flow.yaml")
PROFILE = CONFIG.world.aircraft.profile
V_MIN = CONFIG.world.corridors["main"].lanes[0].min_speed
LENGTH = 5000.0
WIDTH = 10.0
RESERVES = [k / 10 for k in range(10)]
DUTY_CYCLES = (0.01, 0.02, 0.05, 0.1, 0.2, 0.3)


def printed(text: str) -> None:
    assert text in MODEL, f"docs/model.md does not print {text!r}"


def d_safe() -> float:
    p = PROFILE
    return p.v_max * p.t_react + p.v_max**2 / (2.0 * p.b_max)


def approach() -> float:
    return d_safe() + PROFILE.radius - WIDTH / 2.0


def blocking_length() -> float:
    return WIDTH + 2.0 * PROFILE.radius


def capacity(reserve: float) -> loom.LaneCapacity:
    return loom.lane_capacity(LENGTH, V_MIN, reserve, PROFILE)


def critical_speed(v_op: float) -> float:
    p = PROFILE
    return approach() / (p.t_react + v_op / p.b_max)


def test_profile_values() -> None:
    p = PROFILE
    assert (p.radius, p.v_max, p.t_react, V_MIN) == (2.08, 20.0, 1.0, 5.0)
    printed(f"b = {p.b_max:.2f} m/s²")
    printed(f"d_safe = {d_safe():.2f} m")
    printed(f"B = {blocking_length():.2f} m")
    printed(f"the diameter is {math.hypot(2.80, 3.085):.2f} m")


def test_operating_point_table() -> None:
    rows = [capacity(r) for r in RESERVES]
    printed("| N_av | " + " | ".join(str(c.available_aircraft) for c in rows) + " |")
    printed(
        "| v_op (m/s) | " + " | ".join(f"{c.operating_speed:.2f}" for c in rows) + " |"
    )
    printed(
        "| nominal latency L / v_op (s) | "
        + " | ".join(f"{LENGTH / c.operating_speed:.0f}" for c in rows)
        + " |"
    )
    printed(
        "| design flow (per hour) | "
        + " | ".join(f"{c.entry_flow_per_hour:.0f}" for c in rows)
        + " |"
    )
    printed(
        "| critical speed v_c (m/s) | "
        + " | ".join(f"{critical_speed(c.operating_speed):.1f}" for c in rows)
        + " |"
    )


def test_critical_speed_statement() -> None:
    printed(f"Δ = d_safe + r − w/2 = {approach():.2f} m")  # noqa: RUF001
    above = [r for r in RESERVES if critical_speed(capacity(r).operating_speed) > 20.0]
    assert above == [0.0, 0.1, 0.2, 0.3, 0.4]
    printed("for R ≤ 0.4")


def test_mean_distance_levels() -> None:
    levels = ", ".join(f"{blocking_length() / d:.0f}" for d in DUTY_CYCLES[:-1])
    last = f"{blocking_length() / DUTY_CYCLES[-1]:.0f}"
    printed(f"no intruder; {levels} and {last} m")


def test_grid_size_and_warm_up_bound() -> None:
    printed(f"= {len(RESERVES) * (1 + len(DUTY_CYCLES) * 8 * 3)} runs")
    printed(f"{2 * LENGTH / capacity(0.0).operating_speed:.0f} s at R = 0")
