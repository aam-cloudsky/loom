"""The numbers of docs/model.md are the numbers the code computes.

Each quantity is computed through Loom's own functions from the default
configuration (examples/m3_flow/flow.yaml), rounded to the precision the
document prints, and the printed text must appear in docs/model.md. A change
of a default or of an equation that moves a printed number fails here.
"""

import math
from pathlib import Path

import pytest

import loom

ROOT = Path(__file__).resolve().parents[1]
MODEL = (ROOT / "docs" / "model.md").read_text()
CONFIG = loom.config.load(ROOT / "examples" / "m3_flow" / "flow.yaml")
PROFILE = CONFIG.world.aircraft.profile
LANE = CONFIG.world.corridors["main"].lanes[0]
LENGTH = 500.0
V_MIN = LANE.min_speed


def slot(speed: float) -> float:
    p = PROFILE
    return loom.slot(speed, V_MIN, p.t_react, p.b_max, p.radius, p.radius)


def capacity(length: float, reserve: float) -> loom.LaneCapacity:
    return loom.lane_capacity(length, V_MIN, reserve, PROFILE)


def printed(text: str) -> None:
    assert text in MODEL, f"docs/model.md does not print {text!r}"


def test_configuration_values_are_the_documented_defaults() -> None:
    p = PROFILE
    assert (p.radius, p.v_max, p.j_max, p.t_react) == (2.08, 20.0, 20.0, 1.0)
    assert p.a_max == pytest.approx(9.80665 * math.tan(math.radians(30.0)))
    assert p.b_max == p.a_max
    assert (V_MIN, LANE.capacity_reserved, LANE.width) == (5.0, 0.2, 50.0)
    simulation = CONFIG.world.simulation
    assert simulation.decision_dt == 1.0 / 15.0
    assert simulation.physics_dt == 1.0 / 240.0
    assert simulation.substeps == 16
    printed(f"| maximum acceleration | a_max | {p.a_max:.4f} m/s² (g·tan 30°) |")


def test_separation_quantities() -> None:
    p = PROFILE
    floor = slot(V_MIN)
    d_safe = p.v_max * p.t_react + p.v_max**2 / (2.0 * p.b_max)
    c_min = V_MIN * p.t_react + V_MIN**2 / (2.0 * p.b_max) - p.radius
    printed(f"| floor slot(v_min) | Eq. 10 | {floor:.2f} m |")
    printed(
        f"| floor clearance slot(v_min) − 2r | Eq. 9 | {floor - 2 * p.radius:.2f} m |"  # noqa: RUF001
    )
    printed(f"| separation minimum c_min | Eq. 27 | {c_min:.2f} m |")
    printed(f"| repulsion range d_safe | Eq. 21 | {d_safe:.2f} m |")
    printed(f"({d_safe:.2f} m by default)")
    printed(f"({c_min:.2f} m by default)")
    printed(f"({floor:.2f} m for the default aircraft and v_min = 5 m/s)")


def test_separation_minimum_matches_the_recorder() -> None:
    sim, corridors = loom.build_simulation(CONFIG.world)
    lane = corridors["main"].lanes[0]
    for name, x in (("a", 100.0), ("b", 300.0)):
        plane = loom.make_aircraft(CONFIG.world, name)
        loom.start_mission(
            sim.registry, sim.missions, plane, corridors["main"], progress=x
        )
    recorder = loom.TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert lane.min_speed == V_MIN
    assert f"{recorder.separation_minimum:.2f}" == "5.13"


def test_pilot_quantities() -> None:
    p = PROFILE
    tracking = p.radius
    omega = math.sqrt(p.a_max / tracking)
    scale = 0.5 * math.sqrt(p.a_max * tracking)
    rise = p.a_max / p.j_max
    printed(f"| natural frequency ω_n = √(a_max/λ) | Eq. 19 | {omega:.2f} rad/s |")
    printed(f"| velocity scale V = ½·√(a_max·λ) | Eq. 19 | {scale:.2f} m/s |")
    printed(f"| time to full acceleration a_max / j_max | | {rise:.2f} s |")


def test_capacity_of_the_default_lane() -> None:
    c = capacity(LENGTH, 0.2)
    printed(f"| maximum count N_max | Eq. 22 | {c.max_aircraft} |")
    printed(f"| available count N_av | Eq. 23 | {c.available_aircraft} |")
    printed(f"| design spacing s | Eq. 24 | {c.spacing:.2f} m |")
    printed(f"| operating speed v_op | Eq. 25 | {c.operating_speed:.2f} m/s |")
    printed(f"| design headway s / v_op | | {c.spacing / c.operating_speed:.2f} s |")
    printed(f"| design flow v_op / s | | {c.entry_flow_per_hour:.0f} per hour |")
    printed(
        f"N_max = {c.max_aircraft}, N_av = {c.available_aircraft}, "
        f"s = {c.spacing:.2f} m, v_op = {c.operating_speed:.2f} m/s, a design "
        f"headway of {c.spacing / c.operating_speed:.2f} s and a design flow of "
        f"{c.entry_flow_per_hour:.0f} aircraft per hour"
    )


def test_speed_of_maximum_equilibrium_flow() -> None:
    p = PROFILE
    v_star = max(math.sqrt(2 * p.radius * 2 * p.b_max), V_MIN)
    printed(f"| speed of maximum equilibrium flow v* | Eq. 26 | {v_star:.2f} m/s |")
    flows = [v / slot(v) for v in [V_MIN + 0.001 * k for k in range(15000)]]
    best = V_MIN + 0.001 * max(range(len(flows)), key=flows.__getitem__)
    assert best == pytest.approx(v_star, abs=2e-3)


def test_design_flow_table_over_the_reserve() -> None:
    reserves = [k / 10 for k in range(10)]
    rows = [capacity(LENGTH, r) for r in reserves]
    printed("| N_av | " + " | ".join(str(c.available_aircraft) for c in rows) + " |")
    spacing = [
        f"{c.spacing:.2f}" if c.spacing < 100 else f"{c.spacing:.1f}" for c in rows
    ]
    printed("| s (m) | " + " | ".join(spacing) + " |")
    printed(
        "| v_op (m/s) | " + " | ".join(f"{c.operating_speed:.2f}" for c in rows) + " |"
    )
    printed(
        "| design flow (per hour) | "
        + " | ".join(f"{c.entry_flow_per_hour:.0f}" for c in rows)
        + " |"
    )
    best = max(rows, key=lambda c: c.entry_flow_per_hour)
    assert reserves[rows.index(best)] == 0.2


def test_x1_lane_capacity() -> None:
    c = capacity(2000.0, 0.2)
    printed(
        f"N_max = {c.max_aircraft}, N_av = {c.available_aircraft}, "
        f"v_op = {c.operating_speed:.2f} m/s"
    )
