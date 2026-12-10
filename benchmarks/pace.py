"""Pace bench (item SP): how fast Loom runs with N aircraft flying at once.

The scene is a set of straight two-way corridors of length L, laid side by side
(``--layout parallel``) or as a square grid that crosses (``--layout grid``).
Every lane starts filled with aircraft at even spacing, each at the operating
speed of its lane, so the measurement starts with N aircraft in flight and no
warm-up. The run covers ``--seconds`` of simulated time; aircraft placed in the
first 80% of each lane do not reach the end before the run is over.

Output: one CSV row with the ratio of simulated to wall time and the wall
seconds spent in each phase of a decision interval.

    uv run python benchmarks/pace.py --n 300 --seconds 10
"""

import argparse
import csv
import math
import platform
import sys
import time
from collections import defaultdict
from collections.abc import Callable
from typing import Any

import numpy as np

import loom.simulation.simulation as simulation_module
from loom import (
    Acceleration,
    Aircraft,
    CompliantPilot,
    Position,
    Simulation,
    SimulationConfig,
    Velocity,
    decision_interval,
    lane_capacity,
    two_way_corridors,
)
from loom.models.separation import AircraftProfile
from loom.simulation.scenario import start_mission

# FlyCart profile used by the DASC experiments; g tan(30 deg) as in the tests.
PROFILE = AircraftProfile(
    radius=2.08,
    v_max=20.0,
    a_max=5.6618720173484425,
    b_max=5.6618720173484425,
    j_max=20.0,
    t_react=1.0,
)
PHASES = (
    "decide",
    "dynamics",
    "landing",
    "contacts",
    "obstacles",
    "references",
    "kernel",
    "other",
)


def make_aircraft(aircraft_id: str) -> Aircraft:
    zero = np.zeros(3)
    return Aircraft(
        id=aircraft_id,
        pilot=CompliantPilot(),
        radius=PROFILE.radius,
        v_max=PROFILE.v_max,
        a_max=PROFILE.a_max,
        b_max=PROFILE.b_max,
        j_max=PROFILE.j_max,
        position=Position(zero.copy()),
        velocity=Velocity(zero.copy()),
        acceleration=Acceleration(zero.copy()),
        t_react=PROFILE.t_react,
    )


def build(
    n: int,
    layout: str,
    length: float,
    reserve: float,
    physics_hz: float,
    side: int = 4,
    engine: str = "python",
) -> Simulation:
    """Corridors and N aircraft already in flight."""

    capacity = lane_capacity(length, 5.0, reserve, PROFILE)
    lines: list[tuple[np.ndarray, np.ndarray]] = []
    if layout == "parallel":
        corridors_needed = max(
            1, math.ceil(n / (2 * 0.8 * capacity.available_aircraft))
        )
        for k in range(max(corridors_needed, 4)):
            y = 200.0 * k
            lines.append((np.array([0.0, y, 50.0]), np.array([length, y, 50.0])))
    else:
        for k in range(side):
            c = length * (k + 1) / (side + 1)
            lines.append((np.array([0.0, c, 50.0]), np.array([length, c, 50.0])))
            lines.append((np.array([c, 0.0, 50.0]), np.array([c, length, 50.0])))
    corridors = []
    for a, b in lines:
        corridors += two_way_corridors(
            Position(a),
            Position(b),
            width=10.0,
            min_speed=5.0,
            capacity_reserved=reserve,
            operating_speed=capacity.operating_speed,
        )
    simulation = Simulation(
        corridors, SimulationConfig(physics_dt=1.0 / physics_hz, engine=engine)
    )
    per_lane = [
        n // len(corridors) + (1 if i < n % len(corridors) else 0)
        for i in range(len(corridors))
    ]
    count = 0
    for corridor, m in zip(corridors, per_lane, strict=False):
        if m == 0:
            continue
        spacing = 0.8 * length / m
        if spacing < capacity.spacing * 0.999:
            raise SystemExit(
                f"{n} aircraft do not fit: spacing {spacing:.1f} m "
                f"< {capacity.spacing:.1f} m"
            )
        for j in range(m):
            start_mission(
                simulation.registry,
                simulation.missions,
                make_aircraft(f"a{count}"),
                corridor,
                progress=j * spacing + 1.0,
                speed=capacity.operating_speed,
            )
            count += 1
    return simulation


def timed(
    name: str, sink: dict[str, float], function: Callable[..., Any]
) -> Callable[..., Any]:
    def wrapper(*args: Any, **kwargs: Any) -> Any:
        start = time.perf_counter()
        try:
            return function(*args, **kwargs)
        finally:
            sink[name] += time.perf_counter() - start

    return wrapper


def instrument(sink: dict[str, float]) -> None:
    """Time each phase by wrapping the functions the simulation module calls."""

    m = simulation_module
    m.piloting = type(
        "P", (), {"decide": staticmethod(timed("decide", sink, m.piloting.decide))}
    )
    m.aircraft_motion = type(
        "A",
        (),
        {"advance": staticmethod(timed("dynamics", sink, m.aircraft_motion.advance))},
    )
    m.reference_motion = type(
        "R",
        (),
        {
            "advance": staticmethod(
                timed("references", sink, m.reference_motion.advance)
            )
        },
    )
    m.ObstacleIndex.__init__ = timed("obstacles", sink, m.ObstacleIndex.__init__)
    m.ObstacleIndex.obstacles = timed("obstacles", sink, m.ObstacleIndex.obstacles)
    m.Simulation._land = timed("landing", sink, m.Simulation._land)
    m.Simulation._detect_contacts = timed(
        "contacts", sink, m.Simulation._detect_contacts
    )
    from loom.simulation import kernel

    kernel.step = timed("kernel", sink, kernel.step)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--n", type=int, default=100)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--layout", choices=("parallel", "grid"), default="grid")
    parser.add_argument("--length", type=float, default=5000.0)
    parser.add_argument("--reserve", type=float, default=0.5)
    parser.add_argument("--physics-hz", type=float, default=60.0)
    parser.add_argument(
        "--side", type=int, default=8, help="corridors per direction in the grid layout"
    )
    parser.add_argument("--engine", choices=("python", "rust"), default="python")
    parser.add_argument(
        "--phases", action="store_true", help="time each phase (small overhead)"
    )
    parser.add_argument("--header", action="store_true")
    args = parser.parse_args()

    sink: dict[str, float] = defaultdict(float)
    if args.phases:
        instrument(sink)
    simulation = build(
        args.n,
        args.layout,
        args.length,
        args.reserve,
        args.physics_hz,
        args.side,
        args.engine,
    )
    intervals = round(args.seconds / simulation.config.decision_dt)
    active = []
    start = time.perf_counter()
    for _ in range(intervals):
        decision_interval(simulation)
        active.append(len(simulation.registry.active_ids))
    wall = time.perf_counter() - start
    sink["other"] = (
        max(0.0, wall - sum(sink[p] for p in PHASES if p != "other"))
        if args.phases
        else 0.0
    )

    row = {
        "n": args.n,
        "engine": args.engine,
        "layout": args.layout,
        "lanes": sum(len(c.lanes) for c in simulation.corridors),
        "physics_hz": args.physics_hz,
        "sim_s": round(simulation.time, 3),
        "wall_s": round(wall, 3),
        "ratio": round(simulation.time / wall, 4),
        "active_mean": round(float(np.mean(active)), 1),
        "collisions": len(simulation.collisions),
        "intrusions": len(simulation.floor_intrusions),
        **{f"{p}_s": round(sink[p], 3) for p in PHASES},
        "python": platform.python_version(),
        "machine": platform.machine(),
    }
    writer = csv.DictWriter(sys.stdout, fieldnames=list(row))
    if args.header:
        writer.writeheader()
    writer.writerow(row)


if __name__ == "__main__":
    main()
