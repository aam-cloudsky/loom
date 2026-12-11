"""Measure the pace of a session of the service: simulated seconds per real second.

The session is advanced in process, with no pacing, so the result is the
highest rate the paced clock can reach on this machine for this network.

    uv run python tools/service_pace.py
    uv run python tools/service_pace.py --description network.json --seconds 300

Without ``--description`` the network is a chain of two-way corridors of
lengths spread between ``--shortest`` and ``--longest`` meters, with a few
crossings: a stand-in of the size a client is expected to send.
"""

import argparse
import json
import platform
import statistics
import time
from pathlib import Path
from typing import Any

from loom.service import Session, parse_description

A_MAX = 5.6618720173484425  # g tan(30 deg), as in the YAML configurations


def chain(
    corridors: int, shortest: float, longest: float, fleet: int, interval: float
) -> dict[str, Any]:
    """A zigzag chain of ``corridors`` two-way corridors, plus one crossing in four."""

    ports: dict[str, list[float]] = {"P0": [0.0, 0.0]}
    listed: list[dict[str, Any]] = []
    x = 0.0

    def add(a: str, b: str) -> None:
        listed.append(
            {
                "between": [a, b],
                "width": 10.0,
                "min_speed": 5.0,
                "reserve": 0.2,
                "operating_speed": 15.0,
                "fleet": {a: fleet, b: fleet},
            }
        )

    index = 0
    while len(listed) < corridors:
        index += 1
        share = (index - 1) / max(1, corridors - 1)
        length = shortest + (longest - shortest) * share
        x += length * 0.8
        ports[f"P{index}"] = [x, length * 0.6 * (1 if index % 2 else -1)]
        add(f"P{index - 1}", f"P{index}")
        if index % 4 == 0 and len(listed) < corridors:
            # A corridor that crosses the chain, between two new droneports.
            ports[f"X{index}a"] = [x - length * 0.4, length]
            ports[f"X{index}b"] = [x - length * 0.4, -length]
            add(f"X{index}a", f"X{index}b")
    return {
        "version": 1,
        "aircraft": {
            "radius": 2.08,
            "v_max": 20.0,
            "a_max": A_MAX,
            "b_max": A_MAX,
            "j_max": 20.0,
            "t_react": 1.0,
        },
        "droneports": ports,
        "corridors": listed,
        "demand": {"interval": interval},
    }


def measure(document: dict[str, Any], seconds: float) -> dict[str, float]:
    session = Session(parse_description(document))
    intervals = round(seconds * 15)
    active: list[int] = []
    began = time.perf_counter()
    for _ in range(intervals):
        session.step()
        active.append(len(session.simulation.registry.active_ids))
    elapsed = time.perf_counter() - began
    state = session.state()
    return {
        "rate": session.time / elapsed,
        "real_seconds": elapsed,
        "active_mean": statistics.fmean(active),
        "active_max": max(active),
        "delivered": state["packages"]["delivered"],
        "released": state["packages"]["released"],
        "collisions": state["collisions"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--description", type=Path)
    parser.add_argument("--corridors", type=int, default=16)
    parser.add_argument("--shortest", type=float, default=2000.0)
    parser.add_argument("--longest", type=float, default=10000.0)
    parser.add_argument("--fleet", type=int, default=2)
    parser.add_argument("--interval", type=float, default=60.0)
    parser.add_argument("--seconds", type=float, default=300.0)
    parser.add_argument("--repetitions", type=int, default=3)
    arguments = parser.parse_args()

    if arguments.description is not None:
        document = json.loads(arguments.description.read_text())
    else:
        document = chain(
            arguments.corridors,
            arguments.shortest,
            arguments.longest,
            arguments.fleet,
            arguments.interval,
        )
    print(
        f"{len(document['corridors'])} two-way corridors, "
        f"{len(document['droneports'])} droneports, "
        f"{arguments.seconds:g} s of simulated time, "
        f"{platform.machine()} {platform.system()}, Python {platform.python_version()}"
    )
    rates = []
    for repetition in range(1, arguments.repetitions + 1):
        result = measure(document, arguments.seconds)
        rates.append(result["rate"])
        print(
            f"run {repetition}: {result['rate']:.2f} simulated s per real s "
            f"({result['real_seconds']:.1f} s); aircraft flying "
            f"mean {result['active_mean']:.1f}, max {result['active_max']:.0f}; "
            f"released {result['released']:.0f}, delivered {result['delivered']:.0f}, "
            f"collisions {result['collisions']:.0f}"
        )
    spread = max(rates) - min(rates)
    print(f"rate reached: median {statistics.median(rates):.2f}, spread {spread:.2f}")


if __name__ == "__main__":
    main()
