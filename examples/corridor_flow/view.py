"""Corridor flow: compliant aircraft dispatched one after another.

A usage example of Loom's public API with a *consumer policy*: every
``--headway`` seconds of simulated time, one more aircraft starts a mission
at the corridor origin (takeoff abstracted), up to ``--count`` aircraft.
Loom provides the mechanisms (missions, IDM references, compliant pilots,
physics, arrival); the dispatch rule lives here, in the example.

This is not an experiment with acceptance criteria (that is X2); it is a
way to watch the mechanics with several aircraft.

    uv run --group examples python examples/corridor_flow/view.py
    uv run --group examples python examples/corridor_flow/view.py --headway 8 --count 20
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "x1"))
sys.path.insert(0, str(HERE.parent / "viewer"))

import scenario  # noqa: E402  (shared world parameters)
import viewer  # noqa: E402

import loom  # noqa: E402


def make_builder(headway: float, count: int) -> viewer.Builder:
    def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
        sim = loom.Simulation(
            corridors=[scenario.corridor()],
            config=loom.SimulationConfig(check_invariants=True),
        )
        every = round(headway / sim.config.decision_dt)
        dispatched = [0]

        def periodic_dispatch(s: loom.Simulation) -> None:
            if dispatched[0] < count and s.decisions % every == 0:
                plane = scenario.aircraft(f"uav-{dispatched[0]:03d}")
                loom.start_mission(s.registry, s.missions, plane, s.corridors[0])
                dispatched[0] += 1

        return sim, periodic_dispatch

    return build


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--headway", type=float, default=12.0)
    parser.add_argument("--count", type=int, default=12)
    known, rest = parser.parse_known_args()
    sys.argv = [sys.argv[0], *rest]
    viewer.main(
        make_builder(known.headway, known.count),
        f"Loom corridor flow - one aircraft every {known.headway:g} s",
        speed=8.0,
    )
