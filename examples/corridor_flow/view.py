"""Corridor flow: compliant aircraft dispatched one after another.

A usage example of Loom's public API with a *consumer policy*: every
``headway`` seconds of simulated time, one more aircraft starts a mission
at the corridor origin (takeoff abstracted), up to ``count`` aircraft.
Loom provides the mechanisms (missions, IDM references, compliant pilots,
physics, arrival); the dispatch rule lives here, in the example.

World and policy come from ``corridor_flow.yaml`` (or ``--config``);
``--headway`` and ``--count`` override the file.

This is not an experiment with acceptance criteria (that is X2); it is a
way to watch the mechanics with several aircraft.

    uv run --group examples python examples/corridor_flow/view.py
    uv run --group examples python examples/corridor_flow/view.py --headway 8 --count 20
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "viewer"))

import viewer  # noqa: E402

import loom  # noqa: E402

DEFAULT_CONFIG = HERE / "corridor_flow.yaml"


def make_builder(
    config: loom.LoadedConfig, headway: float | None = None, count: int | None = None
) -> viewer.Builder:
    settings = config.sections["experiment"]
    headway = float(settings["headway"]) if headway is None else headway
    count = int(settings["count"]) if count is None else count

    def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
        sim, corridors = loom.build_simulation(config.world)
        corridor = corridors[settings["corridor"]]
        every = round(headway / sim.config.decision_dt)
        dispatched = [0]

        def periodic_dispatch(s: loom.Simulation) -> None:
            if dispatched[0] < count and s.decisions % every == 0:
                plane = loom.make_aircraft(
                    config.world, settings["aircraft_type"], f"uav-{dispatched[0]:03d}"
                )
                loom.start_mission(s.registry, s.missions, plane, corridor)
                dispatched[0] += 1

        return sim, periodic_dispatch

    return build


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--headway", type=float, default=None)
    parser.add_argument("--count", type=int, default=None)
    known, rest = parser.parse_known_args()
    sys.argv = [sys.argv[0], *rest]
    config = loom.config.load(known.config)
    builder = make_builder(config, known.headway, known.count)
    headway = known.headway or config.sections["experiment"]["headway"]
    viewer.main(
        builder,
        f"Loom corridor flow - one aircraft every {headway:g} s",
        speed=float(config.sections["experiment"].get("viewer_speed", 8.0)),
    )
