"""X2 in the interactive viewer (case chosen with --case).

uv run --group examples python examples/x2/view.py --case sequential
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "viewer"))

import viewer  # noqa: E402

import loom  # noqa: E402

DEFAULT_CONFIG = HERE / "x2.yaml"


def make_builder(config: loom.LoadedConfig, case_name: str) -> viewer.Builder:
    settings = config.sections["experiment"]
    case = settings["cases"][case_name]

    def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
        sim, corridors = loom.build_simulation(config.world)
        corridor = corridors[settings["corridor"]]
        planes = [loom.make_aircraft(config.world, name) for name in ("lead", "trail")]
        if case["start"] == "desired_gap":
            lane = corridor.lanes[0]
            v, plane = float(case.get("speed", lane.operating_speed)), planes[0]
            gap = loom.slot(
                v,
                lane.min_speed,
                plane.t_react,
                plane.b_max,
                plane.radius,
                plane.radius,
            )
            lead = float(case["leader_progress"])
            for p, s in zip(planes, (lead, lead - gap), strict=True):
                loom.start_mission(sim.registry, sim.missions, p, corridor, s, v)
            return sim, None
        every = round(float(case["headway"]) / sim.config.decision_dt)

        def dispatch(s: loom.Simulation) -> None:
            if planes and s.decisions % every == 0:
                loom.start_mission(s.registry, s.missions, planes.pop(0), corridor)

        return sim, dispatch

    return build


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--case", default="sequential")
    known, rest = parser.parse_known_args()
    sys.argv = [sys.argv[0], *rest]
    config = loom.config.load(known.config)
    viewer.main(make_builder(config, known.case), f"Loom X2 - {known.case}", speed=4.0)
