"""M3 flow in the interactive viewer (Poisson demand, admission queue).

uv run --group examples python examples/m3_flow/view.py --demand 1200
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "viewer"))

import run as m3  # noqa: E402
import viewer  # noqa: E402

import loom  # noqa: E402


def make_builder(config: loom.LoadedConfig, per_hour: float) -> viewer.Builder:
    def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
        return m3.build(config, per_hour)

    return build


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=str(m3.DEFAULT_CONFIG))
    parser.add_argument("--demand", type=float, default=None)
    known, rest = parser.parse_known_args()
    sys.argv = [sys.argv[0], *rest]
    config = loom.config.load(known.config)
    demand = known.demand or float(
        config.sections["experiment"]["viewer_demand_per_hour"]
    )
    viewer.main(
        make_builder(config, demand), f"Loom M3 - demand {demand:g}/h", speed=4.0
    )
