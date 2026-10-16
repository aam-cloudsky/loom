"""X1 in the interactive viewer: watch one aircraft follow its reference.

uv run --group examples python examples/x1/view.py
uv run --group examples python examples/x1/view.py --config my_x1.yaml
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "viewer"))

import scenario  # noqa: E402
import viewer  # noqa: E402

import loom  # noqa: E402


def make_builder(config: loom.LoadedConfig) -> viewer.Builder:
    def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
        sim, _ = scenario.build(config)
        return sim, None

    return build


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    known, rest = parser.parse_known_args()
    sys.argv = [sys.argv[0], *rest]
    viewer.main(
        make_builder(scenario.load(known.config)),
        "Loom X1 - one aircraft follows its reference",
        speed=4.0,
    )
