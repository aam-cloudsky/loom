"""X3 in the interactive viewer: a reference approaching a hovering aircraft.

uv run --group examples python examples/x3/view.py
uv run --group examples python examples/x3/view.py --scheme ballistic
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "viewer"))

import run as x3  # noqa: E402
import viewer  # noqa: E402

import loom  # noqa: E402


def make_builder(config: loom.LoadedConfig, scheme: str) -> viewer.Builder:
    def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
        sim, _, _ = x3.build(config, scheme)
        return sim, None

    return build


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=str(x3.DEFAULT_CONFIG))
    parser.add_argument("--scheme", default="semi_implicit_euler")
    known, rest = parser.parse_known_args()
    sys.argv = [sys.argv[0], *rest]
    config = loom.config.load(known.config)
    viewer.main(
        make_builder(config, known.scheme), f"Loom X3 - {known.scheme}", speed=4.0
    )
