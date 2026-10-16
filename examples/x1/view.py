"""X1 in the interactive viewer: watch one aircraft follow its reference.

uv run --group examples python examples/x1/view.py
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "viewer"))

import scenario  # noqa: E402
import viewer  # noqa: E402

import loom  # noqa: E402


def build() -> tuple[loom.Simulation, loom.DispatchPolicy | None]:
    sim, _ = scenario.build()
    return sim, None


if __name__ == "__main__":
    viewer.main(build, "Loom X1 - one aircraft follows its reference", speed=4.0)
