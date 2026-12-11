"""Physics-rate convergence (item SP, D-30): golden scenarios at 60 and 120 Hz.

For each scenario the decision-boundary samples are compared aircraft by
aircraft, wherever the same aircraft is present at the same time: the largest
position and speed difference, and the counts of intrusions, overlaps and
active samples.

    uv run python benchmarks/convergence.py
"""

import dataclasses
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
import golden
from loom.simulation import simulation as simulation_module

ORIGINAL = simulation_module.Simulation.__post_init__


def at_rate(hz: float):
    def post_init(self):
        ORIGINAL(self)
        self.config = dataclasses.replace(self.config, physics_dt=1.0 / hz)

    return post_init


def samples(arrays):
    out = {}
    for i, t in enumerate(arrays["time"]):
        lo, hi = int(arrays["offsets"][i]), int(arrays["offsets"][i + 1])
        for j in range(lo, hi):
            if arrays["kind"][j] == golden.AIRCRAFT:
                out[(round(float(t), 6), str(arrays["ids"][j]))] = (
                    arrays["pos"][j],
                    arrays["vel"][j],
                )
    return out


def main() -> None:
    print(
        "scenario,hz,wall_s,common_samples,max_position_m,max_speed_mps,intrusions,ref_intrusions,overlaps,ref_overlaps"
    )
    for name in golden.SCENARIOS:
        simulation_module.Simulation.__post_init__ = at_rate(240.0)
        reference = golden.record(name)
        base = samples(reference)
        for hz in (120.0, 60.0):
            simulation_module.Simulation.__post_init__ = at_rate(hz)
            start = time.perf_counter()
            arrays = golden.record(name)
            wall = time.perf_counter() - start
            other = samples(arrays)
            keys = base.keys() & other.keys()
            dp = max(
                (float(np.linalg.norm(base[k][0] - other[k][0])) for k in keys),
                default=0.0,
            )
            dv = max(
                (float(np.linalg.norm(base[k][1] - other[k][1])) for k in keys),
                default=0.0,
            )
            print(
                f"{name},{hz:g},{wall:.1f},{len(keys)},{dp:.3f},{dv:.3f},"
                f"{len(arrays['intrusion_time'])},{len(reference['intrusion_time'])},"
                f"{len(arrays['overlap_time'])},{len(reference['overlap_time'])}",
                flush=True,
            )
    simulation_module.Simulation.__post_init__ = ORIGINAL


if __name__ == "__main__":
    main()
