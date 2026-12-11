"""Golden masters: bit-identical trajectories of the example scenarios.

A golden master records the state once per decision boundary (every
``sim.config.substeps`` physics steps) and compares it bit for bit with a
file recorded earlier on the same platform (``docs/testing.md``).

The sampler wraps ``Simulation.step``, so it also records examples that
drive the loop themselves. Files are plain ``.npz`` arrays (no pickle) in
``tests/golden/<platform tag>/``, with a ``manifest.json``. Record them with
``uv run python tools/record_golden.py``.
"""

from __future__ import annotations

import dataclasses
import hashlib
import importlib.util
import platform
import sys
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

import loom
from loom.simulation.simulation import Simulation

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"
GOLDEN = Path(__file__).resolve().parent / "golden"
M3_DURATION = 120.0

AIRCRAFT, REFERENCE = 0, 1
KIND_NAMES = {AIRCRAFT: "aircraft", REFERENCE: "reference"}

Arrays = dict[str, np.ndarray]


def platform_tag() -> str:
    """Return the platform tag that names the golden directory."""

    major, minor = sys.version_info[:2]
    return (
        f"{sys.platform}-{platform.machine()}-py{major}.{minor}-numpy{np.__version__}"
    )


def golden_dir(tag: str | None = None) -> Path:
    return GOLDEN / (platform_tag() if tag is None else tag)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


# --- sampler ----------------------------------------------------------------


class Recorder:
    """State samples of the simulation(s) stepped under ``sampling``."""

    def __init__(self) -> None:
        self.simulations: list[Simulation] = []
        self._steps: dict[int, int] = {}
        self.times: list[float] = []
        self.offsets: list[int] = [0]
        self.ids: list[str] = []
        self.kinds: list[int] = []
        self.positions: list[np.ndarray] = []
        self.velocities: list[np.ndarray] = []

    def physics_step(self, sim: Simulation) -> None:
        key = id(sim)
        if key not in self._steps:
            self._steps[key] = 0
            self.simulations.append(sim)  # keeps the instance (and its id) alive
        self._steps[key] += 1
        if self._steps[key] % sim.config.substeps == 0:
            self._sample(sim)

    def _sample(self, sim: Simulation) -> None:
        self.times.append(sim.time)
        for aircraft in sorted(sim.registry.active(), key=lambda a: a.id):
            self._row(aircraft.id, AIRCRAFT, aircraft.position, aircraft.velocity)
        for aircraft_id in sorted(sim.missions):
            reference = sim.missions[aircraft_id].reference
            self._row(aircraft_id, REFERENCE, reference.position, reference.velocity)
        self.offsets.append(len(self.ids))

    def _row(
        self, aircraft_id: str, kind: int, position: np.ndarray, velocity: np.ndarray
    ) -> None:
        self.ids.append(str(aircraft_id))
        self.kinds.append(kind)
        self.positions.append(np.array(position, dtype=np.float64))
        self.velocities.append(np.array(velocity, dtype=np.float64))

    def arrays(self) -> Arrays:
        """Return the samples and the final event lists as plain arrays."""

        if len(self.simulations) != 1:
            raise RuntimeError(
                f"a golden scenario must step exactly one simulation; "
                f"got {len(self.simulations)}"
            )
        sim = self.simulations[0]
        intrusions = sim.floor_intrusions
        overlaps = sim.overlaps
        return {
            "time": np.array(self.times, dtype=np.float64),
            "offsets": np.array(self.offsets, dtype=np.int64),
            "ids": np.array(self.ids, dtype=np.str_),
            "kind": np.array(self.kinds, dtype=np.int8),
            "pos": np.array(self.positions, dtype=np.float64).reshape(-1, 3),
            "vel": np.array(self.velocities, dtype=np.float64).reshape(-1, 3),
            "intrusion_time": np.array([e.time for e in intrusions], np.float64),
            "intrusion_aircraft": np.array([e.aircraft for e in intrusions], np.str_),
            "intrusion_leader": np.array([e.leader for e in intrusions], np.str_),
            "intrusion_gap": np.array([e.gap for e in intrusions], np.float64),
            "intrusion_floor": np.array([e.floor for e in intrusions], np.float64),
            "overlap_time": np.array([e.time for e in overlaps], np.float64),
            "overlap_first": np.array([e.first for e in overlaps], np.str_),
            "overlap_second": np.array([e.second for e in overlaps], np.str_),
            "overlap_clearance": np.array([e.clearance for e in overlaps], np.float64),
        }


@contextmanager
def sampling() -> Iterator[Recorder]:
    """Sample every simulation once per decision boundary while active.

    ``Simulation.step`` is wrapped for the duration of the block and restored
    on exit. Each physics step is counted per instance; a sample is taken
    when the count is a multiple of ``substeps`` (a decision boundary).
    """

    recorder = Recorder()
    original = Simulation.step

    def step(self: Simulation, on_physics_step: loom.Observer | None = None) -> None:
        def observe(sim: Simulation) -> None:
            recorder.physics_step(sim)
            if on_physics_step is not None:
                on_physics_step(sim)

        original(self, observe)

    Simulation.step = step  # type: ignore[method-assign]
    try:
        yield recorder
    finally:
        Simulation.step = original  # type: ignore[method-assign]


# --- scenarios --------------------------------------------------------------

_modules: dict[str, ModuleType] = {}


def load(path: Path, name: str) -> ModuleType:
    """Load an example module once (as ``tests/test_examples.py`` does)."""

    if name not in _modules:
        sys.path.insert(0, str(path.parent))
        spec = importlib.util.spec_from_file_location(name, path)
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        _modules[name] = module
    return _modules[name]


def x1() -> None:
    run = load(EXAMPLES / "x1" / "run.py", "golden_x1_run")
    run.simulate(run.scenario.load())


def _x2(case: str) -> None:
    x2 = load(EXAMPLES / "x2" / "run.py", "golden_x2_run")
    config = loom.config.load(x2.DEFAULT_CONFIG)
    x2.run_case(config, config.sections["experiment"]["cases"][case])


def _x3(scheme: str) -> None:
    x3 = load(EXAMPLES / "x3" / "run.py", "golden_x3_run")
    x3.run_scheme(loom.config.load(x3.DEFAULT_CONFIG), scheme)


class SaturatedDemand:
    """Dispatch policy: the origin queue always holds a waiting aircraft."""

    def __init__(self, world: loom.WorldConfig, queue: loom.OriginQueue) -> None:
        self.world, self.queue = world, queue
        self.count = 0

    def __call__(self, sim: Simulation) -> None:
        while len(self.queue) < 1:
            plane = loom.make_aircraft(self.world, f"uav-{self.count:05d}")
            self.queue.request(plane, sim.time)
            self.count += 1
        loom.admit(sim, self.queue)


def m3_saturated() -> None:
    config = loom.config.load(EXAMPLES / "m3_flow" / "flow.yaml")
    sim, corridors = loom.build_simulation(config.world)
    corridor = corridors[config.sections["experiment"]["corridor"]]
    demand = SaturatedDemand(config.world, loom.OriginQueue(corridor))
    loom.run(sim, M3_DURATION, dispatch=demand)


SCENARIOS: dict[str, Callable[[], None]] = {
    "x1": x1,
    "x2_sequential": lambda: _x2("sequential"),
    "x2_desired_gap": lambda: _x2("desired_gap"),
    "x3_semi_implicit_euler": lambda: _x3("semi_implicit_euler"),
    "x3_ballistic": lambda: _x3("ballistic"),
    "m3_saturated": m3_saturated,
}


@contextmanager
def historical_landing() -> Iterator[None]:
    """Run every simulation created in the block with ``landing=False``.

    The six golden masters were recorded before D-29 (landing at the droneport
    in the physics step), when an arriving aircraft stayed active until the
    decision boundary. They are kept as the historical regression contract
    and run in that mode; the landing rule itself is covered by
    ``tests/test_landing.py`` (docs/decisions.md, D-29).
    """

    original = Simulation.__post_init__

    def post_init(self: Simulation) -> None:
        original(self)
        self.config = dataclasses.replace(self.config, landing=False)

    Simulation.__post_init__ = post_init  # type: ignore[method-assign]
    try:
        yield
    finally:
        Simulation.__post_init__ = original  # type: ignore[method-assign]


def record(name: str, historical: bool = True) -> Arrays:
    """Run one scenario under the sampler and return its arrays.

    ``historical`` (default) runs it with ``landing=False``, the mode the
    golden masters were recorded in (see ``historical_landing``).
    """

    with sampling() as recorder:
        if historical:
            with historical_landing():
                SCENARIOS[name]()
        else:
            SCENARIOS[name]()
    return recorder.arrays()


def save(path: Path, arrays: Arrays) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as handle:
        np.savez_compressed(handle, **arrays)  # type: ignore[arg-type]


def read(path: Path) -> Arrays:
    with np.load(path, allow_pickle=False) as data:
        return {key: data[key] for key in data.files}


# --- comparison -------------------------------------------------------------


def _bits(array: np.ndarray) -> np.ndarray:
    """Return a view whose elementwise equality is bit identity."""

    array = np.ascontiguousarray(array)
    if array.dtype == np.float64:
        return array.view(np.uint64)
    return array


def _identical(a: np.ndarray, b: np.ndarray) -> bool:
    return (
        a.dtype.kind == b.dtype.kind
        and a.shape == b.shape
        and np.array_equal(_bits(a), _bits(b))
    )


def _max_abs(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.max(np.abs(a - b))) if a.size else 0.0


def _sample_diff(expected: Arrays, actual: Arrays) -> str | None:
    t_e, t_a = expected["time"], actual["time"]
    off_e, off_a = expected["offsets"], actual["offsets"]
    for i in range(min(len(t_e), len(t_a))):
        if not _identical(t_e[i : i + 1], t_a[i : i + 1]):
            return f"sample {i}: time {float(t_a[i])!r} instead of {float(t_e[i])!r}"
        rows_e = slice(int(off_e[i]), int(off_e[i + 1]))
        rows_a = slice(int(off_a[i]), int(off_a[i + 1]))
        keys_e = list(
            zip(expected["ids"][rows_e], expected["kind"][rows_e], strict=True)
        )
        keys_a = list(zip(actual["ids"][rows_a], actual["kind"][rows_a], strict=True))
        if keys_e != keys_a:
            missing = sorted(set(keys_e) - set(keys_a))
            extra = sorted(set(keys_a) - set(keys_e))
            return (
                f"t = {float(t_e[i])!r} s (sample {i}): entities differ; "
                f"missing {[f'{k} ({KIND_NAMES[int(c)]})' for k, c in missing]}, "
                f"unexpected {[f'{k} ({KIND_NAMES[int(c)]})' for k, c in extra]}"
            )
        for field in ("pos", "vel"):
            a, b = expected[field][rows_e], actual[field][rows_a]
            rows = np.nonzero(np.any(_bits(a) != _bits(b), axis=1))[0]
            if len(rows):
                row = int(rows[0])
                ident, kind = keys_e[row]
                other = "vel" if field == "pos" else "pos"
                overall = max(
                    _max_abs(expected[name], actual[name])
                    if expected[name].shape == actual[name].shape
                    else float("nan")
                    for name in (field, other)
                )
                return (
                    f"t = {float(t_e[i])!r} s (sample {i}): first difference at "
                    f"{ident} ({KIND_NAMES[int(kind)]}) in {field}; "
                    f"max |diff| there {_max_abs(a[row], b[row]):.3e}; "
                    f"max |diff| over the run (pos, vel) {overall:.3e}"
                )
    if len(t_e) != len(t_a):
        return f"sample count {len(t_a)} instead of {len(t_e)}"
    return None


def compare(expected: Arrays, actual: Arrays) -> str | None:
    """Return None when bit-identical, otherwise a readable description."""

    if set(expected) != set(actual):
        return f"array names differ: {sorted(expected)} vs {sorted(actual)}"
    sample_diff = _sample_diff(expected, actual)
    if sample_diff is not None:
        return sample_diff
    for name in sorted(expected):
        a, b = expected[name], actual[name]
        if _identical(a, b):
            continue
        if a.shape != b.shape:
            return f"{name}: {b.shape[0]} entries instead of {a.shape[0]}"
        index = int(np.nonzero(_bits(a) != _bits(b))[0][0])
        detail = (
            f"; max |diff| {_max_abs(a, b):.3e}"
            if a.dtype == np.float64
            else f": {b[index]!r} instead of {a[index]!r}"
        )
        event = _event(expected, name, index)
        return f"{name}: first difference at entry {index}{detail}{event}"
    return None


EVENT_IDS = {
    "intrusion": ("intrusion_aircraft", "intrusion_leader"),
    "overlap": ("overlap_first", "overlap_second"),
}


def _event(arrays: Arrays, name: str, index: int) -> str:
    """Describe the recorded event at ``index`` (time and the two ids)."""

    prefix = name.split("_", 1)[0]
    if prefix not in EVENT_IDS or index >= len(arrays[f"{prefix}_time"]):
        return ""
    first, second = (str(arrays[key][index]) for key in EVENT_IDS[prefix])
    time = float(arrays[f"{prefix}_time"][index])
    return f" (expected {prefix} at t = {time!r} s, {first} and {second})"


def summary(arrays: Arrays) -> dict[str, Any]:
    return {
        "samples": len(arrays["time"]),
        "floor_intrusions": len(arrays["intrusion_time"]),
        "overlaps": len(arrays["overlap_time"]),
    }
