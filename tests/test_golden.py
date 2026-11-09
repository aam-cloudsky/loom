"""Golden masters: the example trajectories stay bit-identical (docs/testing.md).

Each scenario is run under the decision-boundary sampler and compared bit for
bit with the file recorded on this platform. Goldens are platform specific;
without a directory for this platform the tests are skipped. An intentional
change re-records them (``tools/record_golden.py``) and records why in
``docs/decisions.md``.
"""

import json

import numpy as np
import pytest

import golden


@pytest.mark.slow
@pytest.mark.regression
@pytest.mark.parametrize("scenario", list(golden.SCENARIOS))
def test_golden_master_is_bit_identical(scenario: str) -> None:
    tag = golden.platform_tag()
    directory = golden.golden_dir(tag)
    if not (directory / "manifest.json").is_file():
        pytest.skip(
            f"no golden masters for platform {tag} (or no manifest in {directory}); "
            "record them with: uv run python tools/record_golden.py"
        )
    manifest = json.loads((directory / "manifest.json").read_text())
    entry = manifest["scenarios"].get(scenario)
    assert entry is not None, f"{scenario} is not in {directory / 'manifest.json'}"
    path = directory / entry["file"]
    assert golden.sha256(path) == entry["sha256"], (
        f"{path} does not match the SHA-256 in its manifest"
    )
    diff = golden.compare(golden.read(path), golden.record(scenario))
    assert diff is None, f"{scenario} differs from its golden master: {diff}"


def test_compare_reports_event_differences_with_time_and_ids() -> None:
    # No golden scenario records an event yet, so the event path is checked here.
    def arrays(clearance: float) -> golden.Arrays:
        empty = np.empty(0)
        return {
            "time": np.array([1 / 15]),
            "offsets": np.array([0, 0]),
            "ids": np.empty(0, np.str_),
            "kind": np.empty(0, np.int8),
            "pos": np.empty((0, 3)),
            "vel": np.empty((0, 3)),
            "intrusion_time": empty,
            "intrusion_aircraft": np.empty(0, np.str_),
            "intrusion_leader": np.empty(0, np.str_),
            "intrusion_gap": empty,
            "intrusion_floor": empty,
            "overlap_time": np.array([2.0]),
            "overlap_first": np.array(["a"]),
            "overlap_second": np.array(["b"]),
            "overlap_clearance": np.array([clearance]),
        }

    assert golden.compare(arrays(-0.1), arrays(-0.1)) is None
    diff = golden.compare(arrays(-0.1), arrays(-0.2))
    assert diff is not None
    assert "overlap_clearance" in diff
    assert "t = 2.0 s" in diff
    assert "a and b" in diff
