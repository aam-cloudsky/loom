"""Record the golden masters of this platform (docs/testing.md).

Runs the golden scenarios under the decision-boundary sampler and writes
``tests/golden/<platform tag>/<scenario>.npz`` and ``manifest.json``.
Re-record only for an intentional change, and record why in
``docs/decisions.md``.

    uv run python tools/record_golden.py              # every scenario
    uv run python tools/record_golden.py x1 m3_saturated
"""

from __future__ import annotations

import argparse
import datetime
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))

import golden  # noqa: E402


def git(*args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=ROOT, check=True, capture_output=True, text=True
    ).stdout.strip()


def main() -> int:
    parser = argparse.ArgumentParser(description="Record the golden masters")
    parser.add_argument(
        "scenarios",
        nargs="*",
        metavar="scenario",
        help=f"scenarios to record (default: all of {', '.join(golden.SCENARIOS)})",
    )
    args = parser.parse_args()
    names = args.scenarios or list(golden.SCENARIOS)
    unknown = sorted(set(names) - set(golden.SCENARIOS))
    if unknown:
        parser.error(f"unknown scenario(s): {', '.join(unknown)}")
    tag = golden.platform_tag()
    directory = golden.golden_dir(tag)
    manifest_path = directory / "manifest.json"
    previous = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    scenarios = dict(previous.get("scenarios", {}))
    provenance = {
        "loom_sha": git("rev-parse", "HEAD"),
        # Uncommitted changes to the model or the examples at recording time.
        "uncommitted_changes": bool(
            git("status", "--porcelain", "--", "src", "examples")
        ),
        "recorded": datetime.datetime.now(datetime.UTC).isoformat(timespec="seconds"),
    }
    for name in names:
        started = time.perf_counter()
        arrays = golden.record(name)
        path = directory / f"{name}.npz"
        golden.save(path, arrays)
        scenarios[name] = {
            "file": path.name,
            **golden.summary(arrays),
            "sha256": golden.sha256(path),
            # Each scenario keeps its own provenance: a partial re-recording
            # does not relabel the scenarios it did not record.
            **provenance,
        }
        print(
            f"{name}: {len(arrays['time'])} samples, {path.stat().st_size} bytes, "
            f"{time.perf_counter() - started:.1f} s",
            flush=True,
        )
    manifest = {
        "tag": tag,
        "last_recording": provenance,
        "scenarios": dict(sorted(scenarios.items())),
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    print("manifest:", manifest_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
