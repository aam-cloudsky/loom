"""Seeds: one primary seed per run, one independent stream per purpose.

Each stream is a ``numpy.random.Generator`` seeded by
``SeedSequence(primary, spawn_key=(key,))``, the mechanism of the NumPy guide
"Parallel Random Number Generation", with ``key`` derived from the stream's
name. Consequences:

- the same primary seed and name always give the same stream;
- adding a stream leaves the others unchanged (each depends only on its own
  name), so earlier runs stay reproducible;
- the same primary seed in cells that differ only in the lane policy gives the
  same disturbance: common random numbers (Law, *Simulation Modeling and
  Analysis*, Chapter 11).

There is no global state: a ``Seeds`` object is created per run and passed to
whoever needs a stream. Its generator states are part of every checkpoint.
"""

import hashlib
from typing import Any

import numpy as np


def stream_key(name: str) -> int:
    """Stable 64-bit key of a stream name (independent of Python's hash)."""

    return int.from_bytes(hashlib.sha256(name.encode()).digest()[:8], "big")


class Seeds:
    """Derived random streams of one primary seed."""

    def __init__(self, primary: int) -> None:
        if primary < 0:
            raise ValueError(f"primary seed must be >= 0, got {primary}")
        self.primary = int(primary)
        self._streams: dict[str, np.random.Generator] = {}

    def stream(self, name: str) -> np.random.Generator:
        """The generator of stream ``name`` (created on first use)."""

        if name not in self._streams:
            sequence = np.random.SeedSequence(
                self.primary, spawn_key=(stream_key(name),)
            )
            self._streams[name] = np.random.Generator(np.random.PCG64(sequence))
        return self._streams[name]

    def state(self) -> dict[str, Any]:
        """Primary seed and the bit-generator state of every stream used."""

        return {
            "primary": self.primary,
            "streams": {
                name: generator.bit_generator.state
                for name, generator in self._streams.items()
            },
        }

    @classmethod
    def from_state(cls, state: dict[str, Any]) -> "Seeds":
        """Rebuild the streams exactly where ``state`` left them."""

        seeds = cls(state["primary"])
        for name, bit_state in state["streams"].items():
            seeds.stream(name).bit_generator.state = bit_state
        return seeds
