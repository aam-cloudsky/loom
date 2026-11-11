"""Save and restore the complete state of a run.

``snapshot(*objects)`` serializes a simulation together with every object
that shares references with it (origin queues, recorders, the experiment's
processes and random generators) in one pass, so shared references stay
shared after ``restore``. A run continued from a restored snapshot is
identical, bit for bit, to the uninterrupted run (``tests/test_state.py``).

The format is ``pickle`` (protocol 5): simple and exact, Python only, and
readable only by a compatible version of Loom. Load snapshots only from a
trusted source: unpickling runs code. An explicit, portable schema is the
alternative when a non-Python engine must read the state.
"""

import pickle
from typing import Any

FORMAT_VERSION = 1


def snapshot(*objects: Any) -> bytes:
    """Serialize ``objects`` (and everything they reference) in one pass."""

    return pickle.dumps((FORMAT_VERSION, objects), protocol=5)


def restore(data: bytes) -> tuple[Any, ...]:
    """Rebuild the objects saved by ``snapshot``, in the same order."""

    version, objects = pickle.loads(data)  # trusted checkpoints only
    if version != FORMAT_VERSION:
        raise ValueError(f"snapshot format {version} is not {FORMAT_VERSION}")
    return tuple(objects)
