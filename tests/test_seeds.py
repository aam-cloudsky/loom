"""Seeds (D1): reproducible, independent, serializable streams."""

import numpy as np

from loom.experiments.seeds import Seeds, stream_key


def draws(seeds: Seeds, name: str) -> np.ndarray:
    return seeds.stream(name).random(5)


def test_same_primary_same_streams() -> None:
    assert np.array_equal(draws(Seeds(7), "intruders"), draws(Seeds(7), "intruders"))


def test_different_primary_or_name_differs() -> None:
    assert not np.array_equal(
        draws(Seeds(7), "intruders"), draws(Seeds(8), "intruders")
    )
    assert not np.array_equal(draws(Seeds(7), "intruders"), draws(Seeds(7), "demand"))


def test_new_stream_leaves_existing_streams_unchanged() -> None:
    alone = Seeds(7)
    first = draws(alone, "intruders")
    mixed = Seeds(7)
    mixed.stream("demand").random(1000)
    assert np.array_equal(draws(mixed, "intruders"), first)


def test_state_round_trip_continues_exactly() -> None:
    seeds = Seeds(11)
    seeds.stream("intruders").random(17)
    saved = seeds.state()
    expected = seeds.stream("intruders").random(5)
    restored = Seeds.from_state(saved)
    assert np.array_equal(restored.stream("intruders").random(5), expected)


def test_stream_key_is_stable() -> None:
    # Pinned: a change would silently change every recorded run.
    assert stream_key("intruders") == 0x13a46ca322b72dcf
