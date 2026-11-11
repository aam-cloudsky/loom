"""Crossing geometry (C2), with the lane of the crossing study (L = 5 km, w = 10 m)."""

import numpy as np
import pytest

from helpers import aircraft, vec
from loom import Crossing, Formation, Lane, Position, Speed, occupies

RADIUS = 2.08
D_SAFE = 55.324  # v_max t_react + v_max^2 / 2b for the default aircraft


def lane(width: float = 10.0, destiny: np.ndarray | None = None) -> Lane:
    return Lane(
        origin=Position(vec(0.0)),
        destiny=Position(vec(5000.0) if destiny is None else destiny),
        width=width,
        min_speed=Speed(5.0),
        capacity_reserved=0.2,
        formation=Formation(),
    )


def test_endpoints_direction_and_lengths() -> None:
    crossing = Crossing(lane(), at=0.5, distance=75.0)
    assert np.allclose(crossing.point, vec(2500.0))
    assert np.allclose(crossing.direction, vec(0.0, 1.0))
    assert np.allclose(crossing.a, vec(2500.0, -75.0))
    assert np.allclose(crossing.b, vec(2500.0, 75.0))
    assert crossing.path_length == 150.0
    assert crossing.blocking_length(RADIUS) == pytest.approx(14.16)
    assert crossing.blocking_time(5.0, RADIUS) == pytest.approx(2.832)
    assert crossing.blocking_time(20.0, RADIUS) == pytest.approx(0.708)


def test_blocking_length_matches_lane_occupancy() -> None:
    crossing = Crossing(lane(), at=0.5, distance=75.0)
    half = crossing.blocking_length(RADIUS) / 2.0
    plane = aircraft("x")
    for offset, inside in ((half - 1e-6, True), (half + 1e-6, False)):
        plane.position = Position(crossing.point + crossing.direction * offset)
        assert occupies(crossing.lane, plane) is inside


def test_perception_rule() -> None:
    assert Crossing(lane(), 0.5, 75.0).beyond_perception(D_SAFE, RADIUS)
    # 55.32 + 4.16 + 5 = 64.48 m: a distance of 60 m is inside perception.
    assert not Crossing(lane(), 0.5, 60.0).beyond_perception(D_SAFE, RADIUS)


def test_past_end() -> None:
    crossing = Crossing(lane(), 0.5, 75.0)
    assert not crossing.past_end(crossing.a)
    assert not crossing.past_end(crossing.b)
    assert crossing.past_end(crossing.b + crossing.direction * 1e-6)


@pytest.mark.parametrize("at", [0.0, 1.0, -0.1, 1.5])
def test_invalid_fraction_rejected(at: float) -> None:
    with pytest.raises(ValueError, match="at must satisfy"):
        Crossing(lane(), at, 75.0)


def test_endpoints_must_be_outside_the_lane() -> None:
    with pytest.raises(ValueError, match="half-width"):
        Crossing(lane(), 0.5, 5.0)


def test_vertical_lane_rejected() -> None:
    with pytest.raises(ValueError, match="vertical"):
        Crossing(lane(destiny=vec(0.0, 0.0, 100.0)), 0.5, 75.0)
