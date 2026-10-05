"""Reduced-order dynamics: speed, acceleration and jolt invariants."""

import numpy as np
import pytest

from helpers import A_MAX, vec
from loom.models.quantities import Acceleration, Time, Velocity
from loom.nodes.aircraft_motion.dynamics import shape_acceleration


def run(
    velocity: np.ndarray, command: np.ndarray, seconds: float, dt: float
) -> tuple[np.ndarray, float]:
    v, a, top = velocity.astype(float), vec(0.0), 0.0
    for _ in range(round(seconds / dt)):
        a = shape_acceleration(
            velocity=Velocity(v),
            acceleration=Acceleration(a),
            commanded_acceleration=Acceleration(command),
            max_velocity=20.0,
            max_acceleration=A_MAX,
            max_jolt=20.0,
            delta_t=Time(dt),
        )
        v = v + a * dt
        top = max(top, float(np.linalg.norm(v)))
    return v, top


@pytest.mark.parametrize("dt", [1 / 240, 0.01, 0.05, 0.1, 0.2])
def test_ramp_to_v_max_never_raises_or_exceeds(dt: float) -> None:
    _, top = run(vec(0.0), vec(A_MAX), 10.0, dt)
    assert top == pytest.approx(20.0, abs=1e-6)
    assert top <= 20.0 * (1 + 1e-9)


@pytest.mark.parametrize("lateral", [0.5, 3.0, A_MAX])
def test_turning_at_v_max_never_raises_or_exceeds(lateral: float) -> None:
    _, top = run(vec(20.0), vec(0.0, lateral), 10.0, 1 / 240)
    assert top <= 20.0 * (1 + 1e-9)


def test_random_commands_respect_all_invariants() -> None:
    rng = np.random.default_rng(7)
    dt = 0.1
    for _ in range(100):
        v = rng.normal(0.0, 6.0, 3)
        v *= min(1.0, 19.0 / float(np.linalg.norm(v)))
        a = vec(0.0)
        for _ in range(200):
            new = shape_acceleration(
                velocity=Velocity(v),
                acceleration=Acceleration(a),
                commanded_acceleration=Acceleration(rng.normal(0.0, 8.0, 3)),
                max_velocity=20.0,
                max_acceleration=A_MAX,
                max_jolt=20.0,
                delta_t=Time(dt),
            )
            assert np.linalg.norm(new) <= A_MAX + 1e-9
            assert np.linalg.norm(new - a) <= 20.0 * dt + 1e-9
            v = v + new * dt
            a = new
            assert np.linalg.norm(v) <= 20.0 * (1 + 1e-9)


@pytest.mark.parametrize("dt", [1 / 240, 0.01, 0.1])
@pytest.mark.parametrize(("forward", "lateral"), [(4.0, 2.9), (1.0, 4.0), (5.0, 1.0)])
def test_sustained_turn_while_accelerating_never_raises(
    dt: float, forward: float, lateral: float
) -> None:
    """Command held in the velocity frame: the aircraft keeps turning at v_max.

    Regression: a held perpendicular acceleration rotates into the tangential
    direction while the velocity turns (found in the free-rider example).
    """
    v, a = vec(12.0), vec(0.0)
    for _ in range(round(20.0 / dt)):
        u = v / np.linalg.norm(v)
        n = vec(-u[1], u[0])
        a = shape_acceleration(
            velocity=Velocity(v),
            acceleration=Acceleration(a),
            commanded_acceleration=Acceleration(forward * u + lateral * n),
            max_velocity=20.0,
            max_acceleration=A_MAX,
            max_jolt=20.0,
            delta_t=Time(dt),
        )
        v = v + a * dt
        assert np.linalg.norm(v) <= 20.0 * (1 + 1e-9)
