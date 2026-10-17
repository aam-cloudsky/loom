"""Compliant pilot: geometric tracking gains (2026-10-17) and entry at v_min."""

import math

import numpy as np
import pytest

from helpers import A_MAX, aircraft, simulation, vec
from loom import (
    CompliantPilot,
    Neighborhood,
    Position,
    ReferenceParticle,
    Velocity,
    start_mission,
)

RADIUS = 2.08


def reference(position: np.ndarray, velocity: np.ndarray) -> ReferenceParticle:
    return ReferenceParticle(
        position=Position(position),
        velocity=Velocity(velocity),
        v_max=20.0,
        a_max=A_MAX,
        b_max=A_MAX,
        t_react=1.0,
        radius=2.08,
    )


@pytest.mark.parametrize("length", [None, 10.0])
def test_position_error_of_one_tracking_length_commands_full_acceleration(
    length: float | None,
) -> None:
    L = RADIUS if length is None else length
    plane = aircraft("a", vec(100.0), vec(15.0))
    command = CompliantPilot(length)(
        plane, reference(vec(100.0 + L), vec(15.0)), Neighborhood([plane])
    )
    assert np.allclose(command, vec(A_MAX), rtol=1e-12)


def test_derivative_gain_gives_critical_damping() -> None:
    plane = aircraft("a", vec(100.0), vec(15.0))
    dv = 0.1
    command = CompliantPilot()(
        plane, reference(vec(100.0), vec(15.0 + dv)), Neighborhood([plane])
    )
    k_p = A_MAX / RADIUS
    k_d = command[0] / dv
    assert k_d == pytest.approx(2.0 * math.sqrt(k_p), rel=1e-12)  # zeta = 1


def test_tracking_length_must_be_positive() -> None:
    with pytest.raises(ValueError):
        CompliantPilot(0.0)


def test_missions_start_at_the_lane_minimum_speed_by_default() -> None:
    sim = simulation()
    plane = aircraft("a")
    mission = start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    v_min = sim.corridors[0].lanes[0].min_speed
    assert np.array_equal(plane.velocity, vec(v_min))
    assert np.array_equal(mission.reference.velocity, vec(v_min))
    rest = aircraft("b")
    start_mission(sim.registry, sim.missions, rest, sim.corridors[0], 100.0, 0.0)
    assert np.array_equal(rest.velocity, vec(0.0))
