"""Compliant pilot: geometric tracking gains (2026-10-17) and entry at v_min."""

import itertools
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


# --- B2: continuous repulsion at the cut-off --------------------------------

D_SAFE = 20.0 * 1.0 + 20.0**2 / (2.0 * A_MAX)


def _command_with_neighbor_at(clearance: float) -> np.ndarray:
    """Command of an aircraft on its reference, both at rest, one neighbor."""

    plane = aircraft("a", vec(100.0), vec(0.0))
    other = aircraft("b", vec(100.0 + clearance + 2 * RADIUS), vec(0.0))
    return CompliantPilot()(
        plane, reference(vec(100.0), vec(0.0)), Neighborhood([plane, other])
    )


def test_repulsion_vanishes_at_the_cut_off() -> None:
    just_inside = _command_with_neighbor_at(D_SAFE - 1e-9)
    just_outside = _command_with_neighbor_at(D_SAFE + 1e-9)
    assert np.all(just_outside == 0.0)
    assert np.linalg.norm(just_inside - just_outside) < 1e-9


def test_repulsion_equals_full_acceleration_at_contact() -> None:
    command = _command_with_neighbor_at(0.0)
    assert np.allclose(command, vec(-A_MAX), rtol=1e-9)


def test_repulsion_kernel_values_and_monotonic_decrease() -> None:
    clearances = np.linspace(0.0, D_SAFE, 50)
    magnitudes = [np.linalg.norm(_command_with_neighbor_at(c)) for c in clearances]
    assert all(a > b for a, b in itertools.pairwise(magnitudes))
    half = np.linalg.norm(_command_with_neighbor_at(D_SAFE / 2.0))
    assert half == pytest.approx(A_MAX * (2.0**0.5 - 1.0), rel=1e-9)
