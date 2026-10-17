"""Shared builders for Loom tests."""

import math

import numpy as np

from loom import (
    Acceleration,
    Aircraft,
    CompliantPilot,
    Corridor,
    Formation,
    Lane,
    Pilot,
    Position,
    Simulation,
    SimulationConfig,
    Speed,
    Velocity,
)

A_MAX = 9.80665 * math.tan(math.radians(30.0))


def vec(x: float, y: float = 0.0, z: float = 0.0) -> np.ndarray:
    return np.array([x, y, z], dtype=float)


def aircraft(
    aircraft_id: str,
    position: np.ndarray | None = None,
    velocity: np.ndarray | None = None,
    pilot: Pilot | None = None,
) -> Aircraft:
    return Aircraft(
        id=aircraft_id,
        pilot=CompliantPilot() if pilot is None else pilot,
        radius=2.08,
        v_max=20.0,
        a_max=A_MAX,
        b_max=A_MAX,
        j_max=20.0,
        position=Position((vec(0.0) if position is None else position).copy()),
        velocity=Velocity((vec(0.0) if velocity is None else velocity).copy()),
        acceleration=Acceleration(vec(0.0)),
        t_react=1.0,
    )


def lane(length: float = 2000.0, cruise: float = 15.0) -> Lane:
    return Lane(
        origin=Position(vec(0.0)),
        destiny=Position(vec(length)),
        width=50.0,
        min_speed=Speed(5.0),
        capacity_reserved=0.2,
        formation=Formation(),
        operating_speed=Speed(cruise),
    )


def corridor(length: float = 2000.0, cruise: float = 15.0) -> Corridor:
    return Corridor(
        origin=Position(vec(0.0)),
        destination=Position(vec(length)),
        lanes=[lane(length, cruise)],
    )


def simulation(
    length: float = 2000.0, cruise: float = 15.0, check: bool = True
) -> Simulation:
    return Simulation(
        corridors=[corridor(length, cruise)],
        config=SimulationConfig(check_invariants=check),
    )
