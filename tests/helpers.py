"""Shared builders for aircraft-motion tests (no pygame)."""

import importlib.util
import math
import sys
from pathlib import Path
from types import ModuleType

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.formation import Formation
from loom.models.lane import Lane
from loom.models.quantities import Acceleration, Position, Speed, Velocity
from loom.models.reference_particle import ReferenceParticle

A_MAX = 9.80665 * math.tan(math.radians(30.0))
EXAMPLE = (
    Path(__file__).resolve().parents[1]
    / "examples"
    / "aircraft_motion_free_rider"
    / "example.py"
)


def vec(x: float, y: float = 0.0, z: float = 0.0) -> np.ndarray:
    return np.array([x, y, z], dtype=float)


def aircraft(
    aircraft_id: str,
    position: np.ndarray,
    velocity: np.ndarray | None = None,
) -> Aircraft:
    return Aircraft(
        id=aircraft_id,
        radius=2.08,
        v_max=20.0,
        a_max=A_MAX,
        b_max=A_MAX,
        j_max=20.0,
        position=Position(position.copy()),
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
        cruise_speed=Speed(cruise),
    )


def formation_of(aircrafts: list[Aircraft]) -> Formation:
    """Formation whose references sit exactly on the given aircraft (front first)."""

    return Formation(
        in_transit=[
            ReferenceParticle(
                position=Position(a.position.copy()),
                velocity=Velocity(a.velocity.copy()),
                aircraft=a,
            )
            for a in aircrafts
        ]
    )


def load_example() -> ModuleType:
    name = "aircraft_motion_free_rider_example"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, EXAMPLE)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module
