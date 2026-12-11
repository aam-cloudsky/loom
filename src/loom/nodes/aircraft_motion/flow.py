"""Aircraft motion flow.

Advances every given (active) aircraft by one physics step, using the
command held on each aircraft (``aircraft.command``).

All new states are computed from the same pre-step snapshot and committed
together, so the result does not depend on the order of the aircraft.
Formation and mission membership play no role here. The equations run in the
Rust kernel (``rust/loom_kernel/src/dynamics.rs``, decision D-33).
"""

from collections.abc import Sequence

import loom_kernel  # type: ignore[import-not-found, import-untyped, unused-ignore]
import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.quantities import Acceleration, Position, Time, Velocity


def advance(
    aircrafts: Sequence[Aircraft],
    delta_t: Time,
) -> None:
    """Advance aircraft states using their held commands."""

    for aircraft in aircrafts:
        if aircraft.command is None:
            raise RuntimeError(f"No held command for active aircraft {aircraft.id!r}")
    if not aircrafts:
        return

    def rows(values: list[np.ndarray]) -> np.ndarray:
        return np.array(values, dtype=float).reshape(-1, 3)

    position = rows([a.position for a in aircrafts])
    velocity = rows([a.velocity for a in aircrafts])
    acceleration = rows([a.acceleration for a in aircrafts])
    command = rows([a.command for a in aircrafts])  # type: ignore[misc]
    limits = np.array(
        [[a.radius, a.v_max, a.a_max, a.j_max] for a in aircrafts], dtype=float
    ).reshape(-1, 4)
    loom_kernel.advance_aircraft(
        position, velocity, acceleration, command, limits, float(delta_t)
    )
    for k, aircraft in enumerate(aircrafts):
        aircraft.position = Position(position[k].copy())
        aircraft.velocity = Velocity(velocity[k].copy())
        aircraft.acceleration = Acceleration(acceleration[k].copy())
