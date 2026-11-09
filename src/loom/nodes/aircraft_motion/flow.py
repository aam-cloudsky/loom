"""Aircraft motion flow.

Advances every given (active) aircraft by one physics step, using the
command held on each aircraft (``aircraft.command``).

All new states are computed from the same pre-step snapshot and committed
together, so the result does not depend on the order of the aircraft.
Formation and mission membership play no role here.
"""

from collections.abc import Sequence

from loom.models.aircraft import Aircraft
from loom.models.quantities import Acceleration, Position, Time, Velocity
from loom.nodes.aircraft_motion.dynamics import shape_acceleration
from loom.nodes.aircraft_motion.kinematics import integrate_motion


def advance(
    aircrafts: Sequence[Aircraft],
    delta_t: Time,
) -> None:
    """Advance aircraft states using their held commands."""

    updates: list[tuple[Aircraft, Position, Velocity, Acceleration]] = []

    for aircraft in aircrafts:
        command = aircraft.command

        if command is None:
            raise RuntimeError(
                f"No held command for active aircraft {aircraft.id!r}"
            )

        applied_acceleration = shape_acceleration(
            velocity=aircraft.velocity,
            acceleration=aircraft.acceleration,
            commanded_acceleration=command,
            max_velocity=aircraft.v_max,
            max_acceleration=aircraft.a_max,
            max_jolt=aircraft.j_max,
            delta_t=delta_t,
        )

        position, velocity = integrate_motion(
            position=aircraft.position,
            velocity=aircraft.velocity,
            acceleration=applied_acceleration,
            delta_t=delta_t,
        )

        updates.append(
            (
                aircraft,
                position,
                velocity,
                Acceleration(applied_acceleration),
            )
        )

    for aircraft, position, velocity, acceleration in updates:
        aircraft.position = position
        aircraft.velocity = velocity
        aircraft.acceleration = acceleration
