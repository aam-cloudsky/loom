"""Aircraft motion flow.

Two functions coordinate aircraft motion:

1. decide computes pilot commands for aircraft associated with a lane.
2. advance propagates aircraft motion using the latest pilot commands.

The caller controls execution rates and retains pilot commands between
decisions using a zero-order hold.

Aircraft states are computed from the same snapshot and committed
simultaneously.

Reference particle dynamics are handled separately by reference_motion.
"""

from collections.abc import Mapping

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.lane import Lane
from loom.models.quantities import Acceleration, Position, Time, Velocity
from loom.nodes.aircraft_motion.dynamics import shape_acceleration
from loom.nodes.aircraft_motion.kinematics import integrate_motion
from loom.nodes.aircraft_motion.neighborhood import Neighborhood

Commands = dict[AircraftId, Acceleration]


def decide(
    lane: Lane,
    neighborhood: Neighborhood,
) -> Commands:
    """Compute pilot commands for aircraft associated with a lane."""

    commands: Commands = {}

    for reference in lane.formation.references:
        aircraft = reference.aircraft

        commands[aircraft.id] = aircraft.pilot(
            aircraft=aircraft,
            reference=reference,
            neighborhood=neighborhood,
        )

    return commands


def advance(
    lane: Lane,
    pilot_commands: Mapping[AircraftId, Acceleration],
    delta_t: Time,
) -> None:
    """Advance aircraft states using their latest pilot commands."""

    updates: list[tuple[Aircraft, Position, Velocity, Acceleration]] = []

    for reference in lane.formation.references:
        aircraft = reference.aircraft

        if aircraft.id not in pilot_commands:
            raise KeyError(f"No pilot command for aircraft {aircraft.id!r}")

        command = pilot_commands[aircraft.id]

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
