"""Aircraft kinematics.

This module contains the kinematic equations used to integrate aircraft
motion over a simulation time step.

The aircraft is modeled as a particle subject to constant acceleration
during each simulation step. The applied acceleration is assumed to have
already been shaped by the actuator model.
"""

from loom.models.quantities import (
    Acceleration,
    Position,
    Time,
    Velocity,
)


def integrate_velocity(
    velocity: Velocity,
    acceleration: Acceleration,
    delta_t: Time,
) -> Velocity:
    """Integrate velocity under constant acceleration."""
    return Velocity(
        velocity
        + acceleration * delta_t
    )


def integrate_position(
    position: Position,
    velocity: Velocity,
    acceleration: Acceleration,
    delta_t: Time,
) -> Position:
    """Integrate position under constant acceleration."""
    return Position(
        position
        + velocity * delta_t
        + 0.5 * acceleration * delta_t**2
    )


def integrate_motion(
    position: Position,
    velocity: Velocity,
    acceleration: Acceleration,
    delta_t: Time,
) -> tuple[Position, Velocity]:
    """Integrate particle motion over one simulation step."""

    new_velocity = integrate_velocity(
        velocity,
        acceleration,
        delta_t,
    )

    new_position = integrate_position(
        position,
        velocity,
        acceleration,
        delta_t,
    )

    return new_position, new_velocity
