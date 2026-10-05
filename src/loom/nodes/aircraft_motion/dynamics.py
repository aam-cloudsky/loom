"""Reduced-order aircraft dynamics.

This module converts a commanded acceleration into an acceleration that is
compatible with the translational limits of the aircraft.

The model enforces three kinematic constraints:

1. acceleration magnitude,

       ||a|| <= a_max

2. jolt magnitude,

       ||a(t + dt) - a(t)|| <= j_max dt

3. maximum speed,

       ||v|| <= v_max

The speed constraint requires anticipation when jolt is bounded. If an
aircraft approaches its maximum speed while still accelerating, its
acceleration cannot be reduced instantaneously. Assuming maximum opposing
jolt,

    da / dt = -j_max,

a positive tangential acceleration a_parallel requires

    t = a_parallel / j_max

to return to zero. During this interval, the unavoidable increase in speed
is

    delta_v = a_parallel**2 / (2 j_max).

Therefore, a state remains compatible with the maximum speed only if

    ||v|| + a_parallel**2 / (2 j_max) <= v_max.

Solving for the admissible tangential acceleration gives the velocity
envelope

    a_parallel <= sqrt(
        2 j_max (v_max - ||v||)
    ).

The commanded acceleration is first limited by the aircraft acceleration
bound and then by this velocity envelope. The jolt constraint determines how
quickly the current acceleration can approach that target.

Only the acceleration component parallel to the current velocity is subject
to the anticipatory speed envelope because this component changes speed
instantaneously. Perpendicular acceleration changes the direction of motion
and is retained by this reduced-order model.

The resulting acceleration is subsequently integrated by the kinematic
model. Velocity is therefore not clipped after integration: the dynamics
attempts to keep the aircraft inside the admissible velocity-acceleration
region before the speed limit is reached.

This is a reduced-order translational model rather than a complete online
trajectory generator. Full rigid-body dynamics, aerodynamic forces,
propulsion, attitude, and control allocation are intentionally outside its
scope.
"""

import numpy as np

from loom.models.quantities import Acceleration, Time, Velocity


EPSILON = 1e-10


def shape_acceleration(
    velocity: Velocity,
    acceleration: Acceleration,
    commanded_acceleration: Acceleration,
    max_velocity: float,
    max_acceleration: float,
    max_jolt: float,
    delta_t: Time,
) -> Acceleration:
    """Return the acceleration effectively applied to the aircraft."""

    target_acceleration = Acceleration(
        _limit_magnitude(
            commanded_acceleration,
            max_acceleration,
        )
    )

    target_acceleration = _limit_velocity_envelope(
        velocity=velocity,
        acceleration=target_acceleration,
        max_velocity=max_velocity,
        max_jolt=max_jolt,
    )

    acceleration_change = (
        target_acceleration
        - acceleration
    )

    feasible_change = _limit_magnitude(
        acceleration_change,
        max_jolt * delta_t,
    )

    feasible_acceleration = Acceleration(
        acceleration
        + feasible_change
    )

    _validate_velocity_feasibility(
        velocity=velocity,
        acceleration=feasible_acceleration,
        max_velocity=max_velocity,
        delta_t=delta_t,
    )

    return feasible_acceleration


def _limit_velocity_envelope(
    velocity: Velocity,
    acceleration: Acceleration,
    max_velocity: float,
    max_jolt: float,
) -> Acceleration:
    """Limit tangential acceleration according to the velocity envelope."""

    speed = float(
        np.linalg.norm(velocity)
    )

    if speed == 0.0:
        return acceleration

    velocity_direction = (
        velocity
        / (speed + EPSILON)
    )

    tangential_acceleration = float(
        np.dot(
            acceleration,
            velocity_direction,
        )
    )

    if tangential_acceleration <= 0.0:
        return acceleration

    remaining_velocity = max(
        0.0,
        max_velocity - speed,
    )

    maximum_tangential_acceleration = np.sqrt(
        2.0
        * max_jolt
        * remaining_velocity
    )

    limited_tangential_acceleration = min(
        tangential_acceleration,
        maximum_tangential_acceleration,
    )

    perpendicular_acceleration = (
        acceleration
        - tangential_acceleration
        * velocity_direction
    )

    return Acceleration(
        perpendicular_acceleration
        + limited_tangential_acceleration
        * velocity_direction
    )


def _validate_velocity_feasibility(
    velocity: Velocity,
    acceleration: Acceleration,
    max_velocity: float,
    delta_t: Time,
) -> None:
    """Ensure the next kinematic state does not exceed maximum speed."""

    next_velocity = (
        velocity
        + acceleration * delta_t
    )

    next_speed = float(
        np.linalg.norm(next_velocity)
    )

    if next_speed > max_velocity + EPSILON:
        raise RuntimeError(
            "Aircraft dynamics reached an infeasible state: "
            "the velocity limit cannot be satisfied without "
            "violating the current acceleration or jolt constraints"
        )


def _limit_magnitude(
    vector: np.ndarray,
    maximum: float,
) -> np.ndarray:
    """Limit vector magnitude while preserving its direction."""

    magnitude = float(
        np.linalg.norm(vector)
    )

    if magnitude <= maximum or magnitude == 0.0:
        return vector

    return vector * (
        maximum / magnitude
    )
