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

In discrete time the acceleration chosen now is also applied during the
current step, adding a_parallel dt to the speed before any reduction can
start. The admissible tangential acceleration therefore satisfies the
one-step look-ahead condition

    a_parallel**2 / (2 j_max) + a_parallel dt <= v_max - ||v||,

that is,

    a_parallel <= j_max (-dt + sqrt(dt**2 + 2 (v_max - ||v||) / j_max)).

With maximum opposing jolt the discrete ramp-down adds
a_parallel**2 / (2 j_max) + a_parallel dt / 2 to the speed, so a state that
satisfies this condition remains inside the envelope. While the velocity
turns, a held perpendicular acceleration rotates into the tangential
direction at the rate ||a_perpendicular||**2 / ||v||, so j_max is replaced by
the effective jolt j_max - ||a_perpendicular||**2 / ||v|| in this condition.

Perpendicular acceleration does not change speed in continuous time, but a
constant-acceleration step does: ||v + a dt||**2 = (||v|| + a_parallel dt)**2
+ (||a_perpendicular|| dt)**2. The tangential acceleration is therefore also
limited so that this exact next-step speed does not exceed v_max.

The commanded acceleration is first limited by the aircraft acceleration
bound and then by this velocity envelope. The jolt constraint determines how
quickly the current acceleration can approach that target.

Perpendicular acceleration changes the direction of motion and is retained.
When the jolt limit prevents the tangential component from reaching its
admissible value, the jolt budget is spent on the tangential component first
and the remainder on the perpendicular component.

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

# Relative tolerance of the speed feasibility check (floating-point round-off).
SPEED_TOLERANCE = 1e-9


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
        delta_t=delta_t,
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

    feasible_acceleration = _prioritize_tangential_limit(
        velocity=velocity,
        previous_acceleration=acceleration,
        acceleration=feasible_acceleration,
        max_velocity=max_velocity,
        max_jolt=max_jolt,
        delta_t=delta_t,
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
    delta_t: Time,
) -> Acceleration:
    """Limit tangential acceleration according to the velocity envelope."""

    speed = float(
        np.linalg.norm(velocity)
    )

    if speed == 0.0:
        return acceleration

    velocity_direction = velocity / speed

    tangential_acceleration = float(
        np.dot(
            acceleration,
            velocity_direction,
        )
    )

    perpendicular_acceleration = (
        acceleration
        - tangential_acceleration
        * velocity_direction
    )

    limited_tangential_acceleration = min(
        tangential_acceleration,
        _maximum_tangential_acceleration(
            speed=speed,
            perpendicular_magnitude=float(
                np.linalg.norm(perpendicular_acceleration)
            ),
            max_velocity=max_velocity,
            max_jolt=max_jolt,
            delta_t=delta_t,
        ),
    )

    return Acceleration(
        perpendicular_acceleration
        + limited_tangential_acceleration
        * velocity_direction
    )


def _maximum_tangential_acceleration(
    speed: float,
    perpendicular_magnitude: float,
    max_velocity: float,
    max_jolt: float,
    delta_t: Time,
) -> float:
    """Return the admissible tangential acceleration at the current speed."""

    remaining_velocity = max(
        0.0,
        max_velocity - speed,
    )

    # While the velocity turns, a held perpendicular acceleration rotates
    # into the tangential direction at the rate ||a_perpendicular||**2 / ||v||,
    # so the tangential component can only be reduced at this effective jolt.
    # The floor only applies at low speed, far from the speed limit.
    effective_jolt = max(
        max_jolt - perpendicular_magnitude**2 / speed,
        0.5 * max_jolt,
    )

    look_ahead_limit = effective_jolt * (
        -delta_t
        + np.sqrt(
            delta_t**2
            + 2.0 * remaining_velocity / effective_jolt
        )
    )

    next_step_limit = (
        np.sqrt(
            max(
                0.0,
                max_velocity**2
                - (perpendicular_magnitude * delta_t) ** 2,
            )
        )
        - speed
    ) / delta_t

    return float(
        min(
            look_ahead_limit,
            next_step_limit,
        )
    )


def _prioritize_tangential_limit(
    velocity: Velocity,
    previous_acceleration: Acceleration,
    acceleration: Acceleration,
    max_velocity: float,
    max_jolt: float,
    delta_t: Time,
) -> Acceleration:
    """Spend the jolt budget on the tangential limit before direction change.

    Isotropic jolt limiting may leave the tangential component above its
    admissible value when the commanded direction changes. In that case the
    tangential component is reduced first, as far as the jolt budget allows,
    and the remaining budget is given to the perpendicular change.
    """

    speed = float(
        np.linalg.norm(velocity)
    )

    if speed == 0.0:
        return acceleration

    velocity_direction = velocity / speed
    jolt_budget = max_jolt * delta_t

    previous_tangential = float(
        np.dot(previous_acceleration, velocity_direction)
    )
    previous_perpendicular = (
        previous_acceleration
        - previous_tangential * velocity_direction
    )

    for _ in range(3):
        tangential = float(
            np.dot(acceleration, velocity_direction)
        )
        perpendicular = acceleration - tangential * velocity_direction

        maximum_tangential = _maximum_tangential_acceleration(
            speed=speed,
            perpendicular_magnitude=float(np.linalg.norm(perpendicular)),
            max_velocity=max_velocity,
            max_jolt=max_jolt,
            delta_t=delta_t,
        )

        if tangential <= maximum_tangential + EPSILON:
            return acceleration

        new_tangential = max(
            maximum_tangential,
            previous_tangential - jolt_budget,
        )

        tangential_change = new_tangential - previous_tangential

        perpendicular_budget = np.sqrt(
            max(0.0, jolt_budget**2 - tangential_change**2)
        )

        perpendicular_change = _limit_magnitude(
            perpendicular - previous_perpendicular,
            float(perpendicular_budget),
        )

        acceleration = Acceleration(
            previous_perpendicular
            + perpendicular_change
            + new_tangential * velocity_direction
        )

    return acceleration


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

    if next_speed > max_velocity * (1.0 + SPEED_TOLERANCE):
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
