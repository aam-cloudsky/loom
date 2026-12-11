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

The aircraft then moves under constant acceleration during the step:
v' = v + a dt and p' = p + v dt + a dt**2 / 2.

The equations run in the Rust kernel (``rust/loom_kernel/src/dynamics.rs``,
decision D-33); this module documents them and exposes ``shape_acceleration``.

This is a reduced-order translational model rather than a complete online
trajectory generator. Full rigid-body dynamics, aerodynamic forces,
propulsion, attitude, and control allocation are intentionally outside its
scope.
"""

import loom_kernel  # type: ignore[import-not-found, import-untyped, unused-ignore]
import numpy as np

from loom.models.quantities import Acceleration, Time, Velocity


def shape_acceleration(
    velocity: Velocity,
    acceleration: Acceleration,
    commanded_acceleration: Acceleration,
    max_velocity: float,
    max_acceleration: float,
    max_jolt: float,
    delta_t: Time,
) -> Acceleration:
    """Return the acceleration effectively applied to the aircraft.

    Raises ``RuntimeError`` when the velocity limit cannot hold without
    violating the acceleration or jolt bounds.
    """

    applied = loom_kernel.shape_acceleration(
        [float(x) for x in velocity],
        [float(x) for x in acceleration],
        [float(x) for x in commanded_acceleration],
        [float(max_velocity), float(max_acceleration), float(max_jolt)],
        float(delta_t),
    )
    return Acceleration(np.array(applied, dtype=float))
