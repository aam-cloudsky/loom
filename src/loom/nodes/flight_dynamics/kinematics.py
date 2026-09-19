"""`Kinematics`: physical propagation over `delta_t` (Eq. 1-2).

Taxonomy: "motion propagation from state and control over delta_t,
respecting the modeled physical limits. It does not choose objectives,
leaders, missions, or avoidance strategies." Every decision function that
used to live here (velocity reference, gap, interaction separation,
follower acceleration -- the pre-decomposition `propagate`) moved to
`control.py` in Slice 4, per the Slice 1 decomposition table. This module
is physics only: Eq. 1's constant-acceleration integration, and the one
bound it can enforce from the inputs the architecture gives it.

Ownership boundary (flight_dynamics_flow_architecture.md, "Kinematics"):
inputs are `AircraftState`, `Aircraft` physical properties, `ControlCommand`
and `delta_t` -- **not** `OperatingConditions`. `v_min` lives in
`OperatingConditions` (a mission/lane quantity), not on `Aircraft`, so this
module cannot and does not enforce the `v_min` side of Eq. 2: that is
already satisfied by construction of `control.py`'s `v_ref(x)` (Eq. 9,
whose value never leaves `[v_min, v_max]`) combined with the bounded
acceleration `control.py` commands. `v_max`, however, is a hardware limit
of `Aircraft` itself and is enforced here directly, by rescaling velocity
magnitude rather than by clamping component-wise, so direction is
preserved.
"""

from __future__ import annotations

import numpy as np

from loom.models.aircraft import Aircraft, AircraftState
from loom.nodes.flight_dynamics.control import ControlCommand
from loom.nodes.flight_dynamics.trajectory import Trajectory


def new_position(
    position: np.ndarray,
    velocity: np.ndarray,
    acceleration: np.ndarray,
    delta_t: float,
) -> np.ndarray:
    """Eq. 1: p(t+dt) = p(t) + v(t) dt + 1/2 a(t) dt^2."""
    return position + velocity * delta_t + 0.5 * acceleration * delta_t**2


def new_velocity(
    velocity: np.ndarray,
    acceleration: np.ndarray,
    delta_t: float,
) -> np.ndarray:
    """Eq. 1: v(t+dt) = v(t) + a(t) dt."""
    return velocity + acceleration * delta_t


def _clamp_speed(velocity: np.ndarray, v_max: float) -> np.ndarray:
    """Rescale `velocity` to at most `v_max`, preserving its direction.

    This is the only half of Eq. 2's bound (`v_min <= v <= v_max`) that
    kinematics can enforce from its own inputs -- see the module
    docstring for why `v_min` is out of scope here.
    """
    speed = float(np.linalg.norm(velocity))
    if speed <= v_max or speed == 0.0:
        return velocity
    return velocity * (v_max / speed)


def propagate(
    state: AircraftState,
    aircraft: Aircraft,
    command: ControlCommand,
    delta_t: float,
) -> Trajectory:
    """Propagate one aircraft by one step, returning its `Trajectory`.

    Pure: does not mutate `state`, `aircraft` or `command` (invariant I2/I6
    — the caller reconstructs the next `AircraftState` from this
    `Trajectory` in Slice 6's Final State stage, this function does not
    touch the snapshot at all).
    """
    final_position = new_position(
        state.position, state.velocity, command.acceleration, delta_t
    )
    final_velocity = _clamp_speed(
        new_velocity(state.velocity, command.acceleration, delta_t), aircraft.v_max
    )
    return Trajectory(
        aircraft_id=state.aircraft_id,
        initial_position=state.position,
        initial_velocity=state.velocity,
        final_position=final_position,
        final_velocity=final_velocity,
    )
