"""Aircraft actuator model.

The actuator converts commanded acceleration into the acceleration
effectively applied to the aircraft.

The internal propulsion and attitude-control dynamics are abstracted by
two physical constraints:

- a maximum acceleration magnitude; and
- a maximum rate of change of acceleration (jolt).

This reduced-order model avoids explicitly representing motors, rotors,
thrust allocation, and attitude dynamics.
"""

import numpy as np

from loom.models.disturbance import Disturbance
from loom.models.quantities import Acceleration, Time


def shape_acceleration(
    acceleration: Acceleration,
    commanded_acceleration: Acceleration,
    max_acceleration: float,
    max_jolt: float,
    delta_t: Time,
    disturbance: Disturbance,
) -> Acceleration:
    """Return the acceleration effectively applied to the aircraft."""

    disturbed_command = disturbance.apply(
        commanded_acceleration
    )

    target_acceleration = _limit_magnitude(
        disturbed_command,
        max_acceleration,
    )

    acceleration_change = (
        target_acceleration
        - acceleration
    )

    feasible_change = _limit_magnitude(
        acceleration_change,
        max_jolt * delta_t,
    )

    return Acceleration(
        acceleration + feasible_change
    )


def _limit_magnitude(
    vector: np.ndarray,
    maximum: float,
) -> np.ndarray:
    """Limit vector magnitude while preserving its direction."""

    magnitude = float(np.linalg.norm(vector))

    if magnitude <= maximum or magnitude == 0.0:
        return vector

    return vector * (maximum / magnitude)
