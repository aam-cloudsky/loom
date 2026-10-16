import numpy as np

from loom.models.quantities import Acceleration


class Disturbance:
    """Model stochastic disturbances affecting actuator execution."""

    def __init__(self, acceleration_std: float = 0.0) -> None:
        self.acceleration_std = acceleration_std

    def apply(self, acceleration: Acceleration) -> Acceleration:
        """Apply disturbance to an acceleration vector."""
        noise = np.random.normal(
            loc=0.0,
            scale=self.acceleration_std,
            size=acceleration.shape,
        )

        return Acceleration(acceleration + noise)
