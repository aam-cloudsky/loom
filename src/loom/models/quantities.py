# loom/nodes/flight_dynamics/quantities.py

"""Physical quantities used throughout Loom."""

from typing import NewType

import numpy as np

Position = NewType("Position", np.ndarray)
Velocity = NewType("Velocity", np.ndarray)
Acceleration = NewType("Acceleration", np.ndarray)
Speed = NewType("Speed", float)
Jolt = NewType("Jolt", np.ndarray)
Time = NewType("Time", float)
Gain = NewType("Gain", float)
