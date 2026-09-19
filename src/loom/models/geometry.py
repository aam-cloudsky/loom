"""Shared planarity invariant for V1.

Accepted project decision (docs/flight_dynamics_docs/implementation_state.md):
motion is 2D. Rather than using 2-vectors, position/velocity/acceleration keep
their full 3D representation and the z-component is locked at 0 by
convention, enforced here. This keeps the door open to a future 3D model
(altitude change) without forcing every V1 equation to special-case a vector
length -- the same dot-product/norm code in kinematics.py already works
whether z is always 0 or eventually free.

Every constructor that accepts a position, velocity or acceleration vector in
V1 (`AircraftState`, `ControlCommand`) calls `require_planar` in its
`__post_init__`.
"""

from __future__ import annotations

import numpy as np

PLANAR_TOLERANCE = 1e-9


def require_planar(name: str, vector: np.ndarray) -> None:
    """Raise ``ValueError`` unless ``vector`` is a 3-vector with z == 0."""
    if vector.shape != (3,):
        raise ValueError(f"{name} must be a 3-vector, got shape {vector.shape}")
    if abs(float(vector[2])) > PLANAR_TOLERANCE:
        raise ValueError(
            f"{name} must lie in the z=0 plane for V1 (2D motion), "
            f"got z={vector[2]!r}"
        )
