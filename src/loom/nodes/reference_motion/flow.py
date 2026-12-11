"""Reference motion flow.

Advances the reference particles of a lane using the Intelligent
Driver Model (IDM).

The lane provides the formation and motion constraints. Obstacles are
aircraft occupying the lane without belonging to its formation; they are
read, never moved. References that reach the lane end move to the lane
destination (``formation.at_destination``).

This module updates reference particle states only. Aircraft motion,
pilot execution, missions and obstacle derivation are handled separately.
The equations run in the Rust kernel (``rust/loom_kernel/src/lane.rs``,
decision D-33).
"""

from collections.abc import Sequence

import loom_kernel  # type: ignore[import-not-found, import-untyped, unused-ignore]
import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.lane import Lane
from loom.models.quantities import Position, Time, Velocity
from loom.nodes.reference_motion.lane_dynamics import (
    BALLISTIC,
    REFERENCE_UPDATES,
    SEMI_IMPLICIT_EULER,
    Intrusion,
)


def advance(
    lane: Lane,
    obstacles: Sequence[Aircraft],
    delta_t: Time,
    scheme: str = SEMI_IMPLICIT_EULER,
) -> list[Intrusion]:
    """Advance the reference particles of a lane; return floor intrusions."""

    if scheme not in REFERENCE_UPDATES:
        raise ValueError(f"Unknown reference update {scheme!r}")

    def rows(values: list[np.ndarray]) -> np.ndarray:
        return np.array(values, dtype=float).reshape(-1, 3)

    references = lane.formation.in_transit
    position = rows([r.position for r in references])
    velocity = rows([r.velocity for r in references])
    parameters = np.array(
        [[r.v_max, r.a_max, r.b_max, r.t_react, r.radius] for r in references],
        dtype=float,
    ).reshape(-1, 5)
    out = loom_kernel.advance_lane(
        np.array(
            [
                *lane.origin,
                *lane.direction,
                *lane.destiny,
                lane.length,
                lane.width,
                lane.min_speed,
                lane.operating_speed,
            ],
            dtype=float,
        ),
        position,
        velocity,
        parameters,
        rows([o.position for o in obstacles]),
        rows([o.velocity for o in obstacles]),
        np.array([o.radius for o in obstacles], dtype=float),
        float(delta_t),
        scheme == BALLISTIC,
    )
    for k, reference in enumerate(references):
        reference.position = Position(position[k].copy())
        reference.velocity = Velocity(velocity[k].copy())
    arrived = set(out["arrived"])
    before = list(references)
    references[:] = [before[k] for k in out["order"] if k not in arrived]
    lane.formation.at_destination.extend(before[k] for k in out["arrived"])
    return [
        Intrusion(before[r], obstacles[k] if is_aircraft else before[k], gap, floor)
        for r, is_aircraft, k, gap, floor in out["intrusions"]
    ]
