"""Lane dynamics.

This module propagates the reference particles belonging to a lane's
formation while accounting for obstacles occupying the lane.

Reference-particle motion is divided into three stages:

1. Planning determines the position-dependent reference velocity from
   the acceleration, hardware, and braking envelopes.
2. Leader selection identifies the closest longitudinal object ahead,
   considering both formation particles and lane obstacles.
3. Execution uses the Intelligent Driver Model (IDM) to reconcile the
   planned velocity with the effective leader's state.

Only reference particles belonging to the formation are propagated.
Obstacles are externally controlled and influence the IDM without
being modified by this module.

References that reach the lane destination leave the in-transit
formation and remain at the destination until their associated
aircraft arrive.

The equations run in the Rust kernel (``rust/loom_kernel/src/lane.rs``,
decision D-33), called through ``reference_motion.flow.advance``. This
module keeps the names shared with the rest of Loom: the reference update
schemes, the intrusion tolerance and ``Intrusion``.
"""

from dataclasses import dataclass

from loom.models.aircraft import Aircraft
from loom.models.reference_particle import ReferenceParticle

SEMI_IMPLICIT_EULER = "semi_implicit_euler"
BALLISTIC = "ballistic"
REFERENCE_UPDATES = (SEMI_IMPLICIT_EULER, BALLISTIC)


# Tolerance (m) for reporting a floor intrusion (round-off is not a breach).
INTRUSION_TOLERANCE = 1e-6


@dataclass(frozen=True, eq=False)
class Intrusion:
    """A reference that is, or would be, inside the floor of another object.

    Reported by ``reference_motion.flow.advance`` (detect only, decisions F3 and A2).
    The definition is geometric and does not depend on leader selection: with
    g = x_k - x_i the centre gap along the lane axis from the reference i to
    an object k (its leader, or any lane obstacle),

        -(r_i + r_k) < g < slot(v_min)   (minus a 1e-6 m tolerance),

    i.e. k is ahead within the floor, level with the reference, or behind it
    with the bodies still overlapping along the axis. A reference never
    selects a level or trailing object as its leader (the IDM needs g > 0),
    but the intrusion is still recorded. The reference is stopped at the
    floor or frozen where it is when k is its leader, and keeps moving
    otherwise; the simulation continues. ``leader`` is the object k (the
    field keeps its name). ``gap`` is the centre gap the unconstrained update
    would have reached; ``floor`` is slot(v_min).
    """

    particle: ReferenceParticle
    leader: ReferenceParticle | Aircraft
    gap: float
    floor: float
