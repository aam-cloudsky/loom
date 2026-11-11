"""Compliant aircraft pilot based on dynamic artificial potential fields.

The pilot tracks a moving reference particle while avoiding nearby aircraft.
Each aircraft acts independently using its own state, reference particle, and
the observable position and velocity of neighboring aircraft. The commanded
acceleration is obtained from a normalized artificial potential field:

    a_cmd = a_max (f_att + sum_j f_rep,ij)

The attractive field is a critically damped proportional-derivative tracking
law with a geometric length scale ``L`` (the tracking length):

    f_att =
        -(p_i - p_r) / L
        -(v_i - v_r) / V,        V = sqrt(a_max L) / 2

so that, in acceleration units, k_p = a_max / L and k_d = 2 sqrt(k_p)
(damping ratio 1 for the ideal continuous linear loop; saturation, held
decisions and repulsion make the real loop differ). Geometric reading: when
the reference accelerates at a_max, the steady lag of the ideal loop is
a_max / k_p = L; an error of L already commands full acceleration. ``L`` is
a gain scale, not a bound on |p - p_r|: against one neighbor (repulsion of
order a_max) the error stays of order L, but repulsions of several
neighbors add up (a jammed formation pushed its lead aircraft 6 m, 2.9 L,
ahead of its reference; docs/equations.md section 5). The default is the
aircraft radius.

Repulsion uses the safety distance derived from the aircraft reaction and
braking capability:

    d_safe = v_max t_react + v_max^2 / (2 b_max)

Aircraft within this surface-to-surface distance are treated as dynamic
obstacles. For each neighbor ``j``, the repulsive field is

    f_rep,ij =
        r_hat_ji 2^(-c_ij / d_safe)
        [1 + v_bar_rel max(0, cos(theta_ij))]

where ``c_ij`` is the surface-to-surface clearance, ``r_hat_ji`` points away
from the neighboring aircraft, and the dynamic term increases repulsion when
the aircraft are approaching each other.

The dynamic obstacle formulation is inspired by Choi and Choi (2025), which
uses the angle between relative position and relative velocity to characterize
dynamic obstacle influence. The formulation used here additionally retains
relative-speed magnitude and normalizes spatial and velocity quantities using
aircraft-dependent physical scales. The pilot produces only commanded
acceleration. Physical acceleration and jerk (jolt) constraints are handled by
the actuator layer.

References
----------
Choi, J. and Choi, Y. (2025). Path Planning for Unmanned Aerial Vehicle:
A-Star-Guided Potential Field Method. Drones, 9(8), 545.
https://doi.org/10.3390/drones9080545

Wang, N., Dai, J., and Ying, J. (2021). UAV Formation Obstacle Avoidance
Control Algorithm Based on Improved Artificial Potential Field and Consensus.
International Journal of Aeronautical and Space Sciences, 22, 1413-1427.
https://doi.org/10.1007/s42405-021-00407-6

Goncalves, V. M., Chaikalis, D., Tzes, A., and Khorrami, F. (2024).
Safe multi-agent drone control using control barrier functions and acceleration
fields. Robotics and Autonomous Systems, 172, 104601.
https://doi.org/10.1016/j.robot.2023.104601
"""

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.pilot.base import Pilot
from loom.models.quantities import Acceleration
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.aircraft_motion.neighborhood import Neighborhood


class CompliantPilot(Pilot):
    """Track a moving reference while avoiding neighboring aircraft.

    ``tracking_length`` is the length scale L of the attractive field; the
    default (``None``) uses the aircraft radius.
    """

    def __init__(self, tracking_length: float | None = None) -> None:
        if tracking_length is not None and not tracking_length > 0.0:
            raise ValueError("tracking_length must be positive")
        self.tracking_length = tracking_length

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        # todo: better naming for neighborhood... maybe, neighborhood factory?
        neighborhood: Neighborhood,
    ) -> Acceleration:
        """Return the commanded acceleration for an aircraft."""
        if reference is None:
            raise ValueError(
                f"Compliant pilot of aircraft {aircraft.id!r} has no reference: "
                "a compliant aircraft must have a mission"
            )

        safety_distance = self._safety_distance(aircraft)
        field = self._potential_field(
            safety_distance, aircraft, reference, neighborhood)

        return Acceleration(
            aircraft.a_max * field
        )

    def _safety_distance(self, aircraft: Aircraft) -> float:
        speed = aircraft.v_max
        braking = aircraft.b_max
        t_react = aircraft.t_react

        return speed * t_react + (speed ** 2) / (2 * braking)

    def _potential_field(
        self,
        safety_distance: float,
        aircraft: Aircraft,
        reference: ReferenceParticle,
        neighborhood: Neighborhood,
    ) -> np.ndarray:
        """Compute the resultant artificial potential field."""

        neighbors = neighborhood.nearby(
            safety_distance,
            aircraft,
        )

        attractive_field = self._attractive_field(
            aircraft,
            reference,
        )

        repulsive_field = self._repulsive_field(
            safety_distance,
            aircraft,
            neighbors,
        )

        return attractive_field + repulsive_field

    def _attractive_field(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle,
    ) -> np.ndarray:
        """Critically damped PD field with tracking length L (normalized)."""

        tracking_length = (
            aircraft.radius
            if self.tracking_length is None
            else self.tracking_length
        )
        tracking_speed = 0.5 * np.sqrt(aircraft.a_max * tracking_length)

        position_error = aircraft.position - reference.position
        velocity_error = aircraft.velocity - reference.velocity

        return (
            -position_error / tracking_length
            - velocity_error / tracking_speed
        )

    def _repulsive_field(
        self,
        safety_distance: float,
        aircraft: Aircraft,
        neighbors: list[Aircraft],
    ) -> np.ndarray:
        """Compute the resultant repulsive field from nearby aircraft."""

        resultant_repulsion: np.ndarray = np.zeros_like(aircraft.position)
        for neighbor in neighbors:
            resultant_repulsion += self._repulsion(
                safety_distance, aircraft, neighbor)

        return resultant_repulsion

    def _repulsion(
        self,
        safety_distance: float,
        aircraft: Aircraft,
        neighbor: Aircraft,
    ) -> np.ndarray:
        """Compute the repulsive field generated by a neighboring aircraft."""

        EPSILON = 1e-10

        radial_vector = aircraft.position - neighbor.position
        distance = np.linalg.norm(radial_vector)
        clearance = distance - (aircraft.radius + neighbor.radius)
        normalized_clearance = clearance / safety_distance

        radial_direction = radial_vector / (distance + EPSILON)
        mod_radial_direction = np.linalg.norm(radial_direction)

        relative_velocity = neighbor.velocity - aircraft.velocity

        speed_scale = (
            np.linalg.norm(neighbor.velocity)
            + np.linalg.norm(aircraft.velocity)
        )

        mod_relative_velocity = np.linalg.norm(relative_velocity)

        normalized_relative_speed = (
            mod_relative_velocity / (speed_scale + EPSILON)
        )

        projection = np.dot(radial_direction, relative_velocity,)

        norm = (mod_radial_direction * mod_relative_velocity + EPSILON)

        cosen_theta = projection / norm

        relative_closing_speed = (
            normalized_relative_speed * max(0.0, cosen_theta))

        # Kernel 2^(1 - c/d_safe) - 1: equal to 1 at contact, as the earlier
        # 2^(-c/d_safe) kernel scaled to 1 there, and 0 at the cut-off, so the
        # command is continuous when a neighbor enters or leaves d_safe.
        kernel = max(0.0, float(np.exp2(1.0 - normalized_clearance)) - 1.0)

        return radial_direction * (kernel * (1.0 + relative_closing_speed))
