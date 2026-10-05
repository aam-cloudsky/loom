"""Advance aircraft motion by one simulation time step.

Reference formations are propagated through their associated lanes to produce
the nominal motion tracked by aircraft. Pilots track these references while
reacting to neighboring aircraft.

Pilot commands are constrained by the reduced-order aircraft dynamics and
integrated by the kinematic model to update the physical aircraft state.

Reference-particle motion and physical-aircraft motion remain independent.
"""

from loom.models.aircraft import Aircraft
from loom.models.formation import Formation
from loom.models.lane import Lane
from loom.models.quantities import Acceleration, Position, Time, Velocity
from loom.nodes.aircraft_motion.dynamics import shape_acceleration
from loom.nodes.aircraft_motion.formation_dynamics import FormationDynamics
from loom.nodes.aircraft_motion.kinematics import integrate_motion
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.nodes.aircraft_motion.pilot.base import Pilot


def aircraft_motion_step(
    aircrafts: list[Aircraft],
    formation_lanes: list[tuple[Formation, Lane]],
    pilots: dict[str, Pilot],
    delta_t: Time,
) -> list[Aircraft]:
    """Advance aircraft motion by one simulation time step."""

    for formation, lane in formation_lanes:
        FormationDynamics.advance(
            formation=formation,
            lane=lane,
            dt=delta_t,
        )

    neighborhood = Neighborhood(aircrafts)

    updates: list[
        tuple[Aircraft, Position, Velocity, Acceleration]
    ] = []

    for formation, _ in formation_lanes:
        for reference in formation.references:
            aircraft = reference.aircraft
            pilot = pilots[aircraft.id]

            commanded_acceleration = pilot(
                aircraft=aircraft,
                reference=reference,
                neighborhood=neighborhood,
            )

            applied_acceleration = shape_acceleration(
                velocity=aircraft.velocity,
                acceleration=aircraft.acceleration,
                commanded_acceleration=commanded_acceleration,
                max_velocity=aircraft.v_max,
                max_acceleration=aircraft.a_max,
                max_jolt=aircraft.j_max,
                delta_t=delta_t,
            )

            position, velocity = integrate_motion(
                position=aircraft.position,
                velocity=aircraft.velocity,
                acceleration=applied_acceleration,
                delta_t=delta_t,
            )

            updates.append(
                (
                    aircraft,
                    position,
                    velocity,
                    applied_acceleration,
                )
            )

    for aircraft, position, velocity, acceleration in updates:
        aircraft.position = position
        aircraft.velocity = velocity
        aircraft.acceleration = Acceleration(acceleration)

    return aircrafts
