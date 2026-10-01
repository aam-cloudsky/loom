"""Advance aircraft flight dynamics by one simulation time step.

The flight-dynamics step couples the virtual reference dynamics maintained
by lanes with the physical dynamics of aircraft.

Each lane advances its ordered formation of ReferenceParticles. The
resulting particles provide moving references for their associated
aircraft. A Neighborhood built from the physical aircraft state provides
local perception to each pilot.

For every reference particle, the corresponding pilot computes a commanded
acceleration. The actuator shapes this command according to the aircraft
physical limits and disturbances, and the kinematic model integrates the
resulting acceleration over the simulation time step.

Reference-particle dynamics and physical-aircraft dynamics remain distinct:
reference particles describe nominal motion through the lane, while aircraft
may deviate from their references according to pilot behavior, collision
avoidance, disturbances, and physical constraints.
"""

from loom.models.aircraft import Aircraft
from loom.models.disturbance import Disturbance
from loom.models.lane import Lane
from loom.models.quantities import Acceleration, Time
from loom.nodes.flight_dynamics.actuator import shape_acceleration
from loom.nodes.flight_dynamics.kinematics import integrate_motion
from loom.nodes.flight_dynamics.neighborhood import Neighborhood
from loom.nodes.flight_dynamics.pilot.base import Pilot


def flight_dynamics_step(
    aircrafts: list[Aircraft],
    lanes: list[Lane],
    pilots: dict[str, Pilot],
    disturbances: dict[str, Disturbance],
    max_jolt: float,
    delta_t: Time,
) -> list[Aircraft]:
    """Advance flight dynamics by one simulation time step."""

    for lane in lanes:
        lane.advance(delta_t)

    neighborhood = Neighborhood(aircrafts)

    for lane in lanes:
        for reference in lane.formation:
            aircraft = reference.aircraft
            pilot = pilots[aircraft.id]
            disturbance = disturbances[aircraft.id]

            commanded_acceleration = pilot(
                aircraft=aircraft,
                reference=reference,
                neighborhood=neighborhood,
            )

            applied_acceleration = shape_acceleration(
                acceleration=aircraft.acceleration,
                commanded_acceleration=commanded_acceleration,
                max_acceleration=aircraft.a_max,
                max_jolt=aircraft.j_max,
                delta_t=delta_t,
                disturbance=disturbance,
            )

            position, velocity = integrate_motion(
                position=aircraft.position,
                velocity=aircraft.velocity,
                acceleration=applied_acceleration,
                delta_t=delta_t,
            )

            aircraft.position = position
            aircraft.velocity = velocity
            aircraft.acceleration = Acceleration(
                applied_acceleration
            )

    return aircrafts
