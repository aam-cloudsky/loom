"""Aircraft motion step functions: pilot decisions and physical motion.

Two plain functions make up the aircraft-motion step:

* ``decide`` computes pilot commands from the current state (the 15 Hz part);
* ``advance`` moves every commanded aircraft by one time step and then the
  reference formations (the 240 Hz part).

Neither function knows any rate. The caller decides when to call each one and
keeps the latest commands in a variable between decisions, which is the
zero-order hold.

    commands: dict[AircraftId, Acceleration] = {}
    while running:
        if time >= next_decision:
            commands = decide(aircrafts, formation_lanes, pilots)
            next_decision += PILOT_DT
        advance(aircrafts, formation_lanes, commands, external, PHYSICS_DT)
        time += PHYSICS_DT

The physical state is the ``Aircraft`` objects themselves, updated in place:
it is not passed through anything else. Aircraft outside every formation (for
example a user-controlled free rider) are advanced from ``external_commands``,
in the same step and from the same snapshot as the formation aircraft.
"""

from collections.abc import Mapping

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.formation import Formation
from loom.models.lane import Lane
from loom.models.quantities import Acceleration, Position, Time, Velocity
from loom.nodes.aircraft_motion.dynamics import shape_acceleration
from loom.nodes.aircraft_motion.formation_dynamics import FormationDynamics
from loom.nodes.aircraft_motion.kinematics import integrate_motion
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.nodes.aircraft_motion.pilot.base import Pilot

FormationLanes = list[tuple[Formation, Lane]]
Commands = dict[AircraftId, Acceleration]


def decide(
    aircrafts: list[Aircraft],
    formation_lanes: FormationLanes,
    pilots: Mapping[AircraftId, Pilot],
) -> Commands:
    """Compute the pilot command of every formation aircraft."""

    neighborhood = Neighborhood(aircrafts)
    commands: Commands = {}

    for formation, _ in formation_lanes:
        for reference in formation.references:
            aircraft = reference.aircraft
            commands[aircraft.id] = pilots[aircraft.id](
                aircraft=aircraft,
                reference=reference,
                neighborhood=neighborhood,
            )

    return commands


def advance(
    aircrafts: list[Aircraft],
    formation_lanes: FormationLanes,
    pilot_commands: Mapping[AircraftId, Acceleration],
    external_commands: Mapping[AircraftId, Acceleration],
    delta_t: Time,
) -> None:
    """Advance aircraft and reference motion by one simulation time step."""

    commanded: list[tuple[Aircraft, Acceleration]] = []
    formation_ids: set[AircraftId] = set()

    for formation, _ in formation_lanes:
        for reference in formation.references:
            aircraft = reference.aircraft
            formation_ids.add(aircraft.id)

            if aircraft.id not in pilot_commands:
                raise KeyError(
                    f"No pilot command for formation aircraft {aircraft.id!r}: "
                    "aircraft must be admitted before the decision that "
                    "commands them"
                )

            commanded.append((aircraft, pilot_commands[aircraft.id]))

    for aircraft in aircrafts:
        if aircraft.id not in external_commands:
            continue

        if aircraft.id in formation_ids:
            raise ValueError(
                f"Aircraft {aircraft.id!r} has both a formation reference "
                "and an external command"
            )

        commanded.append((aircraft, external_commands[aircraft.id]))

    # Every new state is computed from the same pre-step snapshot ...
    updates: list[tuple[Aircraft, Position, Velocity, Acceleration]] = []

    for aircraft, command in commanded:
        applied_acceleration = shape_acceleration(
            velocity=aircraft.velocity,
            acceleration=aircraft.acceleration,
            commanded_acceleration=command,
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

        updates.append((aircraft, position, velocity, applied_acceleration))

    # ... and committed together.
    for aircraft, position, velocity, acceleration in updates:
        aircraft.position = position
        aircraft.velocity = velocity
        aircraft.acceleration = Acceleration(acceleration)

    # References advance after the commit, so the next decision compares
    # aircraft(t) with reference(t).
    for formation, lane in formation_lanes:
        FormationDynamics.advance(formation=formation, lane=lane, dt=delta_t)
