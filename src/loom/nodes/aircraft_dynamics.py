from loom.nodes.dynamics_preparation import AircraftDynamicsInput
from loom.nodes.flight_dynamics.kinematics.kinematics import propagate
from loom.states.aircraft import Aircraft


def aircraft_dynamics(
    inputs: list[AircraftDynamicsInput],
) -> list[Aircraft]:
    aircrafts = []

    for item in inputs:
        aircraft = propagate(
            aircraft=item.aircraft,
            origin=item.conditions.origin,
            destination=item.conditions.destination,
            v_min=item.conditions.v_min,
            longitudinal_separation=(
                item.conditions.longitudinal_separation
            ),
            reaction_time=1.0,
            delta_t=item.delta_t,
            leader=item.leader,
        )

        aircrafts.append(aircraft)

    return aircrafts
