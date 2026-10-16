"""X1 world: one compliant aircraft follows its reference along one corridor.

Built only with Loom's public API, as an external experiment repository would.
Parameters are the ones used throughout the Loom tests and the earlier
baseline reports.
"""

import math

import numpy as np

import loom

CORRIDOR_LENGTH = 2000.0  # m
LANE_WIDTH = 50.0  # m
MIN_SPEED = 5.0  # m/s
CRUISE_SPEED = 15.0  # m/s
CAPACITY_RESERVED = 0.2

RADIUS = 2.08  # m
V_MAX = 20.0  # m/s
A_MAX = 9.80665 * math.tan(math.radians(30.0))  # m/s^2 (30 deg bank)
J_MAX = 20.0  # m/s^3
T_REACT = 1.0  # s


def corridor(length: float = CORRIDOR_LENGTH) -> loom.Corridor:
    origin = loom.Position(np.zeros(3))
    destination = loom.Position(np.array([length, 0.0, 0.0]))
    lane = loom.Lane(
        origin=origin,
        destiny=destination,
        width=LANE_WIDTH,
        min_speed=loom.Speed(MIN_SPEED),
        capacity_reserved=CAPACITY_RESERVED,
        formation=loom.Formation(),
        cruise_speed=loom.Speed(CRUISE_SPEED),
    )
    return loom.Corridor(origin=origin, destination=destination, lanes=[lane])


def aircraft(aircraft_id: str) -> loom.Aircraft:
    return loom.Aircraft(
        id=aircraft_id,
        pilot=loom.CompliantPilot(),
        radius=RADIUS,
        v_max=V_MAX,
        a_max=A_MAX,
        b_max=A_MAX,
        j_max=J_MAX,
        position=loom.Position(np.zeros(3)),
        velocity=loom.Velocity(np.zeros(3)),
        acceleration=loom.Acceleration(np.zeros(3)),
        t_react=T_REACT,
    )


def build(
    physics_dt: float = 1.0 / 240.0, decision_dt: float = 1.0 / 15.0
) -> tuple[loom.Simulation, loom.Mission]:
    """Return the X1 simulation and the mission of its single aircraft.

    Dispatch policy: one aircraft, dispatched at t = 0 at the corridor origin
    at rest (takeoff abstracted).
    """

    sim = loom.Simulation(
        corridors=[corridor()],
        config=loom.SimulationConfig(
            decision_dt=decision_dt, physics_dt=physics_dt, check_invariants=True
        ),
    )
    mission = loom.start_mission(
        sim.registry, sim.missions, aircraft("uav-1"), sim.corridors[0]
    )
    return sim, mission
