"""Scenario operations (domain mechanisms).

These are the only operations that activate or deactivate aircraft and that
create or remove reference particles. Each one is atomic: after it returns,
the invariants of ``loom.simulation.invariants`` hold.

They are *mechanisms*. Policies (which aircraft, what demand, when to
dispatch, when to stop) belong to the code that uses Loom.

Cooperative aircraft go through ``start_mission`` / ``complete_mission``.
Non-cooperative aircraft use only ``activate`` / ``deactivate``.
"""

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.corridor import Corridor
from loom.models.mission import Mission, Missions, lane_of
from loom.models.quantities import Acceleration, Position, Velocity
from loom.models.reference_particle import ReferenceParticle
from loom.models.registry import AircraftRegistry


def activate(
    registry: AircraftRegistry,
    aircraft: Aircraft,
    position: Position,
    velocity: Velocity,
) -> None:
    """Register (if needed) and activate an aircraft, initializing its state.

    The acceleration and the held command are initialized to zero.
    """

    registered = registry.aircraft.get(aircraft.id)

    if registered is not None and registered is not aircraft:
        raise ValueError(f"Another aircraft is registered with id {aircraft.id!r}")

    if aircraft.id in registry.active_ids:
        raise ValueError(f"Aircraft {aircraft.id!r} is already active")

    aircraft.position = Position(np.array(position, dtype=float))
    aircraft.velocity = Velocity(np.array(velocity, dtype=float))
    aircraft.acceleration = Acceleration(np.zeros_like(aircraft.position))
    aircraft.command = Acceleration(np.zeros_like(aircraft.position))

    registry.aircraft[aircraft.id] = aircraft
    registry.active_ids.add(aircraft.id)


def deactivate(
    registry: AircraftRegistry,
    missions: Missions,
    aircraft: Aircraft,
) -> None:
    """Deactivate an aircraft without a mission; it stays registered."""

    if aircraft.id in missions:
        raise ValueError(
            f"Aircraft {aircraft.id!r} has a mission; use complete_mission"
        )

    if aircraft.id not in registry.active_ids:
        raise ValueError(f"Aircraft {aircraft.id!r} is not active")

    registry.active_ids.discard(aircraft.id)


def start_mission(
    registry: AircraftRegistry,
    missions: Missions,
    aircraft: Aircraft,
    corridor: Corridor,
    progress: float = 0.0,
    speed: float = 0.0,
) -> Mission:
    """Activate a cooperative aircraft on a corridor and create its mission.

    Takeoff is abstracted: the aircraft and its new reference start on the
    corridor's (first) lane axis at longitudinal ``progress`` from the lane
    origin, moving along the lane at ``speed``. The defaults (0, 0) start
    at the corridor origin, at rest. The reference copies the aircraft's
    kinematic limits as constants (decision D1).
    """

    if aircraft.id in missions:
        raise ValueError(f"Aircraft {aircraft.id!r} already has a mission")

    lane = corridor.lanes[0]

    position = Position(lane.origin + lane.direction * progress)
    velocity = Velocity(lane.direction * speed)

    activate(registry, aircraft, position, velocity)

    reference = ReferenceParticle(
        position=Position(position.copy()),
        velocity=Velocity(velocity.copy()),
        v_max=aircraft.v_max,
        a_max=aircraft.a_max,
        b_max=aircraft.b_max,
        t_react=aircraft.t_react,
    )

    lane.formation.in_transit.append(reference)

    mission = Mission(aircraft=aircraft, corridor=corridor, reference=reference)
    missions[aircraft.id] = mission

    return mission


def complete_mission(
    registry: AircraftRegistry,
    missions: Missions,
    aircraft: Aircraft,
) -> Mission:
    """Remove the mission and its reference, and deactivate the aircraft."""

    mission = missions.get(aircraft.id)

    if mission is None:
        raise ValueError(f"Aircraft {aircraft.id!r} has no mission")

    lane_of(mission).formation.remove(mission.reference)
    del missions[aircraft.id]
    registry.active_ids.discard(aircraft.id)

    return mission


def complete_arrived(
    registry: AircraftRegistry,
    missions: Missions,
) -> list[Mission]:
    """Complete every mission whose aircraft has arrived (s >= L)."""

    arrived = [
        mission
        for _, mission in sorted(missions.items())
        if mission.corridor.has_arrived(mission.aircraft.position)
    ]

    for mission in arrived:
        complete_mission(registry, missions, mission.aircraft)

    return arrived
