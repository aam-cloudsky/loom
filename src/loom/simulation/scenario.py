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
from loom.models.lane import Lane
from loom.models.mission import Mission, Missions, lane_of
from loom.models.quantities import Acceleration, Position, Velocity
from loom.models.reference_particle import ReferenceParticle
from loom.models.registry import AircraftRegistry
from loom.models.separation import slot


def activate(
    registry: AircraftRegistry,
    aircraft: Aircraft,
    position: Position,
    velocity: Velocity,
    *,
    reuse_aircraft: bool = False,
) -> None:
    """Register (if needed) and activate an aircraft, initializing its state.

    The acceleration and the held command are initialized to zero. The
    operation is atomic: inputs are validated before anything is changed.

    Deactivated aircraft stay registered for metrics. With `reuse_aircraft`,
    the same inactive object can be activated for another flight.
    """

    if aircraft.id in registry.lost_ids:
        raise ValueError(f"Aircraft {aircraft.id!r} was lost in a collision")

    if aircraft.id in registry.aircraft:
        if registry.aircraft[aircraft.id] is not aircraft:
            raise ValueError(f"Another aircraft is registered with id {aircraft.id!r}")

        if not reuse_aircraft or registry.is_active(aircraft):
            raise ValueError(
                f"Aircraft {aircraft.id!r} is already registered "
                "(active, or kept for metrics after deactivation)"
            )

    new_position = np.array(position, dtype=float)
    new_velocity = np.array(velocity, dtype=float)

    if new_position.ndim != 1 or new_position.shape != new_velocity.shape:
        raise ValueError("Position and velocity must be vectors of the same shape")

    if not (np.all(np.isfinite(new_position)) and np.all(np.isfinite(new_velocity))):
        raise ValueError("Position and velocity must be finite")

    aircraft.position = Position(new_position)
    aircraft.velocity = Velocity(new_velocity)
    aircraft.acceleration = Acceleration(np.zeros_like(new_position))
    aircraft.command = Acceleration(np.zeros_like(new_position))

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
    speed: float | None = None,
    *,
    reuse_aircraft: bool = False,
) -> Mission:
    """Activate a cooperative aircraft on a corridor and create its mission.

    Takeoff is abstracted: the aircraft and its new reference start on the
    corridor's (first) lane axis at longitudinal ``progress`` from the lane
    origin, moving along the lane at ``speed``. By default an aircraft enters
    at the corridor origin at the lane's mandatory minimum speed v_min (the
    corridor model: entry at v_min, as in admission). The reference copies
    the aircraft's kinematic limits as constants (decision D1).

    ``progress`` and ``speed`` allow starting from a defined along-lane state
    (for example an analytical steady state, FR-S4). They must satisfy
    0 <= progress < lane length and speed >= 0; starting at rest (speed 0)
    requires a lane with min_speed > 0 (the IDM planned speed is zero
    otherwise).

    The new reference must be at least slot(v_min) from every reference
    already in the lane, measured along the axis, with the follower's reaction
    time and planning deceleration. A closer start raises ``ValueError``:
    two references inside each other's floor have no leader relation the
    IDM can resolve, and the lane would carry them without any recorded
    event.
    """

    if aircraft.id in missions:
        raise ValueError(f"Aircraft {aircraft.id!r} already has a mission")

    lane = corridor.lanes[0]

    if speed is None:
        speed = float(lane.min_speed)

    if not 0.0 <= progress < lane.length:
        raise ValueError(f"progress must satisfy 0 <= progress < {lane.length}")

    if speed < 0.0 or (speed == 0.0 and lane.min_speed <= 0.0):
        raise ValueError("speed must be >= 0, and > 0 when the lane has min_speed <= 0")

    _check_floor_clearance(lane, aircraft, progress)

    position = Position(lane.origin + lane.direction * progress)
    velocity = Velocity(lane.direction * speed)

    activate(registry, aircraft, position, velocity, reuse_aircraft=reuse_aircraft)

    reference = ReferenceParticle(
        position=Position(position.copy()),
        velocity=Velocity(velocity.copy()),
        v_max=aircraft.v_max,
        a_max=aircraft.a_max,
        b_max=aircraft.b_max,
        t_react=aircraft.t_react,
        radius=aircraft.radius,
    )

    lane.formation.insert(
        reference,
        lambda member: float(np.dot(member.position - lane.origin, lane.direction)),
    )

    mission = Mission(aircraft=aircraft, corridor=corridor, reference=reference)
    missions[aircraft.id] = mission

    return mission


def _check_floor_clearance(lane: Lane, aircraft: Aircraft, progress: float) -> None:
    """Reject a start inside the floor slot(v_min) of a reference in the lane."""

    for other in lane.formation.in_transit:
        other_progress = float(np.dot(other.position - lane.origin, lane.direction))
        if other_progress >= progress:
            t_react, b_max = aircraft.t_react, aircraft.b_max
        else:
            t_react, b_max = other.t_react, other.b_max
        floor = slot(
            lane.min_speed,
            lane.min_speed,
            t_react,
            b_max,
            aircraft.radius,
            other.radius,
        )
        if abs(other_progress - progress) < floor - 1e-9:
            raise ValueError(
                f"progress {progress} is {abs(other_progress - progress):.3f} m "
                f"from a reference in the lane, closer than slot(v_min) = "
                f"{floor:.3f} m"
            )


def complete_mission(
    registry: AircraftRegistry,
    missions: Missions,
    aircraft: Aircraft,
) -> Mission:
    """Remove the mission and its reference, and deactivate the aircraft."""

    mission = missions.get(aircraft.id)

    if mission is None or mission.aircraft is not aircraft:
        raise ValueError(f"Aircraft {aircraft.id!r} has no mission")

    lane_of(mission).formation.remove(mission.reference)
    del missions[aircraft.id]
    registry.active_ids.discard(aircraft.id)

    return mission


def complete_arrived(
    registry: AircraftRegistry,
    missions: Missions,
    landed: set[str] | frozenset[str] = frozenset(),
) -> list[Mission]:
    """Complete every mission whose aircraft has arrived (s >= L) or has landed
    during the last interval (``landed``, D-29)."""

    arrived = [
        mission
        for aircraft_id, mission in sorted(missions.items())
        if aircraft_id in landed
        or mission.corridor.has_arrived(mission.aircraft.position)
    ]

    for mission in arrived:
        complete_mission(registry, missions, mission.aircraft)

    return arrived


def lose(
    registry: AircraftRegistry,
    missions: Missions,
    aircraft: Aircraft,
) -> Mission | None:
    """Remove an aircraft from the flight after a collision (COL-LOSS).

    Its mission and reference are removed, it is deactivated and marked lost.
    It stays registered and cannot be activated again. Returns the mission it
    was flying, or None for an aircraft without a mission.
    """

    if aircraft.id not in registry.active_ids:
        raise ValueError(f"Aircraft {aircraft.id!r} is not active")

    mission = missions.get(aircraft.id)
    if mission is not None:
        lane_of(mission).formation.remove(mission.reference)
        del missions[aircraft.id]
    registry.active_ids.discard(aircraft.id)
    registry.lost_ids.add(aircraft.id)
    return mission
