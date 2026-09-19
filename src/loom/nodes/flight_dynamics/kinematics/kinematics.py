import math

import numpy as np

from loom.states.aircraft import Aircraft


def new_position(
    position: np.ndarray,
    velocity: np.ndarray,
    acceleration: np.ndarray,
    delta_t: float,
) -> np.ndarray:
    """
    Compute the position after a time interval assuming constant acceleration.

    Args:
        position: Current position vector.
        velocity: Current velocity vector.
        acceleration: Constant acceleration vector.
        delta_t: Time interval.

    Returns:
        Position vector after ``delta_t``.
    """
    return (
        position
        + velocity * delta_t
        + 0.5 * acceleration * delta_t**2
    )


def new_velocity(
    velocity: np.ndarray,
    acceleration: np.ndarray,
    delta_t: float,
) -> np.ndarray:
    """
    Compute the velocity after a time interval assuming constant acceleration.

    Args:
        velocity: Current velocity vector.
        acceleration: Constant acceleration vector.
        delta_t: Time interval.

    Returns:
        Velocity vector after ``delta_t``.
    """
    return velocity + acceleration * delta_t


def longitudinal_direction(
    origin: np.ndarray,
    destination: np.ndarray,
) -> np.ndarray:
    """
    Compute the longitudinal unit vector from origin to destination.

    Args:
        origin: Initial point of the trajectory.
        destination: Final point of the trajectory.

    Returns:
        Longitudinal unit vector.
    """
    displacement = destination - origin
    length = np.linalg.norm(displacement)

    if length == 0:
        raise ValueError("Origin and destination must be different.")

    return displacement / length


def longitudinal_velocity(
    velocity: np.ndarray,
    direction: np.ndarray,
) -> float:
    """
    Project a velocity vector onto the longitudinal direction.

    Args:
        velocity: Velocity vector.
        direction: Longitudinal unit vector.

    Returns:
        Longitudinal velocity component.
    """
    return float(np.dot(velocity, direction))


def longitudinal_position(
    position: np.ndarray,
    origin: np.ndarray,
    direction: np.ndarray,
) -> float:
    """
    Compute the longitudinal position relative to the trajectory origin.

    Args:
        position: Current position vector.
        origin: Initial point of the trajectory.
        direction: Longitudinal unit vector.

    Returns:
        Longitudinal position along the trajectory.
    """
    return float(
        np.dot(position - origin, direction)
    )


def longitudinal_gap(
    follower_position: np.ndarray,
    leader_position: np.ndarray,
    direction: np.ndarray,
) -> float:
    """
    Compute the longitudinal gap between follower and leader.

    Args:
        follower_position: Position vector of the follower.
        leader_position: Position vector of the leader.
        direction: Longitudinal unit vector.

    Returns:
        Longitudinal gap between follower and leader.
    """
    return float(
        np.dot(
            leader_position - follower_position,
            direction,
        )
    )


def minimum_longitudinal_separation(
    velocity: float,
    b_max: float,
    reaction_time: float,
) -> float:
    """
    Compute the minimum longitudinal separation required by the aircraft.
    """
    return (
        velocity * reaction_time
        + velocity**2 / (2 * b_max)
    )


def velocity_in_acceleration(
    distance: float,
    v_min: float,
    a_max: float,
) -> float:
    """
    Compute the velocity allowed by the acceleration profile.
    """
    return float(
        np.sqrt(v_min**2 + 2 * a_max * distance)
    )


def velocity_in_braking(
    distance: float,
    v_min: float,
    b_max: float,
) -> float:
    """
    Compute the velocity allowed by the braking profile.
    """
    return float(
        np.sqrt(v_min**2 + 2 * b_max * distance)
    )


def velocity_reference(
    distance_traveled: float,
    distance_remaining: float,
    v_min: float,
    v_max: float,
    a_max: float,
    b_max: float,
) -> float:
    """
    Compute the reference longitudinal velocity.
    """
    v_acceleration = velocity_in_acceleration(
        distance_traveled,
        v_min,
        a_max,
    )

    v_braking = velocity_in_braking(
        distance_remaining,
        v_min,
        b_max,
    )

    return min(
        v_acceleration,
        v_max,
        v_braking,
    )


def approach_rate(
    v_leader: float,
    v_follower: float,
) -> float:
    """
    Compute the longitudinal approach rate of the follower to the leader.

    A positive value indicates that the follower is approaching the leader.
    """
    return v_follower - v_leader


def dynamic_interaction_separation(
    follower: Aircraft,
    v_follower: float,
    v_leader: float,
    longitudinal_separation: float,
    reaction_time: float,
) -> float:
    """
    Compute the desired longitudinal separation during leader-follower interaction.

    The base separation is the greater of the aircraft physical minimum
    separation and the operational separation defined by the mission.
    """
    delta_v = approach_rate(
        v_leader,
        v_follower,
    )

    minimum_separation = minimum_longitudinal_separation(
        v_follower,
        follower.b_max,
        reaction_time,
    )

    base_separation = max(
        minimum_separation,
        longitudinal_separation,
    )

    interaction_margin = max(
        0.0,
        v_follower
        * delta_v
        / (2 * math.sqrt(follower.a_max * follower.b_max)),
    )

    return base_separation + interaction_margin


def follower_acceleration(
    follower: Aircraft,
    leader: Aircraft,
    direction: np.ndarray,
    v_reference: float,
    longitudinal_separation: float,
    reaction_time: float,
) -> float:
    """
    Compute the longitudinal acceleration of a follower aircraft.
    """
    v_follower = longitudinal_velocity(
        follower.velocity,
        direction,
    )

    v_leader = longitudinal_velocity(
        leader.velocity,
        direction,
    )

    gap = longitudinal_gap(
        follower.position,
        leader.position,
        direction,
    )

    desired_separation = dynamic_interaction_separation(
        follower,
        v_follower,
        v_leader,
        longitudinal_separation,
        reaction_time,
    )

    acceleration_rate = (
        1
        - (v_follower / v_reference) ** 4
        - (desired_separation / gap) ** 2
    )

    return follower.a_max * acceleration_rate


def propagate(
    aircraft: Aircraft,
    origin: np.ndarray,
    destination: np.ndarray,
    v_min: float,
    longitudinal_separation: float,
    reaction_time: float,
    delta_t: float,
    leader: Aircraft | None = None,
) -> Aircraft:
    """
    Propagate an aircraft by one simulation step.

    The aircraft is modeled as a particle whose longitudinal dynamics are
    evaluated along the direction defined by the mission origin and
    destination. The operational longitudinal separation is combined with
    the aircraft physical minimum separation during leader-follower
    interaction.

    Args:
        aircraft: Aircraft being propagated.
        origin: Initial point of the mission.
        destination: Final point of the mission.
        v_min: Minimum velocity at the mission boundaries.
        longitudinal_separation: Operational longitudinal separation defined
            for the mission.
        reaction_time: Reaction time used to determine the aircraft physical
            minimum separation.
        delta_t: Simulation time step.
        leader: Aircraft immediately ahead, if present.

    Returns:
        Aircraft with its propagated position and velocity.
    """
    direction = longitudinal_direction(
        origin,
        destination,
    )

    length = float(
        np.linalg.norm(destination - origin)
    )

    distance_traveled = longitudinal_position(
        aircraft.position,
        origin,
        direction,
    )

    distance_remaining = (
        length - distance_traveled
    )

    velocity = longitudinal_velocity(
        aircraft.velocity,
        direction,
    )

    v_reference = velocity_reference(
        distance_traveled,
        distance_remaining,
        v_min,
        aircraft.v_max,
        aircraft.a_max,
        aircraft.b_max,
    )

    if leader is None:
        acceleration_rate = (
            1 - (velocity / v_reference) ** 4
        )

        longitudinal_acceleration = (
            aircraft.a_max * acceleration_rate
        )

    else:
        longitudinal_acceleration = follower_acceleration(
            aircraft,
            leader,
            direction,
            v_reference,
            longitudinal_separation,
            reaction_time,
        )

    acceleration = (
        longitudinal_acceleration * direction
    )

    position = new_position(
        aircraft.position,
        aircraft.velocity,
        acceleration,
        delta_t,
    )

    velocity = new_velocity(
        aircraft.velocity,
        acceleration,
        delta_t,
    )

    aircraft.position = position
    aircraft.velocity = velocity

    return aircraft
