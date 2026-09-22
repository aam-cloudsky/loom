"""Car-following pilot implementation.

Implements the research proposal's car-following model (Eq. 3-13); see
`docs/flight_dynamics_docs/equations.md` for every equation, its source,
and how each conflict between the proposal and the pre-decomposition
implementation was resolved -- this module implements that resolution,
not a fresh derivation. The math below is unchanged from the
pre-refactor `nodes/flight_dynamics/control.py` (recoverable at
``git show 2ee5eb7:src/loom/nodes/flight_dynamics/control.py``); only its
home moved, from a flow-stage module to this policy's own module, and
its constructor shape changed (see `CarFollowingPilot`'s docstring).

Every function below is pure and stateless: no aircraft mutation, no
shared state (invariant I3: pilot decides, it does not propagate
physics; I4: pilots consume `Observation`, not Loom's internal
representation).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from loom.models.aircraft import AircraftState
from loom.nodes.flight_dynamics.artifacts.control import ControlCommand
from loom.nodes.flight_dynamics.artifacts.observation import Observation

# --------------------------------------------------------------------------
# Longitudinal projection helpers (equations.md, geometry preliminaries).
# Every quantity in equations.md is scalar, evaluated along the lane's
# longitudinal direction; these functions perform that projection.
# --------------------------------------------------------------------------


def longitudinal_direction(origin: np.ndarray, destination: np.ndarray) -> np.ndarray:
    """Unit vector from `origin` to `destination`."""
    displacement = destination - origin
    length = float(np.linalg.norm(displacement))
    if length == 0:
        raise ValueError("origin and destination must be different")
    return displacement / length


def longitudinal_velocity(velocity: np.ndarray, direction: np.ndarray) -> float:
    """Projection of `velocity` onto the longitudinal direction."""
    return float(np.dot(velocity, direction))


def longitudinal_position(
    position: np.ndarray, origin: np.ndarray, direction: np.ndarray
) -> float:
    """Distance traveled from `origin` along the longitudinal direction."""
    return float(np.dot(position - origin, direction))


def longitudinal_gap(
    follower_position: np.ndarray, leader_position: np.ndarray, direction: np.ndarray
) -> float:
    """Eq. 10: g_i(t) = x_{i-1}(t) - x_i(t), positive when the leader is ahead."""
    return float(np.dot(leader_position - follower_position, direction))


def approach_rate(v_leader: float, v_follower: float) -> float:
    """Eq. 11: dv_i(t) = v_i(t) - v_{i-1}(t), positive when the follower closes."""
    return v_follower - v_leader


# --------------------------------------------------------------------------
# Minimum separation (Eq. 3-5).
# --------------------------------------------------------------------------


def minimum_longitudinal_separation(
    velocity: float, b_max: float, reaction_time: float
) -> float:
    """Eq. 3: d(v) = v * t_react + v^2 / (2 b_max)."""
    return velocity * reaction_time + velocity**2 / (2 * b_max)


def interaction_separation(
    velocity: float, b_max: float, reaction_time: float, separation_gain: float
) -> float:
    """Eq. 4-5: d_beta(v) = beta_l * d(v)."""
    return separation_gain * minimum_longitudinal_separation(
        velocity, b_max, reaction_time
    )


# --------------------------------------------------------------------------
# Planning: reference velocity profile v_ref(x) (Eq. 7-9).
# --------------------------------------------------------------------------


def velocity_in_acceleration(
    distance_traveled: float, v_min: float, a_max: float
) -> float:
    """Eq. 7: v_acc(x) = sqrt(v_min^2 + 2 a_max x)."""
    return float(math.sqrt(v_min**2 + 2 * a_max * distance_traveled))


def velocity_in_braking(distance_remaining: float, v_min: float, b_max: float) -> float:
    """Eq. 8: v_brake(x) = sqrt(v_min^2 + 2 b_max (l - x))."""
    return float(math.sqrt(v_min**2 + 2 * b_max * distance_remaining))


def velocity_reference(
    distance_traveled: float,
    distance_remaining: float,
    v_min: float,
    v_max: float,
    a_max: float,
    b_max: float,
) -> float:
    """Eq. 9: v_ref(x) = min(v_acc(x), v_max, v_brake(x))."""
    return min(
        velocity_in_acceleration(distance_traveled, v_min, a_max),
        v_max,
        velocity_in_braking(distance_remaining, v_min, b_max),
    )


# --------------------------------------------------------------------------
# Interaction: desired gap and acceleration (Eq. 12-13).
# --------------------------------------------------------------------------


def dynamic_interaction_separation(
    v_follower: float,
    v_leader: float,
    b_max: float,
    a_max: float,
    reaction_time: float,
    separation_gain: float,
) -> float:
    """Eq. 12 (general asymmetric IDM form -- equations.md section 10):

    s*_i = d_beta(v_i) + max(0, v_i * dv_i / (2 sqrt(a_max b_max)))
    """
    delta_v = approach_rate(v_leader, v_follower)
    base_separation = interaction_separation(
        v_follower, b_max, reaction_time, separation_gain
    )
    interaction_margin = max(0.0, v_follower * delta_v / (2 * math.sqrt(a_max * b_max)))
    return base_separation + interaction_margin


def _clamp_acceleration(value: float, a_max: float, b_max: float) -> float:
    """Bound acceleration to [-b_max, a_max] (equations.md section 10).

    Prevents the divergence documented by Albeaik et al. (2022, SIAM J.
    Applied Dynamical Systems, DOI 10.1137/21M1406477): an unmodified IDM
    acceleration term can diverge to -infinity for some states. This is
    also V1's collision-avoidance mechanism: it is the simplest documented,
    deterministic fix for that divergence (their "Acceleration Projected
    IDM", Definition 5.6), applied uniformly to both the free-flow and the
    interaction branch of Eq. 13.
    """
    return max(-b_max, min(a_max, value))


def free_flow_acceleration(
    v_follower: float, v_reference: float, a_max: float
) -> float:
    """Eq. 13, front-most particle (g_i = infinity, interaction term vanishes)."""
    return a_max * (1 - (v_follower / v_reference) ** 4)


def follower_acceleration(
    v_follower: float,
    v_leader: float,
    v_reference: float,
    gap: float,
    a_max: float,
    b_max: float,
    reaction_time: float,
    separation_gain: float,
) -> float:
    """Eq. 13: a_i(t) = a_max [1 - (v_i/v_ref)^4 - (s*_i/g_i)^2], clamped.

    `gap <= 0` is an already-violated or exactly-coincident separation: the
    (s*/g)^2 term is undefined there (division by zero) or would diverge.
    Per equations.md section 10, this is handled by going directly to the
    strongest available deceleration rather than evaluating the undefined
    term -- the collision guard.
    """
    if gap <= 0:
        return -b_max

    desired_separation = dynamic_interaction_separation(
        v_follower, v_leader, b_max, a_max, reaction_time, separation_gain
    )
    raw = a_max * (
        1 - (v_follower / v_reference) ** 4 - (desired_separation / gap) ** 2
    )
    return _clamp_acceleration(raw, a_max, b_max)


# --------------------------------------------------------------------------
# Leader selection (Slice 1 decision D1.8: a policy decision, not perception).
# --------------------------------------------------------------------------


def select_leader(
    own_state: AircraftState,
    neighbors: tuple[AircraftState, ...],
    direction: np.ndarray,
) -> AircraftState | None:
    """The nearest neighbor strictly ahead along the lane direction, if any.

    Research proposal §4.3.1: "Each particle interacts only with its
    immediate leader, and the ordering established at admission is
    preserved throughout the lane traversal." Overtaking is excluded from
    the model, so the immediate leader is simply whichever neighbor ahead
    has the smallest gap.
    """
    ahead = [
        neighbor
        for neighbor in neighbors
        if longitudinal_gap(own_state.position, neighbor.position, direction) > 0
    ]
    if not ahead:
        return None
    return min(
        ahead,
        key=lambda neighbor: longitudinal_gap(
            own_state.position, neighbor.position, direction
        ),
    )


@dataclass(frozen=True)
class CarFollowingPilot:
    """Pilot based on a longitudinal car-following policy.

    The pilot selects the relevant leader from the perceived neighboring
    aircraft and computes the acceleration command required by the
    adopted car-following model.

    The pilot decides what the aircraft should do; physical state
    propagation remains the responsibility of Flight Dynamics.

    Constructed once per aircraft (`Pilots.by_aircraft` already implies
    one `Pilot` instance per aircraft), so `act` needs only the
    `Observation` and `delta_t`, matching the `Pilot` protocol.

    `max_acceleration`/`max_deceleration`/`max_velocity` are this
    aircraft's own `a_max`/`b_max`/`v_max` (equations.md), passed in
    directly rather than a whole `Aircraft` reference -- unlike the
    pre-refactor `control.py`'s `CarFollowingPilot(aircraft=...)`, this
    policy owns only the three numeric limits Eq. 3-13 actually use, not
    `Aircraft`'s full identity. Whoever assigns pilots to aircraft
    (`scenario.py`, a test, or any future caller) is expected to pass
    `aircraft.a_max`/`aircraft.b_max`/`aircraft.v_max` through at
    construction time.
    """

    max_acceleration: float
    max_deceleration: float
    max_velocity: float
    reaction_time: float = 1.0

    def __post_init__(self) -> None:
        if self.max_acceleration <= 0:
            raise ValueError("max_acceleration must be positive")

        if self.max_deceleration <= 0:
            raise ValueError("max_deceleration must be positive")

        if self.max_velocity <= 0:
            raise ValueError("max_velocity must be positive")

    def act(
        self,
        observation: Observation,
        delta_t: float,
    ) -> ControlCommand:
        """Compute the control command for the observed aircraft."""
        if delta_t <= 0:
            raise ValueError("delta_t must be positive")

        acceleration = self._compute_acceleration(
            observation,
            delta_t,
        )

        return ControlCommand(
            aircraft_id=observation.own_state.aircraft_id,
            acceleration=acceleration,
        )

    def _compute_acceleration(
        self,
        observation: Observation,
        delta_t: float,
    ) -> np.ndarray:
        """Evaluate the car-following policy (Eq. 3-13).

        `delta_t` is accepted, matching the `Pilot` protocol, but not
        used: the car-following law is instantaneous (a function of the
        current `Observation` alone), unlike kinematics' own use of
        `delta_t` to integrate position/velocity over the interval.
        """
        del delta_t

        conditions = observation.operating_conditions
        direction = longitudinal_direction(conditions.origin, conditions.destination)
        length = float(np.linalg.norm(conditions.destination - conditions.origin))

        distance_traveled = longitudinal_position(
            observation.own_state.position, conditions.origin, direction
        )
        distance_remaining = length - distance_traveled

        v_follower = longitudinal_velocity(observation.own_state.velocity, direction)
        v_reference = velocity_reference(
            distance_traveled,
            distance_remaining,
            conditions.v_min,
            self.max_velocity,
            self.max_acceleration,
            self.max_deceleration,
        )

        leader = select_leader(observation.own_state, observation.neighbors, direction)

        if leader is None:
            longitudinal_acceleration = _clamp_acceleration(
                free_flow_acceleration(v_follower, v_reference, self.max_acceleration),
                self.max_acceleration,
                self.max_deceleration,
            )
        else:
            v_leader = longitudinal_velocity(leader.velocity, direction)
            gap = longitudinal_gap(
                observation.own_state.position, leader.position, direction
            )
            longitudinal_acceleration = follower_acceleration(
                v_follower,
                v_leader,
                v_reference,
                gap,
                self.max_acceleration,
                self.max_deceleration,
                self.reaction_time,
                conditions.separation_gain,
            )

        return longitudinal_acceleration * direction
