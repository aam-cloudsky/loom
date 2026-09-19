"""`Pilot` and `ControlCommand`: the control stage.

Taxonomy: "`Pilot`: control policy that maps an observation to an
action/control command. It does not propagate physics. It is not owned by
`Aircraft`." `CarFollowingPilot` implements the research proposal's car-
following model (Eq. 3-13); see docs/flight_dynamics_docs/equations.md for
every equation, its source, and how each conflict between the proposal and
the pre-decomposition implementation was resolved -- this module implements
that resolution, not a fresh derivation.

Every function below is pure and stateless: no aircraft mutation, no shared
state (invariant I3: pilot decides, it does not propagate physics; I4:
pilots consume `Observation`, not Loom's internal representation).

`ControlCommands` and `decide_all` (Slice 8) are the fleet-wide counterpart
to `CarFollowingPilot.act`, added for Reed flow composition
(`flow.py`). `ControlCommands` is its own frozen dataclass, not a bare
`Mapping[AircraftId, ControlCommand]`, for the same reason `Observations`
and `Trajectories` are (see `observation.py`'s module docstring): Reed
routes flow artifacts by `type(value)`, so every fleet-wide collection
needs a distinct runtime type. `Pilot` selection (which `Pilot` decides for
which aircraft) is closed-over configuration supplied to `decide_all`, not
a Reed-typed artifact -- V1 does not change which policy governs an
aircraft mid-flow, so there is no time-varying "pilot assignment" artifact
for Reed to route.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Protocol

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId, AircraftState
from loom.models.geometry import require_planar
from loom.nodes.flight_dynamics.observation import Observation, Observations


@dataclass(frozen=True)
class ControlCommand:
    """The action requested by a pilot: a commanded acceleration (V1)."""

    acceleration: np.ndarray

    def __post_init__(self) -> None:
        require_planar("acceleration", self.acceleration)


class Pilot(Protocol):
    def act(self, observation: Observation, delta_t: float) -> ControlCommand: ...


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
    """The car-following policy, bound to one aircraft's physical limits.

    Constructed once per aircraft (`flow.py`'s `pilots: Mapping[str, Pilot]`
    already implies one `Pilot` instance per aircraft), so `act` needs only
    the `Observation` and `delta_t`, matching the `Pilot` protocol.
    """

    aircraft: Aircraft
    reaction_time: float = 1.0

    def act(self, observation: Observation, delta_t: float) -> ControlCommand:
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
            self.aircraft.v_max,
            self.aircraft.a_max,
            self.aircraft.b_max,
        )

        leader = select_leader(observation.own_state, observation.neighbors, direction)

        if leader is None:
            longitudinal_acceleration = _clamp_acceleration(
                free_flow_acceleration(v_follower, v_reference, self.aircraft.a_max),
                self.aircraft.a_max,
                self.aircraft.b_max,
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
                self.aircraft.a_max,
                self.aircraft.b_max,
                self.reaction_time,
                conditions.separation_gain,
            )

        return ControlCommand(acceleration=longitudinal_acceleration * direction)


# --------------------------------------------------------------------------
# Fleet-wide control (Slice 8: Reed flow composition, `flow.py`).
# --------------------------------------------------------------------------


@dataclass(frozen=True)
class ControlCommands:
    """Fleet-wide `ControlCommand` collection produced by `decide_all`.

    A distinct runtime type (not a bare `Mapping`) so Reed's
    `ArtifactDependencyGraph` can route it independently of every other
    fleet-wide collection artifact -- see this module's docstring.
    """

    by_aircraft: Mapping[AircraftId, ControlCommand]

    def __getitem__(self, aircraft_id: AircraftId) -> ControlCommand:
        return self.by_aircraft[aircraft_id]

    def __iter__(self) -> Iterator[ControlCommand]:
        return iter(self.by_aircraft.values())

    def __len__(self) -> int:
        return len(self.by_aircraft)


def decide_all(
    observations: Observations,
    pilots: Mapping[AircraftId, Pilot],
    delta_t: float,
) -> ControlCommands:
    """Ask every aircraft's `Pilot` to decide from its own `Observation`.

    `pilots` is closed-over configuration (which policy governs which
    aircraft), not a Reed-typed artifact -- see this module's docstring.
    Each pilot decides independently from `observations`, which was built
    from one common `AircraftStates` snapshot (invariant I1); this
    function introduces no additional coupling between pilots.
    """
    return ControlCommands(
        by_aircraft=MappingProxyType(
            {
                aircraft_id: pilots[aircraft_id].act(observation, delta_t)
                for aircraft_id, observation in observations.by_aircraft.items()
            }
        )
    )
