"""Lane dynamics.

This module propagates the reference particles belonging to a lane's
formation while accounting for obstacles occupying the lane.

Reference-particle motion is divided into three stages:

1. Planning determines the position-dependent reference velocity from
   the acceleration, hardware, and braking envelopes.
2. Leader selection identifies the closest longitudinal object ahead,
   considering both formation particles and lane obstacles.
3. Execution uses the Intelligent Driver Model (IDM) to reconcile the
   planned velocity with the effective leader's state.

Only reference particles belonging to the formation are propagated.
Obstacles are externally controlled and influence the IDM without
being modified by this module.

References that reach the lane destination leave the in-transit
formation and remain at the destination until their associated
aircraft arrive.
"""

from bisect import bisect_left, bisect_right
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.lane import Lane
from loom.models.quantities import Position, Time, Velocity
from loom.models.reference_particle import ReferenceParticle
from loom.models.separation import slot

SEMI_IMPLICIT_EULER = "semi_implicit_euler"
BALLISTIC = "ballistic"
REFERENCE_UPDATES = (SEMI_IMPLICIT_EULER, BALLISTIC)


# Tolerance (m) for reporting a floor intrusion (round-off is not a breach).
INTRUSION_TOLERANCE = 1e-6


@dataclass(frozen=True, eq=False)
class Intrusion:
    """A reference that is, or would be, inside the floor of another object.

    Reported by ``LaneDynamics.advance`` (detect only, decisions F3 and A2).
    The definition is geometric and does not depend on leader selection: with
    g = x_k - x_i the centre gap along the lane axis from the reference i to
    an object k (its leader, or any lane obstacle),

        -(r_i + r_k) < g < slot(v_min)   (minus a 1e-6 m tolerance),

    i.e. k is ahead within the floor, level with the reference, or behind it
    with the bodies still overlapping along the axis. A reference never
    selects a level or trailing object as its leader (the IDM needs g > 0),
    but the intrusion is still recorded. The reference is stopped at the
    floor or frozen where it is when k is its leader, and keeps moving
    otherwise; the simulation continues. ``leader`` is the object k (the
    field keeps its name). ``gap`` is the centre gap the unconstrained update
    would have reached; ``floor`` is slot(v_min).
    """

    particle: ReferenceParticle
    leader: ReferenceParticle | Aircraft
    gap: float
    floor: float


class LaneDynamics:
    """Propagate a lane's reference formation."""

    @classmethod
    def advance(
        cls,
        lane: Lane,
        obstacles: Sequence[Aircraft],
        dt: Time,
        scheme: str = SEMI_IMPLICIT_EULER,
    ) -> list[Intrusion]:
        """Advance the lane's formation by one simulation time step.

        ``obstacles`` are aircraft occupying the lane without belonging to
        its formation (their occupancy is decided by the caller); their state
        is read, never modified. ``scheme`` selects the longitudinal update:
        ``semi_implicit_euler`` (default, historical) or ``ballistic`` (with
        the stopping rule of Treiber and Kanagaraj 2015, as in MovSim).
        Returns the floor intrusions of this step (detect only).
        """

        if scheme not in REFERENCE_UPDATES:
            raise ValueError(f"Unknown reference update {scheme!r}")

        states, intrusions = cls._next_particle_states(
            lane=lane,
            obstacles=obstacles,
            dt=dt,
            scheme=scheme,
        )

        cls._update_particles(
            lane=lane,
            states=states,
        )

        cls._update_destinations(
            lane=lane,
        )

        return intrusions

    @classmethod
    def _next_particle_states(
        cls,
        lane: Lane,
        obstacles: Sequence[Aircraft],
        dt: Time,
        scheme: str = SEMI_IMPLICIT_EULER,
    ) -> tuple[list[tuple[Position, Velocity]], list[Intrusion]]:
        """Compute the next state of each in-transit reference particle."""

        states: list[tuple[Position, Velocity]] = []
        intrusions: list[Intrusion] = []
        leaders = cls._leaders(lane=lane, obstacles=obstacles)
        ranked_obstacles = sorted(
            (cls._longitudinal_position(particle=obstacle, lane=lane), index)
            for index, obstacle in enumerate(obstacles)
        )
        obstacle_positions = [position for position, _ in ranked_obstacles]
        reach = max((obstacle.radius for obstacle in obstacles), default=0.0)

        for particle, leader in zip(lane.formation.in_transit, leaders, strict=True):
            position = cls._longitudinal_position(
                particle=particle,
                lane=lane,
            )

            speed = cls._longitudinal_speed(
                particle=particle,
                lane=lane,
            )

            reference_speed = cls._reference_speed(
                particle=particle,
                lane=lane,
                position=position,
            )

            acceleration = cls._idm_acceleration(
                particle=particle,
                leader=leader,
                lane=lane,
                speed=speed,
                reference_speed=reference_speed,
                position=position,
            )

            if leader is not None:
                acceleration = cls._limit_to_stop_at_floor(
                    particle=particle,
                    lane=lane,
                    leader=leader,
                    position=position,
                    speed=speed,
                    acceleration=acceleration,
                    dt=dt,
                    scheme=scheme,
                )

            integrate = (
                cls._integrate
                if scheme == SEMI_IMPLICIT_EULER
                else cls._integrate_ballistic
            )
            next_position, next_velocity = integrate(
                particle=particle,
                lane=lane,
                position=position,
                speed=speed,
                acceleration=acceleration,
                dt=dt,
            )

            if ranked_obstacles:
                intrusions += cls._obstacle_intrusions(
                    particle=particle,
                    lane=lane,
                    leader=leader,
                    reached=float(np.dot(next_position - lane.origin, lane.direction)),
                    obstacles=obstacles,
                    ranked=ranked_obstacles,
                    positions=obstacle_positions,
                    reach=reach,
                )

            if leader is not None:
                floor_position = cls._floor_position(particle, lane, leader)
                reached = float(np.dot(next_position - lane.origin, lane.direction))
                if reached - floor_position > INTRUSION_TOLERANCE:
                    leader_position = cls._longitudinal_position(
                        particle=leader,
                        lane=lane,
                    )
                    intrusions.append(
                        Intrusion(
                            particle=particle,
                            leader=leader,
                            gap=leader_position - reached,
                            floor=leader_position - floor_position,
                        )
                    )
                next_position, next_velocity = cls._respect_floor(
                    particle=particle,
                    lane=lane,
                    leader=leader,
                    position=position,
                    next_position=next_position,
                    next_velocity=next_velocity,
                )

            states.append(
                (next_position, next_velocity)
            )

        return states, intrusions

    @classmethod
    def _obstacle_intrusions(
        cls,
        particle: ReferenceParticle,
        lane: Lane,
        leader: ReferenceParticle | Aircraft | None,
        reached: float,
        obstacles: Sequence[Aircraft],
        ranked: list[tuple[float, int]],
        positions: list[float],
        reach: float,
    ) -> list[Intrusion]:
        """Floor intrusions by lane obstacles other than the leader (A2).

        Geometric test -(r_i + r_k) < g < slot(v_min) - tolerance on the gap
        g = x_k - reached (see ``Intrusion``); the leader is handled by the
        floor logic of ``_next_particle_states``. ``ranked`` holds the
        obstacles' axis positions, sorted, with their indices; ``positions``
        the sorted positions alone and ``reach`` the largest obstacle radius
        (both computed once per step).
        """

        first = bisect_left(positions, reached - particle.radius - reach)
        found: list[Intrusion] = []
        for position, index in ranked[first:]:
            obstacle = obstacles[index]
            floor = slot(
                0.0,
                lane.min_speed,
                particle.t_react,
                particle.b_max,
                particle.radius,
                obstacle.radius,
            )
            gap = position - reached
            if gap >= floor + 2.0 * reach:
                break
            if obstacle is leader:
                continue
            if -(particle.radius + obstacle.radius) < gap < (
                floor - INTRUSION_TOLERANCE
            ):
                found.append(
                    Intrusion(particle=particle, leader=obstacle, gap=gap, floor=floor)
                )
        return found

    @classmethod
    def _floor_position(
        cls,
        particle: ReferenceParticle,
        lane: Lane,
        leader: ReferenceParticle | Aircraft,
    ) -> float:
        """Position of the lane's floor behind a leader: x_l - slot(v_min)."""

        return cls._longitudinal_position(particle=leader, lane=lane) - slot(
            0.0,
            lane.min_speed,
            particle.t_react,
            particle.b_max,
            particle.radius,
            leader.radius,
        )

    @classmethod
    def _limit_to_stop_at_floor(
        cls,
        particle: ReferenceParticle,
        lane: Lane,
        leader: ReferenceParticle | Aircraft,
        position: float,
        speed: float,
        acceleration: float,
        dt: Time,
        scheme: str = SEMI_IMPLICIT_EULER,
    ) -> float:
        """Cap the speed so that braking at b_max still stops at the floor.

        The IDM desired gap is a soft target: alone, a reference reaches the
        floor slot(v_min) behind a stopped leader still at about 4.9 m/s. The
        next speed is capped by the stopping speed v_stop = v_l + v_b, where
        v_b is the largest speed from which braking at b_max (in discrete
        steps) still stops before the floor, v_b^2 / 2b + 3 h v_b / 2 = room
        (continuous limit: sqrt(2 b room), the braking envelope also used for
        the lane destination). Never brakes harder than b_max.
        """

        room = max(0.0, cls._floor_position(particle, lane, leader) - position)
        leader_speed = max(0.0, cls._longitudinal_speed(particle=leader, lane=lane))
        b = particle.b_max
        # Discrete envelope. Braking at b in steps of h from v' covers
        # v'^2 / 2b + v' h / 2. Semi-implicit Euler first advances v' h, so
        # v'^2 / 2b + 3 h v' / 2 <= room; the ballistic step advances
        # (v + v') h / 2, so v'^2 / 2b + h v' <= room - v h / 2.
        if scheme == SEMI_IMPLICIT_EULER:
            stop_speed = leader_speed + b * float(
                -1.5 * dt + np.sqrt(2.25 * dt * dt + 2.0 * room / b)
            )
        else:
            usable = max(0.0, room - 0.5 * speed * dt)
            stop_speed = leader_speed + b * float(
                -dt + np.sqrt(dt * dt + 2.0 * usable / b)
            )
        limited = min(acceleration, (stop_speed - speed) / dt)
        return float(max(limited, -particle.b_max))

    @classmethod
    def _respect_floor(
        cls,
        particle: ReferenceParticle,
        lane: Lane,
        leader: ReferenceParticle | Aircraft,
        position: float,
        next_position: Position,
        next_velocity: Velocity,
    ) -> tuple[Position, Velocity]:
        """Never advance to a gap below the lane's floor slot(v_min) (S11, S14).

        Backstop of ``_limit_to_stop_at_floor``: it only acts when braking at
        b_max cannot stop in time (for example an obstacle appearing inside
        the floor). An update that would end inside the floor stops at the
        floor, moving no faster than the leader; a reference already inside
        the floor stays where it is, at rest.
        """

        floor_position = cls._floor_position(particle, lane, leader)
        reached = float(np.dot(next_position - lane.origin, lane.direction))
        if reached <= floor_position:
            return next_position, next_velocity

        if position >= floor_position:
            return (
                Position(lane.origin + lane.direction * position),
                Velocity(lane.direction * 0.0),
            )

        stop = floor_position
        leader_speed = max(
            0.0,
            cls._longitudinal_speed(particle=leader, lane=lane),
        )
        speed = min(
            float(np.dot(next_velocity, lane.direction)),
            leader_speed,
        )
        return (
            Position(lane.origin + lane.direction * stop),
            Velocity(lane.direction * speed),
        )

    @classmethod
    def _leaders(
        cls,
        lane: Lane,
        obstacles: Sequence[Aircraft],
    ) -> list[ReferenceParticle | Aircraft | None]:
        """Effective leader of every in-transit reference (decision F6).

        The formation keeps its in-transit references ordered by progress
        (``start_mission`` inserts in order; the floor prevents a reference
        from passing its leader), so the leader is the next reference ahead
        or the nearest obstacle ahead, found by binary search. Positions and
        lane membership are computed once per object and step: O(N + M log M)
        instead of the O(N (N + M)) scan of ``_find_leader``, which remains
        the reference implementation (same result, including ties). A
        formation built out of order (by hand) is sorted here once.
        """

        references = lane.formation.in_transit
        positions = [
            cls._longitudinal_position(particle=particle, lane=lane)
            for particle in references
        ]
        if any(b < a for a, b in pairwise(positions)):
            order = sorted(range(len(references)), key=positions.__getitem__)
            references[:] = [references[i] for i in order]
            positions = [positions[i] for i in order]
        within = [
            cls._is_within_lane(particle=particle, lane=lane)
            for particle in references
        ]

        ranked = sorted(
            (
                (cls._longitudinal_position(particle=obstacle, lane=lane), index)
                for index, obstacle in enumerate(obstacles)
            ),
        )
        obstacle_positions = [position for position, _ in ranked]

        leaders: list[ReferenceParticle | Aircraft | None] = []
        count = len(references)
        for index, position in enumerate(positions):
            leader: ReferenceParticle | Aircraft | None = None
            nearest_gap = float("inf")
            ahead = index + 1
            while ahead < count and (
                positions[ahead] <= position or not within[ahead]
            ):
                ahead += 1
            if ahead < count:
                leader = references[ahead]
                nearest_gap = positions[ahead] - position
            first = bisect_right(obstacle_positions, position)
            if first < len(ranked) and ranked[first][0] - position < nearest_gap:
                leader = obstacles[ranked[first][1]]
            leaders.append(leader)
        return leaders

    @classmethod
    def _find_leader(
        cls,
        particle: ReferenceParticle,
        lane: Lane,
        obstacles: Sequence[Aircraft],
    ) -> ReferenceParticle | Aircraft | None:
        """Find the closest longitudinal leader ahead of a particle.

        Candidates include reference particles belonging to the
        formation and obstacles occupying the lane.

        Obstacles outside the lane's lateral boundaries are ignored.
        """

        position = cls._longitudinal_position(
            particle=particle,
            lane=lane,
        )

        leader: ReferenceParticle | Aircraft | None = None
        nearest_gap = float("inf")

        candidates: tuple[ReferenceParticle | Aircraft, ...] = (
            *lane.formation.in_transit,
            *obstacles,
        )
        obstacle_ids = {id(obstacle) for obstacle in obstacles}

        for candidate in candidates:
            if candidate is particle:
                continue

            candidate_position = cls._longitudinal_position(
                particle=candidate,
                lane=lane,
            )

            gap = candidate_position - position

            if gap <= 0.0 or gap >= nearest_gap:
                continue

            # Obstacles were already selected as occupying the lane by the
            # caller (volume criterion); formation references are checked here.
            if id(candidate) not in obstacle_ids and not cls._is_within_lane(
                particle=candidate,
                lane=lane,
            ):
                continue

            leader = candidate
            nearest_gap = gap

        return leader

    @staticmethod
    def _is_within_lane(
        particle: ReferenceParticle | Aircraft,
        lane: Lane,
    ) -> bool:
        """Check whether a particle occupies the lane's lateral region."""

        displacement = particle.position - lane.origin

        longitudinal_position = float(
            np.dot(
                displacement,
                lane.direction,
            )
        )

        if not 0.0 <= longitudinal_position <= lane.length:
            return False

        lateral_displacement = (
            displacement
            - lane.direction * longitudinal_position
        )

        lateral_distance = float(
            np.linalg.norm(lateral_displacement)
        )

        return lateral_distance <= lane.width / 2.0

    @staticmethod
    def _update_particles(
        lane: Lane,
        states: list[tuple[Position, Velocity]],
    ) -> None:
        """Commit the next states of in-transit reference particles."""

        for particle, (position, velocity) in zip(
            lane.formation.in_transit,
            states,
            strict=True,
        ):
            particle.position = position
            particle.velocity = velocity

    @classmethod
    def _update_destinations(
        cls,
        lane: Lane,
    ) -> None:
        """Move completed references to the lane destination."""

        formation = lane.formation

        completed = [
            particle
            for particle in formation.in_transit
            if cls._longitudinal_position(
                particle=particle,
                lane=lane,
            ) >= lane.length
        ]

        for particle in completed:
            particle.position = Position(
                lane.destiny.copy()
            )

            particle.velocity = Velocity(
                lane.direction * lane.min_speed
            )

            formation.in_transit.remove(particle)
            formation.at_destination.append(particle)

    @staticmethod
    def _reference_speed(
        particle: ReferenceParticle,
        lane: Lane,
        position: float,
    ) -> float:
        """Compute the planned speed at a longitudinal position."""

        a_max = particle.a_max
        b_max = particle.b_max
        v_max = particle.v_max

        acceleration_speed = np.sqrt(
            lane.min_speed**2
            + 2.0 * a_max * position
        )

        remaining_distance = max(
            0.0,
            lane.length - position,
        )

        braking_speed = np.sqrt(
            lane.min_speed**2
            + 2.0 * b_max * remaining_distance
        )

        return float(
            min(
                acceleration_speed,
                v_max,
                lane.operating_speed,
                braking_speed,
            )
        )

    @classmethod
    def _idm_acceleration(
        cls,
        particle: ReferenceParticle,
        leader: ReferenceParticle | Aircraft | None,
        lane: Lane,
        speed: float,
        reference_speed: float,
        position: float,
    ) -> float:
        """Compute longitudinal acceleration using the IDM."""

        a_max = particle.a_max
        b_max = particle.b_max

        interaction = 0.0

        if leader is not None:
            leader_position = cls._longitudinal_position(
                particle=leader,
                lane=lane,
            )

            # g > 0: an object level with or behind a reference is never its
            # leader (_find_leader), so the interaction term is finite.
            gap = leader_position - position

            leader_speed = cls._longitudinal_speed(
                particle=leader,
                lane=lane,
            )

            closing_speed = speed - leader_speed

            desired_gap = cls._desired_gap(
                particle=particle,
                lane=lane,
                speed=speed,
                closing_speed=closing_speed,
                leader_radius=leader.radius,
            )

            interaction = (
                desired_gap / gap
            ) ** 2

        acceleration = a_max * (
            1.0
            - (speed / reference_speed) ** 4
            - interaction
        )

        return float(
            np.clip(
                acceleration,
                -b_max,
                a_max,
            )
        )

    @staticmethod
    def _desired_gap(
        particle: ReferenceParticle,
        lane: Lane,
        speed: float,
        closing_speed: float,
        leader_radius: float,
    ) -> float:
        """Compute the IDM desired gap (centre to centre).

        s* = slot(v) + max(0, v dv / (2 sqrt(a b))), where the slot holds both
        bodies, the reaction and the braking distance, with the speed floored
        at the lane's minimum speed (so s* >= slot(v_min), the IDM standstill
        term). The capacity reserve does not enter the gap (decision S8).
        """

        a_max = particle.a_max
        b_max = particle.b_max

        separation = slot(
            speed,
            lane.min_speed,
            particle.t_react,
            b_max,
            particle.radius,
            leader_radius,
        )

        closing_distance = max(
            0.0,
            speed * closing_speed
            / (2.0 * np.sqrt(a_max * b_max)),
        )

        return float(
            separation
            + closing_distance
        )

    @staticmethod
    def _integrate(
        particle: ReferenceParticle,
        lane: Lane,
        position: float,
        speed: float,
        acceleration: float,
        dt: Time,
    ) -> tuple[Position, Velocity]:
        """Integrate the longitudinal reference-particle state."""

        next_speed = (
            speed
            + acceleration * dt
        )

        next_speed = float(
            np.clip(
                next_speed,
                0.0,
                particle.v_max,
            )
        )

        next_position = (
            position
            + next_speed * dt
        )

        position_vector = Position(
            lane.origin
            + lane.direction * next_position
        )

        velocity_vector = Velocity(
            lane.direction * next_speed
        )

        return (
            position_vector,
            velocity_vector,
        )

    @staticmethod
    def _integrate_ballistic(
        particle: ReferenceParticle,
        lane: Lane,
        position: float,
        speed: float,
        acceleration: float,
        dt: Time,
    ) -> tuple[Position, Velocity]:
        """Ballistic update with the stopping rule (MovSim, Treiber 2015).

        advance = v dt + a dt^2 / 2 if a dt >= -v, else -v^2 / (2 a);
        v' = clip(v + a dt, 0, v_max).
        """

        if acceleration * dt >= -speed:
            advance = speed * dt + 0.5 * acceleration * dt * dt
        else:
            advance = -0.5 * speed * speed / acceleration

        next_speed = float(np.clip(speed + acceleration * dt, 0.0, particle.v_max))
        next_position = position + advance

        return (
            Position(lane.origin + lane.direction * next_position),
            Velocity(lane.direction * next_speed),
        )

    @staticmethod
    def _longitudinal_position(
        particle: ReferenceParticle | Aircraft,
        lane: Lane,
    ) -> float:
        """Project particle position onto the lane longitudinal axis."""

        return float(
            np.dot(
                particle.position - lane.origin,
                lane.direction,
            )
        )

    @staticmethod
    def _longitudinal_speed(
        particle: ReferenceParticle | Aircraft,
        lane: Lane,
    ) -> float:
        """Project particle velocity onto the lane longitudinal axis."""

        return float(
            np.dot(
                particle.velocity,
                lane.direction,
            )
        )
