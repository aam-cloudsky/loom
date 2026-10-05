"""Reference formation dynamics.

This module propagates a formation of virtual reference particles through
a lane.

Reference-particle motion is divided into two stages:

1. Planning determines the position-dependent reference velocity from the
   acceleration, hardware, and braking envelopes.
2. Execution uses the Intelligent Driver Model (IDM) to reconcile that
   reference velocity with the state of the immediately preceding particle.

References that reach the lane destination leave the in-transit formation
and remain at the destination until their associated aircraft arrive.
"""

import numpy as np

from loom.models.formation import Formation, ReferenceParticle
from loom.models.lane import Lane
from loom.models.quantities import Position, Time, Velocity


class FormationDynamics:
    """Propagate a reference formation through a lane."""

    @classmethod
    def advance(
        cls,
        formation: Formation,
        lane: Lane,
        dt: Time,
    ) -> None:
        """Advance the formation by one simulation time step."""

        states = cls._next_particle_states(
            formation=formation,
            lane=lane,
            dt=dt,
        )

        cls._update_particles(
            formation=formation,
            states=states,
        )

        cls._update_destinations(
            formation=formation,
            lane=lane,
        )

    @classmethod
    def _next_particle_states(
        cls,
        formation: Formation,
        lane: Lane,
        dt: Time,
    ) -> list[tuple[Position, Velocity]]:
        """Compute the next state of each in-transit reference particle."""

        states: list[tuple[Position, Velocity]] = []
        particles = formation.in_transit

        for index, particle in enumerate(particles):
            leader = (
                particles[index - 1]
                if index > 0
                else None
            )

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

            next_position, next_velocity = cls._integrate(
                particle=particle,
                lane=lane,
                position=position,
                speed=speed,
                acceleration=acceleration,
                dt=dt,
            )

            states.append(
                (next_position, next_velocity)
            )

        return states

    @staticmethod
    def _update_particles(
        formation: Formation,
        states: list[tuple[Position, Velocity]],
    ) -> None:
        """Commit the next states of in-transit reference particles."""

        for particle, (position, velocity) in zip(
            formation.in_transit,
            states,
            strict=True,
        ):
            particle.position = position
            particle.velocity = velocity

    @classmethod
    def _update_destinations(
        cls,
        formation: Formation,
        lane: Lane,
    ) -> None:
        """Move completed references to the lane destination."""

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

        a_max = particle.aircraft.a_max
        b_max = particle.aircraft.b_max
        v_max = particle.aircraft.v_max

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
                lane.cruise_speed,
                braking_speed,
            )
        )

    @classmethod
    def _idm_acceleration(
        cls,
        particle: ReferenceParticle,
        leader: ReferenceParticle | None,
        lane: Lane,
        speed: float,
        reference_speed: float,
        position: float,
    ) -> float:
        """Compute longitudinal acceleration using the IDM."""

        a_max = particle.aircraft.a_max
        b_max = particle.aircraft.b_max

        interaction = 0.0

        if leader is not None:
            leader_position = cls._longitudinal_position(
                particle=leader,
                lane=lane,
            )

            gap = (
                leader_position
                - position
            )

            if gap <= 0.0:
                raise RuntimeError(
                    "Invalid formation state: a reference particle "
                    "reached or passed its leader"
                )

            leader_speed = cls._longitudinal_speed(
                particle=leader,
                lane=lane,
            )

            closing_speed = (
                speed
                - leader_speed
            )

            desired_gap = cls._desired_gap(
                particle=particle,
                lane=lane,
                speed=speed,
                closing_speed=closing_speed,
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
    ) -> float:
        """Compute the dynamic longitudinal separation required by IDM."""

        a_max = particle.aircraft.a_max
        b_max = particle.aircraft.b_max
        t_react = particle.aircraft.t_react

        physical_distance = (
            speed * t_react
            + speed**2 / (2.0 * b_max)
        )

        operational_distance = (
            lane.separation_gain
            * physical_distance
        )

        closing_distance = max(
            0.0,
            speed * closing_speed
            / (2.0 * np.sqrt(a_max * b_max)),
        )

        return float(
            operational_distance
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
                particle.aircraft.v_max,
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
    def _longitudinal_position(
        particle: ReferenceParticle,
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
        particle: ReferenceParticle,
        lane: Lane,
    ) -> float:
        """Project particle velocity onto the lane longitudinal axis."""

        return float(
            np.dot(
                particle.velocity,
                lane.direction,
            )
        )
