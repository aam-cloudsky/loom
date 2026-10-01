"""Lane formation dynamics.

A lane maintains an ordered formation of virtual reference particles.
Each reference particle is associated with one physical aircraft and
defines the nominal position and velocity that the aircraft should track.

Reference-particle motion is divided into two stages:

1. Planning determines the position-dependent reference velocity from the
   acceleration, hardware, and braking envelopes.
2. Execution uses the Intelligent Driver Model (IDM) to reconcile that
   reference velocity with the state of the immediately preceding particle.

The resulting longitudinal acceleration is then integrated to propagate
the reference particle along the lane.
"""

from collections import deque
from dataclasses import dataclass, field
from functools import cached_property

import numpy as np

from loom.models.aircraft import Aircraft
from loom.models.quantities import Position, Speed, Time, Velocity


@dataclass
class ReferenceParticle:
    """Moving reference associated with an aircraft."""

    position: Position
    velocity: Velocity
    aircraft: Aircraft


class Formation(deque[ReferenceParticle]):
    """Ordered reference particles from front to rear."""


@dataclass
class Lane:
    """Unidirectional lane containing an ordered reference formation."""

    origin: Position
    destiny: Position
    width: float
    formation: Formation
    min_speed: Speed
    capacity_reserved: float
    _arrivals: list[Aircraft] = field(default_factory=list, init=False)

    def __post_init__(self) -> None:
        if not 0.0 <= self.capacity_reserved < 1.0:
            raise ValueError(
                "capacity_reserved must satisfy 0 <= capacity_reserved < 1"
            )

        if self.length == 0.0:
            raise ValueError("Lane origin and destiny must be different")

    @cached_property
    def length(self) -> float:
        """Longitudinal length of the lane."""

        return float(np.linalg.norm(self.destiny - self.origin))

    @cached_property
    def direction(self) -> np.ndarray:
        """Unit vector pointing from origin to destiny."""

        return (self.destiny - self.origin) / self.length

    @property
    def separation_gain(self) -> float:
        """Longitudinal separation gain induced by capacity reserve."""

        return 1.0 / (1.0 - self.capacity_reserved)

    # =============================================================================
    # API
    # =============================================================================

    def departure(self, aircraft: Aircraft) -> None:
        """Insert a new reference particle at the rear of the formation."""

        particle = ReferenceParticle(
            position=Position(self.origin.copy()),
            velocity=Velocity(self.direction * self.min_speed),
            aircraft=aircraft,
        )

        self.formation.append(particle)

    def advance(self, dt: Time) -> Formation:

        updates = self._next_particle_states(dt)
        self._update_particles(updates)
        self._update_arrivals()

        return self.formation

    def arrivals(self) -> list[Aircraft]:
        """Return and clear aircraft that completed the lane."""

        arrivals = self._arrivals
        self._arrivals = []

        return arrivals

    # =============================================================================
    # Lane Dynamics
    # =============================================================================

    def _update_particles(self, states: list[tuple[Position, Velocity]]):
        formation = self.formation

        for particle, (position, velocity) in zip(
            formation,
            states, strict=True,
        ):
            particle.position = position
            particle.velocity = velocity

    def _update_arrivals(self) -> None:
        """Move completed aircraft to the arrival buffer.
        Because the formation is ordered from front to rear and overtaking is
        not allowed, checking stops at the first particle that has not reached
        the destination.
        """

        while self.formation:
            particle = self.formation[0]

            if self._longitudinal_position(particle) < self.length:
                break

            particle = self.formation.popleft()
            self._arrivals.append(particle.aircraft)

    def _next_particle_states(self, dt: Time) -> list[tuple[Position, Velocity]]:
        """Advance the reference formation by one simulation step.

        All next states are computed from the same formation snapshot and
        committed simultaneously.
        """

        states: list[tuple[Position, Velocity]] = []

        for index, particle in enumerate(self.formation):
            leader = self.formation[index - 1] if index > 0 else None

            x = self._longitudinal_position(particle)
            v = self._longitudinal_speed(particle)

            # Trapezoidal Velocity Planning.
            v_ref = self._reference_speed(particle, x)

            # IDM Control.
            acceleration = self._idm_acceleration(
                particle=particle,
                leader=leader,
                v=v,
                v_ref=v_ref,
                x=x,
            )

            # Execution.
            position, velocity = self._integrate(
                particle=particle,
                x=x,
                v=v,
                acceleration=acceleration,
                dt=dt,
            )

            states.append((position, velocity))

        return states

    def _reference_speed(
        self,
        particle: ReferenceParticle,
        x: float,
    ) -> float:
        """Compute the planned reference speed at longitudinal position x."""

        a_max = particle.aircraft.a_max
        b_max = particle.aircraft.b_max
        v_max = particle.aircraft.v_max

        v_acc = np.sqrt(
            self.min_speed**2
            + 2.0 * a_max * x
        )

        remaining_distance = max(0.0, self.length - x)

        v_brake = np.sqrt(
            self.min_speed**2
            + 2.0 * b_max * remaining_distance
        )

        return float(
            min(
                v_acc,
                v_max,
                v_brake,
            )
        )

    def _idm_acceleration(
        self,
        particle: ReferenceParticle,
        leader: ReferenceParticle | None,
        v: float,
        v_ref: float,
        x: float,
    ) -> float:
        """Compute longitudinal acceleration using the IDM."""

        a_max = particle.aircraft.a_max
        b_max = particle.aircraft.b_max

        interaction = 0.0

        if leader is not None:
            gap = self._longitudinal_position(leader) - x

            if gap <= 0.0:
                raise RuntimeError(
                    "Invalid formation state: a reference particle "
                    "reached or passed its leader"
                )

            leader_speed = self._longitudinal_speed(leader)
            closing_speed = v - leader_speed

            desired_gap = self._desired_gap(
                particle=particle,
                speed=v,
                closing_speed=closing_speed,
            )

            interaction = (desired_gap / gap) ** 2

        acceleration = a_max * (
            1.0
            - (v / v_ref) ** 4
            - interaction
        )

        return float(
            np.clip(
                acceleration,
                -b_max,
                a_max,
            )
        )

    def _desired_gap(
        self,
        particle: ReferenceParticle,
        speed: float,
        closing_speed: float,
    ) -> float:
        """Compute the dynamic longitudinal separation required by IDM."""

        a_max = particle.aircraft.a_max
        b_max = particle.aircraft.b_max
        t_react = particle.aircraft.t_react

        # Physical reaction and braking distance.
        physical_distance = (
            speed * t_react
            + speed**2 / (2.0 * b_max)
        )

        # Separation imposed by the lane operating regime.
        operational_distance = (
            self.separation_gain * physical_distance
        )

        # IDM dynamic closing term.
        closing_distance = max(
            0.0,
            speed * closing_speed
            / (2.0 * np.sqrt(a_max * b_max)),
        )

        return float(
            operational_distance
            + closing_distance
        )

    def _integrate(
        self,
        particle: ReferenceParticle,
        x: float,
        v: float,
        acceleration: float,
        dt: Time,
    ) -> tuple[Position, Velocity]:
        """Integrate the longitudinal reference-particle state."""

        next_v = v + acceleration * dt

        # Reference particles may stop but never reverse.
        next_v = float(
            np.clip(
                next_v,
                0.0,
                particle.aircraft.v_max,
            )
        )

        next_x = x + next_v * dt

        position = Position(
            self.origin
            + self.direction * next_x
        )

        velocity = Velocity(
            self.direction * next_v
        )

        return position, velocity

    def _longitudinal_position(
        self,
        particle: ReferenceParticle,
    ) -> float:
        """Project particle position onto the lane longitudinal axis."""

        return float(
            np.dot(
                particle.position - self.origin,
                self.direction,
            )
        )

    def _longitudinal_speed(
        self,
        particle: ReferenceParticle,
    ) -> float:
        """Project particle velocity onto the lane longitudinal axis."""

        return float(
            np.dot(
                particle.velocity,
                self.direction,
            )
        )
