"""Separation slot and lane capacity (decisions S6-S10, S13, 2026-10-17).

One separation function is used everywhere in Loom: the **slot**. It is the
centre-to-centre distance that an aircraft (or the reference guiding it)
needs behind its leader at speed ``v``: both bodies plus the reaction and
braking distance, with the speed floored at the lane's minimum speed::

    slot(v) = r_i + r_j + v_e t_react + v_e^2 / (2 b),   v_e = max(v, v_min)

There is no ``d(0)``: every gap is at least ``slot(v_min)``, which is also the
IDM standstill term (s0 = slot(v_min)).

The capacity reserve R applies to the **count** of aircraft, never to a gap
(as the reserve eta of SkyCorridor): with a homogeneous fleet (S13),

    N_max = floor(L / slot(v_min)),   N_av = floor((1 - R) N_max),
    spacing s = L / N_av,              slot(v_op) = s  (v_op capped at v_max).

Admission is by space: the next aircraft enters when the lane origin is
clear by s (decision F5). The design flow v_op / s and the design time
headway s / v_op are reference values.

``v_op`` is the lane's operating (cruise) speed: derived, not configured.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from loom.models.aircraft import Aircraft

# Tolerance for floor() of products such as (1 - R) * N_max (round-off).
COUNT_TOLERANCE = 1e-9


@dataclass(frozen=True)
class AircraftProfile:
    """Performance and size shared by every aircraft of a simulation (S13)."""

    radius: float
    v_max: float
    a_max: float
    b_max: float
    j_max: float
    t_react: float

    @classmethod
    def of(cls, aircraft: Aircraft) -> AircraftProfile:
        """Return the profile of an aircraft."""

        return cls(
            radius=float(aircraft.radius),
            v_max=float(aircraft.v_max),
            a_max=float(aircraft.a_max),
            b_max=float(aircraft.b_max),
            j_max=float(aircraft.j_max),
            t_react=float(aircraft.t_react),
        )


def slot(
    speed: float,
    min_speed: float,
    t_react: float,
    b_max: float,
    radius: float,
    leader_radius: float,
) -> float:
    """Centre-to-centre separation needed behind a leader at ``speed``."""

    v = max(speed, min_speed)
    return radius + leader_radius + v * t_react + v * v / (2.0 * b_max)


def speed_for_slot(
    spacing: float,
    t_react: float,
    b_max: float,
    radius: float,
    leader_radius: float,
) -> float:
    """Return the speed v >= 0 with r_i + r_j + v t + v^2 / 2b = spacing."""

    free = spacing - radius - leader_radius
    if free <= 0.0:
        return 0.0
    return b_max * (-t_react + math.sqrt(t_react * t_react + 2.0 * free / b_max))


@dataclass(frozen=True)
class LaneCapacity:
    """Derived capacity quantities of a lane for the simulation's aircraft."""

    max_aircraft: int
    available_aircraft: int
    spacing: float
    operating_speed: float
    headway: float

    @property
    def entry_flow_per_hour(self) -> float:
        """Design flow 3600 v_op / s = 3600 / h (aircraft per hour)."""

        return 3600.0 / self.headway


def lane_capacity(
    length: float,
    min_speed: float,
    capacity_reserved: float,
    profile: AircraftProfile,
) -> LaneCapacity:
    """Derive N_max, N_av, design spacing, operating speed and design headway."""

    if min_speed <= 0.0:
        raise ValueError("lane capacity needs min_speed > 0")
    if not 0.0 <= capacity_reserved < 1.0:
        raise ValueError("capacity_reserved must satisfy 0 <= R < 1")
    if profile.v_max < min_speed:
        raise ValueError(
            f"aircraft v_max = {profile.v_max:g} m/s is below the lane "
            f"min_speed = {min_speed:g} m/s"
        )
    r = profile.radius
    floor_slot = slot(min_speed, min_speed, profile.t_react, profile.b_max, r, r)
    max_aircraft = math.floor(length / floor_slot + COUNT_TOLERANCE)
    if max_aircraft < 1:
        raise ValueError(
            f"lane of length {length:g} m is shorter than one slot "
            f"({floor_slot:g} m at min_speed)"
        )
    available = math.floor((1.0 - capacity_reserved) * max_aircraft + COUNT_TOLERANCE)
    if available < 1:
        raise ValueError(
            f"capacity_reserved = {capacity_reserved:g} leaves no available slot "
            f"(N_max = {max_aircraft})"
        )
    spacing = length / available
    speed = speed_for_slot(spacing, profile.t_react, profile.b_max, r, r)
    speed = min(max(speed, min_speed), profile.v_max)
    return LaneCapacity(
        max_aircraft=max_aircraft,
        available_aircraft=available,
        spacing=spacing,
        operating_speed=speed,
        headway=spacing / speed,
    )
