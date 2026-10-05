"""Neighborhood, entity identity and lane cruise cap."""

import numpy as np
import pytest

from helpers import aircraft, formation_of, lane, vec
from loom.models.lane import Lane
from loom.models.quantities import Position, Speed
from loom.nodes.aircraft_motion.formation_dynamics import FormationDynamics
from loom.nodes.aircraft_motion.neighborhood import Neighborhood


def test_empty_neighborhood() -> None:
    assert Neighborhood([]).nearby(100.0, aircraft("a", vec(0.0))) == []


def test_neighborhood_matches_brute_force() -> None:
    rng = np.random.default_rng(1)
    for _ in range(50):
        planes = [
            aircraft(str(i), rng.uniform(-200, 200, 3))
            for i in range(int(rng.integers(2, 30)))
        ]
        nb = Neighborhood(planes)
        for p in planes:
            d = float(rng.uniform(0, 150))
            expected = {
                q.id
                for q in planes
                if q is not p
                and np.linalg.norm(p.position - q.position) - p.radius - q.radius <= d
            }
            assert {q.id for q in nb.nearby(d, p)} == expected


def test_entities_compare_by_identity() -> None:
    formation = formation_of([aircraft("a", vec(10.0)), aircraft("b", vec(0.0))])
    second = formation.in_transit[1]
    formation.in_transit.remove(second)  # used to raise ValueError (ndarray __eq__)
    assert second not in formation.in_transit


def test_lane_cruise_speed_caps_reference_speed() -> None:
    capped = formation_of([aircraft("a", vec(1000.0), vec(15.0))])
    reference = capped.in_transit[0]
    speed = FormationDynamics._reference_speed(
        particle=reference, lane=lane(cruise=15.0), position=1000.0
    )
    assert speed == 15.0
    uncapped = Lane(
        origin=Position(vec(0.0)),
        destiny=Position(vec(2000.0)),
        width=50.0,
        min_speed=Speed(5.0),
        capacity_reserved=0.2,
    )
    assert (
        FormationDynamics._reference_speed(
            particle=reference, lane=uncapped, position=1000.0
        )
        == 20.0
    )


def test_cruise_speed_must_exceed_min_speed() -> None:
    with pytest.raises(ValueError):
        lane(cruise=5.0)
