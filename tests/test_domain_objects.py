"""Corridor, mission, registry and formation contracts."""

import numpy as np
import pytest

from helpers import aircraft, corridor, lane, vec
from loom import (
    AircraftRegistry,
    Corridor,
    Formation,
    Mission,
    Position,
    ReferenceParticle,
    Velocity,
    lane_of,
    reference_of,
)


def particle(x: float = 0.0) -> ReferenceParticle:
    return ReferenceParticle(
        position=Position(vec(x)),
        velocity=Velocity(vec(0.0)),
        v_max=20.0,
        a_max=5.0,
        b_max=5.0,
        t_react=1.0,
        radius=2.08,
    )


def test_corridor_progress_and_arrival() -> None:
    c = corridor(1000.0)
    assert c.length == 1000.0
    assert np.allclose(c.direction, vec(1.0))
    assert c.progress(Position(vec(250.0, 30.0))) == 250.0
    assert not c.has_arrived(Position(vec(999.9)))
    # Modelling hypothesis: lateral offset is ignored.
    assert c.has_arrived(Position(vec(1000.0, 400.0)))


def test_corridor_rejects_degenerate_geometry() -> None:
    with pytest.raises(ValueError):
        Corridor(
            origin=Position(vec(0.0)), destination=Position(vec(0.0)), lanes=[lane()]
        )
    with pytest.raises(ValueError):
        Corridor(origin=Position(vec(0.0)), destination=Position(vec(1.0)), lanes=[])


def test_registry_active_order_is_stable_by_id() -> None:
    registry = AircraftRegistry()
    for name in ("c", "a", "b"):
        registry.aircraft[name] = aircraft(name)
        registry.active_ids.add(name)
    assert [a.id for a in registry.active()] == ["a", "b", "c"]
    assert registry.is_active(registry.aircraft["a"])


def test_reference_of_and_lane_of() -> None:
    c = corridor()
    reference = particle()
    c.lanes[0].formation.in_transit.append(reference)
    plane = aircraft("a")
    missions = {"a": Mission(aircraft=plane, corridor=c, reference=reference)}
    assert reference_of(missions, plane) is reference
    assert reference_of(missions, aircraft("other")) is None
    assert lane_of(missions["a"]) is c.lanes[0]


def test_lane_of_requires_exactly_one_holder() -> None:
    c = corridor()
    mission = Mission(aircraft=aircraft("a"), corridor=c, reference=particle())
    with pytest.raises(LookupError):
        lane_of(mission)


def test_formation_remove_and_contains_use_identity() -> None:
    first, second = particle(10.0), particle(10.0)
    formation = Formation(in_transit=[first], at_destination=[second])
    assert formation.contains(second)
    formation.remove(second)
    assert not formation.contains(second)
    assert formation.contains(first)
    with pytest.raises(ValueError):
        formation.remove(second)


def test_corridor_rejects_lanes_off_its_axis() -> None:
    with pytest.raises(ValueError):
        Corridor(
            origin=Position(vec(0.0)),
            destination=Position(vec(1000.0)),
            lanes=[lane(500.0)],
        )
    offset = lane(1000.0)
    offset.origin = Position(vec(0.0, 10.0))
    offset.destiny = Position(vec(1000.0, 10.0))
    parallel = Corridor(
        origin=Position(vec(0.0)), destination=Position(vec(1000.0)), lanes=[offset]
    )
    assert parallel.lanes == [offset]


def test_registry_order_is_lexicographic_for_multi_digit_ids() -> None:
    registry = AircraftRegistry()
    for name in ("a2", "a10", "a1"):
        registry.aircraft[name] = aircraft(name)
        registry.active_ids.add(name)
    assert [a.id for a in registry.active()] == ["a1", "a10", "a2"]


def test_mutable_domain_objects_compare_by_identity() -> None:
    assert Formation() != Formation()
    assert lane() != lane()
    assert AircraftRegistry() != AircraftRegistry()
