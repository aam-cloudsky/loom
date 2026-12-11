"""Event-maintained leader order (decision F6) against the reference scan."""

import pytest

from helpers import aircraft, simulation
from loom import (
    check_invariants,
    decision_interval,
    start_mission,
)
from loom.simulation.invariants import InvariantViolation


def test_start_mission_keeps_the_formation_ordered() -> None:
    sim = simulation()
    for name, progress in (("a", 500.0), ("b", 100.0), ("c", 300.0), ("d", 0.0)):
        start_mission(
            sim.registry, sim.missions, aircraft(name), sim.corridors[0], progress
        )
    order = [r.position[0] for r in sim.corridors[0].lanes[0].formation.in_transit]
    assert order == sorted(order)
    for _ in range(30):
        decision_interval(sim)  # check_invariants is on in the helper
    check_invariants(sim.registry, sim.missions, sim.corridors)


def test_an_unordered_formation_breaks_the_invariant() -> None:
    sim = simulation()
    start_mission(sim.registry, sim.missions, aircraft("a"), sim.corridors[0], 100.0)
    start_mission(sim.registry, sim.missions, aircraft("b"), sim.corridors[0], 300.0)
    sim.corridors[0].lanes[0].formation.in_transit.reverse()
    with pytest.raises(InvariantViolation, match="ordered"):
        check_invariants(sim.registry, sim.missions, sim.corridors)
