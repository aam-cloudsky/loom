"""Event-maintained leader order (decision F6) against the reference scan."""

import numpy as np
import pytest

from helpers import A_MAX, aircraft, corridor, simulation, vec
from loom import (
    Position,
    ReferenceParticle,
    Velocity,
    check_invariants,
    decision_interval,
    start_mission,
)
from loom.nodes.reference_motion.lane_dynamics import LaneDynamics
from loom.simulation.invariants import InvariantViolation


def reference(x: float, y: float = 0.0) -> ReferenceParticle:
    return ReferenceParticle(
        Position(vec(x, y)), Velocity(vec(10.0)), 20.0, A_MAX, A_MAX, 1.0, 2.08
    )


@pytest.mark.parametrize("seed", range(40))
def test_ordered_leaders_match_the_reference_scan(seed: int) -> None:
    rng = np.random.default_rng(seed)
    lane = corridor().lanes[0]
    xs = rng.uniform(-50.0, 2050.0, rng.integers(0, 12))
    xs = np.concatenate([xs, xs[: rng.integers(0, 3)]])  # some equal positions
    for x in xs:
        # some references off the lane laterally, to exercise membership
        lane.formation.in_transit.append(
            reference(float(x), float(rng.choice([0, 0, 40])))
        )
    rng.shuffle(lane.formation.in_transit)
    obstacles = [
        aircraft(f"o{i}", vec(float(x)))
        for i, x in enumerate(
            np.concatenate(
                [rng.uniform(0.0, 2000.0, rng.integers(0, 4)), xs[: rng.integers(0, 2)]]
            )
        )
    ]
    fast = LaneDynamics._leaders(lane=lane, obstacles=obstacles)
    scan = [
        LaneDynamics._find_leader(particle=p, lane=lane, obstacles=obstacles)
        for p in lane.formation.in_transit
    ]
    assert all(a is b for a, b in zip(fast, scan, strict=True))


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
