"""Acceptance tests: functional requirements checked on scenarios (A4).

Each test states the requirement it checks. These are software-conformance
properties that hold by construction of the model; experimental outcomes
(X1-X3 criteria, M3 measurements) are regression snapshots, not acceptance
gates (``docs/testing.md``).
"""

import numpy as np
import pytest

from helpers import aircraft, simulation, vec
from loom import (
    Acceleration,
    Aircraft,
    AircraftProfile,
    Neighborhood,
    OriginQueue,
    Position,
    ReferenceParticle,
    Simulation,
    TrafficRecorder,
    Velocity,
    activate,
    admit,
    lane_occupancy,
    run,
)

pytestmark = pytest.mark.acceptance


class HoverPilot:
    """Non-compliant pilot holding still."""

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle | None,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        return Acceleration(np.zeros(3))


class EveryInterval:
    """Dispatch policy: one new aircraft requests entry every decision interval."""

    def __init__(self, queue: OriginQueue) -> None:
        self.queue, self.count, self.peak = queue, 0, 0

    def __call__(self, sim: Simulation) -> None:
        self.queue.request(aircraft(f"u{self.count:04d}"), sim.time)
        self.count += 1
        admit(sim, self.queue)
        self.peak = max(self.peak, lane_occupancy(self.queue.corridor.lanes[0]))


def test_fr_s1_a_blocked_lane_never_holds_more_than_n_av() -> None:
    """FR-S1 / A1: under a blockage, occupancy reaches N_av and never exceeds it."""

    sim = simulation(length=150.0, check=False)
    lane = sim.corridors[0].lanes[0]
    blocker = aircraft("blocker", pilot=HoverPilot())
    activate(sim.registry, blocker, Position(vec(140.0)), Velocity(vec(0.0)))
    available = lane.capacity(AircraftProfile.of(blocker)).available_aircraft
    dispatch = EveryInterval(OriginQueue(sim.corridors[0]))
    run(sim, 60.0, dispatch=dispatch)
    assert dispatch.peak == available
    assert len(dispatch.queue) > 0  # demand kept waiting: the cap was binding


def test_q10_observers_do_not_change_the_state() -> None:
    """Q10: a run with the recorder attached is bit-identical to one without."""

    def final_state(observe: bool) -> list[tuple[str, bytes, bytes]]:
        sim = simulation(length=300.0, check=False)
        dispatch = EveryInterval(OriginQueue(sim.corridors[0]))
        recorder = TrafficRecorder(sim)
        run(
            sim,
            15.0,
            dispatch=dispatch,
            on_interval=recorder.on_interval if observe else None,
        )
        return sorted(
            (a.id, a.position.tobytes(), a.velocity.tobytes())
            for a in sim.registry.active()
        )

    assert final_state(True) == final_state(False)
