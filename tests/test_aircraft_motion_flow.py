"""Semantics of the aircraft-motion step functions (decide / advance)."""

import numpy as np
import pytest

from helpers import aircraft, formation_of, lane, load_example, vec
from loom.models.aircraft import Aircraft
from loom.models.quantities import Acceleration, Time
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.aircraft_motion.flow import Commands, advance, decide
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.models.pilot.compliant import CompliantPilot

DT = Time(1.0 / 240.0)


def convoy() -> list[Aircraft]:
    return [
        aircraft(f"a{i}", vec(1000.0 - 60.0 * i, 0.5 * i), vec(14.0 + 0.2 * i))
        for i in range(3)
    ]


def snapshot(planes: list[Aircraft]) -> list[tuple[np.ndarray, np.ndarray]]:
    return [(a.position.copy(), a.velocity.copy()) for a in planes]


class RecordingPilot:
    """Pilot that records the aircraft position it observes."""

    def __init__(self) -> None:
        self.seen: list[np.ndarray] = []

    def __call__(
        self,
        aircraft: Aircraft,
        reference: ReferenceParticle,
        neighborhood: Neighborhood,
    ) -> Acceleration:
        self.seen.append(aircraft.position.copy())
        return Acceleration(vec(1.0, 0.5))


def test_decide_does_not_move_anything() -> None:
    planes = convoy()
    formation_lanes = [(formation_of(planes), lane())]
    before = snapshot(planes)
    commands = decide(planes, formation_lanes, {
                      a.id: CompliantPilot() for a in planes})
    assert set(commands) == {a.id for a in planes}
    for (p, v), a in zip(before, planes, strict=True):
        assert np.array_equal(p, a.position) and np.array_equal(v, a.velocity)


def test_advance_uses_the_held_commands_without_deciding() -> None:
    plane = aircraft("a0", vec(100.0), vec(10.0))
    formation_lanes = [(formation_of([plane]), lane())]
    recorder = RecordingPilot()
    commands = decide([plane], formation_lanes, {"a0": recorder})
    held = commands
    for _ in range(16):
        advance([plane], formation_lanes, commands, {}, DT)
    assert len(recorder.seen) == 1  # only the one decision
    assert commands is held


def test_multi_rate_loop_ratio_over_60_s() -> None:
    planes = convoy()
    formation_lanes = [(formation_of(planes), lane())]
    pilots = {a.id: CompliantPilot() for a in planes}
    decisions = steps = 0
    commands: Commands = {}
    for k in range(240 * 60):
        if k % 16 == 0:
            commands = decide(planes, formation_lanes, pilots)
            decisions += 1
        advance(planes, formation_lanes, commands, {}, DT)
        steps += 1
    assert steps / decisions == pytest.approx(16.0, abs=1.0 / decisions)


def test_pilot_sees_latest_committed_state() -> None:
    plane = aircraft("a0", vec(100.0), vec(10.0))
    formation_lanes = [(formation_of([plane]), lane())]
    recorder = RecordingPilot()
    commands = decide([plane], formation_lanes, {"a0": recorder})
    for _ in range(4):
        for _ in range(16):
            advance([plane], formation_lanes, commands, {}, DT)
        committed = plane.position.copy()
        commands = decide([plane], formation_lanes, {"a0": recorder})
        assert np.array_equal(recorder.seen[-1], committed)


def test_motion_is_independent_of_aircraft_list_order() -> None:
    results = []
    for order in ([0, 1, 2], [2, 1, 0], [1, 2, 0]):
        planes = convoy()
        everyone = [planes[i] for i in order]
        formation_lanes = [(formation_of(planes), lane())]
        pilots = {a.id: CompliantPilot() for a in planes}
        commands: Commands = {}
        for k in range(160):
            if k % 16 == 0:
                commands = decide(everyone, formation_lanes, pilots)
            advance(everyone, formation_lanes, commands, {}, DT)
        results.append({a.id: (a.position.copy(), a.velocity.copy())
                       for a in planes})
    for other in results[1:]:
        for key, (p, v) in results[0].items():
            assert np.array_equal(p, other[key][0])
            assert np.array_equal(v, other[key][1])


def test_free_rider_is_seen_by_compliant_pilots() -> None:
    def command(with_free_rider: bool) -> np.ndarray:
        plane = aircraft("a0", vec(1000.0), vec(15.0))
        rider = aircraft("free_rider", vec(1020.0, 1.0))
        everyone = [plane, rider] if with_free_rider else [plane]
        commands = decide(
            everyone, [(formation_of([plane]), lane())], {
                "a0": CompliantPilot()}
        )
        assert "free_rider" not in commands
        return np.asarray(commands["a0"])

    repulsive = command(True) - command(False)
    assert repulsive[0] < -1.0  # pushed back, away from the free rider ahead


def test_free_rider_moves_with_the_same_physics_outside_the_formation() -> None:
    plane = aircraft("a0", vec(1000.0), vec(15.0))
    rider = aircraft("free_rider", vec(900.0, 60.0))
    formation_lanes = [(formation_of([plane]), lane())]
    commands = decide([plane, rider], formation_lanes,
                      {"a0": CompliantPilot()})
    for _ in range(240):
        advance(
            [plane, rider],
            formation_lanes,
            commands,
            {"free_rider": Acceleration(vec(0.0, -3.0))},
            DT,
        )
    assert rider.position[1] < 60.0
    assert np.linalg.norm(rider.acceleration) <= rider.a_max + 1e-12
    assert "free_rider" not in commands


def test_missing_pilot_command_is_an_error() -> None:
    planes = convoy()
    with pytest.raises(KeyError):
        advance(planes, [(formation_of(planes), lane())], {}, {}, DT)


def test_external_command_for_formation_aircraft_is_rejected() -> None:
    planes = convoy()
    formation_lanes = [(formation_of(planes), lane())]
    commands = decide(planes, formation_lanes, {
                      a.id: CompliantPilot() for a in planes})
    with pytest.raises(ValueError, match="both a formation reference"):
        advance(planes, formation_lanes, commands,
                {"a0": Acceleration(vec(1.0))}, DT)


def test_example_sandbox_keeps_rates_and_invariants_for_60_s() -> None:
    example = load_example()
    sandbox = example.Sandbox(example.Scenario(lane_length=1500.0))
    for _ in range(int(60 * example.PHYSICS_HZ)):
        sandbox.step()
    assert sandbox.physics_executions / sandbox.pilot_executions == pytest.approx(
        16.0, abs=1.0 / sandbox.pilot_executions
    )
    assert sandbox.free_rider not in [
        r.aircraft for r in sandbox.formation.references]
