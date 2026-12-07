"""COL-LOSS: a contact removes both aircraft from the flight at the next boundary."""

import math

import pytest

from helpers import aircraft, simulation, vec
from loom import (
    Aircraft,
    Mission,
    NullPilot,
    Position,
    Simulation,
    TrafficRecorder,
    Velocity,
    activate,
    decision_interval,
    start_mission,
)

RADIUS = 2.08
SPEED = 10.0


def head_on(
    lateral: float = 0.0, gap: float = 40.0
) -> tuple[Simulation, Aircraft, Aircraft]:
    """Two NullPilot aircraft flying at each other along x, ``gap`` m apart."""

    sim = simulation(check=False)
    left = aircraft("left", pilot=NullPilot())
    right = aircraft("right", pilot=NullPilot())
    activate(
        sim.registry,
        left,
        Position(vec(1000.0 - gap / 2.0, lateral)),
        Velocity(vec(SPEED)),
    )
    activate(
        sim.registry,
        right,
        Position(vec(1000.0 + gap / 2.0)),
        Velocity(vec(-SPEED)),
    )
    return sim, left, right


def test_contact_onset_is_recorded_at_the_physics_step_where_it_starts() -> None:
    sim, left, right = head_on()
    dt = sim.config.physics_dt
    # Written before the run: centers 40 m apart closing at 20 m/s; contact
    # when the distance falls below 2r = 4.16 m, i.e. after more than
    # (40 - 4.16) / 20 s = 1.792 s, at the first physics step past it.
    expected_step = math.floor((40.0 - 2 * RADIUS) / (2 * SPEED) / dt) + 1
    for _ in range(60):
        if sim.collisions:
            break
        decision_interval(sim)
    (onset,) = sim.collisions
    assert onset.time == pytest.approx(expected_step * dt)
    assert (onset.first, onset.second) == ("left", "right")
    assert onset.clearance < 0.0
    # Still in the flight until the next decision boundary.
    assert sim.registry.is_active(left) and sim.registry.is_active(right)
    decision_interval(sim)
    assert not sim.registry.active_ids
    assert sim.registry.lost_ids == {"left", "right"}
    assert sim.registry.aircraft["left"] is left


def test_one_record_per_episode_of_contact() -> None:
    sim, _, _ = head_on()
    for _ in range(40):
        decision_interval(sim)
    assert len(sim.collisions) == 1


def test_no_loss_without_contact() -> None:
    # Lateral distance 5 m > 2r: they pass each other.
    sim, _, _ = head_on(lateral=5.0)
    for _ in range(60):
        decision_interval(sim)
    assert not sim.collisions
    assert sim.registry.active_ids == {"left", "right"}
    assert not sim.registry.lost_ids


def test_a_lost_aircraft_cannot_fly_again() -> None:
    sim, left, _ = head_on()
    for _ in range(60):
        decision_interval(sim)
    assert sim.registry.is_lost(left)
    with pytest.raises(ValueError, match="lost"):
        start_mission(
            sim.registry,
            sim.missions,
            left,
            sim.corridors[0],
            reuse_aircraft=True,
        )


def test_a_lost_mission_is_not_an_arrival() -> None:
    sim = simulation(check=False)
    corridor = sim.corridors[0]
    carrier = aircraft("carrier")
    start_mission(sim.registry, sim.missions, carrier, corridor, 100.0, 10.0)
    obstacle = aircraft("obstacle", pilot=NullPilot())
    activate(sim.registry, obstacle, Position(vec(100.5)), Velocity(vec(0.0)))
    recorder = TrafficRecorder(sim)
    losses: list[tuple[str, str | None]] = []

    def on_losses(lost: tuple[tuple[Aircraft, Mission | None], ...]) -> None:
        losses.extend(
            (plane.id, None if mission is None else mission.aircraft.id)
            for plane, mission in lost
        )

    for _ in range(3):
        decision_interval(sim, on_losses=on_losses)
        recorder.on_interval(sim)
    assert sorted(losses) == [("carrier", "carrier"), ("obstacle", None)]
    assert "carrier" not in sim.missions
    assert not corridor.lanes[0].formation.in_transit
    assert set(recorder.lost) == {"carrier"}
    assert not recorder.completed
    assert recorder.summary()["arrivals"] == 0
