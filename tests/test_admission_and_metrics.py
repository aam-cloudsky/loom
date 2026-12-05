"""Admission (FR-S1, AD-12), traffic metrics (FR-E1/E5), overlaps (FR-W5)."""

import math

import numpy as np
import pytest

from helpers import A_MAX, aircraft, corridor, simulation, vec
from loom import (
    AircraftProfile,
    Corridor,
    Formation,
    Lane,
    NullPilot,
    OriginQueue,
    Position,
    Simulation,
    SimulationConfig,
    Speed,
    TrafficRecorder,
    Velocity,
    activate,
    admission_spacing,
    admit,
    complete_mission,
    decision_interval,
    entry_clear,
    lane_has_capacity,
    lane_occupancy,
    run,
    start_mission,
)


def test_admission_spacing_spreads_the_available_capacity() -> None:
    lane = corridor().lanes[0]  # 2000 m, v_min 5, R 0.2
    plane = aircraft("a")
    floor_slot = 2 * 2.08 + 5.0 * 1.0 + 25.0 / (2.0 * A_MAX)
    n_max = math.floor(2000.0 / floor_slot)  # 175
    n_av = math.floor(0.8 * n_max)  # 140
    spacing = 2000.0 / n_av
    assert (n_max, n_av) == (175, 140)
    assert admission_spacing(lane, plane) == pytest.approx(spacing, rel=1e-12)


def test_admission_needs_a_positive_entry_speed() -> None:
    lane = corridor().lanes[0]
    object.__setattr__(lane, "min_speed", 0.0)
    with pytest.raises(ValueError):
        admission_spacing(lane, aircraft("a"))


def test_queue_is_fifo_and_admits_by_space() -> None:
    sim = simulation()
    queue = OriginQueue(sim.corridors[0])
    first, second = aircraft("b-first"), aircraft("a-second")
    queue.request(first, 0.0)
    queue.request(second, 0.0)
    started = admit(sim, queue)
    assert [m.aircraft.id for m in started] == ["b-first"]  # request order, not id
    assert len(queue) == 1
    assert admit(sim, queue) == []  # the first one still occupies the origin

    spacing = admission_spacing(sim.corridors[0].lanes[0], second)
    gaps: list[float] = []

    def admit_all(s: Simulation) -> None:
        gaps.append(float(np.linalg.norm(first.position)))  # origin at 0
        admit(s, queue)

    while not queue.admitted[1:]:
        decision_interval(sim, dispatch=admit_all)
        assert sim.time < 10.0
    record = queue.admitted[1]
    assert record.aircraft_id == "a-second"
    assert gaps[-1] >= spacing  # entered only once the space was free
    assert gaps[-2] < spacing
    assert record.depart_delay == pytest.approx(record.entered_at)
    assert queue.admitted[0].depart_delay == 0.0


def test_entry_is_blocked_while_the_origin_is_occupied() -> None:
    sim = simulation()
    lane = sim.corridors[0].lanes[0]
    plane = aircraft("new")
    blocker = aircraft("blocker", pilot=NullPilot())
    activate(sim.registry, blocker, Position(vec(10.0)), Velocity(vec(0.0)))
    assert not entry_clear(sim, lane, plane)

    queue = OriginQueue(sim.corridors[0])
    queue.request(plane, 0.0)
    assert admit(sim, queue) == []
    assert len(queue) == 1
    assert plane not in sim.registry.active()

    needed = admission_spacing(lane, plane)  # s = L / N_av, centres
    for offset, clear in ((-0.01, False), (0.01, True)):
        other_sim = simulation()
        other = aircraft("other", pilot=NullPilot())
        activate(
            other_sim.registry,
            other,
            Position(vec(needed + offset)),
            Velocity(vec(0.0)),
        )
        assert entry_clear(other_sim, other_sim.corridors[0].lanes[0], plane) is clear


def test_recorder_counts_formation_losses_of_separation_and_clearance() -> None:
    sim = simulation()
    leader, follower = aircraft("lead"), aircraft("follow")
    start_mission(sim.registry, sim.missions, leader, sim.corridors[0], 105.0, 10.0)
    mission = start_mission(
        sim.registry, sim.missions, follower, sim.corridors[0], 50.0, 10.0
    )
    # A breach start_mission refuses (B1) is built by moving the follower and
    # its reference to 5 m behind the leader.
    follower.position = Position(vec(100.0))
    mission.reference.position = Position(vec(100.0))
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.formation_losses_of_separation == 1  # 5 m < slot(10 m/s)
    assert recorder.airspace_losses_of_separation == 1  # clearance 0.84 m
    assert recorder.collisions == 0
    assert recorder.min_clearance == pytest.approx(5.0 - 2 * 2.08)
    summary = recorder.summary()
    assert summary["max_occupancy"] == 2
    assert summary["mean_instant_speed_mps"] == pytest.approx(10.0)


def test_recorder_counts_collisions_and_arrivals() -> None:
    sim = simulation(length=60.0)
    plane = aircraft("p")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 40.0, 10.0)
    recorder = TrafficRecorder(sim)
    removed_at: list[float] = []

    def watch(s: Simulation) -> None:  # dispatch runs right after completions
        if "p" not in s.missions and not removed_at:
            removed_at.append(s.time)

    run(sim, 10.0, dispatch=watch, on_interval=recorder.on_interval)
    assert "p" in recorder.completed
    # stamped at the boundary where the mission was removed, not one later
    assert recorder.completed["p"] == pytest.approx(removed_at[0], abs=1e-12)
    assert recorder.entered["p"] == 0.0
    summary = recorder.summary()
    assert summary["arrivals"] == 1
    assert summary["throughput_per_hour"] == pytest.approx(3600.0 / sim.time)
    assert summary["mean_traversal_time_s"] == pytest.approx(removed_at[0])

    crowded = simulation()
    for name, x in (("x", 300.0), ("y", 303.0)):
        activate(
            crowded.registry,
            aircraft(name, pilot=NullPilot()),
            Position(vec(x)),
            Velocity(vec(0.0)),
        )
    collide = TrafficRecorder(crowded)
    collide.on_interval(crowded)
    assert collide.collisions == 1
    assert collide.min_clearance == pytest.approx(3.0 - 2 * 2.08)


@pytest.mark.parametrize("detect", [True, False])
def test_overlaps_are_detected_every_physics_step_when_enabled(detect: bool) -> None:
    sim = Simulation(
        corridors=[corridor()], config=SimulationConfig(detect_overlaps=detect)
    )
    for name, x in (("x", 300.0), ("y", 303.0)):
        activate(
            sim.registry,
            aircraft(name, pilot=NullPilot()),
            Position(vec(x)),
            Velocity(vec(0.0)),
        )
    decision_interval(sim)
    if not detect:
        assert sim.overlaps == []
        return
    assert len(sim.overlaps) == sim.physics_steps
    event = sim.overlaps[0]
    assert (event.first, event.second) == ("x", "y")
    assert event.clearance == pytest.approx(3.0 - 2 * 2.08)
    assert math.isclose(event.time, sim.config.physics_dt)


def test_minimum_clearance_is_global_not_cut_off() -> None:
    sim = simulation()
    for name, x in (("x", 300.0), ("y", 380.0)):
        activate(
            sim.registry,
            aircraft(name, pilot=NullPilot()),
            Position(vec(x)),
            Velocity(vec(0.0)),
        )
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.summary()["min_clearance_m"] == pytest.approx(80.0 - 2 * 2.08)
    assert recorder.collisions == 0


def test_travel_speed_uses_each_mission_corridor() -> None:
    def make(y: float, length: float) -> Corridor:
        lane = Lane(
            origin=Position(vec(0.0, y)),
            destiny=Position(vec(length, y)),
            width=50.0,
            min_speed=Speed(5.0),
            capacity_reserved=0.2,
            formation=Formation(),
            operating_speed=Speed(15.0),
        )
        return Corridor(
            origin=Position(vec(0.0, y)),
            destination=Position(vec(length, y)),
            lanes=[lane],
        )

    short, long_ = make(0.0, 40.0), make(500.0, 120.0)
    sim = Simulation(corridors=[short, long_], config=SimulationConfig())
    start_mission(sim.registry, sim.missions, aircraft("s"), short, 0.0, 5.0)
    start_mission(sim.registry, sim.missions, aircraft("l"), long_, 0.0, 5.0)
    recorder = TrafficRecorder(sim)

    # Independent oracle: first sample (time, progress) and removal boundary.
    first: dict[str, tuple[float, float]] = {}
    removed: dict[str, float] = {}

    def watch(s: Simulation) -> None:
        for name in ("s", "l"):
            if name in first and name not in s.missions:
                removed.setdefault(name, s.time)

    def observe(s: Simulation) -> None:
        recorder.on_interval(s)
        for name, mission in s.missions.items():
            first.setdefault(
                name, (s.time, mission.corridor.progress(mission.aircraft.position))
            )

    run(sim, 40.0, dispatch=watch, on_interval=observe)
    assert set(removed) == {"s", "l"}
    lengths = {"s": 40.0, "l": 120.0}
    distance = sum(lengths[n] - first[n][1] for n in removed)
    duration = sum(removed[n] - first[n][0] for n in removed)
    assert recorder.summary()["mean_travel_speed_mps"] == pytest.approx(
        distance / duration, rel=1e-12
    )


def test_admission_caps_occupancy_at_available_aircraft() -> None:
    """A1: the reserve is an occupancy limit; N_av missions close the entry."""

    sim = simulation()
    lane = sim.corridors[0].lanes[0]
    plane = aircraft("next")
    available = lane.capacity(AircraftProfile.of(plane)).available_aircraft
    queue = OriginQueue(sim.corridors[0])
    # Fill the lane with N_av missions far from the origin (entry is clear),
    # 12 m apart, beyond the floor slot(v_min) = 11.37 m (B1).
    for index in range(available):
        filler = aircraft(f"fill-{index:03d}")
        progress = 1999.0 - 12.0 * index
        start_mission(sim.registry, sim.missions, filler, sim.corridors[0], progress)
    assert lane_occupancy(lane) == available
    assert entry_clear(sim, lane, plane)
    assert not lane_has_capacity(lane, plane)
    queue.request(plane, 0.0)
    assert admit(sim, queue) == []  # capacity, not space, blocks the entry
    assert len(queue) == 1

    # One mission completes: capacity frees and the waiting aircraft enters.
    done = next(iter(sim.missions.values()))
    complete_mission(sim.registry, sim.missions, done.aircraft)
    assert lane_has_capacity(lane, plane)
    assert [m.aircraft.id for m in admit(sim, queue)] == ["next"]
    assert lane_occupancy(lane) == available


FLOOR_CLEARANCE = 5.0 * 1.0 + 25.0 / (2.0 * A_MAX)  # v_min t_react + v_min^2/2b
C_MIN = FLOOR_CLEARANCE - 2.08  # default c_min: less one tracking length (D-15)


@pytest.mark.parametrize(
    ("clearance", "loss", "collision"),
    [
        (C_MIN + 0.01, 0, 0),  # outside the minimum: no loss
        (C_MIN - 0.01, 1, 0),  # inside the minimum, no contact
        (-0.5, 1, 1),  # body overlap: a collision is also a loss
    ],
)
def test_airspace_loss_of_separation_covers_aircraft_without_mission(
    clearance: float, loss: int, collision: int
) -> None:
    """A3: c_ij < c_min over all active pairs, including non-cooperative ones."""

    sim = simulation()
    plane = aircraft("coop")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 100.0, 0.0)
    hover = aircraft("hover", pilot=NullPilot())
    x = 100.0 + 2 * 2.08 + clearance
    activate(sim.registry, hover, Position(vec(x)), Velocity(vec(0.0)))
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.separation_minimum == pytest.approx(C_MIN)
    assert recorder.airspace_losses_of_separation == loss
    assert recorder.collisions == collision
    assert recorder.formation_losses_of_separation == 0  # one formation member


def test_airspace_loss_of_separation_counts_two_cooperative_formations() -> None:
    """A3: pairs of different formations count (e.g. opposite lanes)."""

    sim = simulation()
    first = aircraft("first")
    start_mission(sim.registry, sim.missions, first, sim.corridors[0], 100.0, 0.0)
    other = aircraft("other", pilot=NullPilot())
    side = vec(100.0) + np.array([0.0, 2 * 2.08 + 1.0, 0.0])  # 1 m beside it
    activate(sim.registry, other, Position(side), Velocity(vec(0.0)))
    recorder = TrafficRecorder(sim, separation_minimum=2.0)  # a policy value
    recorder.on_interval(sim)
    assert recorder.airspace_losses_of_separation == 1
    assert recorder.summary()["separation_minimum_m"] == 2.0


def test_loss_events_count_onsets_not_samples() -> None:
    """A pair that stays in breach is one event; leaving and re-entering is two."""

    sim = simulation()
    plane = aircraft("coop")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 100.0, 0.0)
    hover = aircraft("hover", pilot=NullPilot())
    activate(sim.registry, hover, Position(vec(106.0)), Velocity(vec(0.0)))
    recorder = TrafficRecorder(sim)
    for _ in range(3):
        recorder.on_interval(sim)  # clearance 1.84 m < c_min, three samples
    assert recorder.airspace_losses_of_separation == 3
    assert recorder.airspace_loss_events == 1
    hover.position[:] = vec(150.0)  # breach ends
    recorder.on_interval(sim)
    hover.position[:] = vec(106.0)  # and starts again
    recorder.on_interval(sim)
    assert recorder.airspace_loss_events == 2
    assert recorder.summary()["airspace_loss_events"] == 2


def test_occupancy_counts_references_held_at_the_destination() -> None:
    """A1: an aircraft whose reference waits at the destination is still inside."""

    sim = simulation()
    lane = sim.corridors[0].lanes[0]
    mission = start_mission(
        sim.registry, sim.missions, aircraft("late"), sim.corridors[0]
    )
    lane.formation.in_transit.remove(mission.reference)
    lane.formation.at_destination.append(mission.reference)
    assert lane_occupancy(lane) == 1


def overlapping_large_aircraft(sim: Simulation) -> None:
    """Activate two hovering aircraft of radius 10 m overlapping by 1 m."""

    for name, x in (("x", 300.0), ("y", 319.0)):
        plane = aircraft(name, pilot=NullPilot())
        plane.radius = 10.0
        activate(sim.registry, plane, Position(vec(x)), Velocity(vec(0.0)))


def test_derived_separation_minimum_is_clamped_at_zero() -> None:
    """I3: with r = 10 m the D-15 formula gives about -2.79 m; c_min >= 0."""

    unclamped = FLOOR_CLEARANCE - 10.0
    assert unclamped == pytest.approx(-2.792, abs=1e-3)
    sim = simulation()
    overlapping_large_aircraft(sim)
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.separation_minimum == 0.0
    summary = recorder.summary()
    assert summary["separation_minimum_m"] == 0.0
    assert summary["separation_minimum_clamped"] is True


def test_collision_is_an_airspace_loss_when_the_minimum_is_clamped() -> None:
    """I3: with r = 10 m a 1 m body overlap is a collision and a loss event."""

    sim = simulation()
    overlapping_large_aircraft(sim)
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.min_clearance == pytest.approx(-1.0)
    summary = recorder.summary()
    assert summary["collisions"] == 1
    assert summary["airspace_losses_of_separation"] == 1
    assert summary["airspace_loss_events"] == 1


def test_default_separation_minimum_is_not_clamped() -> None:
    """I3: the default profile (r = 2.08 m, v_min 5) keeps c_min = 5.13 m."""

    sim = simulation()
    for name, x in (("x", 300.0), ("y", 380.0)):
        activate(
            sim.registry,
            aircraft(name, pilot=NullPilot()),
            Position(vec(x)),
            Velocity(vec(0.0)),
        )
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    assert recorder.separation_minimum == pytest.approx(C_MIN)
    assert recorder.separation_minimum == pytest.approx(5.13, abs=0.01)
    assert recorder.summary()["separation_minimum_clamped"] is False


def test_negative_policy_separation_minimum_is_rejected() -> None:
    """I3: a policy c_min must be >= 0, checked when the recorder is built."""

    with pytest.raises(ValueError):
        TrafficRecorder(simulation(), separation_minimum=-1.0)


@pytest.mark.parametrize("minimum", [0.0, 2.0])
def test_non_negative_policy_separation_minimum_is_accepted(minimum: float) -> None:
    recorder = TrafficRecorder(simulation(), separation_minimum=minimum)
    assert recorder.separation_minimum == minimum


# --- C3: safety pairs by neighbor search -------------------------------------


@pytest.mark.parametrize("seed", range(20))
def test_close_pairs_and_minimum_equal_the_all_pairs_oracle(seed: int) -> None:
    from loom.metrics import close_pairs, minimum_clearance, pairwise_clearances

    rng = np.random.default_rng(seed)
    count = int(rng.integers(2, 60))
    span = float(rng.choice([20.0, 200.0, 2000.0]))
    fleet = []
    for k in range(count):
        plane = aircraft(f"a{k:03d}", vec(*rng.uniform(0.0, span, size=3)))
        plane.radius = float(rng.choice([2.08, 0.5, 4.0]))
        fleet.append(plane)
    oracle = pairwise_clearances(fleet)
    i_all, j_all = np.triu_indices(count, k=1)
    for threshold in (0.0, 5.13, 7.21, 40.0):
        i, j, clearance = close_pairs(fleet, threshold)
        expected = np.flatnonzero(oracle < threshold)
        assert np.array_equal(i, i_all[expected])
        assert np.array_equal(j, j_all[expected])
        assert np.array_equal(clearance, oracle[expected])  # bit-identical
    assert minimum_clearance(fleet) == float(oracle.min())


def test_close_pairs_threshold_is_strict() -> None:
    from loom.metrics import close_pairs

    first = aircraft("a", vec(0.0))
    second = aircraft("b", vec(10.0 + 2 * 2.08))
    _, _, at = close_pairs([first, second], 10.0)
    _, _, above = close_pairs([first, second], 10.0 + 1e-9)
    assert at.size == 0
    assert above.size == 1


# --- C4: safety event records and running statistics ------------------------


def test_one_airspace_event_per_onset_with_ids_and_midpoint() -> None:
    from loom.metrics import SafetyEvent

    sim = simulation()
    obstacle = aircraft("obstacle", vec(100.0, 3.0), pilot=NullPilot())
    activate(sim.registry, obstacle, Position(vec(100.0, 3.0)), Velocity(vec(0.0)))
    plane = aircraft("plane", vec(95.0), pilot=NullPilot())
    activate(sim.registry, plane, Position(vec(95.0)), Velocity(vec(0.0)))
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    recorder.on_interval(sim)  # the breach persists: still one onset
    airspace = [e for e in recorder.events if e.kind == "airspace_loss"]
    assert len(airspace) == 1
    event = airspace[0]
    assert isinstance(event, SafetyEvent)
    assert (event.first, event.second) == ("obstacle", "plane")
    assert event.position == (97.5, 1.5, 0.0)
    assert event.value == pytest.approx(np.hypot(5.0, 3.0) - 2 * 2.08)
    assert recorder.airspace_loss_events == 1
    assert recorder.airspace_losses_of_separation == 2  # pair-samples


def test_collision_onset_recorded_once() -> None:
    sim = simulation()
    first = aircraft("a", pilot=NullPilot())
    second = aircraft("b", pilot=NullPilot())
    activate(sim.registry, first, Position(vec(100.0)), Velocity(vec(0.0)))
    activate(sim.registry, second, Position(vec(103.0)), Velocity(vec(0.0)))
    recorder = TrafficRecorder(sim)
    for _ in range(3):
        recorder.on_interval(sim)
    kinds = sorted(e.kind for e in recorder.events)
    assert kinds == ["airspace_loss", "collision"]
    assert recorder.collision_events == 1
    assert recorder.collisions == 3  # pair-samples, as before


def test_formation_event_matches_the_count() -> None:
    sim = simulation()
    leader, follower = aircraft("lead"), aircraft("follow")
    start_mission(sim.registry, sim.missions, leader, sim.corridors[0], 105.0, 10.0)
    mission = start_mission(
        sim.registry, sim.missions, follower, sim.corridors[0], 50.0, 10.0
    )
    follower.position = Position(vec(100.0))
    mission.reference.position = Position(vec(100.0))
    recorder = TrafficRecorder(sim)
    recorder.on_interval(sim)
    formation = [e for e in recorder.events if e.kind == "formation_loss"]
    assert [(e.first, e.second, e.value) for e in formation] == [
        ("follow", "lead", 5.0)
    ]
    assert recorder.formation_loss_events == 1


def test_running_stat_matches_numpy() -> None:
    from loom.metrics import RunningStat

    values = np.random.default_rng(3).uniform(0.0, 20.0, 10_000)
    stat = RunningStat()
    for value in values:
        stat.add(float(value))
    assert stat.count == values.size
    assert stat.mean == pytest.approx(float(np.mean(values)), rel=1e-12)
    assert stat.variance == pytest.approx(float(np.var(values, ddof=1)), rel=1e-10)
    assert stat.maximum == float(values.max())


def test_recorder_memory_does_not_grow_with_samples() -> None:
    sim = simulation()
    plane = aircraft("p")
    start_mission(sim.registry, sim.missions, plane, sim.corridors[0], 100.0)
    recorder = TrafficRecorder(sim)
    for _ in range(5000):
        recorder.on_interval(sim)
    sizes = {
        name: len(value)
        for name, value in vars(recorder).items()
        if isinstance(value, (list, dict, set))
    }
    assert max(sizes.values()) <= 1
