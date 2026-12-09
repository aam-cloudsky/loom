"""FF1: a session in process: the hand example, the toy demand, the state,
determinism and a loss.

Fixture values (lengths, reserve 0.2, cruise 15 m/s, intervals) are
verification inputs, not study values.
"""

import math

import pytest

from loom.experiments.network import Package
from loom.service import Session, parse_description
from loom.service.session import collect_frames
from service_helpers import crossing, one_corridor

DECISIONS_PER_SECOND = 15


def check_balance(session: Session) -> None:
    p = session.state()["packages"]
    assert p["released"] == p["waiting"] + p["in_flight"] + p["delivered"] + p["lost"]


def test_hand_example_one_package_on_one_corridor() -> None:
    """A to B, 300 m at 15 m/s, one aircraft at A, one package at time zero.

    Written before the run: delivered once; the flight takes at least
    300 / 15 = 20 s and less than 40 s; the aircraft returns empty to A; the
    balance ends as 1 = 0 + 0 + 1 + 0.
    """

    session = Session(parse_description(one_corridor()))
    session.network.feed(Package("p", ("A", "B")))
    delivered_at = None
    states = set()
    xs = []
    for _ in range(120 * DECISIONS_PER_SECOND):
        session.step()
        check_balance(session)
        frame = session.frame(0)
        for entity in frame["entities"]:
            assert entity["id"] == "A>B#1"
            states.add(entity["state"])
            if entity["state"] == "loaded":
                xs.append(entity["x"])
                # The loaded lane runs half a lane width to the right of A->B.
                assert entity["y"] == pytest.approx(-5.0, abs=0.5)
            else:
                assert entity["y"] == pytest.approx(5.0, abs=0.5)
        if delivered_at is None and session.state()["packages"]["delivered"] == 1:
            delivered_at = session.time
    assert delivered_at is not None and 20.0 <= delivered_at < 40.0
    assert states == {"loaded", "returning"}
    assert xs == sorted(xs) and xs[0] < 1.0 and xs[-1] > 295.0
    final = session.state()
    assert final["packages"] == {
        "released": 1,
        "waiting": 0,
        "in_flight": 0,
        "delivered": 1,
        "lost": 0,
    }
    assert final["aircraft"] == {"active": 0, "lost": []}
    assert [e.kind for e in session.network.events][-1] == "returned"


@pytest.mark.parametrize("interval", [10.0, 7.5])
def test_toy_demand_releases_one_package_on_each_leg_at_each_interval(
    interval: float,
) -> None:
    """Each release happens at the first decision boundary at or after k T.

    After n intervals the boundaries visited are 0, dt, up to (n - 1) dt, so
    each leg has floor((n - 1) dt / T) + 1 packages: ceil(t / T) during the
    first t seconds when T is a multiple of dt. 7.5 s is not a multiple of
    1/15 s.
    """

    session = Session(parse_description(crossing(interval=interval)))
    for step in range(1, 60 * DECISIONS_PER_SECOND + 1):
        session.step()
        last_boundary = (step - 1) / DECISIONS_PER_SECOND
        expected = math.floor(last_boundary / interval + 1e-9) + 1
        assert session.state()["packages"]["released"] == 4 * expected
    assert session.state()["packages"]["released"] == 4 * math.ceil(60 / interval)


def test_no_demand_releases_nothing() -> None:
    session = Session(parse_description(crossing()))
    session.advance(30 * DECISIONS_PER_SECOND)
    assert session.state()["packages"]["released"] == 0
    assert session.frame(0)["entities"] == []


def test_balance_holds_at_every_boundary_of_a_crossing_run() -> None:
    """Two crossing corridors, interval 10 s, two aircraft at each end, 120 s.

    Written before the run: 12 packages on each of the four legs (at 0, 10, up
    to 110 s), 48 in all; the balance holds at each of the 1,800 boundaries;
    delivered is greater than zero.
    """

    session = Session(parse_description(crossing(fleet=2, interval=10.0)))
    for _ in range(120 * DECISIONS_PER_SECOND):
        session.step()
        check_balance(session)
    state = session.state()
    assert state["decisions"] == 1800
    assert state["packages"]["released"] == 48
    assert state["packages"]["delivered"] > 0
    assert state["collisions"] * 2 >= len(state["aircraft"]["lost"])


def test_two_equal_sessions_give_the_same_frames() -> None:
    first = collect_frames(
        Session(parse_description(crossing(fleet=2, interval=10.0))), 600, 1.0
    )
    second = collect_frames(
        Session(parse_description(crossing(fleet=2, interval=10.0))), 600, 1.0
    )
    assert len(first) == 41
    assert first == second
    assert [f["seq"] for f in first] == list(range(41))
    assert any(f["entities"] for f in first)


def test_a_contact_is_reported_as_aircraft_lost_and_packages_lost() -> None:
    """F2 of D4b through the session: a1 leaves 10 decisions before c1."""

    session = Session(parse_description(crossing(fleet=1)))
    session.network.feed(Package("p1", ("A", "B")))
    session.advance(10)
    session.network.feed(Package("p2", ("C", "D")))
    for _ in range(40 * DECISIONS_PER_SECOND):
        session.step()
        check_balance(session)
    state = session.state()
    assert state["collisions"] == 1
    assert state["aircraft"]["lost"] == ["A>B#1", "C>D#1"]
    assert state["packages"]["lost"] == 2 and state["packages"]["delivered"] == 0
    assert session.frame(0)["entities"] == []


def test_frames_are_ordered_and_carry_the_protocol_fields() -> None:
    frames = collect_frames(
        Session(parse_description(crossing(fleet=1, interval=10.0))), 150, 0.5
    )
    times = [f["time"] for f in frames]
    assert times == sorted(times) and times[0] == 0.0
    for frame in frames:
        assert frame["type"] == "frame" and frame["version"] == 1
        assert frame["channel"] == "aircraft"
        ids = [e["id"] for e in frame["entities"]]
        assert ids == sorted(ids)
        for entity in frame["entities"]:
            assert set(entity) == {"id", "x", "y", "z", "state"}
            assert entity["state"] in ("loaded", "returning")


def test_the_state_counts_each_droneport() -> None:
    """Before the run every aircraft is parked at its base. During the run the
    aircraft of a droneport are parked, assigned to a package or flying, and the
    packages waiting at the droneports add up to the packages waiting in the
    network."""

    session = Session(parse_description(crossing(fleet=2, interval=1.0)))
    ports = session.state()["droneports"]
    assert set(ports) == {"A", "B", "C", "D"}
    assert ports["A"] == {
        "ready": 2,
        "fleet": 2,
        "waiting": 0,
        "legs": {"B": {"ready": 2, "waiting": 0}},
    }
    assert {name: list(p["legs"]) for name, p in ports.items()} == {
        "A": ["B"],
        "B": ["A"],
        "C": ["D"],
        "D": ["C"],
    }

    away_seen = False
    for _ in range(DECISIONS_PER_SECOND * 30):
        session.step()
        state = session.state()
        ports = state["droneports"]
        assert all(0 <= p["ready"] <= p["fleet"] == 2 for p in ports.values())
        for p in ports.values():
            # The corridors of a droneport add up to the droneport.
            assert sum(leg["ready"] for leg in p["legs"].values()) == p["ready"]
            assert sum(leg["waiting"] for leg in p["legs"].values()) == p["waiting"]
        parked = sum(p["ready"] for p in ports.values())
        # An aircraft with a package, waiting to be admitted, is neither.
        assert parked + state["aircraft"]["active"] <= 8
        assert sum(p["waiting"] for p in ports.values()) == state["packages"]["waiting"]
        away_seen = away_seen or parked < 8
    assert away_seen
