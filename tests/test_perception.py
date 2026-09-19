"""Slice 3 — perception tests.

Covers the boundary decisions fixed in perception.py's module docstring:
common-snapshot derivation, self-exclusion by identity, inclusive radius
boundary, and deterministic ordering.
"""

from __future__ import annotations

import numpy as np
import pytest

from loom.models.aircraft import AircraftState, AircraftStates
from loom.nodes.flight_dynamics.operating_conditions import OperatingConditions
from loom.nodes.flight_dynamics.perception import perceive, perceive_all


def _state(aircraft_id: str, x: float) -> AircraftState:
    return AircraftState(
        aircraft_id=aircraft_id,
        position=np.array([x, 0.0, 0.0]),
        velocity=np.array([1.0, 0.0, 0.0]),
    )


def _conditions(aircraft_id: str) -> OperatingConditions:
    return OperatingConditions(
        aircraft_id=aircraft_id,
        origin=np.array([0.0, 0.0, 0.0]),
        destination=np.array([100.0, 0.0, 0.0]),
        v_min=1.0,
        longitudinal_separation=5.0,
    )


@pytest.fixture
def three_in_a_row() -> tuple[AircraftStates, dict]:
    states = AircraftStates(
        states=(_state("a1", 0.0), _state("a2", 10.0), _state("a3", 25.0))
    )
    conditions = {aid: _conditions(aid) for aid in ("a1", "a2", "a3")}
    return states, conditions


def test_own_state_is_unambiguous(three_in_a_row) -> None:
    states, conditions = three_in_a_row
    observation = perceive("a2", states, conditions, radius=100.0)
    assert observation.own_state.aircraft_id == "a2"


def test_self_excluded_by_identity_not_distance(three_in_a_row) -> None:
    states, conditions = three_in_a_row
    observation = perceive("a1", states, conditions, radius=100.0)
    assert "a1" not in [n.aircraft_id for n in observation.neighbors]


def test_radius_boundary_is_inclusive(three_in_a_row) -> None:
    states, conditions = three_in_a_row
    # a1 -> a2 distance is exactly 10.0
    observation = perceive("a1", states, conditions, radius=10.0)
    assert "a2" in [n.aircraft_id for n in observation.neighbors]
    observation = perceive("a1", states, conditions, radius=9.999)
    assert "a2" not in [n.aircraft_id for n in observation.neighbors]


def test_neighbor_ordering_matches_snapshot_order(three_in_a_row) -> None:
    states, conditions = three_in_a_row
    observation = perceive("a2", states, conditions, radius=100.0)
    assert [n.aircraft_id for n in observation.neighbors] == ["a1", "a3"]


def test_all_observations_derive_from_the_same_snapshot(three_in_a_row) -> None:
    """perceive_all must not let any aircraft see another's t+dt state.

    All three observations are built from one `AircraftStates` instance;
    mutating that instance is impossible (frozen), so this is checked by
    confirming every own_state/neighbor object is `is`-identical to the
    entry in the shared snapshot, never a copy.
    """
    states, conditions = three_in_a_row
    observations = perceive_all(states, conditions, radius=100.0)
    for state in states:
        observed_own = observations[state.aircraft_id].own_state
        assert observed_own is state
        for other in states:
            if other.aircraft_id == state.aircraft_id:
                continue
            matches = [
                n
                for n in observations[state.aircraft_id].neighbors
                if n.aircraft_id == other.aircraft_id
            ]
            if matches:
                assert matches[0] is other


def test_zero_radius_excludes_all_neighbors(three_in_a_row) -> None:
    states, conditions = three_in_a_row
    observation = perceive("a1", states, conditions, radius=0.0)
    assert observation.neighbors == ()
