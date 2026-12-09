"""FF1: the description of a network is validated entry by entry."""

from typing import Any

import pytest

from loom.service import DescriptionError, Session, parse_description
from service_helpers import crossing, one_corridor


def test_a_valid_description_builds_adjacent_two_way_corridors() -> None:
    session = Session(parse_description(crossing()))
    corridors = session.network.corridors
    assert set(corridors) == {("A", "B"), ("B", "A"), ("C", "D"), ("D", "C")}
    # One simulation holds every corridor: the same world (D4b).
    assert len(session.simulation.corridors) == 4
    forward = corridors["A", "B"].lanes[0]
    backward = corridors["B", "A"].lanes[0]
    # Adjacent lanes (D-22): axes one lane width apart, each on its right.
    assert forward.origin[1] == pytest.approx(-5.0)
    assert backward.origin[1] == pytest.approx(5.0)
    assert forward.capacity_reserved == 0.2


def test_each_corridor_carries_its_own_reserve() -> None:
    document = crossing()
    document["corridors"][1]["reserve"] = 0.5
    session = Session(parse_description(document))
    assert session.network.corridors["A", "B"].lanes[0].capacity_reserved == 0.2
    assert session.network.corridors["C", "D"].lanes[0].capacity_reserved == 0.5
    assert session.network.corridors["D", "C"].lanes[0].capacity_reserved == 0.5


def _with(path: list[Any], value: Any) -> dict[str, Any]:
    document = crossing()
    target: Any = document
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value
    return document


@pytest.mark.parametrize(
    ("document", "path"),
    [
        (_with(["extra"], 1), "extra"),
        (_with(["version"], 2), "version"),
        (_with(["aircraft", "wings"], 2), "aircraft.wings"),
        (_with(["aircraft", "radius"], -1.0), "aircraft.radius"),
        (_with(["droneports", "A"], [0.0]), "droneports.A"),
        (_with(["droneports", "A"], [0.0, "north"]), "droneports.A[1]"),
        (_with(["corridors", 0, "width"], -10.0), "corridors[0].width"),
        (_with(["corridors", 1, "reserve"], 1.0), "corridors[1].reserve"),
        (_with(["corridors", 1, "reserve"], -0.1), "corridors[1].reserve"),
        (_with(["corridors", 0, "colour"], "red"), "corridors[0].colour"),
        (_with(["corridors", 0, "between"], ["A", "Z"]), "corridors[0].between"),
        (_with(["corridors", 1, "between"], ["B", "A"]), "corridors[1].between"),
        (_with(["corridors", 0, "between"], ["A", "A"]), "corridors[0].between"),
        (
            _with(["corridors", 0, "operating_speed"], 25.0),
            "corridors[0].operating_speed",
        ),
        (
            _with(["corridors", 0, "operating_speed"], 2.0),
            "corridors[0].operating_speed",
        ),
        (_with(["corridors", 0, "fleet"], {"C": 1}), "corridors[0].fleet.C"),
        (_with(["corridors", 0, "fleet"], {"A": -1}), "corridors[0].fleet.A"),
        (_with(["corridors", 0, "fleet"], {"A": 1.5}), "corridors[0].fleet.A"),
        (_with(["demand"], {"interval": -1.0}), "demand.interval"),
        (_with(["demand"], {"every": 10.0}), "demand.every"),
        (_with(["corridors"], []), "corridors"),
    ],
)
def test_an_invalid_entry_is_rejected_with_its_path(
    document: dict[str, Any], path: str
) -> None:
    with pytest.raises(DescriptionError) as raised:
        Session(parse_description(document))
    assert raised.value.path == path


def test_a_missing_entry_is_rejected_with_its_path() -> None:
    document = one_corridor()
    del document["corridors"][0]["reserve"]
    with pytest.raises(DescriptionError) as raised:
        parse_description(document)
    assert raised.value.path == "corridors[0].reserve"
    assert raised.value.message == "missing"


def test_a_description_that_is_not_an_object_is_rejected() -> None:
    with pytest.raises(DescriptionError):
        parse_description([1, 2, 3])
