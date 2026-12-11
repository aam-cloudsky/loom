"""Descriptions shared by the tests of the service."""

import copy
from typing import Any

from helpers import A_MAX

AIRCRAFT = {
    "radius": 2.08,
    "v_max": 20.0,
    "a_max": A_MAX,
    "b_max": A_MAX,
    "j_max": 20.0,
    "t_react": 1.0,
}


def corridor(a: str, b: str, fleet: dict[str, int] | None = None) -> dict[str, Any]:
    """Fixture lane values: verification inputs, not study values."""

    return {
        "between": [a, b],
        "width": 10.0,
        "min_speed": 5.0,
        "reserve": 0.2,
        "operating_speed": 15.0,
        "fleet": dict(fleet or {}),
    }


def one_corridor(fleet: dict[str, int] | None = None) -> dict[str, Any]:
    """The hand example: A to B, 300 m, cruise 15 m/s."""

    return {
        "version": 1,
        "aircraft": copy.deepcopy(AIRCRAFT),
        "droneports": {"A": [0.0, 0.0], "B": [300.0, 0.0]},
        "corridors": [corridor("A", "B", {"A": 1} if fleet is None else fleet)],
    }


def crossing(fleet: int = 2, interval: float = 0.0) -> dict[str, Any]:
    """AB east and CD north, 240 m each, crossing at their midpoints (D4b)."""

    document: dict[str, Any] = {
        "version": 1,
        "aircraft": copy.deepcopy(AIRCRAFT),
        "droneports": {
            "A": [0.0, 0.0],
            "B": [240.0, 0.0],
            "C": [120.0, -120.0],
            "D": [120.0, 120.0],
        },
        "corridors": [
            corridor("A", "B", {"A": fleet, "B": fleet}),
            corridor("C", "D", {"C": fleet, "D": fleet}),
        ],
    }
    if interval:
        document["demand"] = {"interval": interval}
    return document
