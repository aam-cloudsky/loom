"""The description of a network: the document a client sends to open a session.

Every value comes from the client: Loom fixes no lane width, reserve or fleet.
An unknown key or an invalid value is rejected with the path of the entry, in
the style of ``loom.config``.
"""

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

PROTOCOL_VERSION = 1
"""Version of the description, of the frames and of the stream messages."""

AIRCRAFT_KEYS = ("radius", "v_max", "a_max", "b_max", "j_max", "t_react")
CORRIDOR_KEYS = (
    "between",
    "width",
    "min_speed",
    "reserve",
    "operating_speed",
    "fleet",
)
TOP_KEYS = ("version", "aircraft", "droneports", "corridors", "demand")


class DescriptionError(ValueError):
    """An entry of the description is missing, unknown or invalid."""

    def __init__(self, path: str, message: str) -> None:
        super().__init__(f"{path}: {message}")
        self.path = path
        self.message = message


@dataclass(frozen=True)
class CorridorDescription:
    """A two-way corridor between two droneports, with its lane parameters.

    ``reserve`` is the capacity reserve of this corridor (one value for each
    corridor). ``fleet`` gives, for each end, the aircraft based there that
    fly this corridor.
    """

    a: str
    b: str
    width: float
    min_speed: float
    reserve: float
    operating_speed: float
    fleet: tuple[int, int]


@dataclass(frozen=True)
class NetworkDescription:
    aircraft: Mapping[str, float]
    droneports: Mapping[str, tuple[float, float, float]]
    corridors: tuple[CorridorDescription, ...]
    demand_interval: float
    """Simulated seconds between two releases on each directed leg; 0 is none."""


def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping) or not all(isinstance(k, str) for k in value):
        raise DescriptionError(path, "must be an object")
    return value


def _reject_unknown(
    value: Mapping[str, Any], known: tuple[str, ...], path: str
) -> None:
    for key in value:
        if key not in known:
            raise DescriptionError(f"{path}.{key}" if path else key, "unknown key")


def _number(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise DescriptionError(path, "must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise DescriptionError(path, "must be finite")
    return number


def _positive(value: Any, path: str) -> float:
    number = _number(value, path)
    if not number > 0.0:
        raise DescriptionError(path, f"must be > 0, got {number!r}")
    return number


def _required(value: Mapping[str, Any], key: str, path: str) -> Any:
    if key not in value:
        raise DescriptionError(f"{path}.{key}" if path else key, "missing")
    return value[key]


def _aircraft(value: Any) -> dict[str, float]:
    spec = _mapping(value, "aircraft")
    _reject_unknown(spec, AIRCRAFT_KEYS, "aircraft")
    return {
        key: _positive(_required(spec, key, "aircraft"), f"aircraft.{key}")
        for key in AIRCRAFT_KEYS
    }


def _droneports(value: Any) -> dict[str, tuple[float, float, float]]:
    ports = _mapping(value, "droneports")
    if len(ports) < 2:
        raise DescriptionError("droneports", "at least two droneports are needed")
    parsed: dict[str, tuple[float, float, float]] = {}
    for name, point in ports.items():
        path = f"droneports.{name}"
        if not name or ">" in name or "#" in name or ":" in name:
            raise DescriptionError(
                path, "a name must be non-empty and hold none of '>', '#', ':'"
            )
        if not isinstance(point, list | tuple) or len(point) not in (2, 3):
            raise DescriptionError(path, "must be [x, y] or [x, y, z] in meters")
        coordinates = [_number(c, f"{path}[{i}]") for i, c in enumerate(point)]
        if len(coordinates) == 2:
            coordinates.append(0.0)
        parsed[name] = (coordinates[0], coordinates[1], coordinates[2])
    return parsed


def _fleet(value: Any, ends: tuple[str, str], path: str) -> tuple[int, int]:
    fleet = _mapping(value, path)
    _reject_unknown(fleet, ends, path)
    counts = []
    for end in ends:
        count = fleet.get(end, 0)
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            raise DescriptionError(f"{path}.{end}", "must be an integer >= 0")
        counts.append(count)
    return counts[0], counts[1]


def _corridors(
    value: Any, ports: Mapping[str, tuple[float, float, float]], v_max: float
) -> tuple[CorridorDescription, ...]:
    if not isinstance(value, list | tuple) or not value:
        raise DescriptionError("corridors", "must be a non-empty list")
    seen: set[frozenset[str]] = set()
    parsed = []
    for index, entry in enumerate(value):
        path = f"corridors[{index}]"
        spec = _mapping(entry, path)
        _reject_unknown(spec, CORRIDOR_KEYS, path)
        between = _required(spec, "between", path)
        if (
            not isinstance(between, list | tuple)
            or len(between) != 2
            or not all(isinstance(end, str) for end in between)
        ):
            raise DescriptionError(f"{path}.between", "must be two droneport names")
        a, b = between
        for end in (a, b):
            if end not in ports:
                raise DescriptionError(f"{path}.between", f"unknown droneport {end!r}")
        if a == b:
            raise DescriptionError(f"{path}.between", "the two ends must differ")
        if ports[a] == ports[b]:
            raise DescriptionError(
                f"{path}.between", "the two droneports are at the same point"
            )
        pair = frozenset((a, b))
        if pair in seen:
            raise DescriptionError(
                f"{path}.between", f"duplicate corridor between {a!r} and {b!r}"
            )
        seen.add(pair)
        min_speed = _positive(_required(spec, "min_speed", path), f"{path}.min_speed")
        operating_speed = _positive(
            _required(spec, "operating_speed", path), f"{path}.operating_speed"
        )
        if operating_speed < min_speed:
            raise DescriptionError(f"{path}.operating_speed", "must be >= min_speed")
        if operating_speed > v_max:
            raise DescriptionError(
                f"{path}.operating_speed", "must be <= aircraft.v_max"
            )
        reserve = _number(_required(spec, "reserve", path), f"{path}.reserve")
        if not 0.0 <= reserve < 1.0:
            raise DescriptionError(
                f"{path}.reserve", f"must be in [0, 1), got {reserve!r}"
            )
        parsed.append(
            CorridorDescription(
                a=a,
                b=b,
                width=_positive(_required(spec, "width", path), f"{path}.width"),
                min_speed=min_speed,
                reserve=reserve,
                operating_speed=operating_speed,
                fleet=_fleet(spec.get("fleet", {}), (a, b), f"{path}.fleet"),
            )
        )
    return tuple(parsed)


def _demand(value: Any) -> float:
    if value is None:
        return 0.0
    demand = _mapping(value, "demand")
    _reject_unknown(demand, ("interval",), "demand")
    interval = _number(demand.get("interval", 0.0), "demand.interval")
    if interval < 0.0:
        raise DescriptionError("demand.interval", f"must be >= 0, got {interval!r}")
    return interval


def parse_description(document: Any) -> NetworkDescription:
    """Validate a description and return it; raise ``DescriptionError`` on any fault."""

    top = _mapping(document, "description")
    _reject_unknown(top, TOP_KEYS, "")
    version = _required(top, "version", "")
    if version != PROTOCOL_VERSION:
        raise DescriptionError(
            "version", f"this service speaks version {PROTOCOL_VERSION}"
        )
    aircraft = _aircraft(_required(top, "aircraft", ""))
    ports = _droneports(_required(top, "droneports", ""))
    corridors = _corridors(_required(top, "corridors", ""), ports, aircraft["v_max"])
    return NetworkDescription(
        aircraft=aircraft,
        droneports=ports,
        corridors=corridors,
        demand_interval=_demand(top.get("demand")),
    )
