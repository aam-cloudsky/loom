"""World configuration files (YAML).

Loom reads the ``world`` section of a configuration file: time stepping,
corridors with their lanes, and aircraft types. Every other top-level section
(for example ``experiment``) belongs to the code using Loom and is returned
untouched: Loom provides mechanisms, consumers choose policies.

Example::

    world:
      simulation:
        decision_dt: 1/15        # numbers or exact fractions "a/b"
        physics_dt: 1/240
        check_invariants: true
        reference_update: semi_implicit_euler   # or: ballistic
      aircraft_types:
        uav:
          radius: 2.08           # m
          v_max: 20.0            # m/s
          a_max: 5.6618720173484425
          b_max: 5.6618720173484425
          j_max: 20.0            # m/s^3
          t_react: 1.0           # s
          pilot: compliant
      corridors:
        main:
          origin: [0, 0, 0]
          destination: [2000, 0, 0]
          lanes:
            - width: 50.0
              min_speed: 5.0
              cruise_speed: 15.0  # optional; omitted = no cruise cap
              capacity_reserved: 0.2

Validation is strict: unknown keys, missing keys and invalid values raise
``ConfigError`` with the path of the offending entry (for example
``world.corridors.main.lanes[0].width``).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from fractions import Fraction
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from loom.models.aircraft import Aircraft
from loom.models.corridor import Corridor
from loom.models.formation import Formation
from loom.models.lane import NO_CRUISE_CAP, Lane
from loom.models.pilot.base import Pilot
from loom.models.pilot.compliant import CompliantPilot
from loom.models.quantities import Acceleration, Position, Speed, Velocity
from loom.simulation.simulation import Simulation, SimulationConfig

PILOTS: dict[str, Callable[[], Pilot]] = {"compliant": CompliantPilot}
"""Pilots that a configuration file can name. Other pilots are passed in code."""


class ConfigError(ValueError):
    """Raised when a configuration file is invalid."""


@dataclass(frozen=True)
class AircraftType:
    """Physical parameters shared by aircraft of one type."""

    radius: float
    v_max: float
    a_max: float
    b_max: float
    j_max: float
    t_react: float
    pilot: str = "compliant"


@dataclass(frozen=True)
class LaneConfig:
    width: float
    min_speed: float
    capacity_reserved: float
    cruise_speed: float | None = None
    origin: tuple[float, ...] | None = None  # default: the corridor origin
    destination: tuple[float, ...] | None = None  # default: the corridor destination


@dataclass(frozen=True)
class CorridorConfig:
    origin: tuple[float, ...]
    destination: tuple[float, ...]
    lanes: tuple[LaneConfig, ...]


@dataclass(frozen=True)
class WorldConfig:
    """Validated ``world`` section of a configuration file."""

    simulation: SimulationConfig
    aircraft_types: Mapping[str, AircraftType]
    corridors: Mapping[str, CorridorConfig]


@dataclass(frozen=True)
class LoadedConfig:
    """A configuration file: Loom's world plus the consumer's other sections."""

    world: WorldConfig
    sections: Mapping[str, Any] = field(default_factory=dict)
    path: Path | None = None


# --------------------------------------------------------------------- reading


def load(path: str | Path) -> LoadedConfig:
    """Read and validate a YAML configuration file."""

    file = Path(path)
    try:
        data = yaml.safe_load(file.read_text())
    except yaml.YAMLError as error:
        raise ConfigError(f"{file}: invalid YAML: {error}") from error
    loaded = from_mapping(data)
    return LoadedConfig(world=loaded.world, sections=loaded.sections, path=file)


def from_mapping(data: object) -> LoadedConfig:
    """Validate an already parsed configuration (a mapping with ``world``)."""

    root = _mapping(data, "config")
    if "world" not in root:
        raise ConfigError("config: missing section 'world'")
    sections = {key: value for key, value in root.items() if key != "world"}
    return LoadedConfig(world=_world(root["world"], "world"), sections=sections)


def _world(data: object, path: str) -> WorldConfig:
    world = _mapping(data, path)
    _keys(world, path, required={"simulation", "aircraft_types", "corridors"})
    return WorldConfig(
        simulation=_simulation(world["simulation"], f"{path}.simulation"),
        aircraft_types={
            str(name): _aircraft_type(spec, f"{path}.aircraft_types.{name}")
            for name, spec in _mapping(
                world["aircraft_types"], f"{path}.aircraft_types"
            ).items()
        },
        corridors={
            str(name): _corridor(spec, f"{path}.corridors.{name}")
            for name, spec in _mapping(world["corridors"], f"{path}.corridors").items()
        },
    )


def _simulation(data: object, path: str) -> SimulationConfig:
    sim = _mapping(data, path)
    _keys(
        sim,
        path,
        required={"decision_dt", "physics_dt"},
        optional={"check_invariants", "reference_update", "detect_overlaps"},
    )
    check = sim.get("check_invariants", False)
    if not isinstance(check, bool):
        raise ConfigError(f"{path}.check_invariants: expected true or false")
    try:
        return SimulationConfig(
            decision_dt=_number(
                sim["decision_dt"], f"{path}.decision_dt", positive=True
            ),
            physics_dt=_number(sim["physics_dt"], f"{path}.physics_dt", positive=True),
            check_invariants=check,
            reference_update=str(sim.get("reference_update", "semi_implicit_euler")),
            detect_overlaps=_flag(sim, "detect_overlaps", path),
        )
    except ValueError as error:
        if isinstance(error, ConfigError):
            raise
        raise ConfigError(f"{path}: {error}") from error


def _flag(data: Mapping[str, Any], key: str, path: str) -> bool:
    value = data.get(key, False)
    if not isinstance(value, bool):
        raise ConfigError(f"{path}.{key}: expected true or false")
    return value


def _aircraft_type(data: object, path: str) -> AircraftType:
    spec = _mapping(data, path)
    numbers = ("radius", "v_max", "a_max", "b_max", "j_max", "t_react")
    _keys(spec, path, required=set(numbers), optional={"pilot"})
    pilot = spec.get("pilot", "compliant")
    if pilot not in PILOTS:
        raise ConfigError(
            f"{path}.pilot: unknown pilot {pilot!r}; known: {sorted(PILOTS)}"
        )
    values = {
        key: _number(spec[key], f"{path}.{key}", positive=key != "t_react")
        for key in numbers
    }
    if values["t_react"] < 0.0:
        raise ConfigError(f"{path}.t_react: must be >= 0")
    return AircraftType(pilot=str(pilot), **values)


def _corridor(data: object, path: str) -> CorridorConfig:
    spec = _mapping(data, path)
    _keys(spec, path, required={"origin", "destination", "lanes"})
    lanes = spec["lanes"]
    if not isinstance(lanes, list) or not lanes:
        raise ConfigError(f"{path}.lanes: expected a non-empty list")
    return CorridorConfig(
        origin=_vector(spec["origin"], f"{path}.origin"),
        destination=_vector(spec["destination"], f"{path}.destination"),
        lanes=tuple(
            _lane(lane, f"{path}.lanes[{index}]") for index, lane in enumerate(lanes)
        ),
    )


def _lane(data: object, path: str) -> LaneConfig:
    spec = _mapping(data, path)
    _keys(
        spec,
        path,
        required={"width", "min_speed", "capacity_reserved"},
        optional={"cruise_speed", "origin", "destination"},
    )
    cruise = spec.get("cruise_speed")
    return LaneConfig(
        width=_number(spec["width"], f"{path}.width", positive=True),
        min_speed=_number(spec["min_speed"], f"{path}.min_speed"),
        capacity_reserved=_number(
            spec["capacity_reserved"], f"{path}.capacity_reserved"
        ),
        cruise_speed=None
        if cruise is None
        else _number(cruise, f"{path}.cruise_speed"),
        origin=None
        if "origin" not in spec
        else _vector(spec["origin"], f"{path}.origin"),
        destination=(
            None
            if "destination" not in spec
            else _vector(spec["destination"], f"{path}.destination")
        ),
    )


def _mapping(data: object, path: str) -> dict[str, Any]:
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: expected a mapping")
    return data


def _keys(
    data: Mapping[str, Any],
    path: str,
    required: set[str],
    optional: frozenset[str] | set[str] = frozenset(),
) -> None:
    missing = required - data.keys()
    unknown = data.keys() - required - optional
    if missing:
        raise ConfigError(f"{path}: missing {sorted(missing)}")
    if unknown:
        raise ConfigError(f"{path}: unknown {sorted(unknown)}")


def _number(value: object, path: str, positive: bool = False) -> float:
    """Return a float from a number or an exact fraction string "a/b"."""

    if isinstance(value, bool):
        raise ConfigError(f"{path}: expected a number, got {value!r}")
    try:
        if isinstance(value, str):
            number = float(Fraction(value.replace(" ", "")))
        elif isinstance(value, int | float):
            number = float(value)
        else:
            raise TypeError
    except (TypeError, ValueError, ZeroDivisionError) as error:
        raise ConfigError(
            f"{path}: expected a number or 'a/b', got {value!r}"
        ) from error
    if not np.isfinite(number):
        raise ConfigError(f"{path}: must be finite")
    if positive and number <= 0.0:
        raise ConfigError(f"{path}: must be > 0")
    return number


def parse_number(value: object, path: str = "value") -> float:
    """Parse a number or an exact fraction string "a/b" (public helper)."""

    return _number(value, path)


def _vector(value: object, path: str) -> tuple[float, ...]:
    if not isinstance(value, list) or len(value) not in (2, 3):
        raise ConfigError(f"{path}: expected a list of 2 or 3 numbers")
    return tuple(_number(item, f"{path}[{index}]") for index, item in enumerate(value))


# -------------------------------------------------------------------- building


def build_simulation(world: WorldConfig) -> tuple[Simulation, dict[str, Corridor]]:
    """Build an empty simulation (no aircraft) and its corridors by name."""

    corridors: dict[str, Corridor] = {}
    for name, spec in world.corridors.items():
        try:
            corridors[name] = _build_corridor(spec)
        except ValueError as error:
            raise ConfigError(f"world.corridors.{name}: {error}") from error
    return Simulation(
        corridors=list(corridors.values()), config=world.simulation
    ), corridors


def _build_corridor(spec: CorridorConfig) -> Corridor:
    origin = Position(np.array(spec.origin, dtype=float))
    destination = Position(np.array(spec.destination, dtype=float))
    lanes = [
        Lane(
            origin=Position(np.array(lane.origin or spec.origin, dtype=float)),
            destiny=Position(
                np.array(lane.destination or spec.destination, dtype=float)
            ),
            width=lane.width,
            min_speed=Speed(lane.min_speed),
            capacity_reserved=lane.capacity_reserved,
            formation=Formation(),
            cruise_speed=NO_CRUISE_CAP
            if lane.cruise_speed is None
            else Speed(lane.cruise_speed),
        )
        for lane in spec.lanes
    ]
    return Corridor(origin=origin, destination=destination, lanes=lanes)


def make_aircraft(
    world: WorldConfig,
    type_name: str,
    aircraft_id: str,
    pilot: Pilot | None = None,
    dimensions: int = 3,
) -> Aircraft:
    """Create an (inactive) aircraft of a configured type.

    ``pilot`` overrides the type's pilot (for example a non-compliant pilot
    written by the consumer). Position and velocity are set by ``activate``
    or ``start_mission``.
    """

    if type_name not in world.aircraft_types:
        raise ConfigError(
            f"unknown aircraft type {type_name!r}; "
            f"known: {sorted(world.aircraft_types)}"
        )
    spec = world.aircraft_types[type_name]
    return Aircraft(
        id=aircraft_id,
        pilot=PILOTS[spec.pilot]() if pilot is None else pilot,
        radius=spec.radius,
        v_max=spec.v_max,
        a_max=spec.a_max,
        b_max=spec.b_max,
        j_max=spec.j_max,
        position=Position(np.zeros(dimensions)),
        velocity=Velocity(np.zeros(dimensions)),
        acceleration=Acceleration(np.zeros(dimensions)),
        t_react=spec.t_react,
    )
