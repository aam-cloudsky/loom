"""World configuration files (loom.config)."""

import copy
import re
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import loom
from helpers import A_MAX, aircraft, simulation
from loom import ConfigError, config

X1_YAML = Path(__file__).resolve().parents[1] / "examples" / "x1" / "x1.yaml"

BASE: dict[str, Any] = {
    "world": {
        "simulation": {"decision_dt": "1/15", "physics_dt": "1/240"},
        "aircraft": {
            "radius": 2.08,
            "v_max": 20.0,
            "a_max": A_MAX,
            "b_max": A_MAX,
            "j_max": 20.0,
            "t_react": 1.0,
        },
        "corridors": {
            "main": {
                "origin": [0, 0, 0],
                "destination": [2000, 0, 0],
                "lanes": [
                    {
                        "width": 50.0,
                        "min_speed": 5.0,
                        "capacity_reserved": 0.2,
                    }
                ],
            }
        },
    },
    "experiment": {"anything": [1, 2, 3]},
}


def variant(**changes: Any) -> dict[str, Any]:
    """Return BASE with dotted-path changes (value None deletes the key)."""

    data = copy.deepcopy(BASE)
    for dotted, value in changes.items():
        *parents, last = dotted.split("__")
        node: Any = data
        for key in parents:
            node = node[int(key)] if key.isdigit() else node[key]
        if value is None:
            del node[last]
        else:
            node[last] = value
    return data


def test_fractions_are_exact_and_sections_pass_through() -> None:
    loaded = config.from_mapping(BASE)
    assert loaded.world.simulation.decision_dt == 1.0 / 15.0
    assert loaded.world.simulation.physics_dt == 1.0 / 240.0
    assert loaded.world.simulation.substeps == 16
    assert loaded.sections == {"experiment": {"anything": [1, 2, 3]}}


def test_x1_yaml_builds_the_same_world_as_code() -> None:
    loaded = config.load(X1_YAML)
    sim, corridors = loom.build_simulation(loaded.world)
    plane = loom.make_aircraft(loaded.world, "a")
    reference = aircraft("a")
    for name in ("radius", "v_max", "a_max", "b_max", "j_max", "t_react"):
        assert getattr(plane, name) == getattr(reference, name), name
    lane = corridors["main"].lanes[0]
    code_lane = simulation(cruise=derived_speed()).corridors[0].lanes[0]
    for name in (
        "width",
        "min_speed",
        "operating_speed",
        "capacity_reserved",
        "length",
    ):
        assert getattr(lane, name) == getattr(code_lane, name), name
    assert sim.config.check_invariants


def derived_speed() -> float:
    profile = loom.AircraftProfile.of(aircraft("probe"))
    return loom.lane_capacity(2000.0, 5.0, 0.2, profile).operating_speed


def test_operating_speed_is_derived_from_capacity_and_reserve() -> None:
    loaded = config.from_mapping(BASE)
    _, corridors = loom.build_simulation(loaded.world)
    lane = corridors["main"].lanes[0]
    capacity = lane.capacity(loaded.world.aircraft.profile)
    assert (capacity.max_aircraft, capacity.available_aircraft) == (175, 140)
    assert lane.operating_speed == capacity.operating_speed
    assert 5.0 < lane.operating_speed < 20.0


def trajectory(sim: loom.Simulation, plane: loom.Aircraft) -> np.ndarray:
    loom.start_mission(sim.registry, sim.missions, plane, sim.corridors[0])
    rows = []
    for _ in range(300):
        loom.decision_interval(sim)
        rows.append(np.concatenate([plane.position, plane.velocity]))
    return np.asarray(rows)


def test_configured_run_is_bit_identical_to_the_code_built_run() -> None:
    loaded = config.load(X1_YAML)
    sim, _ = loom.build_simulation(loaded.world)
    from_file = trajectory(sim, loom.make_aircraft(loaded.world, "a"))
    from_code = trajectory(simulation(cruise=derived_speed()), aircraft("a"))
    assert np.array_equal(from_file, from_code)


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"world__simulation__dt": 0.1}, "unknown"),
        ({"world__simulation__physics_dt": None}, "missing"),
        ({"world__simulation__physics_dt": "1/100"}, "integer multiple"),
        ({"world__simulation__physics_dt": "one/240"}, "a/b"),
        ({"world__simulation__check_invariants": "yes"}, "true or false"),
        ({"world__aircraft__v_max": -1.0}, "> 0"),
        ({"world__aircraft__v_max": True}, "number"),
        ({"world__aircraft__pilot": "reckless"}, "unknown pilot"),
        ({"world__corridors__main__lanes": []}, "non-empty"),
        ({"world__corridors__main__origin": [0, 0, 0, 0]}, "2 or 3"),
        ({"world__corridors__main__lanes__0__width": 0.0}, "> 0"),
        ({"world__corridors__main__lanes__0__colour": "red"}, "lanes[0]: unknown"),
    ],
)
def test_invalid_configurations_name_the_offending_entry(
    changes: dict[str, Any], message: str
) -> None:
    with pytest.raises(ConfigError, match=re.escape(message)):
        config.from_mapping(variant(**changes))


def test_geometry_errors_are_reported_when_building() -> None:
    loaded = config.from_mapping(
        variant(world__corridors__main__lanes__0__destination=[500, 0, 0])
    )
    with pytest.raises(ConfigError, match=r"world\.corridors\.main"):
        loom.build_simulation(loaded.world)


def test_missing_world_is_an_error() -> None:
    with pytest.raises(ConfigError, match="world"):
        config.from_mapping({"experiment": {}})


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        (
            {"world__corridors__main__lanes__0__capacity_reserved": 0.999},
            "no available",
        ),
        ({"world__corridors__main__destination": [10, 0, 0]}, "shorter than one slot"),
    ],
)
def test_lanes_without_capacity_are_errors(
    changes: dict[str, Any], message: str
) -> None:
    loaded = config.from_mapping(variant(**changes))
    with pytest.raises(ConfigError, match=message):
        loom.build_simulation(loaded.world)


def test_invalid_yaml_is_reported(tmp_path: Path) -> None:
    broken = tmp_path / "broken.yaml"
    broken.write_text("world: [unclosed\n")
    with pytest.raises(ConfigError, match="invalid YAML"):
        config.load(broken)


@pytest.mark.parametrize("min_speed", [0.0, -1.0])
def test_lane_min_speed_must_be_positive(min_speed: float) -> None:
    """I1 on the configuration path: reported at load, naming the field."""

    with pytest.raises(ConfigError, match=re.escape("lanes[0].min_speed")):
        config.from_mapping(
            variant(world__corridors__main__lanes__0__min_speed=min_speed)
        )


def test_lane_min_speed_zero_is_rejected_when_loading_a_file(tmp_path: Path) -> None:
    text = X1_YAML.read_text()
    assert text.count("min_speed: 5.0") == 1
    path = tmp_path / "zero.yaml"
    path.write_text(text.replace("min_speed: 5.0", "min_speed: 0"))
    with pytest.raises(ConfigError, match=re.escape("lanes[0].min_speed")):
        config.load(path)


def test_planning_deceleration_above_a_max_is_rejected() -> None:
    """I2 on the configuration path: the message names the field and values."""

    changes = {"world__aircraft__a_max": 4.25, "world__aircraft__b_max": 6.5}
    with pytest.raises(ConfigError) as error:
        config.from_mapping(variant(**changes))
    message = str(error.value)
    assert "aircraft.b_max" in message
    assert "6.5" in message
    assert "4.25" in message


@pytest.mark.parametrize("b_max", [4.25, 3.0])
def test_planning_deceleration_up_to_a_max_is_accepted(b_max: float) -> None:
    changes = {"world__aircraft__a_max": 4.25, "world__aircraft__b_max": b_max}
    loaded = config.from_mapping(variant(**changes))
    assert loaded.world.aircraft.b_max == b_max
