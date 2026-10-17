"""X1 world: one compliant aircraft follows its reference along one corridor.

The world and the experiment settings come from ``x1.yaml`` (or any file
passed with ``--config``). Built only with Loom's public API, as an external
experiment repository would.
"""

from __future__ import annotations

import dataclasses
from pathlib import Path
from typing import Any

import loom

DEFAULT_CONFIG = Path(__file__).resolve().parent / "x1.yaml"


def load(path: str | Path | None = None) -> loom.LoadedConfig:
    """Load the X1 configuration (world + experiment section)."""

    return loom.config.load(DEFAULT_CONFIG if path is None else path)


def experiment(config: loom.LoadedConfig) -> dict[str, Any]:
    section = config.sections.get("experiment")
    if not isinstance(section, dict):
        raise loom.ConfigError("config: missing section 'experiment'")
    return section


def build(
    config: loom.LoadedConfig, physics_dt: float | None = None
) -> tuple[loom.Simulation, loom.Mission]:
    """Return the X1 simulation and the mission of its single aircraft.

    Dispatch policy: one aircraft, dispatched at t = 0 at the corridor origin
    at the lane minimum speed v_min (takeoff abstracted; the corridor model).
    ``physics_dt`` overrides the configured physics step (sensitivity runs).
    """

    world = config.world
    if physics_dt is not None:
        settings = dataclasses.replace(world.simulation, physics_dt=physics_dt)
        world = dataclasses.replace(world, simulation=settings)
    sim, corridors = loom.build_simulation(world)
    settings_exp = experiment(config)
    plane = loom.make_aircraft(
        world, settings_exp["aircraft_type"], settings_exp["aircraft_id"]
    )
    mission = loom.start_mission(
        sim.registry, sim.missions, plane, corridors[settings_exp["corridor"]]
    )
    return sim, mission
