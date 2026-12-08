"""Loom: simulation framework for aircraft traffic in structured corridors.

Loom is the domain and world engine: experiments and applications build and
simulate the world through this public API. Loom provides mechanisms
(physics, missions, the step order); the code using Loom chooses policies
(which aircraft, what demand, when to dispatch, when to stop).
"""

from loom import config
from loom.config import (
    ConfigError,
    LoadedConfig,
    WorldConfig,
    build_simulation,
    make_aircraft,
)
from loom.metrics import TrafficRecorder, flight_key
from loom.models.aircraft import Aircraft, AircraftId
from loom.models.corridor import Corridor, two_way_corridors
from loom.models.crossing import Crossing
from loom.models.formation import Formation
from loom.models.lane import NO_SPEED_CAP, Lane
from loom.models.mission import (
    Mission,
    Missions,
    lane_of,
    reference_of,
    tracking_error,
)
from loom.models.pilot.base import Pilot
from loom.models.pilot.compliant import CompliantPilot
from loom.models.pilot.null import NullPilot
from loom.models.quantities import Acceleration, Position, Speed, Time, Velocity
from loom.models.reference_particle import ReferenceParticle
from loom.models.registry import AircraftRegistry
from loom.models.separation import (
    AircraftProfile,
    LaneCapacity,
    lane_capacity,
    slot,
    speed_for_slot,
)
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.simulation.admission import (
    AdmissionRecord,
    OriginQueue,
    admission_spacing,
    admit,
    entry_clear,
    lane_has_capacity,
    lane_occupancy,
)
from loom.simulation.invariants import InvariantViolation, check_invariants
from loom.simulation.obstacles import lane_obstacles, occupies
from loom.simulation.scenario import (
    activate,
    complete_arrived,
    complete_mission,
    deactivate,
    lose,
    start_mission,
)
from loom.simulation.simulation import (
    Collision,
    DispatchPolicy,
    FloorIntrusion,
    Observer,
    Overlap,
    Simulation,
    SimulationConfig,
    decision_interval,
    run,
)
from loom.simulation.state import restore, snapshot

__all__ = [
    "NO_SPEED_CAP",
    "Acceleration",
    "AdmissionRecord",
    "Aircraft",
    "AircraftId",
    "AircraftProfile",
    "AircraftRegistry",
    "Collision",
    "CompliantPilot",
    "ConfigError",
    "Corridor",
    "Crossing",
    "DispatchPolicy",
    "FloorIntrusion",
    "Formation",
    "InvariantViolation",
    "Lane",
    "LaneCapacity",
    "LoadedConfig",
    "Mission",
    "Missions",
    "Neighborhood",
    "NullPilot",
    "Observer",
    "OriginQueue",
    "Overlap",
    "Pilot",
    "Position",
    "ReferenceParticle",
    "Simulation",
    "SimulationConfig",
    "Speed",
    "Time",
    "TrafficRecorder",
    "Velocity",
    "WorldConfig",
    "activate",
    "admission_spacing",
    "admit",
    "build_simulation",
    "check_invariants",
    "complete_arrived",
    "complete_mission",
    "config",
    "deactivate",
    "decision_interval",
    "entry_clear",
    "flight_key",
    "lane_capacity",
    "lane_has_capacity",
    "lane_obstacles",
    "lane_occupancy",
    "lane_of",
    "lose",
    "make_aircraft",
    "occupies",
    "reference_of",
    "restore",
    "run",
    "slot",
    "snapshot",
    "speed_for_slot",
    "start_mission",
    "tracking_error",
    "two_way_corridors",
]
