"""Simulation: time stepping of the active entities.

The simulation advances the physical and reference states of the active
entities according to the configured time-stepping scheme. It never decides
existence, missions or removal; those are Scenario operations.

One decision interval (architecture section 8):

1. complete missions whose aircraft have arrived (s >= L);
2. apply the caller's dispatch policy (start missions, activate aircraft);
3. decide: every active aircraft's pilot computes its held command from one
   snapshot;
4. physics substeps, commands held: advance all active aircraft from one
   snapshot, then advance the references of every lane (sequential
   coupling: references see aircraft at t + h).
"""

import math
from collections.abc import Callable
from dataclasses import dataclass, field

from loom.models.corridor import Corridor
from loom.models.mission import Mission, Missions
from loom.models.quantities import Time
from loom.models.registry import AircraftRegistry
from loom.nodes.aircraft_motion import flow as aircraft_motion
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.nodes.piloting import flow as piloting
from loom.nodes.reference_motion import flow as reference_motion
from loom.simulation.invariants import check_invariants
from loom.simulation.scenario import complete_arrived

RATIO_TOLERANCE = 1e-9


@dataclass(frozen=True)
class SimulationConfig:
    """Explicit time-stepping configuration (FR-T1)."""

    decision_dt: float = 1.0 / 15.0
    physics_dt: float = 1.0 / 240.0
    check_invariants: bool = False

    def __post_init__(self) -> None:
        if self.physics_dt <= 0.0 or self.decision_dt <= 0.0:
            raise ValueError("decision_dt and physics_dt must be positive")

        ratio = self.decision_dt / self.physics_dt
        substeps = round(ratio)

        if substeps < 1 or not math.isclose(
            ratio, substeps, rel_tol=RATIO_TOLERANCE, abs_tol=0.0
        ):
            raise ValueError(
                "decision_dt must be an integer multiple of physics_dt; "
                f"got ratio {ratio!r}"
            )

    @property
    def substeps(self) -> int:
        """Return the number of physics steps per decision period."""

        return round(self.decision_dt / self.physics_dt)


@dataclass
class Simulation:
    """Active entities and the clock of one simulation run."""

    corridors: list[Corridor]
    config: SimulationConfig = field(default_factory=SimulationConfig)
    registry: AircraftRegistry = field(default_factory=AircraftRegistry)
    missions: Missions = field(default_factory=dict)
    physics_steps: int = 0
    decisions: int = 0

    @property
    def time(self) -> float:
        """Return the simulation time in seconds (independent of wall clock)."""

        return self.physics_steps * self.config.physics_dt

    def step(self) -> None:
        """Advance one decision period of physics with held commands."""

        dt = Time(self.config.physics_dt)

        for _ in range(self.config.substeps):
            active = self.registry.active()
            aircraft_motion.advance(active, dt)

            for corridor in self.corridors:
                for lane in corridor.lanes:
                    reference_motion.advance(lane, (), dt)

            self.physics_steps += 1


DispatchPolicy = Callable[[Simulation], None]


def decision_interval(
    simulation: Simulation,
    dispatch: DispatchPolicy | None = None,
) -> list[Mission]:
    """Run one decision interval; return the missions completed in it."""

    completed = complete_arrived(simulation.registry, simulation.missions)

    if dispatch is not None:
        dispatch(simulation)

    if simulation.config.check_invariants:
        check_invariants(simulation.registry, simulation.missions, simulation.corridors)

    active = simulation.registry.active()
    piloting.decide(active, simulation.missions, Neighborhood(active))
    simulation.decisions += 1

    simulation.step()

    return completed


def run(
    simulation: Simulation,
    duration: float,
    dispatch: DispatchPolicy | None = None,
    on_interval: Callable[[Simulation], None] | None = None,
) -> list[Mission]:
    """Run decision intervals until ``duration`` seconds of simulation time."""

    completed: list[Mission] = []
    intervals = round(duration / simulation.config.decision_dt)

    for _ in range(intervals):
        completed += decision_interval(simulation, dispatch)

        if on_interval is not None:
            on_interval(simulation)

    return completed

