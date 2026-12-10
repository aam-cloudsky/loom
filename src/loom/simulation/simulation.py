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
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import cKDTree  # type: ignore

from loom.models.aircraft import Aircraft
from loom.models.corridor import Corridor
from loom.models.mission import Mission, Missions
from loom.models.quantities import Time
from loom.models.registry import AircraftRegistry
from loom.nodes.aircraft_motion import flow as aircraft_motion
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.nodes.piloting import flow as piloting
from loom.nodes.reference_motion import flow as reference_motion
from loom.nodes.reference_motion.lane_dynamics import (
    REFERENCE_UPDATES,
    SEMI_IMPLICIT_EULER,
    Intrusion,
)
from loom.simulation.invariants import check_invariants
from loom.simulation.obstacles import ObstacleIndex, all_formation_members
from loom.simulation.scenario import complete_arrived, lose

RATIO_TOLERANCE = 1e-9
SMALL_CONTACT_SET = 16
ENGINES = ("python", "rust")
"""Up to this many active aircraft, contacts are checked over all pairs."""


@dataclass(frozen=True)
class SimulationConfig:
    """Explicit time-stepping configuration (FR-T1)."""

    decision_dt: float = 1.0 / 15.0
    physics_dt: float = 1.0 / 60.0
    check_invariants: bool = False
    reference_update: str = SEMI_IMPLICIT_EULER
    detect_overlaps: bool = False
    landing: bool = True
    """Absorb an aircraft at the physics step it lands (D-25): when it has flown
    the whole corridor (s >= L) or its centre is within one aircraft size (2r)
    of the destination point. False keeps completion at the decision boundary only."""
    engine: str = "python"
    """Engine of the physics phase (D-27): ``python`` (the reference) or ``rust``
    (the extension ``loom_kernel``, same equations). ``rust`` falls back to the
    Python engine when ``detect_overlaps`` is set."""

    def __post_init__(self) -> None:
        if self.engine not in ENGINES:
            raise ValueError(f"engine must be one of {ENGINES}; got {self.engine!r}")

        if self.reference_update not in REFERENCE_UPDATES:
            raise ValueError(
                f"reference_update must be one of {REFERENCE_UPDATES}; "
                f"got {self.reference_update!r}"
            )

        if not (math.isfinite(self.physics_dt) and math.isfinite(self.decision_dt)):
            raise ValueError("decision_dt and physics_dt must be finite")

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


@dataclass(frozen=True)
class Collision:
    """Onset of contact between two active aircraft (COL-LOSS).

    Contact is a surface clearance below zero. One record per pair and
    episode, at the physics step where it starts. Both aircraft are removed
    from the flight at the next decision boundary.
    """

    time: float
    first: str
    second: str
    clearance: float


@dataclass(frozen=True)
class Overlap:
    """Body overlap between two active aircraft (FR-W5; detect only)."""

    time: float
    first: str
    second: str
    clearance: float


@dataclass(frozen=True)
class FloorIntrusion:
    """Onset of a floor intrusion (detect only; decisions F3 and A2).

    The reference of ``aircraft`` is, or would have been, inside the floor of
    ``leader``: the aircraft whose reference leads it, or any lane obstacle
    with -(r_i + r_k) < g < slot(v_min) (ahead within the floor, level, or
    behind with the bodies overlapping along the axis; the field keeps the
    name ``leader``). Typically an obstacle appearing closer than the floor.
    When the object is the leader the reference stops at the floor or stays
    where it is; otherwise it keeps moving. The run continues. ``gap`` is the
    centre gap the unconstrained update would have reached; ``floor`` is
    slot(v_min). One event per onset and pair (not per step).
    """

    time: float
    aircraft: str
    leader: str
    gap: float
    floor: float


@dataclass(eq=False)
class Simulation:
    """Active entities and the clock of one simulation run.

    Corridors and lanes must be distinct objects (each lane is advanced
    exactly once per physics step). Advance the run only through
    ``decision_interval`` or ``run``; ``step`` is the physics phase alone.
    """

    corridors: list[Corridor]
    config: SimulationConfig = field(default_factory=SimulationConfig)
    registry: AircraftRegistry = field(default_factory=AircraftRegistry)
    missions: Missions = field(default_factory=dict)
    physics_steps: int = 0
    decisions: int = 0
    overlaps: list[Overlap] = field(default_factory=list)
    floor_intrusions: list[FloorIntrusion] = field(default_factory=list)
    collisions: list[Collision] = field(default_factory=list)
    _intruding: set[tuple[str, str]] = field(default_factory=set, repr=False)
    _touching: set[tuple[str, str]] = field(default_factory=set, repr=False)
    _doomed: set[str] = field(default_factory=set, repr=False)
    _landed: set[str] = field(default_factory=set, repr=False)

    def __post_init__(self) -> None:
        lanes = [lane for corridor in self.corridors for lane in corridor.lanes]

        if len({id(corridor) for corridor in self.corridors}) != len(self.corridors):
            raise ValueError("A corridor is listed more than once")

        if len({id(lane) for lane in lanes}) != len(lanes):
            raise ValueError("A lane belongs to more than one corridor entry")

    def state(self) -> bytes:
        """This simulation alone, serialized (``loom.snapshot``).

        Objects that share references with the simulation (queues, recorders,
        processes) must be saved together with it: use ``loom.snapshot``.
        """

        from loom.simulation.state import snapshot

        return snapshot(self)

    @classmethod
    def from_state(cls, data: bytes) -> "Simulation":
        """Rebuild a simulation saved by ``state``."""

        from loom.simulation.state import restore

        objects = restore(data)
        if len(objects) != 1 or not isinstance(objects[0], cls):
            raise TypeError("the snapshot does not hold a single Simulation")
        simulation: Simulation = objects[0]
        return simulation

    @property
    def time(self) -> float:
        """Return the simulation time in seconds (independent of wall clock)."""

        return self.physics_steps * self.config.physics_dt

    def step(self, on_physics_step: "Observer | None" = None) -> None:
        """Advance one decision period of physics with held commands.

        This is only the physics phase of a decision interval: it does not
        complete missions or recompute commands. Use ``decision_interval``.
        ``on_physics_step`` (observation only) is called after every
        physics step.
        """

        if self.config.engine == "rust" and not self.config.detect_overlaps:
            from loom.simulation import kernel

            kernel.step(self, on_physics_step)
            return

        dt = Time(self.config.physics_dt)
        lanes = [lane for corridor in self.corridors for lane in corridor.lanes]
        # Membership changes only at decision boundaries: compute it once.
        owners = {
            id(mission.reference): aircraft_id
            for aircraft_id, mission in self.missions.items()
        }
        members = all_formation_members(lanes, owners)

        for _ in range(self.config.substeps):
            active = self.registry.active()
            aircraft_motion.advance(active, dt)
            if self.config.landing and self._land(active):
                active = self.registry.active()

            if self.config.detect_overlaps:
                self._record_overlaps(active, (self.physics_steps + 1) * dt)
            self._detect_contacts(active, (self.physics_steps + 1) * dt)

            # Sequential coupling: references see aircraft at t + h, and the
            # obstacles of each lane are derived from that state (FR-S5).
            intrusions = []
            index = ObstacleIndex(active)
            for lane in lanes:
                obstacles = index.obstacles(lane, members[id(lane)])
                intrusions += reference_motion.advance(
                    lane, obstacles, dt, self.config.reference_update
                )

            self.physics_steps += 1
            self._record_intrusions(intrusions, owners)

            if on_physics_step is not None:
                on_physics_step(self)

    def _record_intrusions(
        self, intrusions: list[Intrusion], owners: dict[int, str]
    ) -> None:
        """Record the onset of every floor intrusion (detect only)."""

        current: dict[tuple[str, str], Intrusion] = {}
        for intrusion in intrusions:
            owner = owners.get(id(intrusion.particle), "?")
            leader = intrusion.leader
            leader_id = (
                leader.id
                if isinstance(leader, Aircraft)
                else owners.get(id(leader), "?")
            )
            current[(owner, leader_id)] = intrusion
        # Onsets of one physics step in id order, as collisions: the record does not
        # depend on set iteration order (PYTHONHASHSEED).
        for pair in sorted(current.keys() - self._intruding):
            intrusion = current[pair]
            self.floor_intrusions.append(
                FloorIntrusion(
                    self.time, pair[0], pair[1], intrusion.gap, intrusion.floor
                )
            )
        self._intruding = set(current)

    def _detect_contacts(self, active: list[Aircraft], time: float) -> None:
        """Record the onset of every contact and mark both aircraft (COL-LOSS).

        Aircraft already marked stay in the flight until the next decision
        boundary, where ``remove_lost`` takes them out.
        """

        if len(active) < 2:
            self._touching = set()
            return
        touching: set[tuple[str, str]] = set()
        clearances: dict[tuple[str, str], float] = {}
        candidates: Iterable[tuple[int, int]]
        if len(active) <= SMALL_CONTACT_SET:
            # Few aircraft: every pair, with no array or tree to build.
            candidates = (
                (i, j) for i in range(len(active)) for j in range(i + 1, len(active))
            )
        else:
            positions = np.array([aircraft.position for aircraft in active])
            reach = 2.0 * max(aircraft.radius for aircraft in active)
            candidates = cKDTree(positions).query_pairs(reach)
        for i, j in candidates:
            first, second = active[i], active[j]
            gap = first.position - second.position
            reach_ij = first.radius + second.radius
            distance_sq = float(gap @ gap)
            if distance_sq >= reach_ij * reach_ij:
                continue
            clearance = math.sqrt(distance_sq) - reach_ij
            pair = (min(first.id, second.id), max(first.id, second.id))
            touching.add(pair)
            clearances[pair] = clearance
        for pair in sorted(touching - self._touching):
            self.collisions.append(Collision(time, pair[0], pair[1], clearances[pair]))
            self._doomed.update(pair)
        self._touching = touching

    def _land(self, active: list[Aircraft]) -> bool:
        """Absorb every aircraft that landed in this physics step (D-25).

        A landed aircraft leaves the active set at once: it is no longer moved,
        seen as an obstacle, or tested for contact and separation. Its mission is
        completed at the next decision boundary by ``complete_arrived``. An
        aircraft already marked by a contact is not absorbed: the contact came
        first.
        """

        landed = False
        for aircraft in active:
            mission = self.missions.get(aircraft.id)
            if mission is None or aircraft.id in self._doomed:
                continue
            if mission.corridor.has_arrived(aircraft.position, 2.0 * aircraft.radius):
                self.registry.active_ids.discard(aircraft.id)
                self._landed.add(aircraft.id)
                landed = True
        return landed

    def remove_lost(self) -> list[tuple[Aircraft, Mission | None]]:
        """Take out of the flight every aircraft marked by a contact (COL-LOSS).

        Called at a decision boundary. Returns each lost aircraft with the
        mission it was flying (None if it had none), in id order.
        """

        lost: list[tuple[Aircraft, Mission | None]] = []
        for aircraft_id in sorted(self._doomed):
            if aircraft_id not in self.registry.active_ids:
                continue
            aircraft = self.registry.aircraft[aircraft_id]
            lost.append((aircraft, lose(self.registry, self.missions, aircraft)))
        self._doomed = set()
        active_ids = self.registry.active_ids
        self._touching = {
            pair
            for pair in self._touching
            if pair[0] in active_ids and pair[1] in active_ids
        }
        return lost

    def _record_overlaps(self, active: list[Aircraft], time: float) -> None:
        """Record every pair of active aircraft whose bodies overlap.

        The response is *detect only* (open decision FR-W5): the simulation
        continues and the events are kept in ``overlaps``.
        """

        if len(active) < 2:
            return
        neighborhood = Neighborhood(active)
        for aircraft in active:
            for other in neighborhood.nearby(0.0, aircraft):
                if other.id > aircraft.id:
                    clearance = (
                        float(np.linalg.norm(aircraft.position - other.position))
                        - aircraft.radius
                        - other.radius
                    )
                    self.overlaps.append(
                        Overlap(time, aircraft.id, other.id, clearance)
                    )


DispatchPolicy = Callable[[Simulation], None]
"""Caller policy applied at a decision boundary (may call Scenario operations)."""

Observer = Callable[[Simulation], None]
"""Read-only callback for recording or rendering; must not change the state."""


def decision_interval(
    simulation: Simulation,
    dispatch: DispatchPolicy | None = None,
    on_physics_step: Observer | None = None,
    *,
    on_arrivals: Callable[[tuple[Mission, ...]], None] | None = None,
    on_losses: Callable[[tuple[tuple[Aircraft, Mission | None], ...]], None]
    | None = None,
) -> list[Mission]:
    """Run one interval, optionally handing off losses and arrivals before dispatch.

    At the boundary, aircraft that touched during the last interval are taken
    out of the flight first (COL-LOSS), then arrived missions are completed.
    """

    lost = simulation.remove_lost()
    if on_losses is not None and lost:
        on_losses(tuple(lost))

    completed = complete_arrived(
        simulation.registry, simulation.missions, simulation._landed
    )
    simulation._landed = set()

    if on_arrivals is not None and completed:
        on_arrivals(tuple(completed))

    if dispatch is not None:
        dispatch(simulation)

    for mission in simulation.missions.values():
        if not any(corridor is mission.corridor for corridor in simulation.corridors):
            raise ValueError(
                f"Mission of aircraft {mission.aircraft.id!r} uses a corridor "
                "that is not part of this simulation"
            )

    if simulation.config.check_invariants:
        check_invariants(simulation.registry, simulation.missions, simulation.corridors)

    active = simulation.registry.active()
    piloting.decide(active, simulation.missions, Neighborhood(active))
    simulation.decisions += 1

    simulation.step(on_physics_step)

    return completed


def run(
    simulation: Simulation,
    duration: float,
    dispatch: DispatchPolicy | None = None,
    on_interval: Observer | None = None,
    on_physics_step: Observer | None = None,
) -> list[Mission]:
    """Run decision intervals until ``duration`` seconds of simulation time.

    ``dispatch`` is the caller's policy, applied at each decision boundary
    (after completions, before decisions). ``on_interval`` is for
    observation only (recording, rendering): it must not call Scenario
    operations, because it runs after the physics phase.
    """

    completed: list[Mission] = []
    ratio = duration / simulation.config.decision_dt
    intervals = round(ratio)

    if duration < 0.0 or not math.isclose(ratio, intervals, rel_tol=RATIO_TOLERANCE):
        raise ValueError(
            f"duration must be a non-negative multiple of decision_dt; got {duration!r}"
        )

    for _ in range(intervals):
        completed += decision_interval(simulation, dispatch, on_physics_step)

        if on_interval is not None:
            on_interval(simulation)

    return completed
