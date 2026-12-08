"""Traffic metrics (FR-E1, FR-E5).

``TrafficRecorder`` is a read-only observer: pass ``recorder.on_interval`` to
``loom.run`` (or call it after every ``decision_interval``). It samples the
state at the end of every decision interval and summarizes throughput,
traversal time, mean speed, minimum separation, arrivals, safety events and
lane occupancy.

Timing convention: ``on_interval`` runs at the end of an interval, while
missions start (dispatch) and end (``complete_arrived``) at the boundary that
*opens* the interval. Both events are therefore stamped with the opening
boundary, ``sim.time - decision_dt``. This assumes ``on_interval`` is called
once after every interval, as ``loom.run`` does.

Safety definitions (FR-E5), used by every metric:

* **collision**: surface-to-surface clearance between two aircraft < 0
  (body overlap). The recorder counts overlapping pairs in its samples;
  every physics step is checked when ``SimulationConfig.detect_overlaps`` is
  on (``Simulation.overlaps``, FR-W5);
* **minimum clearance**: the smallest surface-to-surface clearance between
  any two active aircraft over all samples (exact over all pairs, no
  cut-off; computed by ``minimum_clearance`` from a k-d tree);
* **formation loss of separation** (operational): two consecutive aircraft
  of the same lane formation (missions ordered by progress) whose
  longitudinal centre-to-centre gap is below the follower's separation slot,
  slot(v) = r_f + r_l + v_e t_react + v_e^2 / 2b with v_e = max(v, v_min)
  (``models/separation.py``; no reserve);
* **airspace loss of separation** (physical, decision A3): any two active
  aircraft, with or without a mission, in any lane or none, whose surface
  clearance c_ij = |p_i - p_j| - r_i - r_j is below the separation minimum
  c_min. By default c_min is the floor clearance of the fleet less one
  tracking length, v_min t_react + v_min^2 / 2b - r, with the smallest lane
  v_min of the simulation (decision D-15): references hold the floor
  clearance exactly in a jam, and aircraft track them within a scale L = r.
  A policy value can be set instead (``separation_minimum``). Invariant
  c_min >= 0: a configured negative value is rejected when the recorder is
  built; a derived value that comes out negative (a large radius against a
  small floor clearance) is clamped to 0 and ``separation_minimum_clamped``
  records it (also a ``summary`` key). The tracking-length discount of D-15
  is a convention for the metric, not a bound on pilot error, so a collision
  (c_ij < 0 <= c_min) is always an airspace loss of separation.

Units: ``*_losses_of_separation`` and ``collisions`` count **pair-samples**
(one per pair per decision interval, so they scale with the decision rate);
``*_loss_events`` count **onsets** (a pair entering the breach; a pair that
stays in breach counts once).

The three levels nest: collision (c < 0) is an airspace loss of separation
(c < c_min); a formation loss of separation is an operational, speed-
dependent breach between members of one formation and may happen with no
physical loss (at speed the slot is larger than the floor).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np
from scipy.spatial import cKDTree  # type: ignore

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.mission import Mission, lane_of
from loom.models.separation import slot
from loom.simulation.simulation import Simulation


@dataclass
class RunningStat:
    """Count, mean, variance and maximum of a stream, in constant memory.

    Welford's update (Welford, *Technometrics* 4(3), 1962): numerically
    stable, one pass. The mean equals ``np.mean`` of the same values up to
    rounding in the last bits.
    """

    count: int = 0
    mean: float = 0.0
    m2: float = 0.0
    maximum: float = -np.inf

    def add(self, value: float) -> None:
        self.count += 1
        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)
        self.maximum = max(self.maximum, value)

    @property
    def variance(self) -> float | None:
        """Sample variance, or None with fewer than two values."""

        return self.m2 / (self.count - 1) if self.count > 1 else None


@dataclass(frozen=True)
class SafetyEvent:
    """Onset of a safety event between two aircraft, at a decision boundary.

    ``kind`` is ``"collision"`` (surface clearance < 0), ``"airspace_loss"``
    (clearance < c_min) or ``"formation_loss"`` (longitudinal gap below the
    follower's slot; ``value`` is then the gap, otherwise the clearance).
    ``first`` and ``second`` are sorted ids, except for a formation loss,
    where they are the follower and the leader. ``position`` is the midpoint
    of the two centers.
    """

    time: float
    kind: str
    first: AircraftId
    second: AircraftId
    value: float
    position: tuple[float, float, float]


def _midpoint(a: Aircraft, b: Aircraft) -> tuple[float, float, float]:
    middle = (
        np.asarray(a.position, dtype=float) + np.asarray(b.position, dtype=float)
    ) / 2.0
    return (float(middle[0]), float(middle[1]), float(middle[2]))


def flight_key(aircraft_id: AircraftId, flight: int) -> str:
    """The key of the n-th flight of an aircraft in ``TrafficRecorder``.

    The first flight keeps the aircraft id, so a recorder of aircraft that
    fly once reads as before; later flights are ``"<id>#<n>"``.
    """

    if flight < 1:
        raise ValueError(f"flight must be >= 1, got {flight!r}")
    return aircraft_id if flight == 1 else f"{aircraft_id}#{flight}"


@dataclass
class TrafficRecorder:
    """Samples a simulation at decision boundaries and summarizes it.

    ``entered``, ``completed``, ``entry_progress`` and ``distance_to_arrival``
    are keyed by flight (``flight_key``): the aircraft id for its first
    flight, ``"<id>#<n>"`` for its n-th. An aircraft that is reused
    (``start_mission(..., reuse_aircraft=True)``) can complete one mission and
    start the next in the same decision interval; the recorder tells the two
    flights apart by the mission object, not by the aircraft id (D-21).
    """

    simulation: Simulation
    entered: dict[str, float] = field(default_factory=dict)
    completed: dict[str, float] = field(default_factory=dict)
    lost: dict[str, float] = field(default_factory=dict)
    entry_progress: dict[str, tuple[float, float]] = field(default_factory=dict)
    distance_to_arrival: dict[str, float] = field(default_factory=dict)
    min_clearance: float = np.inf
    collisions: int = 0
    formation_losses_of_separation: int = 0
    airspace_losses_of_separation: int = 0
    formation_loss_events: int = 0
    airspace_loss_events: int = 0
    separation_minimum: float | None = None
    separation_minimum_clamped: bool = field(default=False, init=False)
    occupancy: RunningStat = field(default_factory=RunningStat)
    speed: RunningStat = field(default_factory=RunningStat)
    events: list[SafetyEvent] = field(default_factory=list)
    collision_events: int = 0
    samples: int = 0
    flights: dict[AircraftId, int] = field(default_factory=dict)
    _previous: dict[AircraftId, tuple[Mission, str]] = field(default_factory=dict)
    _formation_breaches: set[tuple[AircraftId, AircraftId]] = field(default_factory=set)
    _airspace_breaches: set[tuple[AircraftId, AircraftId]] = field(default_factory=set)
    _collision_breaches: set[tuple[AircraftId, AircraftId]] = field(default_factory=set)

    def __post_init__(self) -> None:
        if self.separation_minimum is not None and not self.separation_minimum >= 0.0:
            raise ValueError(
                f"separation_minimum must be >= 0, got {self.separation_minimum!r}"
            )

    def on_interval(self, sim: Simulation) -> None:
        boundary = sim.time - sim.config.decision_dt
        current = set(sim.missions)
        observed: dict[AircraftId, tuple[Mission, str]] = {}
        for aircraft_id, (mission, key) in self._previous.items():
            now = sim.missions.get(aircraft_id)
            if now is mission:
                observed[aircraft_id] = (mission, key)
            elif aircraft_id in sim.registry.lost_ids:
                self.lost.setdefault(key, boundary)
            else:
                self.completed.setdefault(key, boundary)
        for aircraft_id in sorted(current):
            if aircraft_id in observed:
                continue
            mission = sim.missions[aircraft_id]
            count = self.flights.get(aircraft_id, 0) + 1
            self.flights[aircraft_id] = count
            key = flight_key(aircraft_id, count)
            self.entered.setdefault(key, boundary)
            progress = mission.corridor.progress(mission.aircraft.position)
            self.entry_progress.setdefault(key, (sim.time, progress))
            self.distance_to_arrival.setdefault(
                key, mission.corridor.length - progress
            )
            observed[aircraft_id] = (mission, key)
        self._previous = observed
        self.samples += 1

        active = sim.registry.active()
        self.occupancy.add(len(current))
        for plane in current_aircraft(sim):
            self.speed.add(float(np.linalg.norm(plane.velocity)))

        if len(active) >= 2:
            self.min_clearance = min(self.min_clearance, minimum_clearance(active))
            minimum = self.airspace_separation_minimum(active)
            i, j, clearances = close_pairs(active, minimum)
            self.collisions += int(np.count_nonzero(clearances < 0.0))
            self.airspace_losses_of_separation += int(clearances.size)
            pairs: set[tuple[AircraftId, AircraftId]] = set()
            touching: set[tuple[AircraftId, AircraftId]] = set()
            for a, b, value in zip(
                i.tolist(), j.tolist(), clearances.tolist(), strict=True
            ):
                first, second = sorted((active[a].id, active[b].id))
                pair = (first, second)
                pairs.add(pair)
                where = _midpoint(active[a], active[b])
                if pair not in self._airspace_breaches:
                    self.events.append(
                        SafetyEvent(
                            sim.time, "airspace_loss", first, second, value, where
                        )
                    )
                if value < 0.0:
                    touching.add(pair)
                    if pair not in self._collision_breaches:
                        self.events.append(
                            SafetyEvent(
                                sim.time, "collision", first, second, value, where
                            )
                        )
            self.airspace_loss_events += len(pairs - self._airspace_breaches)
            self.collision_events += len(touching - self._collision_breaches)
            self._airspace_breaches = pairs
            self._collision_breaches = touching
        else:
            self._airspace_breaches = set()
            self._collision_breaches = set()

        formation_pairs: set[tuple[AircraftId, AircraftId]] = set()
        formations: dict[int, list[Mission]] = {}
        for mission in sim.missions.values():
            formations.setdefault(id(lane_of(mission)), []).append(mission)
        for members in formations.values():
            corridor = members[0].corridor
            ordered = sorted(
                members, key=lambda m: corridor.progress(m.aircraft.position)
            )
            for follower, leader in pairwise(ordered):
                f, lead = follower.aircraft, leader.aircraft
                min_speed = lane_of(follower).min_speed
                gap = corridor.progress(lead.position) - corridor.progress(f.position)
                speed = float(np.linalg.norm(f.velocity))
                needed = slot(
                    speed, min_speed, f.t_react, f.b_max, f.radius, lead.radius
                )
                if gap < needed:
                    self.formation_losses_of_separation += 1
                    formation_pairs.add((f.id, lead.id))
                    if (f.id, lead.id) not in self._formation_breaches:
                        self.events.append(
                            SafetyEvent(
                                sim.time,
                                "formation_loss",
                                f.id,
                                lead.id,
                                gap,
                                _midpoint(f, lead),
                            )
                        )
        self.formation_loss_events += len(formation_pairs - self._formation_breaches)
        self._formation_breaches = formation_pairs

    def airspace_separation_minimum(self, active: list[Aircraft]) -> float:
        """Return c_min (m, surface clearance) for the airspace metric (A3).

        ``separation_minimum`` if set. Otherwise (decision D-15) the floor
        clearance less one tracking length,

            c_min = v_min t_react + v_min^2 / 2b - r,

        with the smallest lane v_min of the simulation and the fleet's
        t_react, b and radius r (the baseline tracking length L = r, S2).
        References hold the floor clearance exactly in a jam and aircraft
        track them with errors of order L, so a breach smaller than L is
        tracking noise, not a physical loss. Computed from the aircraft
        active at the first sample with two aircraft and then fixed (the
        fleet is homogeneous, S13); with a mixed fleet set it explicitly.
        A negative derived value is clamped to 0 (c_min >= 0) and
        ``separation_minimum_clamped`` is set.
        """

        if self.separation_minimum is None:
            lanes = [lane for c in self.simulation.corridors for lane in c.lanes]
            if not lanes:
                raise ValueError("no lane: set TrafficRecorder.separation_minimum")
            v_min = min(lane.min_speed for lane in lanes)
            derived = max(
                v_min * a.t_react + v_min * v_min / (2.0 * a.b_max) - a.radius
                for a in active
            )
            self.separation_minimum_clamped = derived < 0.0
            self.separation_minimum = max(derived, 0.0)
        return self.separation_minimum

    def summary(self, warmup: float = 0.0) -> dict[str, float | int | None]:
        """Return the FR-E1 metrics (arrivals counted after ``warmup`` s)."""

        sim = self.simulation
        window = max(sim.time - warmup, 1e-9)
        arrivals = [t for t in self.completed.values() if t >= warmup]
        traversal = [
            self.completed[i] - self.entered[i]
            for i in self.completed
            if i in self.entered
        ]
        # Space-mean travel speed: total distance / total time, over missions
        # observed from their first sample to completion. Each mission uses
        # its own corridor and its own progress at the first sample, so
        # corridors of different lengths and mid-corridor starts are handled.
        travelled = [
            (self.distance_to_arrival[i], self.completed[i] - self.entry_progress[i][0])
            for i in self.completed
            if i in self.entry_progress
        ]
        total_time = sum(t for _, t in travelled)
        return {
            "simulated_s": sim.time,
            "arrivals": len(arrivals),
            "throughput_per_hour": len(arrivals) / window * 3600.0,
            "mean_traversal_time_s": float(np.mean(traversal)) if traversal else None,
            "mean_travel_speed_mps": (
                sum(d for d, _ in travelled) / total_time if total_time > 0 else None
            ),
            "mean_instant_speed_mps": self.speed.mean if self.speed.count else None,
            "min_clearance_m": None
            if np.isinf(self.min_clearance)
            else self.min_clearance,
            "collisions": self.collisions,
            "formation_losses_of_separation": self.formation_losses_of_separation,
            "airspace_losses_of_separation": self.airspace_losses_of_separation,
            "formation_loss_events": self.formation_loss_events,
            "airspace_loss_events": self.airspace_loss_events,
            "separation_minimum_m": self.separation_minimum,
            "separation_minimum_clamped": self.separation_minimum_clamped,
            "mean_occupancy": self.occupancy.mean if self.occupancy.count else 0.0,
            "max_occupancy": int(self.occupancy.maximum) if self.occupancy.count else 0,
            "floor_intrusions": len(sim.floor_intrusions),
            "lost": len(self.lost),
            "collision_onsets": len(sim.collisions),
        }


def close_pairs(
    aircraft: list[Aircraft], threshold: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pairs whose surface clearance is below ``threshold`` (FR-W4 formula).

    Returns index arrays i < j into ``aircraft`` and their clearances, in the
    order of ``pairwise_clearances`` (row-major upper triangle), so counts and
    values equal the all-pairs computation. Candidates come from a k-d tree
    query at center distance threshold + 2 r_max: O(N log N + k) per sample.
    """

    empty = np.empty(0, dtype=np.intp)
    if len(aircraft) < 2:
        return empty, empty, np.empty(0)
    positions = np.asarray([a.position for a in aircraft], dtype=float)
    radii = np.asarray([a.radius for a in aircraft], dtype=float)
    reach = threshold + 2.0 * float(radii.max())
    reach += 1e-9 * max(1.0, reach)  # candidates only; the filter is exact
    if reach < 0.0:
        return empty, empty, np.empty(0)
    candidates = cKDTree(positions).query_pairs(reach, output_type="ndarray")
    if candidates.size == 0:
        return empty, empty, np.empty(0)
    order = np.lexsort((candidates[:, 1], candidates[:, 0]))
    i, j = candidates[order, 0], candidates[order, 1]
    distance = np.linalg.norm(positions[i] - positions[j], axis=1)
    clearance = distance - radii[i] - radii[j]
    keep = clearance < threshold
    return i[keep], j[keep], clearance[keep]


def minimum_clearance(aircraft: list[Aircraft]) -> float:
    """Smallest surface clearance over all pairs, exact, without testing all.

    The nearest center gives an upper bound c0 = d_nn - 2 r_min on the
    minimum; a pair can only beat it if its center distance is at most
    d_nn + 2 (r_max - r_min), so only those pairs are evaluated.
    """

    if len(aircraft) < 2:
        return np.inf
    positions = np.asarray([a.position for a in aircraft], dtype=float)
    radii = np.asarray([a.radius for a in aircraft], dtype=float)
    tree = cKDTree(positions)
    nearest, _ = tree.query(positions, k=2)
    reach = float(nearest[:, 1].min()) + 2.0 * float(radii.max() - radii.min())
    # A small margin keeps the nearest pair a candidate despite rounding
    # differences between the two k-d tree queries.
    reach += 1e-9 * max(1.0, reach)
    candidates = tree.query_pairs(reach, output_type="ndarray")
    i, j = candidates[:, 0], candidates[:, 1]
    distance = np.linalg.norm(positions[i] - positions[j], axis=1)
    return float((distance - radii[i] - radii[j]).min())


def pairwise_clearances(aircraft: list[Aircraft]) -> np.ndarray:
    """Surface-to-surface clearance of every unordered pair (FR-W4 formula).

    Exact over all pairs (no distance cut-off). Cost O(N^2): kept as the test
    oracle of ``close_pairs`` and ``minimum_clearance``, which the recorder
    uses.
    """

    if len(aircraft) < 2:
        return np.empty(0)
    positions = np.asarray([a.position for a in aircraft], dtype=float)
    radii = np.asarray([a.radius for a in aircraft], dtype=float)
    i, j = np.triu_indices(len(aircraft), k=1)
    distance = np.linalg.norm(positions[i] - positions[j], axis=1)
    return distance - radii[i] - radii[j]


def current_aircraft(sim: Simulation) -> list[Aircraft]:
    """Aircraft that currently have a mission."""

    return [mission.aircraft for mission in sim.missions.values()]
