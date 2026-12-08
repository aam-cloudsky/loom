"""Measures of the crossing study, observed at every decision boundary.

``StudyMeasures`` is a read-only observer (``loom.Observer``). It produces
three tables, drained by the sinks while the run proceeds so memory stays
bounded, and a summary at the end (``docs/model.md`` Sections 3.5 and 3.6):

- ``aircraft``: one row per completed mission: lane entry and exit times
  (decision boundaries), latency, tracking error (mean and maximum), maximum
  lateral offset, time with the body outside the lane, and whether its
  reference fell below v_min behind the crossing while an intruder was or had
  recently been inside the lane;
- ``events``: one row per onset of a collision or of a loss of separation at
  each threshold, with the pair, the clearance, the midpoint, the class
  (``intruder``: one intruder and one compliant aircraft; ``compliant``: two
  compliant aircraft; ``intruder_pair``) and the location (``crossing``: the
  midpoint within 2 w of the crossing point along the axis; ``elsewhere``);
- ``passages``: times at which compliant aircraft pass the crossing point
  (a virtual loop detector), from which recovery after an intrusion follows;
- ``intruders`` (written at the end of the run): one row per intruder with
  its times, the recovery after it and the number of aircraft it affected.

Memory: the latencies (for the 95th percentile), the detector passages and
the intruder records grow with the run, one number per completed aircraft or
intrusion (tens of thousands over hours); the per-aircraft state of
completed flights is released.

Thresholds (surface clearance): ``collision`` c < 0; ``c_min`` the airspace
separation minimum (D-15); ``floor`` the floor clearance slot(v_min) - 2r.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from loom.experiments.processes import IntruderProcess
from loom.metrics import RunningStat, close_pairs
from loom.models.crossing import Crossing
from loom.models.lane import Lane
from loom.models.separation import slot
from loom.simulation.simulation import Simulation

RECENT_INTRUSION_S = 120.0
"""Window after an intruder leaves the lane in which braking is attributed to it."""


@dataclass
class _Flight:
    entry: float
    tracking: RunningStat = field(default_factory=RunningStat)
    max_lateral: float = 0.0
    outside_s: float = 0.0
    braked: bool = False
    last_progress: float = 0.0


def default_thresholds(
    lane: Lane, radius: float, t_react: float, b_max: float
) -> dict[str, float]:
    """The three thresholds of the study for a homogeneous fleet."""

    v_min = lane.min_speed
    floor_clearance = slot(v_min, v_min, t_react, b_max, radius, radius) - 2.0 * radius
    c_min = max(v_min * t_react + v_min * v_min / (2.0 * b_max) - radius, 0.0)
    return {"collision": 0.0, "c_min": c_min, "floor": floor_clearance}


def recovery_time(
    passages: list[float],
    lane_entry: float,
    lane_exit: float,
    k: int = 5,
    tolerance: float = 0.1,
) -> float | None:
    """Time from ``lane_exit`` until the flow at the detector recovers.

    The reference is the mean of the k headways that end before
    ``lane_entry``. Recovery is the first passage after ``lane_exit`` at which
    the mean of the last k headways is within ``tolerance`` of the reference.
    Returns None when there are not enough passages before the entry, or when
    the flow never recovers in the data.
    """

    times = np.asarray(sorted(passages), dtype=float)
    before = times[times < lane_entry]
    if before.size < k + 1:
        return None
    reference = float(np.mean(np.diff(before[-(k + 1) :])))
    headways = np.diff(times)
    ends = times[1:]
    for index in range(k - 1, headways.size):
        if ends[index] <= lane_exit:
            continue
        window = headways[index - k + 1 : index + 1]
        if abs(float(window.mean()) - reference) <= tolerance * reference:
            return float(ends[index] - lane_exit)
    return None


class StudyMeasures:
    """Observer of the study's primary, control and secondary measures."""

    def __init__(
        self,
        sim: Simulation,
        lane: Lane,
        warmup: float,
        crossing: Crossing | None = None,
        intruders: IntruderProcess | None = None,
        thresholds: dict[str, float] | None = None,
    ) -> None:
        self.lane = lane
        self.warmup = warmup
        self.crossing = crossing
        self.intruders = intruders
        self.dt = sim.config.decision_dt
        self.thresholds = thresholds
        self.flights: dict[str, _Flight] = {}
        self.rows: dict[str, list[dict[str, Any]]] = {
            "aircraft": [],
            "events": [],
            "passages": [],
        }
        self._breaches: dict[str, set[tuple[str, str]]] = {}
        self.completions = 0
        self.losses = 0
        self.latency: dict[str, list[float]] = {"all": [], "braked": [], "other": []}
        self.event_counts: dict[str, int] = {}
        self.tracking = RunningStat()
        self.outside_s = 0.0
        self.occupancy = RunningStat()
        self.passage_times: list[float] = []
        self.affected: dict[str, set[str]] = {}

    # -- observation ---------------------------------------------------------

    def on_interval(self, sim: Simulation) -> None:
        now = sim.time
        boundary = now - self.dt
        if self.thresholds is None:
            sample = next(iter(sim.registry.aircraft.values()), None)
            if sample is None:
                return
            self.thresholds = default_thresholds(
                self.lane, sample.radius, sample.t_react, sample.b_max
            )
        current = set(sim.missions)
        for name in [n for n in self.flights if n not in current]:
            if name in sim.registry.lost_ids:
                self._lose(name, boundary)
            else:
                self._complete(name, boundary)
        for name in current - self.flights.keys():
            mission = sim.missions[name]
            self.flights[name] = _Flight(
                entry=boundary,
                last_progress=self.lane.progress(mission.aircraft.position),
            )
        intrusion_recent = self._intrusion_recent(now)
        crossing_progress = (
            None if self.crossing is None else self.crossing.at * self.lane.length
        )
        detector = (
            self.lane.length / 2.0 if crossing_progress is None else crossing_progress
        )
        for name, mission in sim.missions.items():
            flight = self.flights[name]
            plane = mission.aircraft
            error = float(np.linalg.norm(plane.position - mission.reference.position))
            flight.tracking.add(error)
            if boundary >= self.warmup:
                self.tracking.add(error)
            lateral = self.lane.lateral_offset(plane.position)
            flight.max_lateral = max(flight.max_lateral, lateral)
            if not self.lane.contains_body(plane.position, plane.radius):
                flight.outside_s += self.dt
            progress = self.lane.progress(plane.position)
            if flight.last_progress < detector <= progress:
                self.passage_times.append(now)
                self.rows["passages"].append({"time": now, "aircraft": name})
            flight.last_progress = progress
            if (
                intrusion_recent is not None
                and crossing_progress is not None
                and self.lane.progress(mission.reference.position) < crossing_progress
                and float(np.linalg.norm(mission.reference.velocity))
                < self.lane.min_speed
            ):
                flight.braked = True
                self.affected.setdefault(intrusion_recent, set()).add(name)
        if boundary >= self.warmup:
            self.occupancy.add(len(current))
        self._safety(sim, now)

    def _intrusion_recent(self, now: float) -> str | None:
        """The latest intruder inside the attribution window at ``now``:
        from its lane entry to ``RECENT_INTRUSION_S`` after its lane exit."""

        if self.intruders is None:
            return None
        for record in reversed(self.intruders.records[-50:]):
            if record.lane_entry <= now <= record.lane_exit + RECENT_INTRUSION_S:
                return record.id
        return None

    def _lose(self, name: str, boundary: float) -> None:
        """A flight ended by a collision (COL-LOSS): counted apart, no latency."""

        self.flights.pop(name)
        if boundary >= self.warmup:
            self.losses += 1

    def _complete(self, name: str, boundary: float) -> None:
        flight = self.flights.pop(name)
        latency = boundary - flight.entry
        if flight.entry >= self.warmup:
            self.latency["all"].append(latency)
            self.latency["braked" if flight.braked else "other"].append(latency)
            self.outside_s += flight.outside_s
        if boundary >= self.warmup:
            self.completions += 1
        self.rows["aircraft"].append(
            {
                "aircraft": name,
                "entry": flight.entry,
                "exit": boundary,
                "latency": latency,
                "tracking_mean": flight.tracking.mean,
                "tracking_max": flight.tracking.maximum,
                "max_lateral": flight.max_lateral,
                "outside_s": flight.outside_s,
                "braked_behind_intruder": flight.braked,
            }
        )

    def _intruder_ids(self) -> set[str]:
        if self.intruders is None:
            return set()
        return set(self.intruders._live)

    def _safety(self, sim: Simulation, now: float) -> None:
        assert self.thresholds is not None
        active = sim.registry.active()
        top = max(self.thresholds.values())
        i, j, clearance = close_pairs(active, top)
        intruders = self._intruder_ids()
        crossing_progress = (
            None if self.crossing is None else self.crossing.at * self.lane.length
        )
        for kind, threshold in self.thresholds.items():
            current: set[tuple[str, str]] = set()
            previous = self._breaches.get(kind, set())
            for a, b, value in zip(
                i.tolist(), j.tolist(), clearance.tolist(), strict=True
            ):
                if not value < threshold:
                    continue
                first, second = sorted((active[a].id, active[b].id))
                pair = (first, second)
                current.add(pair)
                if pair in previous:
                    continue
                count = (first in intruders) + (second in intruders)
                klass = ("compliant", "intruder", "intruder_pair")[count]
                middle = (active[a].position + active[b].position) / 2.0
                where = "elsewhere"
                if (
                    crossing_progress is not None
                    and abs(self.lane.progress(middle) - crossing_progress)
                    <= 2.0 * self.lane.width
                ):
                    where = "crossing"
                key = f"{kind}/{klass}/{where}"
                if now - self.dt >= self.warmup:
                    self.event_counts[key] = self.event_counts.get(key, 0) + 1
                self.rows["events"].append(
                    {
                        "time": now,
                        "kind": kind,
                        "first": first,
                        "second": second,
                        "clearance": value,
                        "x": float(middle[0]),
                        "y": float(middle[1]),
                        "z": float(middle[2]),
                        "class": klass,
                        "location": where,
                    }
                )
            self._breaches[kind] = current

    # -- outputs -------------------------------------------------------------

    def intrusion_rows(self, end: float) -> list[dict[str, Any]]:
        """One row per intruder: times, recovery after it and aircraft affected.

        ``affected`` counts the compliant aircraft whose reference fell below
        v_min behind the crossing while this intruder was the latest one in the
        attribution window; ``recovery_s`` follows ``recovery_time`` and is
        empty when the flow did not recover in the data or had no reference.
        """

        if self.intruders is None:
            return []
        rows = []
        for record in self.intruders.records:
            recovery = (
                recovery_time(self.passage_times, record.lane_entry, record.lane_exit)
                if record.lane_exit < end
                else None
            )
            rows.append(
                {
                    "intruder": record.id,
                    "born": record.born,
                    "lane_entry": record.lane_entry,
                    "lane_exit": record.lane_exit,
                    "removed": record.removed,
                    "recovery_s": recovery,
                    "affected": len(self.affected.get(record.id, ())),
                }
            )
        return rows

    def drain(self) -> dict[str, list[dict[str, Any]]]:
        """Return and clear the rows produced since the last drain."""

        rows, self.rows = self.rows, {"aircraft": [], "events": [], "passages": []}
        return rows

    def scalars(self, sim: Simulation) -> dict[str, float]:
        """Progress values for the scalar logger."""

        elapsed = max(sim.time - self.warmup, 0.0)
        return {
            "time_s": sim.time,
            "occupancy": float(len(sim.missions)),
            "live_intruders": float(len(self._intruder_ids())),
            "completions": float(self.completions),
            "throughput_per_hour": self.completions / elapsed * 3600.0
            if elapsed > 0
            else 0.0,
        }

    def summary(self, end: float) -> dict[str, Any]:
        """Measures over [warmup, end]."""

        window = end - self.warmup

        def stats(values: list[float]) -> dict[str, float | int | None]:
            if not values:
                return {"count": 0, "mean": None, "p95": None}
            array = np.asarray(values)
            return {
                "count": int(array.size),
                "mean": float(array.mean()),
                "p95": float(np.percentile(array, 95)),
            }

        result: dict[str, Any] = {
            "window_s": window,
            "throughput_per_hour": self.completions / window * 3600.0
            if window > 0
            else math.nan,
            "completions": self.completions,
            "losses": self.losses,
            "latency_s": {
                group: stats(values) for group, values in self.latency.items()
            },
            "events": dict(sorted(self.event_counts.items())),
            "thresholds_m": dict(self.thresholds or {}),
            "tracking_error_mean_m": self.tracking.mean
            if self.tracking.count
            else None,
            "tracking_error_max_m": self.tracking.maximum
            if self.tracking.count
            else None,
            "time_outside_lane_s": self.outside_s,
            "mean_occupancy": self.occupancy.mean if self.occupancy.count else None,
        }
        if self.intruders is not None and window > 0:
            records = self.intruders.records
            result["intrusions"] = sum(
                1 for r in records if self.warmup <= r.born < end
            )
            result["duty_cycle"] = self.intruders.duty_cycle()
            result["blocked_fraction"] = self.intruders.blocked_fraction(
                self.warmup, end
            )
            recoveries = [
                recovery_time(self.passage_times, r.lane_entry, r.lane_exit)
                for r in records
                if self.warmup <= r.lane_entry and r.lane_exit < end
            ]
            measured = [r for r in recoveries if r is not None]
            result["recovery_s"] = stats(measured)
            result["recovery_unresolved"] = len(recoveries) - len(measured)
            counted = [r for r in records if self.warmup <= r.born < end]
            result["affected_per_intrusion"] = (
                sum(len(self.affected.get(r.id, ())) for r in counted) / len(counted)
                if counted
                else None
            )
        return result
