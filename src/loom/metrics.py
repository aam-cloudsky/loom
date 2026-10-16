"""Traffic metrics (FR-E1, FR-E5).

``TrafficRecorder`` is a read-only observer: pass ``recorder.on_interval`` to
``loom.run`` (or call it after every ``decision_interval``). It samples the
state at decision boundaries and summarizes throughput, traversal time, mean
speed, minimum separation, arrivals, safety events and lane occupancy.

Safety definitions (FR-E5), used by every metric:

* **collision**: surface-to-surface clearance between two aircraft < 0
  (body overlap). The recorder counts it in its decision-boundary samples;
  every physics step is checked when ``SimulationConfig.detect_overlaps`` is
  on (``Simulation.overlaps``, FR-W5);
* **loss of separation**: two consecutive aircraft of the same corridor
  (ordered by progress) whose longitudinal surface gap is below the bare
  physical separation d(v) = v t_react + v^2 / (2 b) of the follower.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId
from loom.nodes.aircraft_motion.neighborhood import Neighborhood
from loom.simulation.admission import separation
from loom.simulation.simulation import Simulation


@dataclass
class TrafficRecorder:
    """Samples a simulation at decision boundaries and summarizes it."""

    simulation: Simulation
    entered: dict[AircraftId, float] = field(default_factory=dict)
    completed: dict[AircraftId, float] = field(default_factory=dict)
    min_clearance: float = np.inf
    collisions: int = 0
    losses_of_separation: int = 0
    occupancy_samples: list[int] = field(default_factory=list)
    speed_samples: list[float] = field(default_factory=list)
    samples: int = 0
    _previous: set[AircraftId] = field(default_factory=set)

    def on_interval(self, sim: Simulation) -> None:
        current = set(sim.missions)
        for aircraft_id in current - self._previous:
            self.entered.setdefault(aircraft_id, sim.time - sim.config.decision_dt)
        for aircraft_id in self._previous - current:
            self.completed.setdefault(aircraft_id, sim.time)
        self._previous = current
        self.samples += 1

        active = sim.registry.active()
        self.occupancy_samples.append(len(current))
        self.speed_samples.extend(
            float(np.linalg.norm(a.velocity)) for a in current_aircraft(sim)
        )

        if len(active) >= 2:
            neighborhood = Neighborhood(active)
            for aircraft in active:
                close = neighborhood.nearby(0.0, aircraft)
                self.collisions += sum(1 for other in close if other.id > aircraft.id)
                for other in neighborhood.nearby(50.0, aircraft):
                    clearance = (
                        float(np.linalg.norm(aircraft.position - other.position))
                        - aircraft.radius
                        - other.radius
                    )
                    self.min_clearance = min(self.min_clearance, clearance)

        for corridor in sim.corridors:
            ordered = sorted(
                (m for m in sim.missions.values() if m.corridor is corridor),
                key=lambda m: corridor.progress(m.aircraft.position),
            )
            for follower, leader in pairwise(ordered):
                f, lead = follower.aircraft, leader.aircraft
                gap = (
                    corridor.progress(lead.position)
                    - corridor.progress(f.position)
                    - f.radius
                    - lead.radius
                )
                speed = float(np.linalg.norm(f.velocity))
                if gap < separation(speed, f.t_react, f.b_max):
                    self.losses_of_separation += 1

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
        corridor_length = sim.corridors[0].length if sim.corridors else 0.0
        return {
            "simulated_s": sim.time,
            "arrivals": len(arrivals),
            "throughput_per_hour": len(arrivals) / window * 3600.0,
            "mean_traversal_time_s": float(np.mean(traversal)) if traversal else None,
            "mean_travel_speed_mps": (
                corridor_length / float(np.mean(traversal)) if traversal else None
            ),
            "mean_instant_speed_mps": (
                float(np.mean(self.speed_samples)) if self.speed_samples else None
            ),
            "min_clearance_m": None
            if np.isinf(self.min_clearance)
            else self.min_clearance,
            "collisions": self.collisions,
            "losses_of_separation": self.losses_of_separation,
            "mean_occupancy": (
                float(np.mean(self.occupancy_samples))
                if self.occupancy_samples
                else 0.0
            ),
            "max_occupancy": max(self.occupancy_samples, default=0),
        }


def current_aircraft(sim: Simulation) -> list[Aircraft]:
    """Aircraft that currently have a mission."""

    return [mission.aircraft for mission in sim.missions.values()]
