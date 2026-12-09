"""One run built from a description, advanced one decision interval at a time.

The session owns the policies of the service: which aircraft exist, and the
toy demand. Loom provides the mechanisms: the corridors placed by
``two_way_corridors``, the dispatch of ``NetworkScene`` and the step order.
No web dependency lives here; the paced worker and the application drive a
session through ``step``, ``frame`` and ``state``.
"""

from typing import Any

import numpy as np

from loom import (
    Acceleration,
    Aircraft,
    AircraftId,
    CompliantPilot,
    Corridor,
    Position,
    Simulation,
    SimulationConfig,
    Velocity,
    two_way_corridors,
)
from loom.experiments.network import Leg, NetworkScene, Package
from loom.service.description import (
    PROTOCOL_VERSION,
    DescriptionError,
    NetworkDescription,
)

LOADED = "loaded"
RETURNING = "returning"
RELEASE_TOLERANCE = 1e-9
"""Tolerance (s) when comparing the simulated time with a release instant."""
FRAME_DECIMALS = 3
"""Positions in a frame are rounded to the millimeter."""


def aircraft_id(leg: Leg, index: int) -> str:
    """Identifier of the ``index``-th aircraft based at the origin of ``leg``."""

    return f"{leg[0]}>{leg[1]}#{index}"


class Session:
    """A network and its toy demand on one Loom clock."""

    def __init__(self, description: NetworkDescription) -> None:
        self.description = description
        corridors: dict[Leg, Corridor] = {}
        for index, spec in enumerate(description.corridors):
            try:
                forward, backward = two_way_corridors(
                    Position(np.array(description.droneports[spec.a], dtype=float)),
                    Position(np.array(description.droneports[spec.b], dtype=float)),
                    width=spec.width,
                    min_speed=spec.min_speed,
                    capacity_reserved=spec.reserve,
                    operating_speed=spec.operating_speed,
                )
            except ValueError as error:
                raise DescriptionError(f"corridors[{index}]", str(error)) from error
            corridors[spec.a, spec.b] = forward
            corridors[spec.b, spec.a] = backward
        try:
            self.simulation = Simulation(list(corridors.values()), SimulationConfig())
            self.network = NetworkScene(self.simulation, corridors)
        except ValueError as error:
            raise DescriptionError("corridors", str(error)) from error

        for spec in description.corridors:
            for leg, count in (
                ((spec.a, spec.b), spec.fleet[0]),
                ((spec.b, spec.a), spec.fleet[1]),
            ):
                for index in range(1, count + 1):
                    self.network.add_aircraft(leg, self._aircraft(leg, index))

        self._legs: tuple[Leg, ...] = tuple(self.network.corridors)
        self._releases = 0
        self._events_seen = 0
        self._roles: dict[AircraftId, str] = {}

    def _aircraft(self, leg: Leg, index: int) -> Aircraft:
        profile = self.description.aircraft
        return Aircraft(
            id=aircraft_id(leg, index),
            pilot=CompliantPilot(),
            radius=profile["radius"],
            v_max=profile["v_max"],
            a_max=profile["a_max"],
            b_max=profile["b_max"],
            j_max=profile["j_max"],
            position=Position(np.zeros(3)),
            velocity=Velocity(np.zeros(3)),
            acceleration=Acceleration(np.zeros(3)),
            t_react=profile["t_react"],
        )

    @property
    def time(self) -> float:
        """Simulated time, in seconds."""

        return self.simulation.time

    @property
    def decisions(self) -> int:
        return self.simulation.decisions

    def _release_due(self) -> None:
        """Toy demand: one package on each directed leg at each release instant."""

        interval = self.description.demand_interval
        if interval <= 0.0:
            return
        while self._releases * interval <= self.time + RELEASE_TOLERANCE:
            for origin, destination in self._legs:
                self.network.feed(
                    Package(
                        f"{origin}>{destination}:{self._releases}",
                        (origin, destination),
                    )
                )
            self._releases += 1

    def _follow_events(self) -> None:
        events = self.network.events
        for event in events[self._events_seen :]:
            if event.aircraft_id is None:
                continue
            if event.kind == "admitted":
                self._roles[event.aircraft_id] = (
                    RETURNING if event.package_id is None else LOADED
                )
            elif event.kind in ("arrived", "returned", "lost"):
                self._roles.pop(event.aircraft_id, None)
        self._events_seen = len(events)

    def step(self) -> None:
        """Advance one decision interval."""

        self._release_due()
        self.network.step()
        self._follow_events()

    def advance(self, intervals: int) -> None:
        """Advance ``intervals`` decision intervals."""

        if intervals < 0:
            raise ValueError(f"intervals must be >= 0, got {intervals!r}")
        for _ in range(intervals):
            self.step()

    def frame(self, seq: int) -> dict[str, Any]:
        """The frame of the aircraft channel at the present decision boundary."""

        registry = self.simulation.registry
        entities = []
        for identifier in sorted(registry.active_ids):
            position = registry.aircraft[identifier].position
            entities.append(
                {
                    "id": identifier,
                    "x": round(float(position[0]), FRAME_DECIMALS),
                    "y": round(float(position[1]), FRAME_DECIMALS),
                    "z": round(float(position[2]), FRAME_DECIMALS),
                    "state": self._roles.get(identifier, RETURNING),
                }
            )
        return {
            "type": "frame",
            "version": PROTOCOL_VERSION,
            "channel": "aircraft",
            "seq": seq,
            "time": round(self.time, 6),
            "entities": entities,
        }

    def state(self) -> dict[str, Any]:
        """Counts of the run at the present decision boundary."""

        counts = self.network.counts
        return {
            "time": round(self.time, 6),
            "decisions": self.decisions,
            "packages": {
                "released": counts.released,
                "waiting": counts.waiting,
                "in_flight": counts.in_flight,
                "delivered": counts.delivered,
                "lost": counts.lost,
            },
            "aircraft": {
                "active": len(self.simulation.registry.active_ids),
                "lost": sorted(self.network.lost_aircraft),
            },
            "collisions": len(self.simulation.collisions),
            "droneports": self.droneports(),
        }

    def droneports(self) -> dict[str, dict[str, Any]]:
        """For each droneport: the aircraft parked with no package assigned
        (``ready``), the aircraft based there and not lost (``fleet``), and the
        packages waiting for a flight from it (``waiting``). ``legs`` gives
        ``ready`` and ``waiting`` for each corridor that leaves it, by the name
        of the droneport at the other end."""

        lost = self.network.lost_aircraft
        ports: dict[str, dict[str, Any]] = {
            name: {"ready": 0, "fleet": 0, "waiting": 0, "legs": {}}
            for name in self.description.droneports
        }
        for spec in self.description.corridors:
            for leg, count in (
                ((spec.a, spec.b), spec.fleet[0]),
                ((spec.b, spec.a), spec.fleet[1]),
            ):
                port = ports[leg[0]]
                ready = self.network.idle_on(leg)
                waiting = self.network.waiting_on(leg)
                port["ready"] += ready
                port["waiting"] += waiting
                port["legs"][leg[1]] = {"ready": ready, "waiting": waiting}
                port["fleet"] += sum(
                    aircraft_id(leg, index) not in lost for index in range(1, count + 1)
                )
        return ports


def collect_frames(
    session: Session, intervals: int, period: float
) -> list[dict[str, Any]]:
    """Advance ``intervals`` decision intervals and return the frames a
    subscriber with ``period`` (simulated seconds) receives, the first at once."""

    if not period > 0.0:
        raise ValueError(f"period must be > 0, got {period!r}")
    frames = [session.frame(0)]
    due = session.time + period
    for _ in range(intervals):
        session.step()
        if session.time + RELEASE_TOLERANCE >= due:
            frames.append(session.frame(len(frames)))
            due += period
    return frames
