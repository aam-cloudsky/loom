"""Fixed-itinerary package dispatch for paired directional Loom corridors."""

from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass
from itertools import pairwise
from types import MappingProxyType
from typing import Literal

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.corridor import Corridor, lane_side_offset
from loom.models.mission import Mission
from loom.simulation.admission import EntryScope, OriginQueue, admit
from loom.simulation.simulation import Simulation, decision_interval

Leg = tuple[str, str]

ADJACENT_TOLERANCE = 1e-6
"""Tolerance (m) of the lateral offset of a lane from its reference line."""


@dataclass(frozen=True)
class Package:
    id: str
    route: tuple[str, ...]


@dataclass(frozen=True)
class PackageCounts:
    released: int
    waiting: int
    in_flight: int
    delivered: int
    lost: int = 0
    """Packages on an aircraft lost in a collision (COL-LOSS)."""


EventKind = Literal[
    "queued", "requested", "admitted", "arrived", "delivered", "returned", "lost"
]


@dataclass(frozen=True)
class NetworkEvent:
    tick: int
    kind: EventKind
    leg: Leg
    package_id: str | None = None
    aircraft_id: AircraftId | None = None


@dataclass(frozen=True)
class _Shipment:
    package: Package
    leg_index: int = 0

    @property
    def leg(self) -> Leg:
        route = self.package.route
        return route[self.leg_index], route[self.leg_index + 1]


class NetworkScene:
    """A network and its fixed-itinerary dispatch policy on one Loom clock.

    Each leg and its reverse share a reference line, and each lane runs half a
    lane width to its right (D2-ADJ, ``loom.two_way_corridors``), so opposite
    lanes are adjacent and cannot overlap.

    Advance the simulation through `step`. The scene owns dispatch of the
    aircraft assigned with `add_aircraft`; other traffic may share the world.
    """

    def __init__(
        self,
        simulation: Simulation,
        corridors: Mapping[Leg, Corridor],
        entry_scope: EntryScope = "all",
    ):
        if entry_scope not in ("all", "lane"):
            raise ValueError(f"unknown entry scope {entry_scope!r}")
        self._entry_scope: EntryScope = entry_scope
        ordered = dict(sorted(corridors.items()))
        if not ordered or len(set(ordered.values())) != len(ordered):
            raise ValueError("Each directed leg must have a distinct corridor")
        bounds: dict[str, tuple[float, ...]] = {}
        for (origin, destination), corridor in ordered.items():
            if origin == destination or (destination, origin) not in ordered:
                raise ValueError("Each directed leg must have a distinct reverse leg")
            if corridor not in simulation.corridors or len(corridor.lanes) != 1:
                raise ValueError("Each leg must use one lane of this simulation")
            lane = corridor.lanes[0]
            offset = lane_side_offset(corridor, lane)
            if abs(offset - lane.width / 2.0) > ADJACENT_TOLERANCE:
                raise ValueError(
                    f"Leg {(origin, destination)!r}: its lane must run half a lane "
                    f"width to the right of the reference line (D2-ADJ); offset "
                    f"{offset!r} m, width {lane.width!r} m. Build the legs with "
                    "loom.two_way_corridors"
                )
            for port, point in (
                (origin, corridor.origin),
                (destination, corridor.destination),
            ):
                coordinates = tuple(point)
                if bounds.setdefault(port, coordinates) != coordinates:
                    raise ValueError(f"Inconsistent corridor endpoint at port {port!r}")

        self.simulation = simulation
        self.corridors: Mapping[Leg, Corridor] = MappingProxyType(ordered)
        self.ports = tuple(sorted(bounds))
        self.corridor_pairs = tuple(leg for leg in ordered if leg[0] < leg[1])

        self._fleet: dict[AircraftId, Leg] = {}
        self._idle: dict[Leg, deque[Aircraft]] = {leg: deque() for leg in ordered}
        self._waiting: dict[Leg, deque[_Shipment]] = {leg: deque() for leg in ordered}
        self._outbound = {
            leg: OriginQueue(corridor) for leg, corridor in ordered.items()
        }
        self._returns = {
            leg: OriginQueue(corridor) for leg, corridor in ordered.items()
        }
        self._returning: set[AircraftId] = set()
        self._loaded: dict[AircraftId, _Shipment] = {}
        self._released: set[str] = set()
        self._delivered: set[str] = set()
        self._lost: set[str] = set()
        self.lost_aircraft: list[AircraftId] = []
        self.events: list[NetworkEvent] = []

    def add_aircraft(self, home_leg: Leg, aircraft: Aircraft) -> None:
        """Assign an unused aircraft to one home port and its outbound leg."""
        if home_leg not in self.corridors:
            raise ValueError(f"Unknown home leg {home_leg!r}")
        if (
            aircraft.id in self._fleet
            or aircraft.id in self.simulation.registry.aircraft
        ):
            raise ValueError(f"Aircraft {aircraft.id!r} is already registered")
        self._fleet[aircraft.id] = home_leg
        self._idle[home_leg].append(aircraft)

    def feed(self, package: Package) -> None:
        """Release a package on a fixed itinerary of existing directed legs."""
        if package.id in self._released:
            raise ValueError(f"Package {package.id!r} is already released")
        legs = tuple(pairwise(package.route))
        if not legs or any(leg not in self.corridors for leg in legs):
            raise ValueError(f"Invalid itinerary for package {package.id!r}")
        self._released.add(package.id)
        self._enqueue(_Shipment(package))

    def idle_on(self, leg: Leg) -> int:
        """Aircraft parked at the origin of ``leg``, ready for a flight on it."""

        return len(self._idle[leg])

    def waiting_on(self, leg: Leg) -> int:
        """Packages waiting for a flight on ``leg`` (requested or not)."""

        return len(self._waiting[leg])

    @property
    def counts(self) -> PackageCounts:
        return PackageCounts(
            released=len(self._released),
            waiting=sum(len(queue) for queue in self._waiting.values()),
            in_flight=len(self._loaded),
            delivered=len(self._delivered),
            lost=len(self._lost),
        )

    def _record(
        self,
        kind: EventKind,
        leg: Leg,
        package_id: str | None = None,
        aircraft_id: AircraftId | None = None,
    ) -> None:
        self.events.append(
            NetworkEvent(self.simulation.decisions, kind, leg, package_id, aircraft_id)
        )

    def _enqueue(self, shipment: _Shipment) -> None:
        self._waiting[shipment.leg].append(shipment)
        self._record("queued", shipment.leg, shipment.package.id)

    def _dispatch(self, simulation: Simulation) -> None:
        # Empty returns get the first attempt at each boundary, even when
        # the loaded queue for the same leg is already waiting.
        for leg, queue in self._returns.items():
            for mission in admit(
                simulation, queue, reuse_aircraft=True, entry_scope=self._entry_scope
            ):
                self._returning.add(mission.aircraft.id)
                self._record("admitted", leg, aircraft_id=mission.aircraft.id)

        for leg, outbound in self._outbound.items():
            waiting = self._waiting[leg]
            idle = self._idle[leg]
            while idle and len(outbound) < len(waiting):
                aircraft = idle.popleft()
                shipment = waiting[len(outbound)]
                outbound.request(aircraft, simulation.time)
                self._record("requested", leg, shipment.package.id, aircraft.id)
            for mission in admit(
                simulation, outbound, reuse_aircraft=True, entry_scope=self._entry_scope
            ):
                shipment = waiting.popleft()
                self._loaded[mission.aircraft.id] = shipment
                self._record("admitted", leg, shipment.package.id, mission.aircraft.id)

    def _accept_arrivals(self, missions: tuple[Mission, ...]) -> None:
        for mission in missions:
            aircraft_id = mission.aircraft.id
            if aircraft_id in self._returning:
                self._returning.remove(aircraft_id)
                origin, destination = self._fleet[aircraft_id]
                self._idle[origin, destination].append(mission.aircraft)
                self._record("returned", (destination, origin), aircraft_id=aircraft_id)
                continue

            shipment = self._loaded.pop(aircraft_id, None)
            if shipment is None:
                continue

            package = shipment.package
            self._record("arrived", shipment.leg, package.id, aircraft_id)
            next_index = shipment.leg_index + 1
            if next_index == len(package.route) - 1:
                self._delivered.add(package.id)
                self._record("delivered", shipment.leg, package.id, aircraft_id)
            else:
                self._enqueue(_Shipment(package, next_index))

            origin, destination = self._fleet[aircraft_id]
            return_leg = (destination, origin)
            self._returns[return_leg].request(mission.aircraft, self.simulation.time)
            self._record("requested", return_leg, aircraft_id=aircraft_id)

    def _accept_losses(self, lost: tuple[tuple[Aircraft, Mission | None], ...]) -> None:
        """Aircraft removed by a collision (COL-LOSS): their packages are lost
        and their home ports keep one aircraft less."""

        for aircraft, mission in lost:
            aircraft_id = aircraft.id
            if aircraft_id not in self._fleet:
                continue
            self.lost_aircraft.append(aircraft_id)
            shipment = self._loaded.pop(aircraft_id, None)
            if shipment is not None:
                self._lost.add(shipment.package.id)
                self._record("lost", shipment.leg, shipment.package.id, aircraft_id)
                continue
            self._returning.discard(aircraft_id)
            leg = self._fleet[aircraft_id]
            if mission is not None:
                leg = (leg[1], leg[0])
            self._record("lost", leg, aircraft_id=aircraft_id)

    def step(self) -> None:
        """Advance one network decision interval."""
        decision_interval(
            self.simulation,
            self._dispatch,
            on_arrivals=self._accept_arrivals,
            on_losses=self._accept_losses,
        )
