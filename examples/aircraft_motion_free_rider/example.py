"""Interactive single-lane sandbox: multi-rate aircraft motion and a free rider.

Compliant aircraft fly one 5 km lane through the aircraft-motion step functions.
One extra aircraft, the free rider, is flown by the user. It is a physical
aircraft that compliant pilots see through the neighborhood, but it belongs to
no formation, has no reference particle and has no pilot.

Rates are owned by this outer loop, never by the flow functions:

    physics                   240 Hz   -> flow.advance
    pilot                      15 Hz   -> flow.decide   (commands held in between)
    render                    ~60 FPS

The map is static: the lane stays put and the aircraft move across it. The
view only jumps when the free rider leaves the screen (or when you drag/zoom).
The keys set the free rider's desired velocity and releasing them brakes it to
hover; the resulting command still goes through the same reduced-order
dynamics (a_max, j_max, v_max) as the compliant aircraft. Physics gets a fixed
wall-clock budget per frame, so on a slow machine simulated time slows down
(shown as "achieved speed") instead of the window freezing.

Run interactively (needs the ``examples`` dependency group, pygame-ce):

    uv run --group examples python examples/aircraft_motion_free_rider/example.py

Run headless with a scripted free rider (no pygame needed):

    uv run python examples/aircraft_motion_free_rider/example.py \
        --headless --duration 600
"""

from __future__ import annotations

import argparse
import itertools
import math
import time
import traceback
from dataclasses import dataclass, field

import numpy as np

from loom.models.aircraft import Aircraft, AircraftId
from loom.models.formation import Formation
from loom.models.lane import Lane
from loom.models.quantities import Acceleration, Position, Speed, Time, Velocity
from loom.models.reference_particle import ReferenceParticle
from loom.nodes.aircraft_motion.flow import Commands, advance, decide
from loom.models.pilot.base import Pilot
from loom.models.pilot.compliant import CompliantPilot

PHYSICS_HZ = 240.0
PILOT_HZ = 15.0
RENDER_HZ = 60.0
PHYSICS_DT = 1.0 / PHYSICS_HZ
PILOT_DT = 1.0 / PILOT_HZ

FREE_RIDER_ID = "free_rider"


@dataclass(frozen=True)
class Scenario:
    """Experimental assumptions of the sandbox (not aircraft data)."""

    lane_length: float = 5000.0
    lane_width: float = 50.0
    min_speed: float = 5.0
    cruise_speed: float = 15.0
    capacity_reserved: float = 0.2
    spacing: float = 200.0  # seeded centre-to-centre spacing [m]

    # FlyCart-30-class aircraft (see the baseline validation report).
    radius: float = 2.08
    v_max: float = 20.0  # manufacturer
    a_max: float = 9.80665 * math.tan(math.radians(30.0))  # g tan(30 deg)
    b_max: float = 9.80665 * math.tan(math.radians(30.0))
    j_max: float = 20.0
    t_react: float = 1.0

    free_rider_start: tuple[float, float] = (2500.0, 70.0)

    # The free rider is a nimbler vehicle than the compliant traffic: it is a
    # user-flown perturbation, not a FlyCart-30-class aircraft.
    free_rider_v_max: float = 25.0
    free_rider_a_max: float = 12.0
    free_rider_j_max: float = 150.0


def _vec(x: float, y: float = 0.0) -> np.ndarray:
    return np.array([x, y, 0.0], dtype=float)


def equilibrium_speed(scenario: Scenario, spacing: float) -> float:
    """IDM equilibrium speed for a given spacing at the cruise reference speed.

    Solves spacing = beta d(v) / sqrt(1 - (v / v0)**4), with
    d(v) = v t_react + v**2 / (2 b_max) and v0 = cruise speed.
    """

    beta = 1.0 / (1.0 - scenario.capacity_reserved)
    v0 = min(scenario.cruise_speed, scenario.v_max)

    def gap(v: float) -> float:
        d = v * scenario.t_react + v * v / (2.0 * scenario.b_max)
        return beta * d / math.sqrt(1.0 - (v / v0) ** 4) - spacing

    low, high = 1e-6, v0 * (1.0 - 1e-9)
    for _ in range(200):
        mid = 0.5 * (low + high)
        if gap(mid) > 0.0:
            high = mid
        else:
            low = mid
    return low


@dataclass
class Sandbox:
    """Simulation state plus the two outer-loop primitives (decide, step)."""

    scenario: Scenario = field(default_factory=Scenario)

    def __post_init__(self) -> None:
        sc = self.scenario
        self.lane = Lane(
            origin=Position(_vec(0.0)),
            destiny=Position(_vec(sc.lane_length)),
            width=sc.lane_width,
            min_speed=Speed(sc.min_speed),
            capacity_reserved=sc.capacity_reserved,
            cruise_speed=Speed(sc.cruise_speed),
        )
        self.formation = Formation()
        self.aircrafts: list[Aircraft] = []
        self.pilots: dict[AircraftId, Pilot] = {}
        self.formation_lanes = [(self.formation, self.lane)]

        # Latest pilot commands, held between decisions (zero-order hold).
        self.commands: Commands = {}
        self.external_commands: Commands = {}

        # Instrumentation.
        self.pilot_executions = 0
        self.physics_executions = 0
        self.command_age = 0  # physics steps since the last pilot execution

        self.time = 0.0
        self.next_pilot_time = 0.0
        self.next_id = 0
        self.arrivals = 0
        self.admission_backlog = 0.0
        self.max_speed_ratio = 0.0
        self.min_free_rider_clearance = math.inf
        self.overlap_steps = 0

        self.equilibrium_speed = equilibrium_speed(sc, sc.spacing)
        self.inflow = self.equilibrium_speed / sc.spacing  # aircraft per second

        self.free_rider = self._new_aircraft(
            FREE_RIDER_ID, _vec(*sc.free_rider_start), _vec(0.0)
        )
        self.free_rider.v_max = sc.free_rider_v_max
        self.free_rider.a_max = sc.free_rider_a_max
        self.free_rider.b_max = sc.free_rider_a_max
        self.free_rider.j_max = sc.free_rider_j_max
        self.aircrafts.append(self.free_rider)
        self.set_free_rider_command(_vec(0.0))

        self._seed_traffic()

    # ---------------------------------------------------------------- traffic
    def _new_aircraft(
        self, aircraft_id: str, position: np.ndarray, velocity: np.ndarray
    ) -> Aircraft:
        sc = self.scenario
        return Aircraft(
            id=aircraft_id,
            radius=sc.radius,
            v_max=sc.v_max,
            a_max=sc.a_max,
            b_max=sc.b_max,
            j_max=sc.j_max,
            position=Position(position.copy()),
            velocity=Velocity(velocity.copy()),
            acceleration=Acceleration(_vec(0.0)),
            t_react=sc.t_react,
        )

    def _add_compliant(self, x: float, speed: float) -> None:
        aircraft = self._new_aircraft(f"a{self.next_id}", _vec(x), _vec(speed))
        self.next_id += 1
        reference = ReferenceParticle(
            position=Position(_vec(x)),
            velocity=Velocity(_vec(speed)),
            aircraft=aircraft,
        )
        # caller keeps front-to-rear order
        self.formation.in_transit.append(reference)
        self.aircrafts.append(aircraft)
        self.pilots[aircraft.id] = CompliantPilot()

    def _planned_speed(self, x: float) -> float:
        sc = self.scenario
        return min(
            math.sqrt(sc.min_speed**2 + 2.0 * sc.a_max * x),
            sc.v_max,
            sc.cruise_speed,
            math.sqrt(sc.min_speed**2 + 2.0 * sc.b_max *
                      max(0.0, sc.lane_length - x)),
        )

    def _seed_traffic(self) -> None:
        """Place references at the IDM equilibrium spacing, aircraft on them."""

        sc = self.scenario
        x = sc.lane_length - sc.spacing
        while x > sc.spacing:
            self._add_compliant(
                x, min(self.equilibrium_speed, self._planned_speed(x)))
            x -= sc.spacing

    def _admission_gap(self) -> float:
        sc = self.scenario
        beta = 1.0 / (1.0 - sc.capacity_reserved)
        return beta * (sc.min_speed * sc.t_react + sc.min_speed**2 / (2.0 * sc.b_max))

    def _admit_and_remove(self) -> None:
        """Membership changes happen only right before a pilot decision."""

        sc = self.scenario
        arrived = [
            a
            for a in self.aircrafts
            if a is not self.free_rider and a.position[0] >= sc.lane_length
        ]
        for aircraft in arrived:
            self.aircrafts[:] = [
                a for a in self.aircrafts if a is not aircraft]
            self.formation.in_transit[:] = [
                r for r in self.formation.in_transit if r.aircraft is not aircraft
            ]
            self.formation.at_destination[:] = [
                r for r in self.formation.at_destination if r.aircraft is not aircraft
            ]
            del self.pilots[aircraft.id]
            self.arrivals += 1

        self.admission_backlog += self.inflow * PILOT_DT
        if self.admission_backlog >= 1.0:
            gap = self._admission_gap()
            last = self.formation.in_transit[-1] if self.formation.in_transit else None
            reference_clear = last is None or last.position[0] >= gap
            origin_clear = all(
                np.linalg.norm(a.position - self.lane.origin) >= gap
                for a in self.aircrafts
            )
            if reference_clear and origin_clear:
                self._add_compliant(0.0, sc.min_speed)
                self.admission_backlog -= 1.0

    # ------------------------------------------------------------- outer loop
    def set_free_rider_command(self, command: np.ndarray) -> None:
        """Hold the user's command until the next call (zero-order hold)."""

        self.free_rider_command = command
        self.external_commands = {FREE_RIDER_ID: Acceleration(command.copy())}

    def decide(self) -> None:
        self._admit_and_remove()
        self.commands = decide(
            self.aircrafts, self.formation_lanes, self.pilots)
        self.pilot_executions += 1
        self.command_age = 0

    def step(self) -> None:
        """One physics tick, preceded by a pilot decision when one is due."""

        if self.time >= self.next_pilot_time - 1e-12:
            self.decide()
            self.check_invariants()
            self.next_pilot_time += PILOT_DT
        advance(
            self.aircrafts,
            self.formation_lanes,
            self.commands,
            self.external_commands,
            Time(PHYSICS_DT),
        )
        self.physics_executions += 1
        self.command_age += 1
        self.time += PHYSICS_DT
        self._measure()

    def _measure(self) -> None:
        sc = self.scenario
        positions = np.array([a.position for a in self.aircrafts])
        speeds = np.linalg.norm(
            np.array([a.velocity for a in self.aircrafts]), axis=1)
        self.max_speed_ratio = max(
            self.max_speed_ratio, float(speeds.max()) / sc.v_max)
        others = positions[1:] if self.aircrafts[0] is self.free_rider else None
        if others is not None and len(others):
            d = (
                np.linalg.norm(others - self.free_rider.position, axis=1)
                - 2.0 * sc.radius
            )
            clearance = float(d.min())
            self.min_free_rider_clearance = min(
                self.min_free_rider_clearance, clearance
            )
            if clearance < 0.0:
                self.overlap_steps += 1

    def check_invariants(self) -> None:
        ids = [a.id for a in self.aircrafts]
        assert len(ids) == len(set(ids)), "duplicate aircraft"
        xs = [r.position[0] for r in self.formation.in_transit]
        assert all(a > b for a, b in itertools.pairwise(xs)), (
            "in_transit not front-to-rear"
        )
        assert not (
            {id(r) for r in self.formation.in_transit}
            & {id(r) for r in self.formation.at_destination}
        )
        assert all(
            r.aircraft is not self.free_rider for r in self.formation.references
        ), "free rider in formation"
        assert FREE_RIDER_ID not in self.pilots, "free rider has a pilot"
        assert FREE_RIDER_ID not in self.commands, "pilot commanded the free rider"
        for a in self.aircrafts:
            assert np.all(np.isfinite(a.position)) and np.all(
                np.isfinite(a.velocity)
            ), f"non-finite state {a.id}"
            assert np.linalg.norm(a.velocity) <= a.v_max * (1.0 + 1e-9), (
                f"{a.id} above v_max"
            )

    @property
    def compliant_count(self) -> int:
        return len(self.aircrafts) - 1


# --------------------------------------------------------------------- control
def hold_position_command(
    sandbox: Sandbox, target: np.ndarray, gain: float = 0.3, damping: float = 1.2
) -> np.ndarray:
    """PD command that brings the free rider to rest at ``target``."""

    fr = sandbox.free_rider
    return gain * (target - fr.position) - damping * fr.velocity


def scripted_free_rider(sandbox: Sandbox, t: float) -> np.ndarray:
    """Headless maneuvers.

    Wait beside the lane, block it, cross it, fly against and along the
    traffic, then leave.
    """

    sc = sandbox.scenario
    fr = sandbox.free_rider
    if t < 60.0:
        return hold_position_command(sandbox, _vec(2500.0, 70.0))
    if t < 180.0:  # hover in the middle of the lane
        return hold_position_command(sandbox, _vec(2500.0, 0.0))
    if t < 240.0:  # cross to the other side
        return hold_position_command(sandbox, _vec(2500.0, -70.0))
    if t < 330.0:  # fly against the traffic inside the lane
        return 1.0 * (_vec(-10.0, 0.0) - fr.velocity) + 0.3 * _vec(0.0, -fr.position[1])
    if t < 450.0:  # fly along the traffic inside the lane
        return 1.0 * (_vec(12.0, 0.0) - fr.velocity) + 0.3 * _vec(0.0, -fr.position[1])
    return hold_position_command(
        sandbox, _vec(min(fr.position[0], sc.lane_length - 200.0), 90.0)
    )


def run_headless(duration: float, scenario: Scenario | None = None) -> dict[str, float]:
    sandbox = Sandbox(scenario or Scenario())
    start = time.perf_counter()
    steps = round(duration * PHYSICS_HZ)
    frame_steps = round(PHYSICS_HZ / RENDER_HZ)
    for k in range(steps):
        if k % frame_steps == 0:  # the "user" acts once per rendered frame
            sandbox.set_free_rider_command(
                scripted_free_rider(sandbox, sandbox.time))
        sandbox.step()
    wall = time.perf_counter() - start
    return {
        "simulated_s": sandbox.time,
        "wall_s": wall,
        "real_time_factor": sandbox.time / wall,
        "physics_executions": sandbox.physics_executions,
        "pilot_executions": sandbox.pilot_executions,
        "ratio": sandbox.physics_executions / max(1, sandbox.pilot_executions),
        "max_speed_ratio": sandbox.max_speed_ratio,
        "arrivals": sandbox.arrivals,
        "compliant_now": sandbox.compliant_count,
        "min_free_rider_clearance_m": sandbox.min_free_rider_clearance,
        "overlap_steps_with_free_rider": sandbox.overlap_steps,
    }


# ----------------------------------------------------------------- rendering
# Wall-clock budget for physics inside one rendered frame. When the machine
# cannot keep up, simulated time slows down instead of the window freezing.
PHYSICS_BUDGET_S = 0.012
SIM_SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0)


def free_rider_velocity_command(
    sandbox: Sandbox, direction: np.ndarray, fraction: float, gain: float = 4.0
) -> np.ndarray:
    """Keys set a desired velocity; releasing them brakes to hover.

    The returned acceleration still goes through the same reduced-order
    dynamics (a_max, j_max, v_max) as every other aircraft.
    """

    norm = float(np.linalg.norm(direction))
    desired = (
        fraction * sandbox.free_rider.v_max * direction / norm
        if norm > 0.0
        else _vec(0.0)
    )
    return gain * (desired - sandbox.free_rider.velocity)


def run_interactive(scenario: Scenario | None = None) -> None:
    import pygame  # imported here so headless runs and tests never need it

    sandbox = Sandbox(scenario or Scenario())
    sc = sandbox.scenario
    pygame.init()
    width, height = 1280, 720
    try:  # vsync avoids tearing; not every platform/driver supports it
        screen = pygame.display.set_mode(
            (width, height), pygame.SCALED, vsync=1)
    except pygame.error:
        screen = pygame.display.set_mode((width, height))
    pygame.display.set_caption(
        "Loom — multi-rate aircraft motion with a free rider")
    font = pygame.font.SysFont("monospace", 15)
    clock = pygame.time.Clock()

    # Static camera: the map stays put and the aircraft move across it.
    cam = np.array([sc.free_rider_start[0], 0.0, 0.0])
    scale = width / 500.0  # pixels per metre (about 500 m of lane visible)
    background: pygame.Surface | None = None  # lane layer, redrawn on pan/zoom
    dragging = False
    show_radii = True
    paused = False
    speed_index = SIM_SPEEDS.index(1.0)
    failure: list[str] = []
    trail: list[np.ndarray] = []
    accumulator = 0.0
    last = time.perf_counter()
    window = (last, sandbox.physics_executions,
              sandbox.pilot_executions, sandbox.time)
    measured = {"physics": 0.0, "pilot": 0.0, "rtf": 0.0}
    d_safe = sc.v_max * sc.t_react + sc.v_max**2 / (2.0 * sc.b_max)

    def to_screen(p: np.ndarray) -> tuple[int, int]:
        return (
            int(width / 2 + (p[0] - cam[0]) * scale),
            int(height / 2 - (p[1] - cam[1]) * scale),
        )

    def to_world(px: tuple[int, int]) -> np.ndarray:
        return _vec(
            cam[0] + (px[0] - width / 2) / scale,
            cam[1] - (px[1] - height / 2) / scale,
        )

    def draw_background() -> pygame.Surface:
        layer = pygame.Surface((width, height))
        layer.fill((18, 20, 26))
        half = sc.lane_width / 2.0
        x0, y0 = to_screen(_vec(0.0, half))
        x1, y1 = to_screen(_vec(sc.lane_length, -half))
        pygame.draw.rect(layer, (34, 40, 52),
                         pygame.Rect(x0, y0, x1 - x0, y1 - y0))
        for y in (half, -half):
            pygame.draw.line(
                layer,
                (120, 130, 150),
                to_screen(_vec(0.0, y)),
                to_screen(_vec(sc.lane_length, y)),
                1,
            )
        step = 100.0 if scale > 0.5 else 500.0
        for x in np.arange(0.0, sc.lane_length + 1.0, step):
            a, b = to_screen(_vec(x, half)), to_screen(_vec(x, -half))
            if -20 < a[0] < width + 20:
                pygame.draw.line(layer, (44, 50, 64), a, b, 1)
                chevron = [
                    to_screen(_vec(x + step / 2 - 6 / scale, 4 / scale)),
                    to_screen(_vec(x + step / 2, 0.0)),
                    to_screen(_vec(x + step / 2 - 6 / scale, -4 / scale)),
                ]
                pygame.draw.lines(layer, (90, 100, 125), False, chevron, 1)
                layer.blit(
                    font.render(f"{x:.0f} m", True, (90, 100, 125)),
                    (a[0] + 3, a[1] - 18),
                )
        for point, label in (
            (sandbox.lane.origin, "origin"),
            (sandbox.lane.destiny, "destination"),
        ):
            pygame.draw.circle(layer, (200, 200, 200), to_screen(point), 4)
            layer.blit(
                font.render(label, True, (200, 200, 200)),
                to_screen(point + _vec(0, half + 12 / scale)),
            )
        return layer

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_p and not failure:
                    paused = not paused
                elif event.key == pygame.K_r:
                    show_radii = not show_radii
                elif event.key == pygame.K_c:
                    cam[:2] = sandbox.free_rider.position[:2]
                    background = None
                elif event.key == pygame.K_RIGHTBRACKET:
                    speed_index = min(len(SIM_SPEEDS) - 1, speed_index + 1)
                elif event.key == pygame.K_LEFTBRACKET:
                    speed_index = max(0, speed_index - 1)
            elif event.type == pygame.MOUSEWHEEL:
                anchor = to_world(pygame.mouse.get_pos())
                scale = float(np.clip(scale * (1.15**event.y), 0.1, 20.0))
                cam[:2] += (anchor - to_world(pygame.mouse.get_pos()))[:2]
                background = None
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                dragging = True
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                dragging = False
            elif event.type == pygame.MOUSEMOTION and dragging:
                cam[0] -= event.rel[0] / scale
                cam[1] += event.rel[1] / scale
                background = None

        # Keyboard -> desired velocity of the free rider, held until next frame.
        keys = pygame.key.get_pressed()
        direction = _vec(
            float(keys[pygame.K_RIGHT] or keys[pygame.K_d])
            - float(keys[pygame.K_LEFT] or keys[pygame.K_a]),
            float(keys[pygame.K_UP] or keys[pygame.K_w])
            - float(keys[pygame.K_DOWN] or keys[pygame.K_s]),
        )
        fraction = 0.3 if keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT] else 1.0
        if keys[pygame.K_SPACE]:
            direction = _vec(0.0)
        if not failure:
            sandbox.set_free_rider_command(
                free_rider_velocity_command(sandbox, direction, fraction)
            )

        frame_start = time.perf_counter()
        elapsed = min(frame_start - last, 0.1)
        last = frame_start
        if not paused and not failure:
            accumulator += elapsed * SIM_SPEEDS[speed_index]
            try:
                while (
                    accumulator >= PHYSICS_DT
                    and time.perf_counter() - frame_start < PHYSICS_BUDGET_S
                ):
                    sandbox.step()
                    accumulator -= PHYSICS_DT
            except Exception:  # shown on screen and the simulation stops
                failure = traceback.format_exc().strip().splitlines()[-12:]
                paused = True
            # Never carry more than a few frames of backlog: if the machine is
            # too slow, simulated time runs slower (shown as "achieved speed").
            accumulator = min(accumulator, 4 * PHYSICS_DT)

        # Static map: only jump when the free rider leaves the view.
        fx, fy = to_screen(sandbox.free_rider.position)
        if not (0 <= fx < width and 0 <= fy < height) and not dragging:
            cam[:2] = sandbox.free_rider.position[:2]
            background = None

        if frame_start - window[0] >= 1.0:
            span = frame_start - window[0]
            measured = {
                "physics": (sandbox.physics_executions - window[1]) / span,
                "pilot": (sandbox.pilot_executions - window[2]) / span,
                "rtf": (sandbox.time - window[3]) / span,
            }
            window = (
                frame_start,
                sandbox.physics_executions,
                sandbox.pilot_executions,
                sandbox.time,
            )

        if background is None:
            background = draw_background()
        screen.blit(background, (0, 0))

        rad_px = max(3, int(sc.radius * scale))
        for reference in sandbox.formation.references:
            a = reference.aircraft
            pa, pr = to_screen(a.position), to_screen(reference.position)
            if not (-200 < pa[0] < width + 200 or -200 < pr[0] < width + 200):
                continue
            if show_radii:
                pygame.draw.circle(
                    screen, (52, 60, 96), pa, int(
                        (d_safe + sc.radius) * scale), 1
                )
            pygame.draw.line(screen, (90, 160, 90), pr, pa, 1)
            pygame.draw.circle(screen, (90, 200, 90), pr, 3, 1)
            pygame.draw.circle(screen, (120, 170, 255), pa, rad_px)

        trail.append(sandbox.free_rider.position.copy())
        del trail[:-180]
        if len(trail) > 1:
            pygame.draw.lines(
                screen, (150, 60, 50), False, [to_screen(p) for p in trail], 2
            )
        fr = to_screen(sandbox.free_rider.position)
        pygame.draw.circle(screen, (255, 90, 70), fr, rad_px + 3)
        pygame.draw.circle(screen, (255, 255, 255), fr, rad_px + 3, 1)
        tip = sandbox.free_rider.position + sandbox.free_rider.velocity
        pygame.draw.line(screen, (255, 200, 190), fr, to_screen(tip), 2)

        # minimap of the whole lane with the current view
        mx0, mx1, my = 20, width - 20, 14
        pygame.draw.line(screen, (120, 130, 150), (mx0, my), (mx1, my), 1)
        for a in sandbox.aircrafts:
            u = mx0 + (mx1 - mx0) * a.position[0] / sc.lane_length
            colour = (255, 90, 70) if a is sandbox.free_rider else (
                120, 170, 255)
            v = int(my - a.position[1] / sc.lane_width * 6)
            pygame.draw.circle(screen, colour, (int(u), v), 2)
        view = width / scale / sc.lane_length * (mx1 - mx0)
        u = mx0 + (mx1 - mx0) * cam[0] / sc.lane_length
        pygame.draw.rect(
            screen,
            (200, 200, 200),
            pygame.Rect(int(u - view / 2), my - 7, max(2, int(view)), 14),
            1,
        )

        ratio = sandbox.physics_executions / max(1, sandbox.pilot_executions)
        sim_s = max(sandbox.time, 1e-9)
        lines = [
            f"Pilot calls:   {sandbox.pilot_executions:7d} total |"
            f" {sandbox.pilot_executions / sim_s:5.1f} per sim-second |"
            f" {measured['pilot']:5.1f} per real second",
            f"Physics steps: {sandbox.physics_executions:7d} total |"
            f" {sandbox.physics_executions / sim_s:5.0f} per sim-second |"
            f" {measured['physics']:5.0f} per real second   (ratio {ratio:.2f})",
            f"Render: {clock.get_fps():3.0f} FPS (target {RENDER_HZ:.0f})"
            f"   frame work {clock.get_rawtime():3d} ms",
            f"Sim time {sandbox.time:7.1f} s   speed requested"
            f" x{SIM_SPEEDS[speed_index]:g}, achieved x{measured['rtf']:.2f}",
            f"Compliant aircraft: {sandbox.compliant_count}"
            f"   arrivals {sandbox.arrivals}",
            f"Free rider speed: {np.linalg.norm(sandbox.free_rider.velocity):5.2f} m/s",
            f"Pilot command age: {sandbox.command_age} physics ticks",
            "Arrows/WASD fly  Shift slow  Space hover  [ ] sim speed"
            "  wheel zoom  drag pan  C centre  R radii  P pause  Esc quit",
        ]
        if paused and not failure:
            lines.append("PAUSED")
        for i, text in enumerate(lines):
            screen.blit(font.render(text, True, (230, 230, 230)),
                        (12, 30 + 18 * i))
        if failure:
            pygame.draw.rect(
                screen, (60, 10, 10), pygame.Rect(
                    40, height - 260, width - 80, 230)
            )
            screen.blit(
                font.render("SIMULATION STOPPED — exception:",
                            True, (255, 160, 160)),
                (52, height - 252),
            )
            for i, text in enumerate(failure):
                screen.blit(
                    font.render(text[:150], True, (255, 220, 220)),
                    (52, height - 232 + 17 * i),
                )

        pygame.display.flip()
        clock.tick(RENDER_HZ)

    pygame.quit()


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="run the scripted free rider without a window",
    )
    parser.add_argument(
        "--duration", type=float, default=600.0, help="simulated seconds for --headless"
    )
    parser.add_argument(
        "--spacing", type=float, default=Scenario.spacing, help="seeded spacing [m]"
    )
    args = parser.parse_args()
    if args.headless:
        for key, value in run_headless(
            args.duration, Scenario(spacing=args.spacing)
        ).items():
            print(f"{key:32s} {value}")
    else:
        run_interactive(Scenario(spacing=args.spacing))


if __name__ == "__main__":
    main()
