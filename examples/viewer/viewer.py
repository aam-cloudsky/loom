"""Interactive viewer for Loom simulations (pygame-ce).

A read-only frontend for validating the mechanics by eye: it renders any
``loom.Simulation`` top-down and drives it with the public API only.

Layout (inspired by HighwayEnv's ego-following road view and by the
time-series panels of traffic-simulation.de):

* overview strip: the whole corridor, every aircraft and reference;
* main view: a camera that follows the selected aircraft;
* side panel: execution counters (FR-V2) and the selected aircraft's
  tracking error and speed, with short strip charts.

Simulation time is independent of wall-clock time: each frame runs as many
decision intervals as the chosen speed factor asks for. A failure in the
simulation stops it and is displayed, never hidden (FR-V3).

Controls: SPACE pause/resume - RIGHT one decision (while paused) - UP/DOWN
speed x2 / /2 - TAB next aircraft - F follow on/off - mouse wheel zoom -
R restart - H help - ESC quit.
"""

from __future__ import annotations

import argparse
import math
import time
import traceback
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

import loom

# Colors (dark surface; aircraft and references use distinct hues and shapes,
# so identity never depends on color alone).
SURFACE = (26, 26, 25)
PANEL = (36, 36, 34)
LANE = (58, 58, 55)
LANE_EDGE = (90, 89, 84)
TEXT = (240, 239, 236)
TEXT_MUTED = (160, 159, 150)
AIRCRAFT = (57, 135, 229)  # blue: compliant (has a mission)
FREE = (144, 133, 233)  # violet: non-compliant (no mission)
REFERENCE = (217, 89, 38)  # orange
HELD = (160, 159, 150)  # reference held at destination
INACTIVE = (95, 94, 89)
LINK = (230, 230, 225)
ERROR_BG = (120, 28, 28)

WIDTH, HEIGHT = 1280, 760
PANEL_WIDTH = 340
OVERVIEW_HEIGHT = 90
HISTORY_SECONDS = 30.0

Builder = Callable[[], tuple[loom.Simulation, loom.DispatchPolicy | None]]


@dataclass
class Trace:
    """Recent history of the selected aircraft (for the strip charts)."""

    times: deque[float] = field(default_factory=lambda: deque(maxlen=2000))
    errors: deque[float] = field(default_factory=lambda: deque(maxlen=2000))
    speeds: deque[float] = field(default_factory=lambda: deque(maxlen=2000))
    reference_speeds: deque[float] = field(default_factory=lambda: deque(maxlen=2000))


@dataclass
class Counters:
    """Execution counters (FR-V2)."""

    started: float = field(default_factory=time.perf_counter)
    frames: int = 0
    fps: float = 0.0
    last_fps_time: float = field(default_factory=time.perf_counter)
    last_fps_frames: int = 0


def tracking(
    sim: loom.Simulation, aircraft: loom.Aircraft
) -> tuple[float, float] | None:
    """Return (e_p, e_v) of an aircraft with a mission, else None."""

    reference = loom.reference_of(sim.missions, aircraft)

    if reference is None:
        return None

    e_p = float(np.linalg.norm(aircraft.position - reference.position))
    e_v = float(np.linalg.norm(aircraft.velocity - reference.velocity))

    return e_p, e_v


class Viewer:
    """Pygame front end around a Loom simulation."""

    def __init__(self, build: Builder, title: str, speed: float = 4.0) -> None:
        import pygame

        self.pg = pygame
        pygame.init()
        pygame.display.set_caption(title)
        self.screen = pygame.display.set_mode((WIDTH, HEIGHT))
        self.font = pygame.font.SysFont("dejavusansmono,menlo,consolas,monospace", 14)
        self.small = pygame.font.SysFont("dejavusansmono,menlo,consolas,monospace", 12)
        self.title = title
        self.build = build
        self.speed = speed
        self.zoom = 6.0  # pixels per metre in the main view
        self.follow = True
        self.paused = False
        self.show_help = False
        self.reset()

    # ----------------------------------------------------------------- state

    def reset(self) -> None:
        self.sim, self.dispatch = self.build()
        self.selected: str | None = None
        self.trace = Trace()
        self.counters = Counters()
        self.error: str | None = None
        self.pending = 0.0
        self.completed = 0
        corridor = self.sim.corridors[0]
        self.camera = np.array(corridor.origin[:2], dtype=float)

    def advance(self, intervals: int) -> None:
        for _ in range(intervals):
            try:
                done = loom.decision_interval(self.sim, self.dispatch)
            except Exception as exc:  # FR-V3: stop and show, never hide
                self.error = f"{type(exc).__name__}: {exc}"
                self.paused = True
                traceback.print_exc()
                return
            self.completed += len(done)
            self.record()

    def record(self) -> None:
        aircraft = self.selected_aircraft()
        if aircraft is None:
            return
        errors = tracking(self.sim, aircraft)
        self.trace.times.append(self.sim.time)
        self.trace.errors.append(math.nan if errors is None else errors[0])
        self.trace.speeds.append(float(np.linalg.norm(aircraft.velocity)))
        reference = loom.reference_of(self.sim.missions, aircraft)
        self.trace.reference_speeds.append(
            math.nan if reference is None else float(np.linalg.norm(reference.velocity))
        )

    def selected_aircraft(self) -> loom.Aircraft | None:
        active = self.sim.registry.active()
        if not active:
            return None
        ids = [a.id for a in active]
        if self.selected not in ids:
            # Prefer an aircraft with a mission (the one being guided).
            guided = [i for i in ids if i in self.sim.missions]
            self.selected = (guided or ids)[0]
            self.trace = Trace()
        return self.sim.registry.aircraft[self.selected]

    def select_next(self) -> None:
        active = [a.id for a in self.sim.registry.active()]
        if not active:
            return
        index = active.index(self.selected) + 1 if self.selected in active else 0
        self.selected = active[index % len(active)]
        self.trace = Trace()

    # ------------------------------------------------------------------ loop

    def handle(self, event: object) -> bool:
        pg = self.pg
        if event.type == pg.QUIT:  # type: ignore[attr-defined]
            return False
        if event.type == pg.MOUSEWHEEL:  # type: ignore[attr-defined]
            self.zoom = float(np.clip(self.zoom * (1.2**event.y), 0.2, 40.0))  # type: ignore[attr-defined]
        if event.type != pg.KEYDOWN:  # type: ignore[attr-defined]
            return True
        key = event.key  # type: ignore[attr-defined]
        if key == pg.K_ESCAPE:
            return False
        if key == pg.K_SPACE:
            self.paused = not self.paused
        elif key == pg.K_RIGHT and self.paused:
            self.advance(1)
        elif key == pg.K_UP:
            self.speed = min(self.speed * 2.0, 256.0)
        elif key == pg.K_DOWN:
            self.speed = max(self.speed / 2.0, 0.125)
        elif key == pg.K_TAB:
            self.select_next()
        elif key == pg.K_f:
            self.follow = not self.follow
        elif key == pg.K_r:
            self.reset()
        elif key == pg.K_h:
            self.show_help = not self.show_help
        return True

    def frame(self, real_dt: float) -> None:
        if not self.paused and self.error is None:
            self.pending += real_dt * self.speed / self.sim.config.decision_dt
            intervals = int(self.pending)
            self.pending -= intervals
            self.advance(min(intervals, 2000))
        self.draw()
        self.counters.frames += 1
        now = time.perf_counter()
        if now - self.counters.last_fps_time >= 0.5:
            self.counters.fps = (
                self.counters.frames - self.counters.last_fps_frames
            ) / (now - self.counters.last_fps_time)
            self.counters.last_fps_time = now
            self.counters.last_fps_frames = self.counters.frames

    def loop(
        self, max_frames: int | None = None, screenshot: str | None = None
    ) -> None:
        pg = self.pg
        clock = pg.time.Clock()
        running = True
        frames = 0
        while running:
            real_dt = clock.tick(60) / 1000.0
            for event in pg.event.get():
                running = self.handle(event) and running
            self.frame(real_dt if max_frames is None else 1.0 / 60.0)
            pg.display.flip()
            frames += 1
            if max_frames is not None and frames >= max_frames:
                break
        if screenshot:
            pg.image.save(self.screen, screenshot)
        pg.quit()

    # --------------------------------------------------------------- drawing

    def draw(self) -> None:
        self.screen.fill(SURFACE)
        self.draw_main()
        self.draw_overview()
        self.draw_panel()
        if self.error:
            self.banner(self.error)
        if self.show_help:
            self.draw_help()

    def to_main(self, point: np.ndarray) -> tuple[int, int]:
        view_w = WIDTH - PANEL_WIDTH
        top = OVERVIEW_HEIGHT
        view_h = HEIGHT - top
        x = view_w / 2 + (point[0] - self.camera[0]) * self.zoom
        y = top + view_h / 2 - (point[1] - self.camera[1]) * self.zoom
        return round(x), round(y)

    def draw_lanes(
        self, to_screen: Callable[[np.ndarray], tuple[int, int]], scale: float
    ) -> None:
        pg = self.pg
        for corridor in self.sim.corridors:
            for lane in corridor.lanes:
                d = lane.direction[:2]
                n = np.array([-d[1], d[0]])
                half = lane.width / 2.0
                o, e = lane.origin[:2], lane.destiny[:2]
                corners = [o + n * half, e + n * half, e - n * half, o - n * half]
                pg.draw.polygon(self.screen, LANE, [to_screen(c) for c in corners])
                pg.draw.line(
                    self.screen,
                    LANE_EDGE,
                    to_screen(o + n * half),
                    to_screen(e + n * half),
                    1,
                )
                pg.draw.line(
                    self.screen,
                    LANE_EDGE,
                    to_screen(o - n * half),
                    to_screen(e - n * half),
                    1,
                )
                for mark in (o, e):
                    pg.draw.line(
                        self.screen,
                        TEXT_MUTED,
                        to_screen(mark + n * half),
                        to_screen(mark - n * half),
                        2,
                    )
                for reference in lane.formation.at_destination:
                    self.diamond(
                        to_screen(reference.position[:2]), max(4, int(3 * scale)), HELD
                    )

    def diamond(
        self,
        center: tuple[int, int],
        r: int,
        color: tuple[int, int, int],
        width: int = 0,
    ) -> None:
        x, y = center
        points = [(x, y - r), (x + r, y), (x, y + r), (x - r, y)]
        self.pg.draw.polygon(self.screen, color, points, width)

    def draw_main(self) -> None:
        pg = self.pg
        selected = self.selected_aircraft()
        if self.follow and selected is not None:
            self.camera = np.array(selected.position[:2], dtype=float)
        clip = pg.Rect(
            0, OVERVIEW_HEIGHT, WIDTH - PANEL_WIDTH, HEIGHT - OVERVIEW_HEIGHT
        )
        self.screen.set_clip(clip)
        self.draw_lanes(lambda p: self.to_main(p), self.zoom)
        self.draw_grid()
        for aircraft in self.sim.registry.active():
            center = self.to_main(aircraft.position[:2])
            radius = max(5, int(aircraft.radius * self.zoom))
            color = AIRCRAFT if aircraft.id in self.sim.missions else FREE
            pg.draw.circle(self.screen, color, center, radius)
            if aircraft.id == self.selected:
                pg.draw.circle(self.screen, TEXT, center, radius + 3, 2)
            tip = aircraft.position[:2] + aircraft.velocity[:2] * 0.5
            pg.draw.line(self.screen, TEXT, center, self.to_main(tip), 2)
            label = self.small.render(aircraft.id, True, TEXT)
            self.screen.blit(label, (center[0] + radius + 4, center[1] - radius - 14))
        # References on top (hollow diamonds), linked to their aircraft.
        for mission in self.sim.missions.values():
            a = self.to_main(mission.aircraft.position[:2])
            r = self.to_main(mission.reference.position[:2])
            pg.draw.line(self.screen, LINK, a, r, 1)
            self.diamond(r, max(6, int(1.2 * self.zoom)), REFERENCE, width=2)
        self.screen.set_clip(None)

    def draw_grid(self) -> None:
        """Distance ticks every 50 m along the corridor axis."""
        corridor = self.sim.corridors[0]
        d = corridor.direction[:2]
        n = np.array([-d[1], d[0]])
        half = corridor.lanes[0].width / 2.0 + 6.0
        for s in range(0, int(corridor.length) + 1, 50):
            base = corridor.origin[:2] + d * s
            x, y = self.to_main(base - n * half)
            if 0 <= x <= WIDTH - PANEL_WIDTH:
                text = self.small.render(f"{s} m", True, TEXT_MUTED)
                self.screen.blit(text, (x - text.get_width() // 2, y + 2))

    def draw_overview(self) -> None:
        pg = self.pg
        pg.draw.rect(self.screen, PANEL, (0, 0, WIDTH - PANEL_WIDTH, OVERVIEW_HEIGHT))
        corridor = self.sim.corridors[0]
        margin = 30
        span = (WIDTH - PANEL_WIDTH - 2 * margin) / corridor.length
        mid = OVERVIEW_HEIGHT // 2 + 8

        def to_strip(p: np.ndarray) -> tuple[int, int]:
            s = corridor.progress(loom.Position(p))
            normal = np.array([-corridor.direction[1], corridor.direction[0]])
            lateral = float(np.dot(p[:2] - corridor.origin[:2], normal))
            return int(margin + s * span), int(mid - lateral * 0.4)

        pg.draw.line(
            self.screen,
            LANE_EDGE,
            (margin, mid),
            (int(margin + corridor.length * span), mid),
            6,
        )
        for mission in self.sim.missions.values():
            self.diamond(to_strip(mission.reference.position), 4, REFERENCE)
        for aircraft in self.sim.registry.active():
            color = AIRCRAFT if aircraft.id in self.sim.missions else FREE
            pg.draw.circle(self.screen, color, to_strip(aircraft.position), 4)
        title = self.font.render(
            f"{self.title}  -  corridor {corridor.length:.0f} m", True, TEXT
        )
        self.screen.blit(title, (margin, 8))
        legend = self.small.render(
            "blue: compliant aircraft   violet: non-compliant   "
            "orange diamond: reference   grey diamond: held at destination",
            True,
            TEXT_MUTED,
        )
        self.screen.blit(legend, (margin, 28))

    def draw_panel(self) -> None:
        pg = self.pg
        x0 = WIDTH - PANEL_WIDTH
        pg.draw.rect(self.screen, PANEL, (x0, 0, PANEL_WIDTH, HEIGHT))
        sim = self.sim
        real = max(time.perf_counter() - self.counters.started, 1e-9)
        lines = [
            ("EXECUTION", None),
            ("state", "PAUSED" if self.paused else "running"),
            ("speed factor", f"x{self.speed:g}"),
            ("sim time", f"{sim.time:9.2f} s"),
            ("real time", f"{real:9.2f} s"),
            ("achieved speed", f"x{sim.time / real:7.2f}"),
            ("decisions / sim s", f"{sim.decisions / max(sim.time, 1e-9):7.2f}"),
            ("decisions / real s", f"{sim.decisions / real:7.1f}"),
            ("physics / sim s", f"{sim.physics_steps / max(sim.time, 1e-9):7.1f}"),
            ("physics / real s", f"{sim.physics_steps / real:7.1f}"),
            ("frame rate", f"{self.counters.fps:7.1f} fps"),
            ("", None),
            ("TRAFFIC", None),
            ("active aircraft", f"{len(sim.registry.active_ids)}"),
            ("missions", f"{len(sim.missions)}"),
            ("completed", f"{self.completed}"),
        ]
        queue = getattr(self.dispatch, "queue", None)
        if isinstance(queue, loom.OriginQueue):
            delays = [record.depart_delay for record in queue.admitted]
            lines += [
                ("queued at origin", f"{len(queue)}"),
                ("mean depart delay", f"{np.mean(delays) if delays else 0.0:7.2f} s"),
            ]
        if sim.overlaps:
            lines.append(("body overlaps (steps)", f"{len(sim.overlaps)}"))
        aircraft = self.selected_aircraft()
        if aircraft is not None:
            corridor = sim.corridors[0]
            errors = tracking(sim, aircraft)
            lines += [
                ("", None),
                (f"SELECTED  {aircraft.id}", None),
                ("speed", f"{np.linalg.norm(aircraft.velocity):7.2f} m/s"),
                ("|a|", f"{np.linalg.norm(aircraft.acceleration):7.2f} m/s2"),
                (
                    "progress s / L",
                    f"{corridor.progress(aircraft.position):6.0f}/{corridor.length:.0f}",
                ),
                ("e_p |pa - pr|", "-" if errors is None else f"{errors[0]:7.3f} m"),
                ("e_v |va - vr|", "-" if errors is None else f"{errors[1]:7.3f} m/s"),
            ]
        y = 12
        for label, value in lines:
            if value is None:
                surface = self.font.render(label, True, TEXT)
                self.screen.blit(surface, (x0 + 14, y))
            else:
                self.screen.blit(
                    self.small.render(label, True, TEXT_MUTED), (x0 + 14, y + 1)
                )
                text = self.small.render(value, True, TEXT)
                self.screen.blit(text, (WIDTH - 14 - text.get_width(), y + 1))
            y += 19
        self.strip_chart(
            x0 + 14, y + 10, "e_p (m), last 30 s", [(self.trace.errors, AIRCRAFT)]
        )
        self.strip_chart(
            x0 + 14,
            y + 100,
            "speed (m/s): aircraft blue, reference orange",
            [(self.trace.speeds, AIRCRAFT), (self.trace.reference_speeds, REFERENCE)],
        )
        hint = self.small.render("H: help", True, TEXT_MUTED)
        self.screen.blit(hint, (x0 + 14, HEIGHT - 22))

    def strip_chart(
        self,
        x: int,
        y: int,
        title: str,
        series: list[tuple[deque[float], tuple[int, int, int]]],
    ) -> None:
        pg = self.pg
        w, h = PANEL_WIDTH - 28, 60
        self.screen.blit(self.small.render(title, True, TEXT_MUTED), (x, y))
        box = pg.Rect(x, y + 16, w, h)
        pg.draw.rect(self.screen, SURFACE, box)
        times = list(self.trace.times)
        if len(times) < 2:
            return
        start = times[-1] - HISTORY_SECONDS
        visible = [
            [
                (t, v)
                for t, v in zip(times, list(values), strict=True)
                if t >= start and not math.isnan(v)
            ]
            for values, _ in series
        ]
        top = max((v for pairs in visible for _, v in pairs), default=0.0) or 1.0
        for pairs, (_, color) in zip(visible, series, strict=True):
            if len(pairs) < 2:
                continue
            points = [
                (
                    box.left + int((t - start) / HISTORY_SECONDS * w),
                    box.bottom - int(v / (top * 1.1) * h),
                )
                for t, v in pairs
            ]
            pg.draw.lines(self.screen, color, False, points, 2)
        self.screen.blit(
            self.small.render(f"max {top:.3g}", True, TEXT_MUTED),
            (box.right - 70, box.top + 2),
        )

    def banner(self, message: str) -> None:
        pg = self.pg
        pg.draw.rect(self.screen, ERROR_BG, (0, HEIGHT - 60, WIDTH - PANEL_WIDTH, 60))
        self.screen.blit(
            self.font.render("SIMULATION STOPPED (R to restart)", True, TEXT),
            (14, HEIGHT - 54),
        )
        width = 105
        for row, start in enumerate(range(0, min(len(message), 2 * width), width)):
            text = self.small.render(message[start : start + width], True, TEXT)
            self.screen.blit(text, (14, HEIGHT - 34 + 15 * row))

    def draw_help(self) -> None:
        pg = self.pg
        rows = [
            "SPACE  pause / resume",
            "RIGHT  one decision interval (paused)",
            "UP / DOWN  speed x2 / /2",
            "TAB  select next aircraft",
            "F  follow selected on/off",
            "wheel  zoom",
            "R  restart      H  help      ESC  quit",
        ]
        box = pg.Rect(40, OVERVIEW_HEIGHT + 30, 420, 30 + 20 * len(rows))
        pg.draw.rect(self.screen, PANEL, box)
        pg.draw.rect(self.screen, LANE_EDGE, box, 1)
        for i, row in enumerate(rows):
            self.screen.blit(
                self.small.render(row, True, TEXT),
                (box.left + 16, box.top + 15 + 20 * i),
            )


def main(build: Builder, title: str, speed: float = 4.0) -> None:
    """Command-line entry point shared by the examples."""

    parser = argparse.ArgumentParser(description=title)
    parser.add_argument(
        "--speed", type=float, default=speed, help="simulated seconds per real second"
    )
    parser.add_argument(
        "--frames", type=int, default=None, help="stop after N frames (headless checks)"
    )
    parser.add_argument(
        "--screenshot", default=None, help="save the last frame to this PNG file"
    )
    args = parser.parse_args()
    Viewer(build, title, args.speed).loop(args.frames, args.screenshot)
