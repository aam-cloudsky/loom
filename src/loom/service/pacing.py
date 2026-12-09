"""The paced clock: a worker that advances a session by itself.

After ``start`` with rate k, the worker advances the session one decision
interval at a time, at k simulated seconds for each real second, or as fast as
the machine allows when that is slower. It never runs faster than asked to
recover lost time. ``pause`` takes effect at the next decision boundary.

Frames go to subscribers through a callback each one provides. The worker
never waits for a subscriber: a slow client loses frames, and the sequence
number of its stream shows how many.

Threads. While a run is running, only the worker touches the session. It
takes no lock: a worker that is slower than the rate asked never sleeps, and
a lock it held in a loop would starve every reader. A reader gets the state
the worker published after its last decision interval. Commands exclude each
other with one lock, and those that change the session stop the worker first.
"""

import threading
import time
from collections import deque
from collections.abc import Callable
from typing import Any

from loom.service.description import NetworkDescription
from loom.service.session import RELEASE_TOLERANCE, Session

IDLE = "idle"
RUNNING = "running"
PAUSED = "paused"
CLOSED = "closed"

RATE_WINDOW = 3.0
"""Real seconds over which the rate reached is measured."""
MAX_LAG = 0.5
"""Real seconds of delay after which the worker stops trying to catch up."""
IDLE_SLEEP = 0.002
"""Real seconds the worker sleeps when it is ahead of the clock."""


class ModeError(RuntimeError):
    """A command that the present mode of the session does not allow."""


class Subscriber:
    """One stream: a period in simulated seconds and where to hand its frames."""

    def __init__(self, deliver: Callable[[dict[str, Any]], None]) -> None:
        self.deliver = deliver
        self.period: float | None = None
        self.with_state = False
        self.due = 0.0
        self.seq = 0


class PacedRun:
    """A session, its mode and the worker of its paced clock."""

    def __init__(self, identifier: str, description: NetworkDescription) -> None:
        self.identifier = identifier
        self.description = description
        self.session = Session(description)
        self.mode = IDLE
        self.rate_asked = 0.0
        self.rate_reached = 0.0
        # Held by commands only, never by the worker.
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # Replaced, never changed in place: the worker reads it with no lock.
        self._subscribers: tuple[Subscriber, ...] = ()
        self._published: dict[str, Any] = self.session.state()

    # Commands -------------------------------------------------------------

    def start(self, rate: float) -> None:
        if not rate > 0.0:
            raise ValueError(f"rate must be > 0, got {rate!r}")
        with self._lock:
            if self.mode not in (IDLE, PAUSED):
                raise ModeError(f"cannot start a session that is {self.mode}")
            self.mode = RUNNING
            self.rate_asked = float(rate)
            self.rate_reached = 0.0
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._run, name=f"loom-{self.identifier}", daemon=True
            )
            self._thread.start()

    def pause(self) -> None:
        with self._lock:
            if self.mode != RUNNING:
                raise ModeError(f"cannot pause a session that is {self.mode}")
            self._halt()
            self.mode = PAUSED
            self._announce()

    def reset(self) -> None:
        with self._lock:
            if self.mode == CLOSED:
                raise ModeError("cannot reset a session that is closed")
            self._halt()
            self.session = Session(self.description)
            self._published = self.session.state()
            self.mode = IDLE
            self.rate_asked = 0.0
            self.rate_reached = 0.0
            self._announce()

    def close(self) -> None:
        with self._lock:
            self._halt()
            self.mode = CLOSED
            subscribers, self._subscribers = self._subscribers, ()
        for subscriber in subscribers:
            subscriber.deliver({"type": "closed"})

    def _halt(self) -> None:
        """Stop the worker at the next decision boundary and wait for it."""

        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join()
        self._thread = None
        self._published = self.session.state()

    # Stream ---------------------------------------------------------------

    def attach(self, subscriber: Subscriber) -> None:
        with self._lock:
            if self.mode == CLOSED:
                raise ModeError("the session is closed")
            self._subscribers = (*self._subscribers, subscriber)

    def detach(self, subscriber: Subscriber) -> None:
        with self._lock:
            self._subscribers = tuple(
                s for s in self._subscribers if s is not subscriber
            )

    def subscribe(
        self, subscriber: Subscriber, period: float, with_state: bool = False
    ) -> None:
        """Start (or change) the frames of a stream; the first is sent at once.

        While the run is running the worker sends it, at its next decision
        boundary: only the worker reads the session then. With ``with_state``
        each frame carries the state of the session, so that a client that
        follows a run needs no other reading.
        """

        if not period > 0.0:
            raise ValueError(f"period must be > 0, got {period!r}")
        with self._lock:
            subscriber.due = -1.0
            subscriber.period = float(period)
            subscriber.with_state = with_state
            if self.mode != RUNNING:
                self._send(subscriber)

    def unsubscribe(self, subscriber: Subscriber) -> None:
        with self._lock:
            subscriber.period = None

    def _send(self, subscriber: Subscriber) -> None:
        assert subscriber.period is not None
        frame = self.session.frame(subscriber.seq)
        if subscriber.with_state:
            frame["state"] = self.state()
        subscriber.deliver(frame)
        subscriber.seq += 1
        subscriber.due = self.session.time + subscriber.period

    def _announce(self) -> None:
        """After a command, with the worker stopped: one frame to every stream,
        so that a client learns the new mode from the stream itself."""

        for subscriber in self._subscribers:
            if subscriber.period is not None:
                self._send(subscriber)

    def _publish(self) -> None:
        now = self.session.time
        for subscriber in self._subscribers:
            if subscriber.period is None:
                continue
            if now + RELEASE_TOLERANCE >= subscriber.due:
                self._send(subscriber)

    # State ----------------------------------------------------------------

    def state(self) -> dict[str, Any]:
        """The state at the last decision boundary. It never waits for the worker."""

        state = dict(self._published)
        state.update(
            session=self.identifier,
            mode=self.mode,
            rate_asked=self.rate_asked,
            rate_reached=round(self.rate_reached, 3),
            subscribers=len(self._subscribers),
        )
        return state

    # Worker ---------------------------------------------------------------

    def _run(self) -> None:
        rate = self.rate_asked
        wall_start = time.monotonic()
        sim_start = self.session.time
        samples: deque[tuple[float, float]] = deque([(wall_start, sim_start)])
        while not self._stop.is_set():
            now = time.monotonic()
            target = sim_start + (now - wall_start) * rate
            if self.session.time >= target:
                time.sleep(IDLE_SLEEP)
                continue
            if target - self.session.time > MAX_LAG * rate:
                # The machine is slower than the rate asked: do not owe time.
                wall_start = now
                sim_start = self.session.time
            self.session.step()
            self._published = self.session.state()
            simulated = self.session.time
            now = time.monotonic()
            samples.append((now, simulated))
            while len(samples) > 2 and now - samples[0][0] > RATE_WINDOW:
                samples.popleft()
            elapsed = now - samples[0][0]
            if elapsed > 0.0:
                self.rate_reached = (simulated - samples[0][1]) / elapsed
            self._publish()
