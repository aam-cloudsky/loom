"""The HTTP and WebSocket application of the service (``docs/service.md``).

Commands, each one answered: open a session, start, pause, reset, close, read
the state. Frames, pushed: a WebSocket for each session, where the client
subscribes to the aircraft channel with a period in simulated seconds.
"""

import asyncio
import contextlib
import json
from collections.abc import AsyncIterator
from typing import Any

from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect

from loom.service.description import (
    PROTOCOL_VERSION,
    DescriptionError,
    parse_description,
)
from loom.service.pacing import ModeError, PacedRun, Subscriber

CHANNELS = ("aircraft",)
DEFAULT_PERIOD = 1.0
"""Simulated seconds between two frames when the client names no period."""
DEFAULT_RATE = 1.0
MAX_SESSIONS = 8


class Sessions:
    """The sessions of one service, by identifier."""

    def __init__(self, limit: int = MAX_SESSIONS) -> None:
        self.limit = limit
        self.runs: dict[str, PacedRun] = {}
        self._opened = 0

    def open(self, document: Any) -> PacedRun:
        if len(self.runs) >= self.limit:
            raise HTTPException(409, f"at most {self.limit} sessions are open at once")
        try:
            description = parse_description(document)
            self._opened += 1
            run = PacedRun(f"s{self._opened}", description)
        except DescriptionError as error:
            raise HTTPException(
                422, {"path": error.path, "message": error.message}
            ) from error
        self.runs[run.identifier] = run
        return run

    def get(self, identifier: str) -> PacedRun:
        run = self.runs.get(identifier)
        if run is None:
            raise HTTPException(404, f"unknown session {identifier!r}")
        return run

    def close(self, identifier: str) -> None:
        self.get(identifier)
        self.runs.pop(identifier).close()

    def close_all(self) -> None:
        for identifier in list(self.runs):
            self.runs.pop(identifier).close()


def _number(body: dict[str, Any], key: str, default: float) -> float:
    value = body.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int | float) or not value > 0:
        raise HTTPException(422, {"path": key, "message": "must be a number > 0"})
    return float(value)


def create_app(limit: int = MAX_SESSIONS) -> FastAPI:
    sessions = Sessions(limit)

    @contextlib.asynccontextmanager
    async def lifespan(_: FastAPI) -> AsyncIterator[None]:
        try:
            yield
        finally:
            await asyncio.to_thread(sessions.close_all)

    app = FastAPI(
        title="loom service", version=str(PROTOCOL_VERSION), lifespan=lifespan
    )
    app.state.sessions = sessions

    @app.get("/health")
    def health() -> dict[str, Any]:
        return {
            "status": "ok",
            "version": PROTOCOL_VERSION,
            "sessions": len(sessions.runs),
        }

    @app.post("/sessions", status_code=201)
    def open_session(document: Any = Body(...)) -> dict[str, Any]:  # noqa: B008
        run = sessions.open(document)
        return {
            "session": run.identifier,
            "stream": f"/sessions/{run.identifier}/stream",
        }

    @app.get("/sessions/{identifier}")
    def read_state(identifier: str) -> dict[str, Any]:
        return sessions.get(identifier).state()

    @app.post("/sessions/{identifier}/start")
    def start(
        identifier: str,
        body: dict[str, Any] | None = Body(None),  # noqa: B008
    ) -> dict[str, Any]:
        run = sessions.get(identifier)
        rate = _number(body or {}, "rate", DEFAULT_RATE)
        try:
            run.start(rate)
        except ModeError as error:
            raise HTTPException(409, str(error)) from error
        return run.state()

    @app.post("/sessions/{identifier}/pause")
    def pause(identifier: str) -> dict[str, Any]:
        run = sessions.get(identifier)
        try:
            run.pause()
        except ModeError as error:
            raise HTTPException(409, str(error)) from error
        return run.state()

    @app.post("/sessions/{identifier}/reset")
    def reset(identifier: str) -> dict[str, Any]:
        run = sessions.get(identifier)
        run.reset()
        return run.state()

    @app.delete("/sessions/{identifier}")
    def close(identifier: str) -> dict[str, Any]:
        sessions.close(identifier)
        return {"session": identifier, "mode": "closed"}

    @app.websocket("/sessions/{identifier}/stream")
    async def stream(websocket: WebSocket, identifier: str) -> None:
        run = sessions.runs.get(identifier)
        if run is None:
            await websocket.close(code=4404, reason="unknown session")
            return
        await websocket.accept()
        loop = asyncio.get_running_loop()
        # Latest frame only: a newer one replaces an older one not yet sent.
        outbox: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=1)

        def offer(message: dict[str, Any]) -> None:
            if outbox.full():
                outbox.get_nowait()
            outbox.put_nowait(message)

        def deliver(message: dict[str, Any]) -> None:
            # Called by the worker thread: never blocks, never waits.
            with contextlib.suppress(RuntimeError):
                loop.call_soon_threadsafe(offer, message)

        subscriber = Subscriber(deliver)
        try:
            run.attach(subscriber)
        except ModeError:
            await websocket.close(code=4409, reason="session closed")
            return
        await websocket.send_json(
            {"type": "hello", "version": PROTOCOL_VERSION, "channels": list(CHANNELS)}
        )

        async def send_frames() -> None:
            while True:
                message = await outbox.get()
                await websocket.send_json(message)
                if message.get("type") == "closed":
                    await websocket.close()
                    return

        async def read_commands() -> None:
            while True:
                text = await websocket.receive_text()
                try:
                    message = json.loads(text)
                    kind = message.get("type")
                    channels = message.get("channels", list(CHANNELS))
                    if kind not in ("subscribe", "unsubscribe"):
                        raise ValueError(f"unknown message type {kind!r}")
                    if not isinstance(channels, list) or any(
                        channel not in CHANNELS for channel in channels
                    ):
                        raise ValueError(f"channels must be among {list(CHANNELS)}")
                    if kind == "unsubscribe":
                        await asyncio.to_thread(run.unsubscribe, subscriber)
                        continue
                    period = message.get("period", DEFAULT_PERIOD)
                    if isinstance(period, bool) or not isinstance(period, int | float):
                        raise ValueError("period must be a number")
                    with_state = message.get("state", False)
                    if not isinstance(with_state, bool):
                        raise ValueError("state must be true or false")
                    await asyncio.to_thread(
                        run.subscribe, subscriber, float(period), with_state
                    )
                except (ValueError, AttributeError) as error:
                    offer({"type": "error", "message": str(error)})

        sender = asyncio.create_task(send_frames())
        reader = asyncio.create_task(read_commands())
        try:
            await asyncio.wait({sender, reader}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in (sender, reader):
                task.cancel()
            for task in (sender, reader):
                with contextlib.suppress(asyncio.CancelledError, WebSocketDisconnect):
                    await task
            run.detach(subscriber)

    return app
