"""FF1: the application of the service: commands over HTTP, the paced clock
and frames over a WebSocket.

These tests use the real clock. Their bounds are wide: they check that the
pacing holds, not how fast the machine is.
"""

import time
from collections.abc import Iterator
from itertools import pairwise
from typing import Any

import pytest

pytest.importorskip("fastapi")

from fastapi.testclient import TestClient

from loom.service.app import create_app
from service_helpers import crossing, one_corridor


@pytest.fixture
def client() -> Iterator[TestClient]:
    with TestClient(create_app()) as test_client:
        yield test_client


def open_session(client: TestClient, document: dict[str, Any]) -> str:
    answer = client.post("/sessions", json=document)
    assert answer.status_code == 201, answer.text
    body = answer.json()
    assert body["stream"] == f"/sessions/{body['session']}/stream"
    return str(body["session"])


def wait_until(condition: Any, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.05)
    return False


def test_health(client: TestClient) -> None:
    assert client.get("/health").json() == {"status": "ok", "version": 1, "sessions": 0}


def test_open_start_pause_reset_close(client: TestClient) -> None:
    session = open_session(client, crossing(fleet=1, interval=10.0))
    state = client.get(f"/sessions/{session}").json()
    assert state["mode"] == "idle" and state["time"] == 0.0
    assert state["packages"]["released"] == 0

    started = client.post(f"/sessions/{session}/start", json={"rate": 2.0})
    assert started.status_code == 200
    assert started.json()["mode"] == "running" and started.json()["rate_asked"] == 2.0
    assert wait_until(
        lambda: client.get(f"/sessions/{session}").json()["time"] > 0.5, 10.0
    )

    paused = client.post(f"/sessions/{session}/pause").json()
    assert paused["mode"] == "paused"
    time.sleep(0.5)
    later = client.get(f"/sessions/{session}").json()
    assert later["time"] == paused["time"] and later["decisions"] == paused["decisions"]
    # A pause takes effect at a decision boundary.
    assert later["time"] * 15 == pytest.approx(later["decisions"])
    assert later["packages"]["released"] >= 4

    resumed = client.post(f"/sessions/{session}/start", json={"rate": 2.0}).json()
    assert resumed["mode"] == "running"

    reset = client.post(f"/sessions/{session}/reset").json()
    assert reset["mode"] == "idle" and reset["time"] == 0.0
    assert reset["packages"]["released"] == 0 and reset["rate_asked"] == 0.0

    assert client.delete(f"/sessions/{session}").json() == {
        "session": session,
        "mode": "closed",
    }
    assert client.get(f"/sessions/{session}").status_code == 404
    assert client.get("/health").json()["sessions"] == 0


def test_an_unknown_session_answers_404(client: TestClient) -> None:
    assert client.get("/sessions/nope").status_code == 404
    assert client.post("/sessions/nope/start").status_code == 404
    assert client.post("/sessions/nope/pause").status_code == 404
    assert client.post("/sessions/nope/reset").status_code == 404
    assert client.delete("/sessions/nope").status_code == 404


def test_a_command_the_mode_does_not_allow_answers_409(client: TestClient) -> None:
    session = open_session(client, one_corridor())
    assert client.post(f"/sessions/{session}/pause").status_code == 409
    assert client.post(f"/sessions/{session}/start").status_code == 200
    assert client.post(f"/sessions/{session}/start").status_code == 409
    assert client.post(f"/sessions/{session}/pause").status_code == 200
    assert client.post(f"/sessions/{session}/pause").status_code == 409


def test_an_invalid_description_answers_422_with_the_path(client: TestClient) -> None:
    document = crossing()
    document["corridors"][1]["reserve"] = 1.5
    answer = client.post("/sessions", json=document)
    assert answer.status_code == 422
    assert answer.json()["detail"]["path"] == "corridors[1].reserve"
    assert client.post("/sessions", json=[1, 2]).status_code == 422
    session = open_session(client, one_corridor())
    bad_rate = client.post(f"/sessions/{session}/start", json={"rate": 0})
    assert bad_rate.status_code == 422 and bad_rate.json()["detail"]["path"] == "rate"


def test_the_number_of_open_sessions_is_bounded() -> None:
    with TestClient(create_app(limit=2)) as client:
        open_session(client, one_corridor())
        open_session(client, one_corridor())
        assert client.post("/sessions", json=one_corridor()).status_code == 409


def test_paced_clock_follows_the_rate_asked(client: TestClient) -> None:
    """Rate 1: after 2 s of real time the simulated time is between 1 s and 3 s."""

    session = open_session(client, one_corridor())
    client.post(f"/sessions/{session}/start", json={"rate": 1.0})
    time.sleep(2.0)
    state = client.get(f"/sessions/{session}").json()
    assert 1.0 <= state["time"] <= 3.0


def test_hand_example_delivers_at_rate_five(client: TestClient) -> None:
    """Rate 5 on the hand example: delivered within 10 s of real time.

    Written before the run: the state reports rate asked 5 and a rate reached
    between 4 and 5.5.
    """

    document = one_corridor()
    document["demand"] = {"interval": 1000.0}
    session = open_session(client, document)
    began = time.monotonic()
    client.post(f"/sessions/{session}/start", json={"rate": 5.0})
    rates: list[float] = []

    def delivered() -> bool:
        state = client.get(f"/sessions/{session}").json()
        if state["time"] > 10.0:
            rates.append(state["rate_reached"])
        return bool(state["packages"]["delivered"] == 1)

    assert wait_until(delivered, 10.0)
    assert time.monotonic() - began < 10.0
    state = client.get(f"/sessions/{session}").json()
    assert state["rate_asked"] == 5.0
    assert rates and 4.0 <= rates[-1] <= 5.5
    assert 20.0 <= state["time"] < 40.0 + 5.0


def test_stream_hello_subscribe_frames_and_unsubscribe(client: TestClient) -> None:
    session = open_session(client, crossing(fleet=1, interval=10.0))
    with client.websocket_connect(f"/sessions/{session}/stream") as stream:
        assert stream.receive_json() == {
            "type": "hello",
            "version": 1,
            "channels": ["aircraft"],
        }
        stream.send_json({"type": "subscribe", "channels": ["aircraft"], "period": 0.5})
        first = stream.receive_json()
        assert first["type"] == "frame" and first["seq"] == 0 and first["time"] == 0.0
        assert first["entities"] == []

        client.post(f"/sessions/{session}/start", json={"rate": 4.0})
        frames = [stream.receive_json() for _ in range(8)]
        assert [f["seq"] for f in frames] == sorted({f["seq"] for f in frames})
        assert frames[0]["seq"] >= 1
        times = [f["time"] for f in frames]
        assert times == sorted(times) and times[0] > 0.0
        # The period is honored within one decision interval.
        for earlier, later in pairwise(frames):
            steps = later["seq"] - earlier["seq"]
            gap = later["time"] - earlier["time"]
            assert gap == pytest.approx(0.5 * steps, abs=steps / 15 + 1e-6)
        assert any(f["entities"] for f in frames)
        for frame in frames:
            assert frame["channel"] == "aircraft" and frame["version"] == 1
            for entity in frame["entities"]:
                assert set(entity) == {"id", "x", "y", "z", "state"}

        client.post(f"/sessions/{session}/pause")
        stream.send_json({"type": "unsubscribe", "channels": ["aircraft"]})
        stream.send_json({"type": "ping"})
        # Frames already on their way may arrive before the answer.
        for _ in range(50):
            message = stream.receive_json()
            if message["type"] == "error":
                break
        assert message["type"] == "error" and "ping" in message["message"]

        stream.send_json({"type": "subscribe", "channels": ["queues"]})
        assert stream.receive_json()["type"] == "error"


def test_no_frame_before_subscribe_and_a_closed_session_ends_the_stream(
    client: TestClient,
) -> None:
    session = open_session(client, one_corridor())
    with client.websocket_connect(f"/sessions/{session}/stream") as stream:
        assert stream.receive_json()["type"] == "hello"
        client.post(f"/sessions/{session}/start", json={"rate": 2.0})
        time.sleep(0.5)
        client.delete(f"/sessions/{session}")
        # Nothing was subscribed: the next message is the end of the stream.
        assert stream.receive_json() == {"type": "closed"}


def test_a_reset_sends_a_frame_at_time_zero(client: TestClient) -> None:
    session = open_session(client, crossing(fleet=1, interval=10.0))
    with client.websocket_connect(f"/sessions/{session}/stream") as stream:
        stream.receive_json()
        stream.send_json({"type": "subscribe", "period": 1.0})
        assert stream.receive_json()["time"] == 0.0
        client.post(f"/sessions/{session}/start", json={"rate": 4.0})
        assert wait_until(
            lambda: client.get(f"/sessions/{session}").json()["time"] > 2.0, 10.0
        )
        client.post(f"/sessions/{session}/reset")
        for _ in range(50):
            frame = stream.receive_json()
            if frame["time"] == 0.0:
                break
        assert frame["time"] == 0.0 and frame["entities"] == []


def test_a_client_that_does_not_read_does_not_delay_the_run(client: TestClient) -> None:
    session = open_session(client, crossing(fleet=1, interval=10.0))
    with client.websocket_connect(f"/sessions/{session}/stream") as stream:
        stream.receive_json()
        stream.send_json({"type": "subscribe", "period": 1 / 15})
        client.post(f"/sessions/{session}/start", json={"rate": 3.0})
        time.sleep(2.0)
        state = client.get(f"/sessions/{session}").json()
        assert state["time"] >= 3.0
        assert state["subscribers"] == 1


def test_the_service_answers_while_the_run_is_slower_than_the_rate_asked(
    client: TestClient,
) -> None:
    """A rate no machine reaches: the worker never sleeps. The state, a new
    subscription and the commands must still answer at once."""

    session = open_session(client, crossing(fleet=2, interval=1.0))
    client.post(f"/sessions/{session}/start", json={"rate": 100000.0})
    with client.websocket_connect(f"/sessions/{session}/stream") as stream:
        stream.receive_json()
        last = 0.0
        for _ in range(40):
            began = time.monotonic()
            state = client.get(f"/sessions/{session}").json()
            assert time.monotonic() - began < 1.0
            assert state["mode"] == "running" and state["time"] >= last
            last = state["time"]
        assert last > 0.0 and state["rate_reached"] < 100000.0
        stream.send_json({"type": "subscribe", "period": 0.5})
        first = stream.receive_json()
        second = stream.receive_json()
        assert first["type"] == second["type"] == "frame"
        assert second["time"] > first["time"]
        stream.send_json({"type": "subscribe", "period": 2.0})
        began = time.monotonic()
        assert client.post(f"/sessions/{session}/pause").json()["mode"] == "paused"
        assert time.monotonic() - began < 2.0
    check = client.get(f"/sessions/{session}").json()["packages"]
    assert check["released"] == (
        check["waiting"] + check["in_flight"] + check["delivered"] + check["lost"]
    )


def test_an_unknown_session_refuses_the_stream(client: TestClient) -> None:
    from starlette.websockets import WebSocketDisconnect

    with (
        pytest.raises(WebSocketDisconnect) as closed,
        client.websocket_connect("/sessions/nope/stream"),
    ):
        pass
    assert closed.value.code == 4404


def test_a_stream_with_state_needs_no_other_reading(client: TestClient) -> None:
    """With ``state`` in the subscription each frame carries the state of the
    session: the mode after each command, the rate and the counts."""

    session = open_session(client, crossing(fleet=1, interval=10.0))
    with client.websocket_connect(f"/sessions/{session}/stream") as stream:
        stream.receive_json()  # hello
        stream.send_json({"type": "subscribe", "period": 0.5, "state": True})
        first = stream.receive_json()
        assert first["state"]["mode"] == "idle" and first["state"]["time"] == 0.0
        assert first["state"] == client.get(f"/sessions/{session}").json()

        client.post(f"/sessions/{session}/start", json={"rate": 4.0})
        running = [stream.receive_json() for _ in range(4)]
        for frame in running[1:]:
            assert frame["state"]["mode"] == "running"
            assert frame["state"]["rate_asked"] == 4.0
            assert frame["state"]["time"] == frame["time"]
            assert set(frame["state"]["droneports"]) == {"A", "B", "C", "D"}

        client.post(f"/sessions/{session}/pause")
        for _ in range(50):
            frame = stream.receive_json()
            if frame["state"]["mode"] == "paused":
                break
        assert frame["state"]["mode"] == "paused"

        client.post(f"/sessions/{session}/reset")
        frame = stream.receive_json()
        assert frame["state"]["mode"] == "idle" and frame["time"] == 0.0

        stream.send_json({"type": "subscribe", "state": "yes"})
        assert stream.receive_json()["type"] == "error"
