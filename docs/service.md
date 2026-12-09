# The service of Loom

Loom can run as a process of its own. A client describes a network in meters,
starts a run and receives the positions of the aircraft while the run advances.
Commands travel over HTTP with JSON, each one answered. Frames travel over a
WebSocket, pushed by the service.

The service lives in `loom.service`, behind the optional extra `service`. The
core of Loom keeps its three dependencies and never imports the service
([tests/test_layers.py](../tests/test_layers.py)). Loom holds no geography:
every position is in meters, in the local frame the client chose.

## Run it

```bash
uv sync --locked --extra service
uv run python -m loom.service --port 8100
```

Or in a container, with the [Dockerfile](../Dockerfile) of the repository:

```bash
docker build -t loom-service .
docker run --rm -p 8100:8100 loom-service
```

## The layers

| Module | Role | Web dependency |
|---|---|---|
| `loom.service.description` | The document a client sends, validated entry by entry. | no |
| `loom.service.session` | One run built from a description, advanced one decision interval at a time: the toy demand, the state, the frames. | no |
| `loom.service.pacing` | The worker of the paced clock, and the hand-off of frames to the subscribers. | no |
| `loom.service.app` | The HTTP and WebSocket application. | yes |

The session is a plain object. The tests drive it in process, and the
application is a thin shell over it.

## The description of a network

```json
{
  "version": 1,
  "aircraft": {"radius": 2.08, "v_max": 20.0, "a_max": 5.66, "b_max": 5.66, "j_max": 20.0, "t_react": 1.0},
  "droneports": {"A": [0.0, 0.0], "B": [240.0, 0.0], "C": [120.0, -120.0], "D": [120.0, 120.0]},
  "corridors": [
    {"between": ["A", "B"], "width": 10.0, "min_speed": 5.0, "reserve": 0.2, "operating_speed": 15.0, "fleet": {"A": 2, "B": 2}},
    {"between": ["C", "D"], "width": 10.0, "min_speed": 5.0, "reserve": 0.2, "operating_speed": 15.0, "fleet": {"C": 2, "D": 2}}
  ],
  "demand": {"interval": 10.0}
}
```

| Entry | Meaning |
|---|---|
| `version` | The version of the protocol. This service speaks version 1. |
| `aircraft` | The profile shared by every aircraft: radius (m), `v_max` (m/s), `a_max` and `b_max` (m/s²), `j_max` (m/s³), `t_react` (s). |
| `droneports` | A name and a point, `[x, y]` or `[x, y, z]`, in meters. A name holds none of `>`, `#`, `:`. |
| `corridors[i].between` | The two droneports the corridor joins. One corridor for each pair. |
| `corridors[i].width` | The width of each of its two lanes, in meters. |
| `corridors[i].min_speed`, `operating_speed` | The speeds of its lanes, in m/s, with `min_speed <= operating_speed <= aircraft.v_max`. |
| `corridors[i].reserve` | The capacity reserve of this corridor, in [0, 1). Each corridor carries its own. |
| `corridors[i].fleet` | For each end, the aircraft based there that fly this corridor. Absent means none. |
| `demand.interval` | The toy demand: simulated seconds between two releases. Zero or absent means no demand. |

Each corridor is two-way: the service places its two adjacent lanes with
`loom.two_way_corridors` (D-22), and every corridor is in the same simulation,
so corridors that cross interact (D-24).

An unknown key or an invalid value is rejected, and the answer names the path
of the entry, for example `corridors[1].reserve`.

### The toy demand

At the first decision boundary at or after each multiple of the interval, one
package is released on each directed leg, from one end of a corridor to the
other. It exists to put traffic on a network. It is a policy of the service,
not a demand model.

## Commands

| Command | Body | Effect | Answer |
|---|---|---|---|
| `GET /health` | | | `{"status": "ok", "version": 1, "sessions": 0}` |
| `POST /sessions` | a description | Opens a session at time zero, idle. | 201, `{"session": "s1", "stream": "/sessions/s1/stream"}` |
| `POST /sessions/{id}/start` | `{"rate": 1.0}`, optional | Starts or resumes the paced clock. | the state |
| `POST /sessions/{id}/pause` | | Pauses at the next decision boundary. | the state |
| `POST /sessions/{id}/reset` | | Back to time zero with the same description, idle. | the state |
| `DELETE /sessions/{id}` | | Stops and closes. | `{"session": "s1", "mode": "closed"}` |
| `GET /sessions/{id}` | | | the state |

Errors: 404 for an unknown session; 409 for a command the mode does not allow
(start while running, pause while not running) and when the limit of open
sessions is reached; 422 for an invalid description or rate, with
`{"detail": {"path": "...", "message": "..."}}`.

### The state

```json
{
  "session": "s1", "mode": "running", "time": 42.0, "decisions": 630,
  "rate_asked": 1.0, "rate_reached": 0.97, "subscribers": 1,
  "packages": {"released": 20, "waiting": 3, "in_flight": 5, "delivered": 12, "lost": 0},
  "aircraft": {"active": 5, "lost": []},
  "collisions": 0,
  "droneports": {"A": {"ready": 1, "fleet": 2, "waiting": 3,
                        "legs": {"B": {"ready": 1, "waiting": 3}}}}
}
```

For each droneport: `ready` is the aircraft parked there with no package
assigned, `fleet` the aircraft based there and not lost, `waiting` the packages
waiting for a flight from it. An aircraft that holds a package and waits to be
admitted is not ready and not yet active. `legs` gives `ready` and `waiting`
for each corridor that leaves the droneport, by the name of the droneport at
its other end; they add up to the counts of the droneport.

`mode` is `idle`, `running`, `paused` or `closed`. At every decision boundary,
`released = waiting + in_flight + delivered + lost`. A collision removes both
aircraft from the flight; they are listed in `aircraft.lost`, and their
packages count as `lost`.

### The paced clock

After `start` with rate k, the session advances by itself at k simulated
seconds for each real second (1 is real time), or as fast as the machine
allows when that is slower. `rate_reached` is measured over the last three
real seconds. The clock never runs faster than asked to recover lost time.

## The stream

A WebSocket at the address `stream` of the answer to `POST /sessions`.

On connection, the service sends:

```json
{"type": "hello", "version": 1, "channels": ["aircraft"]}
```

The client subscribes with a period in simulated seconds (1 when absent), and
may change it by subscribing again:

```json
{"type": "subscribe", "channels": ["aircraft"], "period": 1.0}
```

The first frame is sent at once, and the next ones each time the simulated
time advances by the period:

```json
{
  "type": "frame", "version": 1, "channel": "aircraft", "seq": 42, "time": 42.0,
  "entities": [
    {"id": "A>B#1", "x": 131.2, "y": -5.0, "z": 0.0, "state": "loaded"},
    {"id": "C>D#2", "x": 125.0, "y": 14.6, "z": 0.0, "state": "returning"}
  ]
}
```

| Field | Meaning |
|---|---|
| `seq` | The number of the frame in this stream, from 0. A gap is the number of frames the client did not receive. |
| `time` | The simulated time, in seconds. |
| `entities` | The aircraft flying, sorted by identifier. An aircraft on the ground is absent. |
| `id` | `origin>destination#n`: the n-th aircraft based at `origin` that flies the corridor to `destination`. |
| `x`, `y`, `z` | The position in meters, rounded to the millimeter. |
| `state` | `loaded` when the aircraft carries a package, `returning` when it flies back empty to its base. |

With `"state": true` in the subscription, each frame also carries `state`,
the state of the session as `GET /sessions/{id}` gives it. A client that
follows a run then needs no other reading: the mode, the rate reached and the
counts arrive with the positions.

Other messages: `{"type": "unsubscribe", "channels": ["aircraft"]}` stops the
frames; after a pause one frame is sent, and after a reset a frame at time zero; `{"type": "closed"}` ends
the stream when the session is closed; `{"type": "error", "message": "..."}`
answers a message the service does not understand.

The service keeps only the latest frame for a client that does not read. A slow
client loses frames and never delays the run.

## Determinism

Two sessions with the same description, advanced by the same number of decision
intervals, give the same frames
([tests/test_service_session.py](../tests/test_service_session.py)). The paced
clock decides when a decision interval runs, never what it computes.

## Pace

`tools/service_pace.py` advances a session with no pacing and reports the
highest rate the paced clock can reach on the machine, with the number of
aircraft flying. The cost grows with the aircraft flying; the measures are in
[decisions.md](decisions.md), D-28.

## What the service does not do yet

A stepped clock, where the client advances N decision intervals. A log of
commands that replays a session bit for bit. Channels other than aircraft, such
as the queues of the droneports.
