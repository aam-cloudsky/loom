"""`FlightEvent` and event detection: read-only facts about the interval.

Taxonomy: "evaluation of trajectories/interactions to produce events. It
must not alter the pilot decision or mutate the final state." Per
`flight_dynamics_implementation_plan.md`'s Slice 7 goal ("start with only
events justified by current requirements... especially collision"), V1
implements exactly one event: `CollisionEvent`.

## Why closest-point-of-approach, and why linear interpolation

`Trajectory` deliberately does not store acceleration
(`flight_dynamics_flow_architecture.md`, "Trajectory": "do not
over-generalize... before the event requirements demand it"), only the
interval's endpoints. Checking only the two endpoints would violate the
taxonomy's requirement that a trajectory be "sufficient for... supported
event detection" and "not merely the global state at t+delta_t" -- two
aircraft can cross paths and separate again entirely between samples.

V1 therefore checks the **closest point of approach (CPA)** between each
pair of trajectories, under a **linear interpolation** of position between
each trajectory's own endpoints (not the true constant-acceleration
parabola of Eq. 1). This is a standard, closed-form technique: relative
position is `dp(s) = dp0 + s*(dp1 - dp0)` for `s in [0, 1]`, so `||dp(s)||^2`
is a single quadratic in `s`, minimized in closed form -- no root-finding,
no iteration. It is a deliberate simplification (`not_to_do.md`:
"`Trajectory` is not required to become a general-purpose
continuous-geometry framework in V1"): for the small `delta_t` a
flight-dynamics step uses, and given `control.py`'s car-following law
already maintains a safety margin along each lane (equations.md, Eq. 12-13
and its collision guard), linear CPA is a reasonable and much simpler
secondary check across lanes. The true quadratic-path CPA is recorded
below as future work if Slice 9's end-to-end scenario needs the extra
precision.

Aircraft are modeled as point particles throughout Loom (no radius field
exists anywhere in `loom.models`), so "collision" here means the CPA
distance falling within `COLLISION_TOLERANCE` of zero, not within some
invented physical size.

`FlightEvents` and `detect_events_from_trajectories` (Slice 8) are the
Reed-flow-facing counterpart to `detect_events`, added for flow
composition (`flow.py`). `detect_events` itself is unchanged: it keeps
consuming a plain `tuple[Trajectory, ...]`, matching its existing Slice 7
tests. `FlightEvents` exists because Reed
(`reed.composition.flow.artifact_dependency_graph.ArtifactDependencyGraph`)
routes flow artifacts by `type(value)`, and a bare `tuple[FlightEvent,
...]` return value is, at runtime, plain `tuple` -- no different from any
other tuple-shaped value. Wrapping it in its own frozen dataclass keeps
this artifact's identity unambiguous and consistent with `Observations`/
`ControlCommands`/`Trajectories` (see `observation.py`'s module
docstring), even though no other node in this V1 flow happens to produce
a bare tuple today.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from loom.models.aircraft import AircraftId
from loom.nodes.flight_dynamics.trajectory import Trajectories, Trajectory

COLLISION_TOLERANCE = 1e-6


class FlightEvent(Protocol): ...


@dataclass(frozen=True)
class CollisionEvent:
    aircraft_ids: tuple[AircraftId, AircraftId]
    time_offset: float


def _closest_approach(
    a: Trajectory, b: Trajectory, delta_t: float
) -> tuple[float, float]:
    """Closest distance and its time offset, under linear interpolation.

    Returns `(distance, time_offset)`, `time_offset` in `[0, delta_t]`.
    """
    relative_initial = b.initial_position - a.initial_position
    relative_final = b.final_position - a.final_position
    relative_delta = relative_final - relative_initial

    denominator = float(np.dot(relative_delta, relative_delta))
    if denominator == 0.0:
        # No relative motion under the linear model: the separation is
        # constant over the interval.
        return float(np.linalg.norm(relative_initial)), 0.0

    s = -float(np.dot(relative_initial, relative_delta)) / denominator
    s = max(0.0, min(1.0, s))
    closest = relative_initial + s * relative_delta
    return float(np.linalg.norm(closest)), s * delta_t


def detect_events(
    trajectories: tuple[Trajectory, ...],
    delta_t: float,
) -> tuple[FlightEvent, ...]:
    """Detect `CollisionEvent`s among `trajectories` over `[0, delta_t]`.

    Read-only (invariant I5): only reads `Trajectory` fields, never
    constructs or touches an `AircraftState`. Each unordered pair is
    checked exactly once, so no duplicate event is ever produced for the
    same pair.
    """
    events: list[FlightEvent] = []
    for i, a in enumerate(trajectories):
        for b in trajectories[i + 1 :]:
            distance, time_offset = _closest_approach(a, b, delta_t)
            if distance <= COLLISION_TOLERANCE:
                first, second = sorted((a.aircraft_id, b.aircraft_id))
                pair: tuple[AircraftId, AircraftId] = (first, second)
                events.append(
                    CollisionEvent(aircraft_ids=pair, time_offset=time_offset)
                )
    return tuple(events)


@dataclass(frozen=True)
class FlightEvents:
    """Fleet-wide `FlightEvent` collection produced by
    `detect_events_from_trajectories` (Slice 8).

    A distinct runtime type (not a bare `tuple`) -- see this module's
    docstring.
    """

    events: tuple[FlightEvent, ...]

    def __iter__(self) -> Iterator[FlightEvent]:
        return iter(self.events)

    def __len__(self) -> int:
        return len(self.events)


def detect_events_from_trajectories(
    trajectories: Trajectories, delta_t: float
) -> FlightEvents:
    """Reed-flow-facing wrapper around `detect_events` (Slice 8).

    Unwraps `trajectories` into the plain tuple `detect_events` already
    expects, and wraps its result into `FlightEvents`. No detection logic
    lives here -- see `detect_events` for that.
    """
    return FlightEvents(events=detect_events(tuple(trajectories), delta_t))
