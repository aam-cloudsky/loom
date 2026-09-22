"""Flight Dynamics flow composition.

This module declares the computational graph used to advance aircraft
flight dynamics over one simulation step.

The Flow is declarative and stateless. Runtime inputs such as aircraft
states, pilots, operating conditions, perception configuration, and the
simulation time step are fed to a Reed `Session` by
`flight_dynamics_step` (or by any other caller building its own
`Session` over `build_flow()`, e.g. `examples/flight_dynamics_viewer`).

The graph is:

    AircraftStates ───────────────┐
    OperatingConditionsSet ───────┼──► Perception ──► Observations
    PerceptionConfig ─────────────┘

    Observations ─────────────────┐
    Pilots ───────────────────────┼──► Control ──► ControlCommands
    DeltaT ────────────────────────┘

    AircraftStates ───────────────┐
    AircraftFleet ────────────────┼──► Kinematics ──► Trajectories
    ControlCommands ──────────────┤
    DeltaT ────────────────────────┘

    AircraftStates ───────────────┐
    Trajectories ─────────────────┴──► Final State ──► NextAircraftStates

    Trajectories ────────────────────► Event Detection ──► Events

Each stage declares its dependencies through its typed function signature.
Reed derives the artifact dependency graph from these types.

## `Sampled` inputs (Slice 10)

`AircraftFleet`, `Pilots`, `OperatingConditionsSet`, `PerceptionConfig`
and `DeltaT` do not change from one simulation step to the next within
one scenario (`docs/flight_dynamics_docs/implementation_state.md`,
"Key decisions already made") -- only `AircraftStates` does. Every node
below that consumes one of these five types marks it
`Annotated[T, Sampled]`: under Reed's default `ALL_INPUTS_CHANGED`
policy, a `Sampled` consumed type still has to be fed at least once
(`Session._is_fully_covered`) but its arrival never marks the node
fresh (`Session._record_input`) and is never required to be fresh again
for the node to re-fire. `AircraftStates` (and, downstream, the values
the flow itself produces each cascade -- `Observations`,
`ControlCommands`, `Trajectories`) are deliberately left as plain,
unmarked (TRIGGERING) parameters: they are exactly what should mark a
node fresh again on every step.

This is what makes the intended calling pattern correct: feed the five
`Sampled` artifacts once, then call `session.invoke(states)` (or
`session.feed(states); session.push()`) once per simulation step --
without this, a caller holding one `Session` open across many steps
would have to re-feed every input on every step for
`ALL_INPUTS_CHANGED` to re-fire anything, defeating the point of a
long-lived `Session`. `flight_dynamics_step` below does exactly this,
once per call (a fresh `Session` every call, so re-feeding is not an
issue there either way); `examples/flight_dynamics_viewer`'s driver
does it once for a whole multi-step run.
"""

from __future__ import annotations

from collections.abc import Mapping
from types import MappingProxyType
from typing import Annotated

from reed import Flow, Sampled

from loom.models.aircraft import Aircraft, AircraftId, AircraftStates
from loom.models.operating_conditions import OperatingConditions
from loom.nodes.flight_dynamics.artifacts.control import (
    ControlCommands,
)
from loom.nodes.flight_dynamics.artifacts.events import Events
from loom.nodes.flight_dynamics.artifacts.inputs import (
    AircraftFleet,
    DeltaT,
    OperatingConditionsSet,
    PerceptionConfig,
    Pilots,
)
from loom.nodes.flight_dynamics.artifacts.observation import Observations
from loom.nodes.flight_dynamics.artifacts.state import NextAircraftStates
from loom.nodes.flight_dynamics.artifacts.trajectory import Trajectories
from loom.nodes.flight_dynamics.stages.control import decide_all
from loom.nodes.flight_dynamics.stages.event_detection import (
    detect_events_from_trajectories,
)
from loom.nodes.flight_dynamics.stages.final_state import (
    apply_trajectories_all,
)
from loom.nodes.flight_dynamics.stages.kinematics import (
    propagate_all,
)
from loom.nodes.flight_dynamics.stages.perception import (
    perceive_all,
)
from loom.pilots import Pilot


def perception(
    states: AircraftStates,
    operating_conditions: Annotated[OperatingConditionsSet, Sampled],
    config: Annotated[PerceptionConfig, Sampled],
) -> Observations:
    """Build pilot observations from the current aircraft-state snapshot."""
    return perceive_all(
        states=states,
        operating_conditions=operating_conditions.by_aircraft,
        radius=config.radius,
    )


def control(
    observations: Observations,
    pilots: Annotated[Pilots, Sampled],
    delta_t: Annotated[DeltaT, Sampled],
) -> ControlCommands:
    """Evaluate each pilot against its current observation."""
    return decide_all(
        observations=observations,
        pilots=pilots.by_aircraft,
        delta_t=delta_t.seconds,
    )


def kinematics(
    states: AircraftStates,
    commands: ControlCommands,
    aircraft: Annotated[AircraftFleet, Sampled],
    delta_t: Annotated[DeltaT, Sampled],
) -> Trajectories:
    """Propagate aircraft according to the issued control commands."""
    return propagate_all(
        states=states,
        commands=commands,
        aircraft=aircraft.by_id,
        delta_t=delta_t.seconds,
    )


def final_state(
    states: AircraftStates,
    trajectories: Trajectories,
) -> NextAircraftStates:
    """Materialize the next aircraft-state snapshot."""
    return apply_trajectories_all(
        states=states,
        trajectories=trajectories,
    )


def event_detection(
    trajectories: Trajectories,
    delta_t: Annotated[DeltaT, Sampled],
) -> Events:
    """Detect flight events occurring during the simulation interval."""
    return detect_events_from_trajectories(
        trajectories=trajectories,
        delta_t=delta_t.seconds,
    )


def build_flow() -> Flow:
    """Build the Flight Dynamics artifact dependency graph."""
    flow = Flow()

    flow.add(perception)
    flow.add(control)
    flow.add(kinematics)
    flow.add(final_state)
    flow.add(event_detection)

    return flow


def flight_dynamics_step(
    states: AircraftStates,
    *,
    aircraft: Mapping[AircraftId, Aircraft],
    pilots: Mapping[AircraftId, Pilot],
    operating_conditions: Mapping[AircraftId, OperatingConditions],
    radius: float,
    delta_t: float,
) -> tuple[AircraftStates, Events]:
    """Advance one simulation step: (X_t) -> (X_{t+delta_t}, Events).

    A single-step facade over `build_flow()` and a Reed `Session`
    (Slice 10, restoring Slice 8/9's facade of the same name against the
    `artifacts`/`stages`/`pilots` layout and the new `Session`/`Sampled`
    API). Builds one fresh `Flow` and `Session` per call, feeds every
    `Sampled` (run-scoped) input exactly once, then `session.invoke(states)`
    to fire the cascade and read back the result.

    Ownership boundary (`flight_dynamics_flow_architecture.md`): this
    function owns exactly one step. Multi-step orchestration -- looping
    this call, feeding each step's returned `AircraftStates` back in as
    the next call's `states` -- is the caller's responsibility, not
    this flow's (see `examples/flight_dynamics_viewer`'s driver for such
    a caller, built to reuse one `Flow`/`Session` across many steps
    instead of rebuilding one per call, unlike this function).

    Returns a plain `AircraftStates`, not the internal `NextAircraftStates`
    the flow actually produces: Reed's `Session` dispatches a fed value by
    its exact runtime type, so returning `NextAircraftStates` directly
    would mean the *next* call's `states=` argument -- if a caller fed it
    straight back in -- finds zero consumers (`Perception`/`Kinematics`
    only consume `AircraftStates`) and silently produces nothing. This
    rewrap is what makes `states = flight_dynamics_step(states, ...)[0]`,
    called in a loop, safe.
    """
    flow = build_flow()
    session = flow.session()

    session.feed(AircraftFleet(by_id=MappingProxyType(dict(aircraft))))
    session.feed(Pilots(by_aircraft=MappingProxyType(dict(pilots))))
    session.feed(
        OperatingConditionsSet(
            by_aircraft=MappingProxyType(dict(operating_conditions))
        )
    )
    session.feed(PerceptionConfig(radius=radius))
    session.feed(DeltaT(seconds=delta_t))

    snapshot = session.invoke(states)

    next_states = snapshot[NextAircraftStates]
    events = snapshot[Events]

    return AircraftStates(states=next_states.states), events
