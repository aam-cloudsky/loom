"""`FlightDynamicsFlow`: wires Slices 3-7 together with Reed (Slice 8).

Implements flight_dynamics_flow_architecture.md's proposed dataflow:

    AircraftStates -> Perception -> Control -> Kinematics
    AircraftStates ---------------------------> Final State
    Kinematics/Trajectories ------------------> Final State
    Kinematics/Trajectories ------------------> Event Detection

as a `reed.Flow`: `AircraftStates -[Perception]-> Observations
-[Control]-> ControlCommands -[Kinematics]-> Trajectories`, with
`Trajectories` joined against the original `AircraftStates` at
`[Final State] -> NextAircraftStates` and independently consumed by
`[Event Detection] -> Events`.

## Two Reed constraints this design works around

Both were discovered by inspecting `reed`'s actual source (per AGENTS.md's
source-of-truth precedence and the external research protocol), not
guessed at:

1.  **Self-flow is a hard error, not a style question.**
    `reed.composition.node.domain_signature.DomainNodeSignatureParser.
    _validate_self_flow` raises `TypeError` at `Flow.add(...)` time if a
    node's produced type is also one of its consumed types
    (architectural_invariants.md #11). Final State must consume the
    common `AircraftStates` snapshot (the flow architecture doc: "The
    same AircraftStates snapshot must feed both Perception and Final
    State") while producing the *next* snapshot -- reusing
    `AircraftStates` as both would be self-flow. `final_state.py`'s
    `NextAircraftStates` (a trivial, field-free subclass) resolves this:
    it is a distinct runtime type, so Reed accepts it, and -- correctly
    for this flow's own scope -- nothing inside this Flow consumes it, so
    `Run.publish(...)`'s automatic propagation cascade
    (`reed.execution.run.Run.publish`) does not loop the simulation
    forward on its own. Multi-step orchestration belongs to whatever
    calls `flight_dynamics_step` repeatedly, not to this flow
    (flight_dynamics_flow_architecture.md, "Ownership boundary": this
    flow does not own "simulation-clock advancement" or "global
    orchestration"). `NextAircraftStates` is internal plumbing only --
    `flight_dynamics_step` converts back to plain `AircraftStates` before
    returning, so a caller chaining steps never has to think about it
    (see that function's own docstring for why this conversion is not
    merely tidiness but required correctness).

2.  **Reed routes every artifact by `type(value)`, not by a declared
    annotation.** `reed.composition.flow.artifact_dependency_graph.
    ArtifactDependencyGraph` keys producers/consumers by the *runtime*
    type of the value a node returns. Every fleet-wide collection this
    flow moves between stages (`Observations`, `ControlCommands`,
    `Trajectories`) was, before this slice, a bare `Mapping` type alias --
    at runtime, plain `dict`, indistinguishable from any other
    `dict`-shaped artifact. `observation.py`, `control.py`, `trajectory.py`
    and `event_detection.py` each now define their fleet-wide collection
    as its own frozen dataclass for exactly this reason (see
    `observation.py`'s module docstring for the fullest account).

## What is a Reed artifact here, and what is closed-over configuration

Only the genuinely time-varying, inter-stage values are modeled as
Reed-typed artifacts: `AircraftStates` (the step's input), `Observations`,
`ControlCommands`, `Trajectories`, `NextAircraftStates`, `Events`.
Per-aircraft physical limits (`Aircraft`), pilot assignment
(`Mapping[AircraftId, Pilot]`), mission input (`OperatingConditions`),
the perception radius, and `delta_t` do not change mid-step in V1 --
flight_dynamics_flow_architecture.md's own diagram already treats
`Pilot(s)` and `delta_t` as external inputs to specific stages, not
values that flow node-to-node. `build_flow` closes each node function
over this configuration instead of inventing a "fleet configuration"
Reed artifact no completed slice requires
(not_to_do.md: prefer "the smallest complete transition").
"""

from __future__ import annotations

from collections.abc import Mapping

from reed import Flow
from reed.observability.presentation import PresentationPolicy

from loom.models.aircraft import Aircraft, AircraftId, AircraftStates
from loom.nodes.flight_dynamics.control import (
    ControlCommands,
    Pilot,
    decide_all,
)
from loom.nodes.flight_dynamics.event_detection import (
    Events,
    detect_events_from_trajectories,
)
from loom.nodes.flight_dynamics.final_state import (
    NextAircraftStates,
    apply_trajectories_all,
)
from loom.nodes.flight_dynamics.kinematics import propagate_all
from loom.nodes.flight_dynamics.observation import Observations
from loom.nodes.flight_dynamics.operating_conditions import OperatingConditions
from loom.nodes.flight_dynamics.perception import perceive_all
from loom.nodes.flight_dynamics.trajectory import Trajectories


def build_flow(
    *,
    aircraft: Mapping[AircraftId, Aircraft],
    pilots: Mapping[AircraftId, Pilot],
    operating_conditions: Mapping[AircraftId, OperatingConditions],
    radius: float,
    delta_t: float,
) -> Flow:
    """Compose one `FlightDynamicsFlow` bound to this step's configuration.

    Every registered node closes over `aircraft`/`pilots`/
    `operating_conditions`/`radius`/`delta_t` -- see this module's
    docstring for why those are configuration, not Reed artifacts. Each
    node function is otherwise a thin adapter onto an already-implemented,
    already-tested pure function (`perceive_all`, `decide_all`,
    `propagate_all`, `apply_trajectories_all`,
    `detect_events_from_trajectories`); no decision logic is duplicated
    here.
    """
    flow = Flow()

    def perception(states: AircraftStates) -> Observations:
        return perceive_all(states, operating_conditions, radius)

    def control(observations: Observations) -> ControlCommands:
        return decide_all(observations, pilots, delta_t)

    def kinematics(states: AircraftStates, commands: ControlCommands) -> Trajectories:
        return propagate_all(states, commands, aircraft, delta_t)

    def final_state(
        states: AircraftStates, trajectories: Trajectories
    ) -> NextAircraftStates:
        return apply_trajectories_all(states, trajectories)

    def event_detection(trajectories: Trajectories) -> Events:
        return detect_events_from_trajectories(trajectories, delta_t)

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
    observability: str | PresentationPolicy | None = "silent",
) -> tuple[AircraftStates, Events]:
    """Advance `states` by one `delta_t`, per this flow's own conceptual
    transition (flight_dynamics_flow_architecture.md, "Purpose"):

        F_flight: (X_t, Pi, delta_t) -> (X_{t+delta_t}, E_[t, t+delta_t])

    Builds a fresh `Flow` (and therefore a fresh `Run`) for this one step:
    `Flow`/`Run` construction is a plain, cheap composition object (no
    I/O -- see `reed.Flow.__init__`/`reed.execution.run.Run.__init__`),
    and a fresh `Run` per step keeps this call side-effect-free and
    independent of any other step, matching invariant I7 (determinism)
    and this flow's ownership boundary (it does not own simulation-clock
    advancement across steps).

    `run.publish(states)` runs the whole cascade to quiescence in one
    call; its own return value is only the *first* iteration's direct
    result (`Observations`, from Perception -- see
    `reed.execution.run.Run.publish`'s docstring), not the step's overall
    result, so the actual outputs are read back from `run.repository`
    once the cascade has finished.

    `observability` defaults to Reed's own `"silent"` preset ("no
    terminal output at all -- e.g. Reed embedded inside another
    application", `reed.observability.presentation.PresentationPolicy.
    silent`) rather than `Flow.run(...)`'s own default (the `"nodes"`
    preset, which prints a line per node firing): this flow is exactly
    the embedded-library case that preset describes, and a step function
    called once per simulation tick should not print by default. Passed
    through unchanged for a caller who wants Reed's own terminal output
    (e.g. a demonstration script).

    Returns a plain `AircraftStates`, not `NextAircraftStates`:
    `NextAircraftStates` exists purely so Reed accepts Final State's
    signature (see this module's docstring, point 1) and never needs to
    leak past this function's boundary -- the architecture's own math
    does not distinguish X_t and X_{t+delta_t} by type, only by moment in
    time, and a caller chaining steps needs the result to be directly
    re-publishable as the next step's `states` without knowing about this
    flow's internal plumbing. `states` is normalized the same way on the
    way in, for the same reason: Reed's `Run.publish(...)` dispatches by
    the exact runtime `type(value)`, not by `isinstance`, so publishing a
    `NextAircraftStates` value directly -- for example, one returned by a
    naive earlier version of this function, or fed straight from another
    step's raw output -- would silently find zero consumers (Perception
    is registered against `AircraftStates`, not its subclass) and this
    function would raise below with no committed artifacts at all. This
    was caught by running an actual multi-step scenario during Slice 9,
    not anticipated in the abstract.
    """
    states = AircraftStates(states=tuple(states))

    flow = build_flow(
        aircraft=aircraft,
        pilots=pilots,
        operating_conditions=operating_conditions,
        radius=radius,
        delta_t=delta_t,
    )
    run = flow.run(observability=observability)
    run.publish(states)

    next_states_record = run.repository.get_artifact_record(NextAircraftStates)
    events_record = run.repository.get_artifact_record(Events)

    if next_states_record is None or events_record is None:
        raise RuntimeError(
            "FlightDynamicsFlow did not complete a full step: "
            f"next_states={'committed' if next_states_record else 'missing'}, "
            f"events={'committed' if events_record else 'missing'}"
        )

    next_states = next_states_record.value
    events = events_record.value
    assert isinstance(next_states, NextAircraftStates)
    assert isinstance(events, Events)
    return AircraftStates(states=next_states.states), events
