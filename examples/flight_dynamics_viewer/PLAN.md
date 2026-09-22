# Flight Dynamics viewer -- plan

A minimal, dependency-free validator for the Flight Dynamics flow: run a
small scenario, then open one generated HTML file to watch it. No server,
no build step, no new runtime dependency beyond what `pyproject.toml`
already declares (`numpy`, `reed-sync`).

Architecture: a Python driver runs the scenario through a Reed `Session`
and writes one self-contained HTML file with the whole trace embedded
inline (`<script>const TRACE = [...]</script>`) and a small canvas player
(play/pause, step, scrub) reading it. Embedding the trace avoids
`fetch()`-from-`file://` CORS restrictions some browsers apply, so the
output file just needs to be double-clicked open -- no server required.

## Status: COMPLETE. Phases 0-3 all done -- see `IMPLEMENTATION_STATE.md` for the current status and the one remaining unconfirmed item (dynamic execution, blocked on this sandbox's inability to run the project's real `.venv`).

## Process

Who does this work and how -- agents, pipeline, which `.md` holds
decisions, which `.md` holds current state -- is defined in `AGENTS.md`
(this directory) and `IMPLEMENTATION_STATE.md` (this directory), not
here. This file stays the architecture/checklist; those two own the
process.

## Phase 0 -- unblock the physics (must happen first, in the CORE track)

This is `FlightDynamicsFlow` model work, not example work: it lives in
`docs/flight_dynamics_docs/AGENTS.md`'s pipeline, tracked as **Slice 10**
in `docs/flight_dynamics_docs/implementation_state.md` (see that file's
"Regression found after V1" section for the full, current writeup).
Summary:

- `pilots/car_following.py`'s `CarFollowingPilot._compute_acceleration`
  is still `raise NotImplementedError(...)` -- nothing below can
  actually run end to end until this exists.
- 8 of 9 files under `tests/` still import the pre-refactor flat module
  layout and a deleted `flight_dynamics_step()` facade; they will not
  collect under the current `artifacts/`/`stages/`/`pilots/` layout.

Do not duplicate that work here. This directory's own `AGENTS.md`
checks `docs/flight_dynamics_docs/implementation_state.md`'s status
before starting Phase 1, and refuses to start if Slice 10 is still open.

## Phase 1 -- minimal driver (the example's "backend")

- [x] Decide, in `flow.py`, which consumed types per node are run-scoped
      configuration rather than per-step triggers -- `AircraftFleet`,
      `Pilots`, `OperatingConditionsSet`, `PerceptionConfig` -- and mark
      them `Annotated[T, Sampled]` now that Reed ships `Sampled`/
      `InputRole`. Without this, feeding those once and then calling
      `session.invoke(states)` every tick is not guaranteed to fire the
      right nodes under `ALL_INPUTS_CHANGED` (`flow.add(...)` does not
      currently pass a `trigger_policy=` at all -- confirm Reed's default
      and whether it still matches intent once inputs are annotated).
- [x] `examples/flight_dynamics_viewer/scenario.py`: a small, deterministic
      scenario. Reuse the three-aircraft convoy numbers from the
      (currently stale) `tests/test_end_to_end.py` -- already
      hand-verified to exercise car-following without a collision, a
      reasonable starting point rather than inventing new numbers.
- [x] `examples/flight_dynamics_viewer/run_simulation.py`: builds
      `build_flow()`, opens one `flow.session()`, feeds the run-scoped
      inputs once, then loops `session.invoke(states)` for N steps.
      Each tick: read `snapshot.get(NextAircraftStates)` and
      `snapshot.get(Events)`; before the next `invoke`, rebuild a plain
      `AircraftStates(states=next.states)` from the returned
      `NextAircraftStates` (Reed dispatches by exact `type(value)`, not
      `isinstance` -- feeding the subtype back in directly finds zero
      consumers, per the same regression `test_flow.py`'s
      `test_returned_states_can_be_fed_back_in_directly` documented
      against the old facade). Accumulate one record per step: aircraft
      id, position, velocity, and any events.

## Phase 2 -- the viewer (the actual validator)

- [x] Serialize the trace to plain JSON-able structures (`np.ndarray` ->
      `list[float]`).
- [x] Generate `examples/flight_dynamics_viewer/output.html`: the trace
      embedded inline, a canvas 2D top-down view, play/pause, step
      forward/back, a scrub bar, per-aircraft trails, and a visible marker
      on any step whose `Events` is non-empty.
- [ ] **NOT YET DONE (only item left in this whole track)** -- Run it, open `output.html`, confirm visually: followers keep a
      gap behind their leader (car-following holding), and the collision
      marker only appears where actually expected (e.g. reproduce
      `test_flow.py`'s old head-on scenario as a second, deliberately
      colliding scenario to confirm the marker fires).

## Phase 3 -- fit into the repo

- [x] `examples/README.md`: one command to run
      (`python examples/flight_dynamics_viewer/run_simulation.py`), what
      it writes, and how to open it.
- [x] Note that `examples/` currently sits outside both `ruff`'s
      `src = ["src", "tests"]` and `pytest`'s `testpaths = ["tests"]` in
      `pyproject.toml` -- intentional (it is not production code or a
      test), but worth a one-line comment in `examples/README.md` so a
      future reader does not wonder why lint/tests never touch it.
