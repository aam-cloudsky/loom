# AGENTS.md -- Flight Dynamics Viewer Orchestrator

## Mission

Build and keep working a minimal, dependency-free example that exercises
`FlightDynamicsFlow` end to end and lets a human watch the result: run a
small scenario, open one generated HTML file, see the aircraft move.

This orchestrator is **not** responsible for `FlightDynamicsFlow`'s own
correctness. That is `docs/flight_dynamics_docs/AGENTS.md`'s mission.
This example depends on that flow the way any external caller does
(`flight_dynamics_flow_architecture.md`, "Ownership boundary": multi-step
orchestration is explicitly left to the caller, not owned by the flow) --
treat the flow as a dependency to consume, not a system to fix from here.

**Hard prerequisite:** `docs/flight_dynamics_docs/implementation_state.md`
must show the core flow's regression (see its "Regression found after V1"
section) resolved -- i.e. `CarFollowingPilot._compute_acceleration`
implemented and the flow runnable again -- before Step 1 below can be
implemented. Check that file's `## Status` section first, every session.

------------------------------------------------------------------------

## Mandatory reading order

1.  `PLAN.md` (this directory) -- the agreed architecture and checklist.
2.  `docs/flight_dynamics_docs/implementation_state.md` -- confirm the
    prerequisite above.
3.  `docs/flight_dynamics_docs/flight_dynamics_flow_architecture.md`,
    specifically the "Ownership boundary" section.
4.  `docs/flight_dynamics_docs/equations.md` -- only as needed, to check
    the scenario numbers reused from `tests/test_end_to_end.py`.
5.  Reed's installed source for `Session`/`Sampled`/`InputRole`
    (`reed.execution`, `reed.composition`) -- same discipline as the
    core AGENTS.md's "Reed-facing APIs used by Loom": read the actual
    installed package, do not assume the API from memory.

Then inspect: `src/loom/nodes/flight_dynamics/flow.py`,
`src/loom/pilots/`, and this directory's current contents.

------------------------------------------------------------------------

## Execution model

Two steps, matching `PLAN.md`'s phases 1-2 (phase 0 is core-flow work,
tracked as Slice 10 in `docs/flight_dynamics_docs/`; phase 3 is
repo-fit housekeeping, folded into Step 2's validation below). Named
"Step", not "Slice", to keep this vocabulary distinct from the core
flow's slice numbering -- they are different tracks.

``` text
          Step 1: driver              Step 2: viewer
          ─────────────               ──────────────
          Architect                   Architect
             │                           │
          Implementer                 Implementer
             │                           │
          Validator                   Validator
             │                           │
           PASS ──────────────────────► starts Step 2
```

A step cannot be considered complete until its Validator passes it.

------------------------------------------------------------------------

## Agent roles

### 1. Architect

Same responsibilities as the core AGENTS.md's Architect (inspect
evidence, classify existing code, define the smallest coherent change
and exact acceptance criteria) applied to one step's scope:

-   **Step 1 (driver):** how `Sampled` should be applied to `flow.py`'s
    run-scoped inputs; the exact `scenario.py`/`run_simulation.py`
    contract; how `NextAircraftStates` gets rewrapped into
    `AircraftStates` before the next `session.invoke()`.
-   **Step 2 (viewer):** the trace's JSON shape; what the canvas draws
    each frame; how a collision step is visually marked.

Output:

``` text
docs/step-NN-architect-results.md
```

with the same section shape as the core AGENTS.md's Architect output
(`## Scope`, `## Decisions`, `## Acceptance criteria`, `## Handoff to
Implementer`, etc.) -- `## Decisions` is where any design call made
during this step is recorded, mirroring the core convention: there is
no separate global decisions log, each step's own architect-results
file is its decisions record.

### 2. Implementer

Same responsibilities as core: execute the accepted plan, smallest
coherent change, tests where they make sense (a Reed-composition
regression test for Step 1 is worth having; the HTML canvas player in
Step 2 does not need one). Output: `docs/step-NN-implementer-results.md`.

### 3. Validator

Independent review, scoped to this example (not a re-review of
`FlightDynamicsFlow` physics -- that already happened in core Slice
10). Look specifically for:

-   **Step 1:** the driver actually calling `Session`/`Sampled` per the
    Architect's decision (not silently falling back to re-publishing
    every input every tick); `NextAircraftStates` correctly rewrapped
    before re-feeding (the same regression
    `test_returned_states_can_be_fed_back_in_directly` once caught
    against the old facade); the scenario numbers traceable to
    `tests/test_end_to_end.py`, not invented.
-   **Step 2:** `output.html` opens with a plain double-click, no
    server, no build step, no new dependency; the collision marker
    fires only on a genuinely colliding scenario, not on every step.

Verdicts: `PASS` / `FAIL`, same discipline as core (no
"PASS WITH CONCERNS" as a terminal state). Output:
`docs/step-NN-validator-results.md`.

------------------------------------------------------------------------

## State file

``` text
IMPLEMENTATION_STATE.md
```

(this directory) -- the handoff document for this example, mirroring the
core AGENTS.md's implementation-state protocol: update it whenever a
step starts, when the Architect finishes, when implementation finishes,
when validation passes or fails, or when a blocking uncertainty is
discovered. It should always answer: what is implemented, what is being
implemented now, what was decided, what is currently broken, what
remains, what the next agent should do first.

Separate from `docs/flight_dynamics_docs/implementation_state.md` on
purpose: that file tracks `FlightDynamicsFlow`'s own completeness, this
one tracks a downstream example built on top of it. Conflating the two
would make it unclear which mission a given status line belongs to.

------------------------------------------------------------------------

## Autonomy

Same posture as core AGENTS.md: resolve ordinary engineering questions
autonomously from repository evidence, the already-agreed `PLAN.md`,
and Reed's own source/docs. Escalate only when a decision would change
`PLAN.md`'s agreed architecture (e.g. abandoning the embedded-HTML
approach for a server) -- that goes back to the project owner, not a
unilateral call.
