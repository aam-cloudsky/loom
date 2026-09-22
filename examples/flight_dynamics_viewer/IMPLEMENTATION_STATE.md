# Flight Dynamics Viewer -- Implementation State

## Status

**Phase:** Step 1 and Step 2 both COMPLETE. Validator verdict `PASS` for
both (`docs/step-01-validator-results.md`, `docs/step-02-validator-results.md`),
each with the same one non-blocking follow-up: this example has never
actually been *run*. See "What is currently broken" below -- it is not
broken, it is simply unconfirmed by dynamic execution, for the same
environment reason recorded throughout this whole track and the core
Slice 10 docs.

**Current objective:** none in this track. The one remaining action is
outside any agent's reach from here -- see "What the next agent should
do first".

## What is implemented

-   `scenario.py`: `Scenario` dataclass, `convoy_scenario()` (three-aircraft,
    collision-free, 8 steps -- numbers from `tests/test_end_to_end.py`),
    `head_on_collision_scenario()` (two-aircraft, deliberately colliding,
    1 step -- numbers from `tests/test_flow.py::
    test_flow_detects_a_genuine_collision_end_to_end`), `SCENARIOS`
    registry.
-   `run_simulation.py`: `run(scenario)` -- one long-lived Reed `Session`
    per run, `Sampled` inputs fed once, `session.invoke(states)` looped
    per step, `NextAircraftStates` rewrapped before each re-feed;
    `_trace_json()`/`render_html()` -- serializes the trace and embeds it
    into a self-contained HTML page with a canvas 2D top-down player
    (play/pause/step/scrub, per-aircraft trails, a collision marker keyed
    off `StepRecord.collisions`); `main()` -- CLI (`--scenario`, `--out`)
    writing `output.html`/`output_<scenario>.html`.
-   `examples/README.md`: the one command to run, what it writes, the
    `examples/` lint/test exclusion note.
-   `docs/step-01-{architect,implementer,validator}-results.md`,
    `docs/step-02-{architect,implementer,validator}-results.md`: full
    process record for both steps.

## What is being implemented now

Nothing. Both steps are complete.

## What was decided

See `docs/step-01-architect-results.md` and
`docs/step-02-architect-results.md`, "## Decisions" -- each step's own
file is its decisions record (this file does not duplicate them). The
two decisions most worth knowing without opening those files: (1) the
driver and viewer ended up in one file (`run_simulation.py`) despite
being governed as separate Steps -- a deliberate call, not an oversight
(step-01 Decision 4); (2) two scenarios exist (`convoy`, `collision`),
both with numbers reused verbatim from already-passing core tests, no
invented physics inputs.

## What is currently broken

Nothing known to be broken. What is unconfirmed: `run_simulation.py`
has never actually been executed against real `reed`/`numpy`/`loom` --
this `examples/` directory was built entirely from a `device_bash`
sandbox that cannot run this project's own `.venv` (same root cause as
core Slice 10; see `docs/step-01-validator-results.md`/
`docs/step-02-validator-results.md`, "Tooling/package validation", for
the full explanation). The embedded JavaScript is the one exception --
it was independently syntax-checked AND dynamically smoke-run with
Node.js in this sandbox (including the collision-marker branch
specifically), which the Python driver/viewer glue could not be.

## What remains

One command, in a real Terminal on the project owner's machine:

```bash
uv run python examples/flight_dynamics_viewer/run_simulation.py
uv run python examples/flight_dynamics_viewer/run_simulation.py --scenario collision
```

Then open both `output.html` and `output_collision.html` in a browser
and visually confirm: the convoy scenario's followers hold a gap behind
their leaders with no collision marker ever appearing; the collision
scenario shows the red X marker fire on its one step. If either fails or
looks wrong, that is a genuine defect to report and fix -- not expected,
given the static/manual verification recorded in the Step 1/Step 2
Validator docs, but not yet excluded either.

## What the next agent should do first

1.  If the project owner reports the command above ran and both files
    look correct: this track is fully closed, nothing further to do.
2.  If it fails or looks wrong: read the specific error or visual
    problem, then read `docs/step-01-validator-results.md` and
    `docs/step-02-validator-results.md` first (they record exactly what
    was and was not verified, and why) before touching code -- the
    failure is likely to fall exactly in the gap those docs already flag
    (an assumption about Reed's runtime behavior that could only be
    checked by reading source, not by running it).
3.  If asked to extend this example (more scenarios, a velocity readout,
    a packaged Node-based JS test) -- see each step's Validator doc,
    "Non-blocking future work", for the specific ideas already
    identified.
