# Step 02 — Architect results (viewer)

## Scope

The viewer half of `run_simulation.py`: `_trace_json()` (serialize a
scenario + its `StepRecord`s to plain JSON), `render_html()` (embed the
trace into a self-contained HTML page), and `main()` (CLI entry point
tying `scenario.py` + `run()` + `render_html()` together and writing the
output file). Implemented in the same file as Step 1's driver — see
`step-01-architect-results.md`, Decision 4, for why, and treat that
decision as inherited here rather than re-litigated.

## Repository evidence

`PLAN.md`'s Phase 2 checklist is the direct spec: embed the trace inline
(avoids `fetch()`-from-`file://` CORS restrictions some browsers apply
to loading a separate JSON file, so the output just needs a
double-click), a canvas 2D top-down view, play/pause/step/scrub, trails,
and a visible marker on any step with a non-empty `Events`. Phase 2 also
directs reproducing the head-on scenario to confirm the marker fires —
already available via Step 1's `head_on_collision_scenario()`
(pulled forward into Step 1, per that step's Decision 3).

## Existing implementation inventory

`StepRecord` (Step 1) already carries exactly what the viewer needs per
step: `positions` (per-aircraft x/y) and `collisions` (aircraft-id
pairs). No new data needs to flow out of `run()` for this step.

## Applicable invariants

None of the 12 core invariants apply directly to a static HTML/JS
artifact with no Reed involvement; the relevant constraint here is
`AGENTS.md`'s own Step 2 validator checklist ("opens with a plain
double-click, no server, no build step, no new dependency").

## Decisions

1.  **Embed the trace as one inline `<script>const TRACE = {...}
    </script>` JSON literal**, not a separate `.json` file fetched at
    load time. Per `PLAN.md`'s own stated reason: some browsers block
    `fetch()` against `file://` URLs (CORS), which would silently break
    the double-click-to-open promise on exactly the browsers most likely
    to be used casually. A single file with everything inline has no
    such failure mode.
2.  **Frame 0 is the scenario's initial state; frame N (`N >= 1`) is
    `TRACE.steps[N-1]`.** This lets the player show "before anything
    happened" as a real, scrubbable frame rather than starting the timel
    ine at step 1 with no way to see the starting positions.
3.  **Collision marker keyed off `StepRecord.collisions` directly**, not
    re-derived in JS from positions. The Python side already has the
    authoritative `CollisionEvent` data from Reed's own event-detection
    stage; re-deriving "are these two aircraft colliding" from raw
    coordinates in JavaScript would be a second, independent (and
    possibly inconsistent) implementation of a check the flow already
    performs. The marker is drawn at the midpoint between the two
    aircraft named in each colliding pair for that frame.
4.  **Vanilla JS, no framework, no build step**, per `AGENTS.md`'s
    "dependency-free" mission and `PLAN.md`'s explicit "no new runtime
    dependency" constraint. Canvas 2D is a browser built-in; no bundler,
    no `npm install`, nothing beyond what a browser already ships.
5.  **Dark, minimal styling** (inline `<style>`, no external stylesheet)
    — consistent with "self-contained," and avoids Google Fonts/CDN
    dependencies that would make the file fail offline.
6.  **Auto-fit view bounds computed from the whole trace up front**
    (`bounds()`, scanning every step's every position once at load),
    rather than a fixed hard-coded viewport. Scenario-agnostic: the same
    viewer code works unmodified for the convoy scenario's ~2000-unit
    corridor and the collision scenario's ~20-unit intersection without
    per-scenario tuning.

## Alternatives considered

-   A separate `trace.json` file next to `output.html`, loaded via
    `fetch()` — rejected per Decision 1 (CORS risk on `file://`).
-   A 3D or SVG renderer instead of canvas 2D — rejected as
    disproportionate for a top-down, planar (z locked at 0) domain;
    canvas 2D is the simplest tool that fits the data.
-   Deriving collisions from a distance threshold in JS instead of
    trusting `StepRecord.collisions` — rejected per Decision 3.

## External evidence, if used

None beyond browser-standard Canvas 2D API knowledge (no external
library, per Decision 4).

## Exact files/interfaces affected

`examples/flight_dynamics_viewer/run_simulation.py` (viewer half:
`_HTML_TEMPLATE`, `_trace_json()`, `render_html()`, `main()`). No other
files.

## Acceptance criteria

1.  `output.html` is a single self-contained file: no external
    `<script src=...>`, no external `<link rel=stylesheet...>`, no
    `fetch()` calls.
2.  The embedded JS is syntactically valid and does not throw when
    exercised against a representative trace.
3.  The collision marker appears only on frames whose
    `StepRecord.collisions` is non-empty.
4.  `main()` supports `--scenario convoy|collision` and writes to the
    documented default filename per scenario.
5.  `examples/README.md` documents the one command to run and the
    `examples/` exclusion from `ruff`/`pytest` (`PLAN.md` Phase 3).

## Required tests

None (static HTML/JS artifact, outside `pytest`'s `testpaths` by
design). Verification is the syntax/smoke check described in the
Implementer and Validator docs.

## Risks

Same sandbox limitation as Step 1 for the Python glue. Partially
mitigated for the JS specifically: this sandbox has Node.js available,
so the embedded JavaScript (unlike the Python driver) *can* be
dynamically syntax-checked and smoke-run here against a stubbed DOM —
see Implementer/Validator docs for what that did and did not prove.

## Handoff to Implementer

Proceed with Decisions 1-6. No open questions.
