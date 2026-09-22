# Step 02 — Implementer results (viewer)

Executes `step-02-architect-results.md`'s six decisions.

## Changes made

-   **`_HTML_TEMPLATE`**: a single triple-quoted HTML string — inline
    `<style>` (dark theme, flex controls layout), a `<canvas id="stage"
    width="640" height="480">`, play/pause/step-back/step-forward
    buttons, a scrub `<input type="range">`, a step counter, a
    per-aircraft color legend, and an event line for collision text.
    `__TRACE_JSON__` is a literal placeholder substituted (via
    `str.replace`, not `str.format`, to avoid the CSS/JS braces in the
    template colliding with format-string syntax) with the actual JSON
    payload at render time.
-   Embedded JS: reads `TRACE` (scenario name/description, `aircraft_ids`,
    `initial_positions`, `steps[]`); assigns each aircraft a color from a
    fixed 6-color palette; computes `numFrames = steps.length + 1`
    (Decision 2); `bounds()` scans every frame's every position once to
    auto-fit the view (Decision 6); `toCanvas(x, y)` maps world
    coordinates to canvas pixels, uniform-scaled and Y-flipped so +y is
    "up"; `draw(frame)` renders per-aircraft trails (all frames up to
    `frame`, 40% opacity), current-frame markers with id labels, and — if
    `collisionsForFrame(frame)` is non-empty — a red X at the midpoint of
    each colliding pair plus a text line naming the pair(s) (Decision 3);
    play/pause runs a 400ms `setInterval` advancing one frame at a time
    and auto-stops at the last frame; step buttons and the scrub input
    each call `setFrame()` directly.
-   **`_trace_json(scenario, records)`**: builds the plain-dict payload
    (`scenario`, `description`, `aircraft_ids` sorted, `initial_positions`,
    `steps` — each with `step`/`time`/`positions`/`collisions`, all
    already-plain floats/strings from `StepRecord`, nothing needing a
    custom JSON encoder) and returns `json.dumps(payload)`.
-   **`render_html(scenario, records)`**: `_HTML_TEMPLATE.replace(
    "__TRACE_JSON__", _trace_json(scenario, records))`.
-   **`main()`**: `argparse` with `--scenario` (choices from
    `SCENARIOS`, default `convoy`) and `--out` (optional explicit path);
    resolves the default output filename (`output.html` for `convoy`,
    `output_<scenario>.html` otherwise) relative to the script's own
    directory via `Path(__file__).resolve().parent` (works regardless of
    the caller's cwd); runs the scenario, renders, writes the file, and
    prints a one-line summary (step count, collision-event count, "open
    it in a browser").
-   **`examples/README.md`** (new): one command to run
    (`uv run python examples/flight_dynamics_viewer/run_simulation.py`),
    what it writes, how to open it, the `--scenario collision` variant,
    and the one-line note that `examples/` sits outside `ruff`'s
    `src=[...]` and pytest's `testpaths=[...]` on purpose (`PLAN.md`
    Phase 3).

## Existing code reused

`StepRecord` and `Scenario` (Step 1) are consumed as-is; no changes to
either were needed for the viewer half.

## Files changed

```text
examples/flight_dynamics_viewer/run_simulation.py   (viewer half, same file as Step 1's driver)
examples/README.md                                    (new)
```

## Tests added/changed

None as `pytest` tests (outside `testpaths` by design). Added instead:
an ad hoc, throwaway Node.js smoke check (not committed to the
repository — a one-off verification step, described under "Commands/
checks executed").

## Commands/checks executed

1.  `python3 -m py_compile run_simulation.py` — clean (already covered
    by Step 1's check; re-run after the viewer half was added).
2.  **Extracted the embedded `<script>...</script>` block with a regex,
    substituted `__TRACE_JSON__` with a small representative sample
    payload (one aircraft, one step, no collisions), stubbed
    `document.getElementById` to return an object with the methods the
    script calls (`addEventListener`, `getContext` returning a
    no-op-method canvas-2d-context stand-in, plus `textContent`/
    `innerHTML`/`value`/`max`/`style`), and ran the result through
    `node --check` (syntax only) and then `node` directly (actually
    executes the module-level code, including the `draw(0)` call at the
    bottom of the script).** Both succeeded with no thrown error and no
    non-zero exit. This is genuine dynamic verification of the
    JavaScript — unlike the Python driver, Node.js is available in this
    `device_bash` sandbox, so this is not a substitute check, it is the
    real thing, for the JS half only.
3.  Manually re-read `_trace_json()`'s output shape against what the JS
    reads (`TRACE.scenario`, `.description`, `.aircraft_ids`,
    `.initial_positions`, `.steps[i].positions`, `.steps[i].collisions`)
    — every field the JS dereferences is produced by `_trace_json()`
    under the same key name; no mismatch found.

## Results

-   `py_compile`: clean.
-   Node.js syntax check (`node --check`): passed.
-   Node.js smoke run (actual execution against stubbed DOM + sample
    data): passed, no exceptions, `draw(0)` completed.
-   Manual JSON-shape cross-check: no field-name mismatch between
    Python's `_trace_json()` output and the JS's `TRACE.*` accesses.
-   **Still not verified:** the actual visual output in a real browser
    (does the canvas render legibly, do the controls feel right, does
    the auto-fit viewport look reasonable for both scenarios) — the
    Node smoke test proves the JS doesn't crash and touches the DOM API
    surface it expects, not that the picture is correct or attractive.
    Also not verified: that `render_html()`/`main()` actually produce a
    working file end to end, since that requires the Python side
    (`reed`/`numpy`/`loom`) which cannot run in this sandbox.

## Deviations from plan

None from the Architect doc's six decisions.

## Remaining concerns

-   Visual confirmation (open `output.html` in an actual browser, watch
    the convoy hold its gaps, watch the collision marker fire on the
    `--scenario collision` run) is the one thing that has never
    happened and can only happen on the owner's own machine.
-   `examples/README.md`'s accuracy depends on `run_simulation.py`
    actually working as described — also unconfirmed until the real
    Terminal run happens.

## Handoff to Validator

Focus on: (1) whether the Node.js check described above is legitimate
evidence or overclaimed (it proves the JS parses and runs against a
stubbed DOM with sample data — it does not prove the visuals are
correct); (2) whether `_trace_json()`'s shape and the JS's expectations
genuinely match, independently re-checked rather than trusted; (3)
whether `examples/README.md` accurately describes what the code does.
