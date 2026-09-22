# Step 01 — Validator results (driver)

## Verdict

**PASS**, with the same non-waivable follow-up as core Slice 10:
`run_simulation.py` has never been dynamically executed against real
`reed`/`numpy`/`loom` by anyone. See "Tooling/package validation".

## Acceptance criteria review

Against `step-01-architect-results.md`'s five criteria:

1.  **`scenario.py` exposes the two functions and a registry.** Met —
    confirmed present with the exact signatures described.
2.  **Every scenario number traces to an existing test.** Met —
    independently re-checked with a field-by-field `grep` cross-diff
    against `tests/test_end_to_end.py` (convoy) and
    `tests/test_flow.py::test_flow_detects_a_genuine_collision_end_to_end`
    (collision): every literal (`v_max`, `a_max`, `b_max`, positions,
    velocities, `destination`, `v_min`, `separation_gain`, `radius`,
    `delta_t`) matches exactly. No transcription drift found.
3.  **One `Session` per `run()` call, `Sampled` inputs fed once.** Met —
    the five `session.feed(...)` calls for
    `AircraftFleet`/`Pilots`/`OperatingConditionsSet`/`PerceptionConfig`/
    `DeltaT` are outside the `for step in range(...)` loop; only
    `session.invoke(states)` is inside it.
4.  **Correct rewrap before re-feed.** Met — `states =
    AircraftStates(states=next_states.states)` is the loop's last
    statement, executed every iteration including the last (harmless —
    the rewrapped value is simply never used again after the loop
    exits).
5.  **Syntactically valid.** Met — `py_compile` clean, independently
    re-run at validation time, not just trusted from the Implementer's
    report.

## Architecture/invariant review

Invariant #8 (flow does not own multi-step orchestration) is respected
by construction: `run()` lives in `examples/`, outside
`src/loom/nodes/flight_dynamics/`, and nothing in the core flow's own
files changed to support it. The core flow's `flight_dynamics_step`
still owns exactly one step; this driver is the caller `flow.py`'s own
docstring already anticipates.

## Mathematical validation

Not applicable to this step directly — the equations themselves were
Slice 10's concern, already validated there. This step only wires
already-validated pieces together; reviewed for wiring correctness (see
"Test review" below), not re-derived.

## Test review

No automated tests were added for this step (Architect Decision, "Required
tests" — deferred as non-blocking future work per `AGENTS.md`'s own
framing that this is optional for Step 1). Reviewed instead by manual
trace: walked `run()` step by step against `reed/execution/session.py`'s
actual `feed`/`invoke`/`snapshot` bodies (the same source read in Slice
10) and confirmed no divergence between the code and the documented
Reed semantics.

## Tooling/package validation

**Not performed**, same root cause as Slice 10: this `device_bash` shell
is Linux `aarch64`, the project's `.venv` is native macOS `arm64`,
`import reed` / `import numpy` / `import loom` are unavailable here
(the packages exist only inside that `.venv`). `python3 -m py_compile`
verifies syntax only, not that the module imports or runs. The one
command that actually proves this driver works is:

```bash
uv run python examples/flight_dynamics_viewer/run_simulation.py
```

run in a real Terminal on the owner's machine. This has not happened as
of this document.

## Problems found

None blocking. One thing double-checked and found fine, worth recording
so a future reader doesn't have to re-derive it: `Snapshot.__getitem__`
(`reed/execution/snapshot.py`) raises `KeyError` if a type was never
produced by the cascade — `run()` indexes `snapshot[NextAircraftStates]`
and `snapshot[Events]` directly (not `.get(...)`) without a guard. This
is safe *given* `build_flow()`'s graph, where `AircraftStates` firing
always cascades to both `final_state` and `event_detection` producing
their outputs — but it is an assumption about the graph shape, not
something `run()` itself defends against. Not a defect (the assumption
is correct and `flight_dynamics_step` makes the identical assumption),
just flagged as an implicit dependency worth remembering if `build_flow()`
is ever restructured.

## Required corrections

None.

## Non-blocking future work

-   A Reed-composition regression test for `run()` (`AGENTS.md`'s own
    suggestion) — would give this driver dynamic coverage independent
    of `run_simulation.py` actually being run manually.
-   Once the real Terminal run happens and confirms `run()` works,
    consider whether `snapshot[NextAircraftStates]` should move to
    `.get(...)` with an explicit error message for robustness against
    future graph changes — not needed today, `build_flow()`'s shape is
    stable.
