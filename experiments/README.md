# Studies

Each folder is one study: a configuration (`study.yaml`, read by
`loom.config` and `loom.experiments`), an entry script and its `runs/`
(ignored by git). Studies use the public API of `loom` and
`loom.experiments` only. Install the extra once: `uv sync --extra experiments`.

| Study | Question | Design |
|---|---|---|
| `reserve_under_crossings/` | Which capacity reserve maximizes the throughput of a saturated lane crossed by non-compliant aircraft, and at what cost in latency and safety? | `docs/model.md` Sections 2.3 and 3 |
