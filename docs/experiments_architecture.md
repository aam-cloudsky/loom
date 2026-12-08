# Loom: Experiment Architecture

**Status:** implemented (2026-11-11, slices D1 to D7 and E1), pending Davi's review. It complements `architecture.md`, which covers the simulation core, and `model.md` Section 3, which defines the experiment this layer runs.

## 1. Purpose

Loom provides the whole toolset to run a study: the simulation core and the means to drive it as an experiment. This document fixes the second part: how runs are seeded, observed, recorded, checkpointed, resumed and stopped, and where each piece lives.

The requirements come from the thesis experiment (`model.md` Section 3):

1. **Reproducibility.** A run is reproduced bit for bit from its configuration and its seed.
2. **Variability.** Replications differ only through derived random streams of one primary seed.
3. **Durability.** Data are written during the run, in segments; an interruption loses at most one segment.
4. **Resumption.** An interrupted run resumes from its last checkpoint, with a result identical to an uninterrupted run.
5. **Observability.** Progress and scalar metrics are visible while the run proceeds, in the format chosen (terminal, CSV, TensorBoard).
6. **Cost.** Lanes of 5 to 7.5 km hold several hundred aircraft; no measurement may cost O(N²) per interval.

## 2. Layers and dependency rule

One package, two layers:

```
src/loom/                 simulation core: models, nodes, simulation, metrics, config
src/loom/experiments/     experiment toolset: seeds, scenario processes, measures, sinks,
                          checkpoints, callbacks, runner
experiments/              concrete studies: configuration, entry script, run outputs
examples/                 verification experiments and demos (X1, X2, X3, M3), unchanged
```

- `loom.experiments` imports the core. The core never imports `loom.experiments`. A test enforces the rule (Layers pattern, Buschmann et al., *Pattern-Oriented Software Architecture*, vol. 1, 1996).
- The core stays deterministic given its inputs. Randomness enters only through `loom.experiments` (seeds and scenario processes), never inside `src/loom` outside that subpackage.
- `experiments/<study>/` holds what is specific to one study and imports only the public API of both layers.
- Heavy dependencies are optional extras: `loom[experiments]` (pandas, pyarrow) and `loom[tensorboard]`. The core keeps numpy, pyyaml and scipy; CSV output uses the standard library.

## 3. What the core must offer

| Capability | Why | Form |
|---|---|---|
| State save and restore | checkpoint and resume (requirement 4) | `loom.snapshot(*objects)` and `loom.restore(data)` (pickle) save a simulation together with the objects sharing references with it; `Simulation.state()` and `Simulation.from_state()` for a simulation alone |
| Observation hook per decision interval | measures and sinks observe without changing the loop | the experiment calls `step(decision_dt)` and then its observers, in a fixed order |
| Efficient pair search | safety measures on long lanes (requirement 6) | pairs closer than a threshold through `scipy.spatial.cKDTree.query_pairs`, nearest neighbor for the global minimum clearance; counts identical to the all-pairs version (golden masters unchanged) |
| Per-aircraft read access | latency, tracking error, containment | lane entry and exit times, aircraft position, reference position, lateral offset from the axis |

## 4. Modules of `loom.experiments`

### 4.1 Seeds (`seeds.py`)

- One primary seed per run. Each random stream is derived with `numpy.random.SeedSequence(primary, spawn_key=(...))`, one key per purpose (`intruders`, later `demand`), following the NumPy guide "Parallel Random Number Generation".
- Adding a stream leaves existing streams unchanged.
- The same primary seed in cells that differ only in R gives the same intruder sequence: common random numbers (Law, *Simulation Modeling and Analysis*, 5th ed., Chapter 11), so differences between reserves come from the reserve.
- No global state: the seed object is passed to the runner. Generator states (`bit_generator.state`) go into every checkpoint.

### 4.2 Scenario processes (`processes.py`)

- `SaturatedDemand`: keeps the origin queue non-empty at every decision boundary.
- `IntruderProcess`: Poisson arrivals with mean spacing D along the crossing path, speed v_int; activates a `NullPilot` aircraft at A and removes it at B; measures the blocked fraction p.
- Each process acts at the decision boundary, in a fixed order: admission, then intruders.

### 4.3 Measures (`measures.py`)

Read-only observers, called after each decision interval.

| Measure | Level | Data |
|---|---|---|
| Throughput | primary | completions after warm-up |
| Latency T_lane | primary | lane entry and exit time per aircraft |
| Collisions and losses of separation | primary | onset events: time, kind, pair, clearance, position, class, location; three thresholds |
| Blocked fraction p | control | union of intervals with an intruder inside the lane |
| Tracking error | secondary | distance from aircraft to its reference: running mean and maximum per aircraft |
| Lane containment | secondary | time with the body outside the lane volume, maximum lateral offset |
| Recovery and affected aircraft | secondary | per intrusion: T_recovery and the number of aircraft that braked behind it (N_surprised and N_near are not implemented) |

Per-aircraft state is released at completion and rows are drained to the table store at every segment. The latencies (for the 95th percentile), the detector passages and the intruder records grow by one number per completed aircraft or intrusion.

### 4.4 Sinks (`sinks.py`)

Two kinds of output, two interfaces:

- **Scalar logger.** Key-value scalars every `log_every_s` simulated seconds: time, occupancy, live intruders, completions and throughput since the warm-up. Writers are pluggable: terminal, CSV, JSON, TensorBoard. The design is the Stable-Baselines3 logger (`KVWriter`, `configure(folder, formats)`), already adapted with its MIT license in the wildfire_pyro project; Strategy pattern for the writers, Composite for several at once (Gamma et al., 1994).
- **Table store.** One table per record kind: `aircraft`, `events`, `passages` (detector at the crossing), and `intruders` (written at the end of the run). A `TableStore` protocol with a CSV implementation first and Parquet behind the same interface later, the design of Reed's `RecordingStore`. Rows are buffered and written once per segment, with flush and fsync at the segment boundary.

### 4.5 Checkpoints and resumption (`checkpoint.py`)

- Every N simulated seconds the runner writes a checkpoint: simulation state, generator states, process and measure states, logger step, segment index (Memento pattern, Gamma et al., 1994).
- The write is atomic: temporary file, fsync, rename.
- Each checkpoint closes one segment of every table (`part-00007.csv`). On resume, the runner loads the last checkpoint and deletes segments written after it.
- Guarantee, enforced by a test: one run of 2 h equals a run of 1 h, checkpoint, resume and 1 h more, bit for bit.

### 4.6 Callbacks and stopping (`callbacks.py`)

- Hooks `on_run_start`, `on_interval`, `on_checkpoint`, `on_run_end`, after the Stable-Baselines3 `BaseCallback` and `CallbackList` (Observer pattern).
- Stopping criteria are callbacks: horizon reached; target precision reached (relative half-width of the throughput confidence interval below a set value, Law Chapter 9); wall-clock limit (stop with a checkpoint).

### 4.7 Runner and manifest (`runner.py`)

- Builds the world from YAML and the cell overrides (R, D, v_int, seed), runs warm-up and measurement, drives processes, measures, sinks, checkpoints and callbacks.
- Writes `manifest.json`: Loom commit and dirty flag, configuration, overrides, derived values (N_av, v_op, T_b, f, A, B), primary seed, warm-up, horizon, stop reason, measured p, wall time, content hash of every table.
- A grid runner enumerates the cells of a study, runs them in parallel processes (joblib) and skips cells whose manifest is complete.

### 4.8 Pilot runs

Warm-up and horizon are determined from data, not fixed in advance:

- Without intruders the run is deterministic, so one long run per R suffices; the end of the transient is read from the series of throughput and occupancy (Welch's procedure, Law Chapter 9, applies to replicated runs with intruders).
- The same runs give the variance of throughput per window, from which the horizon for a target precision follows.

### 4.9 Network dispatch (`network.py`)

`NetworkScene` runs a network of directed legs on one Loom clock: each leg has one corridor of one lane, and each leg has its reverse. It is a dispatch policy, so it lives here and not in the core.

- `add_aircraft(home_leg, aircraft)`: the aircraft belongs to the origin port of its home leg and flies only that leg loaded and its reverse empty (N13, N14).
- `feed(package)`: a package with a fixed itinerary of existing legs (N12) joins the demand queue of its first port. It stays waiting until its flight is admitted (N7, N8).
- `step()`: one decision interval. Arrivals are handed over first (`on_arrivals`, D-21): a package that reaches an intermediate port joins that port's queue, and the aircraft requests its empty return. Returns are admitted before loaded flights of the same leg. Every step appends `NetworkEvent` records (queued, requested, admitted, arrived, delivered, returned) with the decision index.
- `counts`: released = waiting + in flight + delivered + lost at every boundary; the package of a carrier lost in a collision is lost (D-24).
- The legs are built with `loom.two_way_corridors`, which places each lane half a lane width to the right of its reference line (D-22); other layouts are rejected.

`network_measures.py` applies the counting rules of D-23 to a network run: `NetworkMeasures` records waiting work, passages through a crossing and flight time at each boundary, and its functions give the arrivals per window, the abrupt drops against a paired run, the blocked windows, the interlocks, the delays and the collision rates.

Observers must key per-mission records by flight, not by aircraft id (`flight_key`, D-21). Opposite lanes are adjacent and never overlap (D-22); with overlapping lanes each held the aircraft of the other as obstacles and the traffic stopped. A shared port carries traffic both ways (`tests/test_network.py::test_shared_port_with_adjacent_lanes_carries_traffic_both_ways`).

## 5. Run folder

```
experiments/reserve_under_crossings/runs/<cell-id>_<study-hash>/
├── manifest.json
├── progress.csv                 scalar logger, CSV writer
├── tb/                          scalar logger, TensorBoard writer (optional)
├── summary.json                 measures of the run
├── checkpoints/ckpt-00007.pkl   last checkpoints only
└── tables/
    ├── aircraft/part-00001.csv ...
    ├── events/part-00001.csv ...
    ├── passages/part-00001.csv ...
    └── intruders/part-NNNNN.csv  (last segment)
```

The folder name joins the cell id (factor levels and a hash of them) and a hash of the study file without its grid and logger sections, so a cell of another configuration (the 500 m variant, say) never reuses a folder, and a checkpoint written for another configuration is refused on resume.

## 6. Performance path

1. Python implementation correct first, verified by the golden masters.
2. Profile (`cProfile` for time per function, `py-spy` for a running process).
3. Optimize where the profile points, golden masters unchanged.
4. If still too slow, port the hot loop to Rust (PyO3); the golden masters are the oracle of the port.

## 7. Open points

- Checkpoint format: `pickle` chosen by default; an explicit state schema remains the option for a Rust port.
- Checkpoint and segment period: 600 simulated seconds by default (`segment_s`).
- Whether verification examples (X1, X2, X3, M3) move to `experiments/` or stay in `examples/`.
