# Performance of the Python core on the study lane (2026-11-11)

**Question.** How long does one simulated second take on the lane of the crossing study (5000 m, 10 m, `experiments/reserve_under_crossings/study.yaml`), and can the grid of `docs/model.md` Section 3.3 run in Python?

**Method.** The lane at R = 0 was filled with 434 missions spaced at the design spacing and moving at v_op, then advanced decision interval by decision interval (`decision_interval` plus `StudyMeasures.on_interval`), on the cloud machine (x86_64, Python 3.13, numpy 2.5.3, 2 cores). Wall time measured without a profiler over 5 simulated seconds; the profile (`cProfile`, 10 simulated seconds) gives the share of each function.

## Results

| Quantity | Value |
|---|---|
| Aircraft in the lane | 434 |
| Wall time per simulated second | 6.9 s (15.1 s under the profiler) |
| Aircraft-steps per simulated second | 104,160 (240 physics steps × 434) |
| Wall time per aircraft-step | about 66 µs |

Share of the profiled time (151 s for 10 simulated seconds):

| Part | Cumulative share | Main cost |
|---|---|---|
| Reference motion (`lane_dynamics.advance`) | 40 % | per-particle IDM, leader search, floor position, in Python loops |
| Aircraft motion (`aircraft_motion.advance`) | 37 % | `shape_acceleration` per aircraft: 12.5 million `numpy.linalg.norm` calls on 3-vectors |
| Piloting (`piloting.decide`) | 15 % | repulsion per neighbor pair (about 10 neighbors per aircraft inside d_safe) |
| Measures and safety pairs | under 2 % | the k-d tree pair search (C3) is negligible |

The cost is linear in the number of aircraft (C3 removed the only O(N²) term), but the constant is high: every aircraft and every reference is advanced by Python code operating on 3-element numpy arrays, where the call overhead dominates the arithmetic.

## Consequences for the study

- One cell of the design (warm-up about 2000 s plus 3600 s of measurement) takes about 7 to 11 hours of one core at low reserves (fewer aircraft at high reserves: about 2 to 3 times faster at R = 0.9).
- The first pass (1450 cells) would take on the order of 10,000 core-hours. It cannot run in the Python core as it is.
- The pilot runs on the 5 km lane (one long undisturbed run per reserve) take 4 to 6 hours each. They were run on the 500 m variant instead (`study_500m.yaml`), labelled preliminary.

## Options (decision for Davi)

1. **Vectorize the hot loop in numpy** (all aircraft and references of a lane as arrays: IDM, integration, shaping, repulsion). Expected gain one to two orders of magnitude; it stays in Python; the golden masters are the oracle, though bit identity is unlikely to survive a change in the order of floating-point operations, so the comparison becomes a tolerance plus re-recorded goldens with the difference recorded.
2. **Port the hot loop to Rust (PyO3)**, after 1. or instead of it: the largest gain, a second language to maintain; the golden masters again serve as oracle.
3. **Reduce the design**: a shorter lane (the cost scales with N, so 2.5 km halves it), fewer speeds or seeds, or the precision stop instead of a fixed horizon.

Recorded by the implementation of slice E4; no optimization was made.
