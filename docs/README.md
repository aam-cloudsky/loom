# Loom documentation

Start here. Every document in this repository has one of four statuses:

| Status | Meaning |
|---|---|
| **current** | Describes the code on this branch. If it disagrees with the code, it is a bug. |
| **analysis** | Explains a result of a specific version (named in the document). Stays true for that version. |
| **proposal** | Not implemented; may never be. |
| **historical** | Describes an earlier design. Kept for the record; do not use it to understand the current code. |

## Reading order

1. [`../README.md`](../README.md) — what Loom is for, the core idea, a first run.
2. [`architecture.md`](architecture.md) — entities, contracts, ownership, step order (§1–§11).
3. [`equations.md`](equations.md) — every equation, its hypotheses and the function that implements it.
4. [`../examples/README.md`](../examples/README.md) — the experiments (X1, X2, X3, M3) and the viewer.
5. [`architecture.md` §12](architecture.md#12-implementation-history-and-experiments) — criteria fixed before each experiment and the results.
6. [`analysis/x1_compliant_pilot.md`](analysis/x1_compliant_pilot.md) — why the previous pilot failed X1, and what was decided.
7. [`architecture.md` §13](architecture.md#13-open-questions) — open questions.
8. [`decisions.md`](decisions.md) — the decision history: every decision with its motivation for and against, trade-offs, rejected options and examples, in order, so the direction of the project is visible.
9. [`testing.md`](testing.md) — test categories: unit, regression, acceptance, experiment (verification vs validation).

## Status of every document

| Document | Status | Notes |
|---|---|---|
| `../README.md` | current | |
| `architecture.md` | current | §1–§11 and §13 describe the current code; §12 is a dated record (criteria and results per round; definitions there may be superseded, see `decisions.md`) |
| `equations.md` | current | replaces `legacy/flight_dynamics_docs/equations.md` |
| `decisions.md` | current | decision history (newest last); every new decision is appended there |
| `testing.md` | current | test categories (decision A4) |
| `analysis/x1_compliant_pilot.md` | analysis | pilot law up to `720e1df`; replaced on 2026-10-17 (`397d5de`), see its outcome note |
| `../examples/README.md` | current | |
| `implementation/slice-*.md` | historical | slice records of the earlier, Reed-era work |
| `legacy/flight_dynamics_docs/` | historical | Reed-era `FlightDynamicsFlow` design; `equations.md` there is superseded by `equations.md` here (its §12 lists the differences) |
| `legacy/aircraft_motion_docs/` | historical | pre-refactor `aircraft_motion` design (NAVIGATE/AVOID pilot, aircraft-level IDM); moved out of the package (`nodes/aircraft_motion/docs/`) on 2026-10-17. Its §1.1 states the research question (below) |
| `legacy/concepts/`, `legacy/dynamics/`, `legacy/architecture.md`, `legacy/roadmap.md` | historical | State / Artifact / Node / Flow design built on Reed |

## Research question

As recorded in the research ideas of 2026-09-26 (quoted in `legacy/aircraft_motion_docs/architecture.md` §1.1):

> How does aircraft non-compliance propagate through collision-avoidance interactions in bidirectional UAM corridors, and how should operational capacity be reserved and controlled to preserve safe throughput?

The hypothesis is a causal chain across scales: a non-compliant pilot (microscopic) → collision-avoidance interactions → propagation to the other lane or direction (mesoscopic) → throughput and capacity degradation (macroscopic) → capacity reserve R and admission control as the remedy.

**What distinguishes it from existing work.** Murthy et al. (2025), *Separation Assurance in Urban Air Mobility Systems Using Shared Scheduling Protocols*, already study non-compliant aircraft in UAM; their testing environment is public ([UAM Shared Scheduling](https://github.com/suryakmurthy/UAM_shared_scheduling), with a `non_compliant_percentage` parameter; it builds on the code of Brittain et al., arXiv 2003.08353). In the paper, as summarized in `legacy/aircraft_motion_docs/architecture.md` §2.4, non-compliant aircraft follow the corridor and nominal speed but ignore "wait" commands, and same-route overtaking conflicts are explicitly excluded. The repository's README does not define the behavior. Loom targets the interactions they exclude: in-lane conflicts produced by a non-compliant pilot, and their propagation between lanes. This must be checked against the code of those projects before it is claimed (roadmap step 2).

## Roadmap

Working roadmap (2026-10-17). Each step has a completion criterion; a step is done only when its criterion holds.

| # | Step | Completion criterion | Status |
|---|---|---|---|
| 0 | Trustworthy measurement | Metric definitions in `equations.md` §11, each tested against an independent oracle | **done** (`720e1df`) |
| 1 | Reliable core behavior | X1 and X3 pass their criteria, fixed before running; open questions 5 and 6 of `architecture.md` §13 decided | **done** (2026-10-17): X1, X2, X3 pass; separation and capacity model (§12.7) |
| 2 | Positioning | One shared scenario (one corridor, fixed demand, one non-compliance disturbance) run in Loom and in a BlueSky-based simulator, with separation, flow and recovery compared; the difference in what each can represent written down | open |
| 3 | One corridor under demand | Capacity of one lane as a function of R and v_min, compared with the analytical baselines; entry rule settled (open question 9) | partial: admission by space and by occupancy (N_av is enforced, A1); M3 saturates at ≈ 1080 /h (66 % of the design flow, accepted as the model's answer); R sweep pending |
| 4 | Non-compliance | Conformance measured on trajectories (open question 11); effect of one non-compliant aircraft on flow and separation in one lane | open |
| 5 | Propagation | Two lanes in opposite directions; a propagation measure between lanes defined and measured | open (needs lane geometry for two directions) |
| 6 | Integration | Corridors built from SkyWeaver route data; experiments in their own repositories | open |
