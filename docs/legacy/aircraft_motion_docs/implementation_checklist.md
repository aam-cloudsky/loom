# Flight Dynamics — Implementation Checklist

| Field | Value |
|---|---|
| Specification | [`new_architecture.md`](new_architecture.md) (normative) |
| Diagnosis | [`architecture.md`](architecture.md) |
| Status | Not started, 2026-09-28 (revised after review) |

## How this checklist is organized

The work is divided into **slices**, ordered from the least interdependent to the most interdependent. A slice only uses what earlier slices delivered. Slices inside the same block do not depend on each other and can be done in any order.

| Block | Slices | What they depend on |
|---|---|---|
| A. Independent building blocks | S0, S0.5, S1–S6 | Nothing but shared types (S0.5 uses the current code) |
| B. World infrastructure | S7–S9 | Block A |
| C. Compliant behavior | S10–S13 | Blocks A–B |
| D. Observation | S14–S15 | Blocks A–C |
| E. Validation of the compliant model | S16 | Blocks A–D |
| F. Non-compliance and experiments | S17–S20 | Blocks A–E |
| G. Consolidation | S21 | Everything |

Each slice has four parts:

- **Depends on:** the slices whose deliverables it uses.
- **Decide first:** open questions (Section 14 of the specification) that must be answered before coding starts. A slice with an open gate is blocked.
- **Checklist:** each item is a verifiable outcome, not an activity.
- **Done when:** the condition that closes the slice.

Working rule for every slice: first write the test that fails, then make it pass. No slice is closed with a red test or an unrun suite.

Module paths are **suggestions**. The final layout is an implementation decision.

---

# Block A — Independent Building Blocks

## S0 — Test harness

**Depends on:** nothing.

- [ ] `tests/` exists again, and `uv run pytest` collects and runs it
- [ ] The obsolete `loom.legacy` assertions are gone from the suite
- [ ] `uv run ruff check`, `uv run ruff format --check` and `uv run mypy` run on `src/` and `tests/` (they may still report findings; they must run)
- [ ] Hypothesis is available as a dev dependency for property tests
- [ ] A shared numeric tolerance for floating-point assertions is defined in one place

**Done when:** an empty test run passes, and all three tools execute.

## S0.5 — Characterization tests of the current code

**Depends on:** S0. **Evidence:** probes P1–P8 in `architecture.md`, Appendix A.

The purpose is an executable snapshot of the problem before the redesign starts.

- [ ] P1–P8 exist as tests in `tests/`, written against the current API
- [ ] Each test asserts the **desired** behavior and is marked `xfail(strict=True)` with the finding id (for example "F1: avoidance produces no turn")
- [ ] The suite passes: all eight tests are expected failures
- [ ] When a slice fixes a finding, its test turns into an unexpected pass, which fails the suite under `strict=True` and forces the marker to be removed or the test to be migrated
- [ ] These tests are temporary. S16 rewrites them as scenarios against the new API, and S21 deletes whatever still targets the old API

**Done when:** `pytest` reports eight expected failures and nothing else.

## S1 — `AircraftProfile`

**Depends on:** nothing. **Spec:** §2.2.

- [ ] Immutable profile with `max_speed`, `max_forward_acceleration`, `max_braking_acceleration`, `max_lateral_acceleration`, and `max_jolt` (optional, `None` by default)
- [ ] Units documented as SI on every field
- [ ] Construction rejects non-positive limits
- [ ] At least one multirotor example profile exists for tests

**Done when:** construction and validation tests pass.

## S2 — Lane geometry

**Depends on:** nothing. **Spec:** §3.1, §3.2.

- [ ] `Lane(id, start, end)` computes `ŝ`, `ê` and `L`
- [ ] Projections `s`, `e`, `v_s`, `v_e` match hand-computed values for simple positions and velocities (test 15.3)
- [ ] Round trip: a point rebuilt from `(s, e)` equals the original within tolerance
- [ ] Sign convention verified: `e > 0` is left of the lane direction
- [ ] `Corridor(AB, BA, w)` holds two opposite lanes, and its lateral spacing equals `w`
- [ ] Nothing in the lane module imports physics, pilots or the World

**Done when:** geometry tests pass for axis-aligned and oblique lanes.

## S3 — Kinematics

**Depends on:** nothing. **Spec:** §6.

- [ ] Planar ballistic update: `p′ = p + v·Δt + ½·a·Δt²`, `v′ = v + a·Δt`
- [ ] Matches the closed-form constant-acceleration trajectory (test 15.1)
- [ ] Contains no limit, clip, lane or behavior logic
- [ ] State is 2-D; the z-locked 3-vector convention from V1 is removed or isolated

**Done when:** closed-form tests pass.

## S4 — `SafetySeparation` geometry

**Depends on:** nothing. **Spec:** §3.4, §8 ("Collision between samples").

- [ ] One object holds `r_conflict` and `r_collision`, and rejects `r_collision ≥ r_conflict`
- [ ] `in_conflict(p_i, p_j)` and `in_collision(p_i, p_j)` are true exactly when the distance is below the respective radius
- [ ] The minimum pair distance over a step is computed exactly for constant-acceleration trajectories: `r(τ) = Δp + Δv·τ + ½·Δa·τ²` is evaluated at the endpoints `τ = 0`, `τ = Δt` and at every real root in `[0, Δt]` of `r(τ)·ṙ(τ) = 0` (a cubic)
- [ ] Degenerate cases are handled explicitly: `Δa = 0` (linear stationary-point equation) and `Δv = Δa = 0` (constant distance)
- [ ] A test catches a collision that happens between two samples while both endpoints are outside `r_collision`
- [ ] The computed minimum agrees with dense sampling of the same trajectories within tolerance (property test)
- [ ] No time-to-CPA prediction exists anywhere in the baseline

**Done when:** geometry and between-sample tests pass.

## S5 — `LongitudinalFollowing` (IDM)

**Depends on:** nothing, because it receives lane-projected scalars. **Spec:** §4.3.

**Decide first:** the IDM variant (a well-posed variant, or classical IDM plus the safeguard).

- [ ] Input: `(v_s, v_Ls, Δs)` or `(v_s, None)` without a leader; output: `a_s`
- [ ] Free road: `a_s → 0` as `v_s → v_des` (test 15.4)
- [ ] Equilibrium: with `Δv = 0`, `a_s = 0` exactly at `Δs = (s₀ + v_s·T)/√(1 − (v_s/v_des)^δ)`
- [ ] Safeguard: `a_s ≥ −v_s/Δt` for every input (property test)
- [ ] Stopped leader: over a scalar simulation, `v_s` never becomes negative and never oscillates in sign (the P6 case)
- [ ] The public longitudinal-following output remains finite and bounded for arbitrarily small positive gaps (property test). This tests the computational contract, not the classical IDM equation, whose interaction term diverges as `Δs → 0⁺`
- [ ] `Δs ≤ 0` (the assigned leader is physically level with or behind the follower, which non-compliance can produce) has explicitly defined behavior and never produces NaN or Inf

**Done when:** unit and property tests pass.

## S6 — `LaneTracking` (lateral PD)

**Depends on:** nothing, because it receives lane-projected scalars. **Spec:** §4.3.

- [ ] Input: `(e, v_e, e_ref)`; output: `a_e = −k_p (e − e_ref) − k_d v_e`
- [ ] Default gains are critically damped for the normalized model (`k_d = 2√k_p`), and the assumption is documented
- [ ] Scalar simulation: an initial offset converges to `e_ref` with overshoot within a stated tolerance
- [ ] `LaneTracking` knows nothing about physical limits. Behavior under actuator saturation is tested in S11, where lane tracking, pilot and actuator are integrated

**Done when:** the unsaturated convergence tests pass.

---

# Block B — World Infrastructure

## S7 — Actuator

**Depends on:** S1. **Spec:** §5.

**Decide first:** how the speed limit is enforced without leaving the envelope.

- **A. Uniform scaling.** Take the largest `λ ∈ [0, 1]` with `‖v + λ·a·Δt‖ ≤ max_speed`. Because the envelope is convex and contains the origin, `λ·a` stays inside it by construction. Cost: at maximum speed any lateral command also shrinks, so avoidance at top speed is weaker.
- **B. Keep the lateral component.** Keep `a_n` and choose the `a_t` that brings `‖v + a·Δt‖` back to `max_speed`, if that `a_t` lies within the braking limit (otherwise fall back to A). The aircraft slows slightly in order to turn.
- Recommendation: B, because lateral avoidance is the safety maneuver.

- [ ] The contract is explicit: `actuator(command, velocity, previous_acceleration, profile, dt) → applied_acceleration`
- [ ] Decomposition in the motion frame: `t̂ = v/‖v‖`, `n̂ ⊥ t̂`
- [ ] Near zero speed, a deterministic fallback frame is used (commanded direction, or stored heading)
- [ ] Clips: `a_t ∈ [−max_braking, +max_forward]`, `|a_n| ≤ max_lateral`
- [ ] Combined maximum braking plus lateral command keeps full braking authority
- [ ] Speed limit: the applied acceleration guarantees `‖v + a·Δt‖ ≤ max_speed`, using the rule decided above
- [ ] Speed-limit enforcement never creates an acceleration outside the longitudinal/lateral envelope (property test over random commands and velocities)
- [ ] Optional jolt limit `‖a − a_prev‖ ≤ max_jolt·Δt` works when enabled, and is off by default
- [ ] The actuator imports nothing from lanes, pilots or events

**Done when:** every case in test 15.2 passes.

## S8 — State types

**Depends on:** S1, S2. **Spec:** §1 ("The complete dynamic state is committed").

- [ ] `AircraftPhysicalState(position, velocity, applied_acceleration)`, immutable
- [ ] `PilotState` (mode, active intruder, avoidance side, maneuver start, extensible memory), immutable
- [ ] `OperationalState(assigned_lane, assigned_leader)` per aircraft
- [ ] `WorldState X(t)` holds time, all three per aircraft, and the profile and pilot identifiers
- [ ] Static configuration (lanes, corridors, profiles) is separate from `X(t)`
- [ ] Equality and hashing make two snapshots comparable for replay tests

**Done when:** construction and immutability tests pass.

## S9 — Synchronous `World.step()`

**Depends on:** S3, S7, S8. **Spec:** §7.

- [ ] Steps 1–5 of §7: freeze `X(t)`; every pilot reads the same snapshot; actuator and kinematics are computed from `X(t)`; the commit is atomic
- [ ] A trivial test pilot (constant command) runs N aircraft through the step
- [ ] Order invariance: shuffling the aircraft iteration order yields an identical `X(t+Δt)` (property test)
- [ ] A pilot cannot observe a partially advanced state (a test pilot that inspects its input detects no mixed times)
- [ ] Hooks exist, still empty, for event detection (step 6) and operational updates (step 7)

**Done when:** tests 15.11 (determinism and order invariance) pass with the trivial pilot.

---

# Block C — Compliant Behavior

## S10 — Assigned-leader queue

**Depends on:** S8, S9. **Spec:** §3.3.

- [ ] Admission to a lane records the order and sets `assigned_leader` (the first aircraft gets `None`)
- [ ] The relationship is never recomputed from geometry during a step
- [ ] Formal queue rule: when an aircraft leaves the operational queue, its direct follower is assigned to the departing aircraft's leader (`follower.assigned_leader = departing.assigned_leader`). Tested with the aircraft leaving at the head (`A ◄── B` → `B.leader = None`) and in the middle (`X ◄── A ◄── B` → `B.leader = X`)
- [ ] The queue changes only through explicit operational events (such as `Arrival`), never because of physical position
- [ ] `LaneExit` alone never modifies the queue: an aircraft that physically leaves its lane keeps its place and its relationships (test)
- [ ] No leader-search cone exists in the codebase

**Done when:** the admission, queue-rule and `LaneExit`-invariance tests pass.

## S11 — Pilot contract and `CompliantPilot` in NAVIGATE

**Depends on:** S5, S6, S9, S10. **Spec:** §4.1–§4.3.

- [ ] The `Pilot` protocol receives own state, `PilotState`, assigned lane, assigned leader state, intruders, profile and `Δt`, and returns `a_cmd ∈ ℝ²`, the next `PilotState` and decision metadata
- [ ] `CompliantPilot` composes `a_cmd = a_s·ŝ + a_e·ê` from S5 and S6
- [ ] Without a leader, only the free-road term acts
- [ ] A single aircraft converges to its lane and to `v_des` (test 15.4)
- [ ] A compliant platoon follows only assigned leaders and never overtakes (test 15.6)
- [ ] The P1b case: a 90° heading error at equal speed produces a non-zero lateral command
- [ ] Integration with saturation: lane tracking through the pilot and the actuator still converges to the lane when `a_e` saturates at `max_lateral_acceleration`, with overshoot within a stated tolerance

**Done when:** tests 15.4 and 15.6 pass in the World.

## S12 — Presence-based avoidance and modes

**Depends on:** S4, S11. **Spec:** §4.3 ("Conflict avoidance", "Modes").

**Decide first:** avoidance side `σ`, magnitude `e_avoid`, handling of several simultaneous intruders, and the recovery tolerances `e_tol` and `v_e,tol`.

- [ ] The World derives each aircraft's intruder set from `r_conflict` on `X(t)` (§7 step 2)
- [ ] NAVIGATE → AVOID on presence; AVOID → RECOVER when no intruder remains; RECOVER → NAVIGATE within the tolerances; RECOVER → AVOID on a new intruder
- [ ] In AVOID, `e_ref = σ·e_avoid`; in NAVIGATE and RECOVER, `e_ref = 0`
- [ ] Longitudinal following stays active in every mode
- [ ] Artificial avoidance test (the P1 case, not a nominal scenario): inject a head-on intruder into the same lane and verify that avoidance produces a real lateral displacement, and that the aircraft returns to the lane afterward (test 15.7)
- [ ] `PilotState` survives the commit, and replay reproduces the mode sequence

**Done when:** test 15.7 passes.

## S13 — Arrival

**Depends on:** S11, S10. **Spec:** §4.3 ("Arrival").

**Decide first:** the arrival tolerance, and whether an arrived aircraft is removed from the World or held.

- [ ] `v_des,eff = min(v_des, √(2·b·d))` with `d = L − s`
- [ ] A single aircraft reaches the terminal region with position and speed within the declared arrival tolerances, `|s − L| ≤ ε_s` and `|v_s| ≤ ε_v` (the P3 case)
- [ ] The terminal condition exposes what the event detector needs

**Done when:** the arrival scenario passes.

---

# Block D — Observation

## S14 — World-level event detection

**Depends on:** S4, S9, S10, S12, S13. **Spec:** §8.

**Decide first:** the lane-region definition for `LaneExit` and `LaneRecovered`.

- [ ] Detection runs after the commit, from `X(t)` and `X(t+Δt)` (§7 step 6)
- [ ] `ConflictEntered` / `ConflictExited` per pair
- [ ] `AvoidEntered`, `AvoidExited` and `RecoverEntered` match the pilot-state transitions one to one
- [ ] `Collision` uses the between-sample check from S4
- [ ] `LaneExit` / `LaneRecovered` use the decided lane region
- [ ] `QueueInversion` fires when the physical order along a lane differs from the operational order
- [ ] `Arrival` fires, and the queue transition from S10 runs in §7 step 7
- [ ] Event order is deterministic and reproduced on replay

**Done when:** every event type has a scenario test that produces it exactly once.

## S15 — Provenance (`triggered_by`)

**Depends on:** S14.

- [ ] `AvoidEntered` carries the intruder's id; `LaneExit` during avoidance carries the triggering event's id
- [ ] Every `triggered_by` refers to an aircraft or event that exists in the same run
- [ ] Changing the aircraft iteration order does not change any attribution
- [ ] A helper rebuilds the trigger chain of any event as a graph

**Done when:** the chain-reconstruction test passes.

---

# Block E — Validation of the Compliant Model

## S16 — Compliant-model validation gates

**Depends on:** S1–S15. **Spec:** §10, §15.

**Decide first:** the numerical parameter values for the first scenarios.

- [ ] Scenario validation at initialization: the World requires `0 < r_collision < r_conflict < w`
- [ ] 1-D limiting case: with `e = v_e = 0` and no intruders, the planar platoon matches a pure longitudinal simulation (test 15.5)
- [ ] Nominal opposite lanes: compliant AB and BA traffic crosses with zero `ConflictEntered` events (test 15.8)
- [ ] `Δt` convergence: representative scenarios repeated at decreasing `Δt`; the observed order is reported (test 15.13)
- [ ] All probes P1–P8 of `architecture.md` are expressed as scenarios and now pass

**Done when:** every gate above passes and the `Δt` report is saved with the tests.

---

# Block F — Non-Compliance and Experiments

## S17 — Entity-keyed random streams

**Depends on:** S8, S9. It can start any time after Block B; it is placed here because nothing before S18 needs it.

- [ ] Random streams are derived as `f(run_seed, aircraft_id, stochastic_process_id)`
- [ ] No module uses the global `numpy.random` state
- [ ] Adding or removing one aircraft leaves every other aircraft's draws unchanged (test)
- [ ] Shuffling the evaluation order leaves all draws unchanged (test)

**Done when:** both alignment tests pass.

## S18 — Minimal-difference treatments

**Depends on:** S11–S16.

**Decide first:** the precise definition of each treatment.

- [ ] `SpeedingPilot`: only `v_des` differs
- [ ] `TailgatingPilot`: only `T` and/or `s₀` differ
- [ ] `FailureToYieldPilot`: only the response to a declared intruder class differs
- [ ] `OvertakingPilot`: ignores `assigned_leader` and runs FOLLOW → LEAVE_LANE → PASS → RETURN; it reuses unchanged compliant components wherever they are not part of its `Δπ`
- [ ] Each treatment documents its `Δπ`
- [ ] Minimal-difference test: given identical inputs, the treatment and `CompliantPilot` produce identical outputs except where `Δπ` applies
- [ ] Every treatment respects the physical envelope (actuator bounds hold)
- [ ] The overtaking scenario produces `QueueInversion`, and the World does not reorder the queue (test 15.9)

**Done when:** tests 15.9 and the minimal-difference tests pass.

## S19 — Paired experiments

**Depends on:** S16, S17, S18. **Spec:** §12.

- [ ] One call runs a baseline and a treatment from the same `X(0)`, demand and seeds
- [ ] The only declared difference between the two runs is the treatment pilot (checked automatically)
- [ ] Standard outputs per run: lane throughput, delay, avoidance count and duration, lateral excursion, opposite-lane incursions, collisions, recovery time, propagation depth from S15
- [ ] `Δmetric = treatment − baseline` for every output
- [ ] The cross-lane propagation scenario (test 15.10) shows the chain AB → BA in the treatment and none in the baseline

**Done when:** tests 15.10 and 15.12 pass.

## S20 — Capacity-reserve policies

**Depends on:** S10, S19. **Spec:** §11.

- [ ] `AdmissionPolicy(reserve=R)` controls admission and nothing else
- [ ] `OperationalSpacingPolicy(beta=β)` controls in-flight spacing explicitly, never through hidden IDM changes
- [ ] H1, H2 and H3 can each be configured, and every run records which is active
- [ ] H1 validation: a saturated single compliant lane reproduces the closed-form throughput `K(R)` within a stated tolerance

**Done when:** all three configurations run, and the H1 validation passes. Which hypothesis is correct remains a research question.

---

# Block G — Consolidation

## S21 — Cleanup and demonstration

**Depends on:** everything above.

- [ ] The standalone `Control` stage, the geometric leader cone, the old `flight_dynamics_step` and every unused type are removed
- [ ] `ruff check`, `ruff format --check` and `mypy --strict` are clean on `src/` and `tests/`
- [ ] `readme.md` describes the new architecture, or points to `new_architecture.md`
- [ ] `docs/flight_dynamics_docs/` is marked as the superseded V1, or removed
- [ ] The demonstration runs in one command: an AB/BA corridor with one overtaker, written as a trace and rendered in a single-file HTML viewer showing the lanes, the modes, the collisions and the event counters
- [ ] Reed integration is **not** part of this checklist. It starts only after S21, and must preserve the common-snapshot and atomic-commit contract

**Done when:** the demonstration runs and the full suite is green.

---

# Decision Gates Summary

| Open question (spec §14) | Blocks slice |
|---|---|
| IDM variant or safeguard | S5 |
| Speed-limit enforcement rule (A or B) | S7 |
| Avoidance side, magnitude, multiple intruders; recovery tolerances | S12 |
| Arrival tolerance and removal semantics | S13 |
| Lane region for `LaneExit` / `LaneRecovered` | S14 |
| Numerical parameter values | S16 |
| Definitions of non-compliance treatments | S18 |
| Where capacity reserve acts | S20 (supports all three; does not decide) |
