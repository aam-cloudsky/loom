# Loom: decision history

**Status:** current. This file is the history of the decisions that shape Loom: what was decided, why, at what cost, what was rejected, and what replaced what. Read it top to bottom to see where the project is heading. New decisions are appended; superseded ones stay, marked.

**Convention** (Davi, 2026-10-17). Every decision records:
- its **positive motivation** (why do it);
- its **negative motivation** (what speaks against it);
- its **trade-offs**;
- the **rejected options**, with reasons;
- **positive and negative examples** (what satisfies the decision and what violates it).

Full discussions are kept outside the repository, in `references/raw/discussions/` (named below).

## 1. Direction

1. **Engine, not framework.** Reed was removed from the simulation loop. Loom became a domain and world engine that experiments and SkyWeaver import (session 2026-10-16, entries 16 and 20).
2. **Core behavior, verified.** A compliant aircraft follows a reference particle that drives a lane formation (IDM). Aircraft without a mission act as obstacles. X1–X3 pass their pre-registered criteria.
3. **One separation model.** One slot (bodies, reaction, braking, a floor at v_min). The reserve R applies to the aircraft count. The operating speed is derived. Admission works by occupancy and space.
4. **Now: explicit, verifiable guarantees.** Every claim states its conditions. Verification is separated from validation. Unsafe situations are *represented and measured*, not hidden (the third review: "a simulator that represents correctly when and why they happen").
5. **Next** (`README.md` roadmap): capacity as a function of R and v_min (step 3); non-compliance measured on trajectories (step 4); comparison with a BlueSky-based simulator (step 2); two opposite lanes and propagation (step 5).

## 2. History (oldest first)

| ID | Date | Decision | Status | Record |
|---|---|---|---|---|
| E16 | 2026-10-16 | Remove Reed from the simulation loop; Loom is the domain and world engine | active | session 2026-10-16, entry 16 |
| E7, E10 | 2026-10-16 | The aircraft list is independent of lanes; the Mission is the only link between an aircraft and its reference | active | entries 7, 10 |
| E12 | 2026-10-16 | Arrival: longitudinal progress s ≥ L (a modelling hypothesis) | active | entry 12 |
| E15 | 2026-10-16 | The held command lives on the aircraft | active | entry 15 |
| E21 (D1) | 2026-10-16 | A reference carries constant kinematic parameters copied at `start_mission` | active | entry 21 |
| E23 | 2026-10-16 | Configuration in YAML; Loom reads only the `world` section | active | entry 23 |
| P1 | 2026-10-17 | Entry at v_min; critically damped attraction (ideal loop) with tracking length L | active; wording revised by B1 | `2026-10-17_pilot_tracking_length/` |
| S1 | 2026-10-17 | Keep the jolt limit | active; value made explicit by B5 | `2026-10-17_separation_and_capacity_model/decision_record.md` |
| S2 | 2026-10-17 | L = aircraft radius | active | same |
| S3 | 2026-10-17 | An aircraft arriving before its reference is a success | active | same |
| S4, S5 | 2026-10-17 | A reference brakes and waits behind an obstacle; the repulsion is not strengthened | active | same |
| S6, S7 | 2026-10-17 | One slot, centre to centre, with bodies and a floor at v_min; the IDM standstill term s0 = slot(v_min) | active | same |
| S8 | 2026-10-17 | The reserve R applies to the aircraft count, not to the gap | active; enforced by A1 | same |
| S9 | 2026-10-17 | The operating speed is derived from capacity and reserve | active | same |
| S10 | 2026-10-17 | Admission time headway s/v_op | **superseded by F5** | same |
| S11 | 2026-10-17 | `InfeasibleSeparation` raised for a reference collision | **superseded by F3** | same |
| S13 | 2026-10-17 | Homogeneous fleet (one aircraft profile) | active (explicit limitation) | same |
| S14 | 2026-10-17 | Stop at the floor, braking at most at b_max; backstop freeze | active; conditions stated by B2 | same |
| F1 | 2026-10-17 | Accept the measured saturation as the model's answer (73 %; 66 % after F5) | active | same, §8 |
| F2 | 2026-10-17 | Compliant neighbours repel each other at nominal spacing (S-02): keep | active; jam consequence measured in A0 | same, §8 |
| F3 | 2026-10-17 | Floor intrusions are detect-only events | active; definition replaced by A2 | same, §8 |
| F4 | 2026-10-17 | Profile before optimizing | active | same, §8 |
| F5 | 2026-10-17 | Admission by space, not time | active; completed by A1 | same, §9 |
| F6 | 2026-10-17 | Leader order maintained by events (the SUMO pattern) | active | same, §9 |
| M1 | 2026-10-17 | Loss of separation over consecutive missions of a corridor | **superseded by A3** | `metrics.py` before `8e71177` |
| A1 | 2026-10-17 | Admission caps occupancy at N_av | active | §3 below |
| A2 | 2026-10-17 | Geometric floor-intrusion detection | active | §3 |
| A3 | 2026-10-17 | Formation and airspace losses of separation | active | §3 |
| A4 | 2026-10-17 | Four test categories; experiments never gate | active | §3, `testing.md` |
| B1 | 2026-10-17 | L is a gain scale, not a bound | active | §3 |
| B2 | 2026-10-17 | The floor's guarantee with its conditions | active | §3 |
| B5 | 2026-10-17 | j_max = 20 m/s³ is an experimental hypothesis | active | §3 |
| C1 | 2026-10-17 | Version `uv.lock` | active | §3 |
| D-10 | 2026-10-17 | A reference held at the destination is not a leader | active | §3 |
| D-11 | 2026-10-17 | Keep sequential coupling | active | §3 |
| D-12 | 2026-10-17 | Split and merge move the same reference (design choice, not derivation) | proposed for roadmap step 5 | §3 |
| D-13 | 2026-10-17 | The one-writer rule stays a convention, now tested | active | §3 |
| D-14 | 2026-10-17 | Keep this decision history, in this format | active | §3 |
| D-15 | 2026-10-17 | Default c_min = floor clearance less one tracking length; losses also reported as onset events | active | §3 |
| D-16 | 2026-11-09 | Domain invariants: min_speed > 0, b_max ≤ a_max, c_min ≥ 0 | active | §4 |
| D-17 | 2026-11-09 | `model.md` is the normative model and method; `model_conformance.md` maps it to the code | active | §5 |
| D-18 | 2026-11-11 | Repulsion kernel continuous at the cut-off | active | §6 |
| D-19 | 2026-11-11 | Experiment toolset inside Loom (`loom.experiments`); Heddle retired | active | §6 |
| D-20 | 2026-11-11 | Lane of the crossing study: 5000 m × 10 m | active | §6 |
| D-21 | 2026-12-07 | Aircraft re-use is opt-in; arrivals handed to the caller before dispatch; the recorder counts flights | active | §7 |
| D-22 | 2026-12-07 | The two lanes of a corridor are adjacent and derived from its reference line | active | §8 |
| D-23 | 2026-12-08 | Counting rules of a network run: throughput windows, blocking, interlock, delays, collision rates | active | §8 |
| D-24 | 2026-12-07 | A collision removes both aircraft from the flight (supersedes the detect-only overlap of FR-W5) | active | §8 |

## 3. Decisions of the third review round (2026-10-17)

Source: `references/raw/discussions/2026-10-17_second_external_review/` (plan, the review, and the message map of the round). Commits: `fb2e34d`, `7d043a4`, `8e71177`, `9ae18e9`, and the documentation commit that adds this file.

### A1. Admission caps occupancy at N_av
- **Decision.** An aircraft enters only if the lane holds fewer than N_av missions **and** the entry is clear by s = L/N_av.
- **For (+).**
  - S8 defines the reserve as capacity "intentionally kept unavailable", counted in aircraft.
  - S10 records Davi's purpose: "admission controls how many aircraft are inside".
  - Measured: without the cap, a blocked lane reached 41 missions with N_av = 34 (A0).
- **Against (−).**
  - One more rule at the entry.
  - It may hold aircraft at the origin while the entry looks free.
- **Trade-offs.**
  - The reserve holds under congestion; queues grow sooner in a jam.
  - It is an occupancy constraint, not a separation guarantee.
- **Rejected.**
  - R as a design parameter only: contradicts S8 and S10.
  - Counting non-mission aircraft in the occupancy: admission cannot control them, so an intruder could close the lane.
  - Replacing the space rule with the count: they protect different things.
- **Examples.**
  - (+) The blocked lane holds at most 34 (`test_fr_s1_a_blocked_lane_never_holds_more_than_n_av`).
  - (−) A lane with N_av missions admits nobody even with a clear entry.

### A2. Geometric floor-intrusion detection
- **Decision.** An intrusion is any object k with −(r_i + r_k) < g < slot(v_min) relative to the reference. Leader selection stays strictly ahead.
- **For (+).**
  - Detecting an unsafe state and choosing whom to follow are different responsibilities (third review).
  - Before this change, a level obstacle went unrecorded.
- **Against (−).**
  - Detection now has its own scan over the lane obstacles: a bisect window per reference, O(N·k) with k obstacles in the window (sorted positions and the largest radius are computed once per step).
- **Trade-offs.**
  - The IDM keeps its g > 0 domain.
  - A level or trailing obstacle is recorded but does not freeze the reference, so the reference moves on.
- **Rejected.**
  - Making level obstacles leaders: the IDM is singular at g = 0.
  - 0 ≤ g only: misses trailing bodies that still overlap (third review).
  - |g| < slot for objects behind: the floor is an obligation towards objects ahead; behind, only the bodies matter.
- **Examples.**
  - (+) g = 0 and g = −4.15 m are recorded.
  - (−) g = −4.17 m and g = 11.38 m are not (`test_intrusion_is_geometric_not_tied_to_the_leader`).

### A3. Formation and airspace losses of separation
- **Decision.**
  - *Formation* loss (operational): consecutive members of one formation closer than the follower's slot(v).
  - *Airspace* loss (physical): any two active aircraft with c_ij < c_min.
  - The default c_min is set by D-15 (5.13 m for the default aircraft). A policy value can replace it.
- **For (+).**
  - Non-cooperative aircraft and different formations (future opposite lanes) are covered.
  - Collision ⊂ airspace loss, and the formation loss is a separate, operational measure.
- **Against (−).**
  - The default c_min is a model choice, not a regulatory standard.
  - O(N²) per sample (already paid by the minimum clearance).
- **Trade-offs.**
  - The default is consistent with the floor every formation accepts; a regulatory "well clear" value can be passed instead.
- **Rejected.**
  - "At least one aircraft without a mission": misses two cooperative formations (third review).
  - The speed-dependent slot for arbitrary pairs: a non-cooperative aircraft has no follower or leader role.
  - Extending the old metric: mixes two meanings.
- **Examples.**
  - (+) A cooperative aircraft 5.1 m from a hovering one is counted.
  - (+) Two cooperative aircraft 1 m apart in different formations are counted.
  - (−) The old metric gave zero in both cases.

### A4. Four test categories; experiments never gate
- **Decision.** Unit, regression, acceptance and experiment (`testing.md`). X1–X3 outcomes become regression snapshots, not "must pass".
- **For (+).**
  - Separates verification from validation.
  - A physically infeasible scenario is a result, not a bug.
  - Unintended outcome changes are still caught.
- **Against (−).**
  - A snapshot that is all `True` looks like "must pass". The difference is procedural: an intentional change updates it and records why here.
- **Trade-offs.**
  - Development is not blocked by scientific outcomes, so reviewers must read the experiment reports.
- **Rejected.**
  - "Every criterion passes" as acceptance (the plan's first version): it would forbid the model from showing infeasibility.
  - Keeping the old format-only checks: a regression gap (second review, point 6).
- **Examples.**
  - (+) The FR-S1 acceptance test.
  - (−) Asserting the X3 clearance as an acceptance requirement.

### B1. L is a gain scale, not a bound
- **Decision.** The documentation states that the ideal loop is critically damped and lags by L, and that ‖p − p_r‖ ≤ L does not hold in general.
- **For (+).**
  - Correct mathematics.
  - Measured counterexample: a jammed lead aircraft 6.03 m (2.9 L) ahead of its reference.
- **Against (−).** Loses a simple (but false) safety statement.
- **Trade-offs.** Safety now rests explicitly on feasible references **and** on small summed repulsion.
- **Rejected.**
  - Changing the pilot in this round: the review advised against it.
  - Keeping the wording: it would claim a guarantee that does not hold.
- **Examples.**
  - (+) "X1 keeps e_p within its tolerances."
  - (−) "L bounds how far avoidance can push an aircraft."

### B2. The floor's guarantee with its conditions
- **Decision.** "Never violated" is replaced with three statements:
  - a reference never moves *deeper* into the floor;
  - braking at b_max keeps it out when braking can;
  - an object appearing inside the floor puts it there, and it is held at rest (a corrective intervention on a virtual object).
- **For (+).** Every "never" now states its condition (third review).
- **Against (−).** Longer text.
- **Trade-offs.** None in behaviour; the code is unchanged.
- **Rejected.** Removing the freeze: it is the recovery when braking cannot help.
- **Examples.**
  - (+) X3 stops at 11.368 m.
  - (−) An obstacle activated 6 m ahead: recorded, and the reference is frozen inside the floor.

### B5. j_max = 20 m/s³ is an experimental hypothesis
- **Decision.**
  - The physical justification (attitude response, S1) is kept separate from the numeric value.
  - τ = a_max/j_max ≈ 0.28 s is stated, and the value is labelled a hypothesis.
- **For (+).** A source on multirotor response times can support the *form* of the limit, not this number (third review).
- **Against (−).** A result that depends on j_max is weaker until a sensitivity study is done.
- **Trade-offs.** Honest scope instead of a borrowed citation.
- **Rejected.** Citing a response time as if it fixed 20 m/s³.
- **Examples.**
  - (+) "With j_max = 20 m/s³ (τ ≈ 0.28 s)…"
  - (−) A safety result presented as independent of j_max while the limit binds in 6–10 % of steps.

### C1. Version `uv.lock`
- **Decision.** Remove `uv.lock` from `.gitignore` and commit it.
- **For (+).** Experimental results must be reproducible with the dependency versions that produced them.
- **Against (−).** The lock changes when dependencies are updated, which creates diffs to review.
- **Trade-offs.** Reproducibility over a quieter history.
- **Rejected.** Keeping it ignored.
- **Note.** The third review asked whether the private Reed dependency is still needed. It is not present: `pyproject.toml` and `uv.lock` have no Reed entry, so nothing was removed.

### D-10. A reference held at the destination is not a leader
- **For (+).**
  - The lane ends at the destination.
  - S3 completes the mission when the aircraft crosses L.
  - F6 keeps held references out of the order.
- **Against (−).** Aircraft near the exit are protected only by the aircraft metrics and the repulsion. A3 measures this.
- **Rejected.** Leading from the destination: it would stop followers for references already outside the lane model.

### D-11. Keep sequential coupling
- **For (+).** No defect has been traced to it, all gates pass, and AD-7 says measure first.
- **Against (−).** It is first order in h.
- **Rejected.** Switching to simultaneous (Jacobi) now: it would change results without a reason.

### D-12. Split and merge move the same reference (design choice)
- **For (+).**
  - Keeps the reference's state and identity.
  - Invariant 3 holds.
  - `Formation.insert` already places a reference in order.
- **Against (−).** It is *not* implied by the mission's identity: a mission could keep its identity with a new reference (third review). The earlier wording "derived" was corrected.
- **Status.** Proposed for roadmap step 5; not implemented.

### D-13. The one-writer rule stays a convention, now tested
- **For (+).** The rule costs nothing at run time; `test_q10_observers_do_not_change_the_state` detects a mutating observer.
- **Against (−).** A mutation outside the tested path is not caught.
- **Rejected.** Read-only views or copies: they cost performance (NFR-1).

### D-14. Keep this decision history
- **For (+).**
  - Shows where the project is heading.
  - Every decision is findable with its reasons and examples.
- **Against (−).** Must be maintained with every decision.
- **Trade-offs.** A few lines per decision, in exchange for not re-deciding settled questions.
- **Examples.**
  - (+) An entry with for, against, trade-offs, rejected options and examples.
  - (−) A commit message as the only record of a decision.

### D-15. Default c_min and loss events (after the independent review)
- **Decision.**
  - Default c_min = v_min·t_react + v_min²/(2b) − r, 5.13 m for the default aircraft.
  - Both loss metrics are also reported as *onset events* (a pair entering the breach), next to the pair-sample counts.
- **For (+).**
  - The independent review showed that the first default, the floor clearance (7.21 m), is exactly where references stop in a jam. Aircraft tracking jitter of a few centimetres then counted thousands of "losses": 3019 pair-samples in a 90 s jammed lane.
  - With D-15, the same run counts 925 pair-samples but **1 event**, the lead aircraft pushed towards the obstacle, which is the real physical case (1.44 m clearance).
  - Events do not scale with the decision rate.
- **Against (−).**
  - The tolerance uses the tracking length L = r, which B1 says is a scale, not a bound. So the threshold is a modelling convention, not a derived limit.
  - The formation metric still counts jitter at the floor in jams (106 onsets in that run).
- **Trade-offs.**
  - The airspace metric becomes interpretable (one event per real approach), at the cost of a convention tied to L.
  - A policy value overrides it.
- **Rejected.**
  - Keeping the floor clearance: the count would be dominated by tracking noise.
  - c_min = r alone (an NMAC-like threshold): it measures near-collision, not loss of separation.
  - Adding the same tolerance to the formation metric: it changes an established operational definition (S10). It is left for a later decision, and the jitter is documented instead.
- **Examples.**
  - (+) A cooperative aircraft 5.1 m from a hovering one is one event however long it stays.
  - (−) Counting 3019 losses for one jam.

## 4. Domain invariants (2026-11-09)

### D-16. Domain invariants: min_speed > 0, b_max ≤ a_max, c_min ≥ 0
- **Decision.**
  - **I1. min_speed > 0.** `Lane` raises `ValueError` and the configuration raises `ConfigError` at `...lanes[i].min_speed` when min_speed ≤ 0. min_speed = 0 is forbidden.
  - **I2. b_max ≤ a_max.** `Aircraft` raises `ValueError` and the configuration raises `ConfigError` at `aircraft.b_max` when b_max > a_max. b_max is the planning deceleration (v_ref, IDM, slot, d_safe); the actuator limits the aircraft by a_max in every direction. b_max = a_max is the default parameter value of the configurations, not a rule of any equation.
  - **I3. c_min ≥ 0.** `TrafficRecorder` rejects a configured negative `separation_minimum`. A derived D-15 value below 0 is clamped to 0, and `separation_minimum_clamped` records it in the summary.
- **For (+).**
  - I1: min_speed divides the IDM ratio v/v_ref at x = 0 and sets the admission spacing. A hand-built lane with min_speed = 0 and a mission started at progress 0 with positive speed reached `ZeroDivisionError` in the IDM at the first decision interval; it now fails where the lane is built.
  - I2: a multirotor accelerates and brakes by tilting, so one limit, a_max, bounds it in every direction. With b_max ≤ a_max the plan never assumes a braking the aircraft cannot deliver.
  - I3: a negative minimum would count overlapping bodies as separated. With c_min ≥ 0 every collision is an airspace loss, as A3 states.
  - No trajectory changes: the golden masters stay bit-identical.
- **Against (−).**
  - I1 removes lanes whose minimum speed is 0. A mission can still start at rest explicitly (speed 0 at `start_mission`).
  - I3 adds a summary key and a flag that readers must know about.
- **Trade-offs.**
  - Three checks at construction and at load, in exchange for errors that name the field instead of failures deep in the simulation.
  - The D-15 tracking-length discount stays a convention of the metric, not a bound on pilot error; the clamp only keeps it from going below 0.
- **Rejected.**
  - Supporting min_speed = 0: every use of v_min (IDM ratio, slot floor, admission spacing, entry speed) would need a special case, and the corridor model enters at v_min.
  - A separate braking limit in the actuator, or allowing b_max > a_max: the actuator would brake harder than the attitude response allows, or the plan would assume a braking the aircraft cannot deliver.
  - Changing the D-15 formula: it would change a decided metric for a case (a large radius against a small floor clearance) that the clamp already covers.
- **Examples.**
  - (+) The default lane (v_min = 5 m/s) and aircraft (b_max = a_max = 5.66 m/s²) load unchanged; c_min = 5.13 m, not clamped.
  - (+) An aircraft with b_max = 3 m/s² and a_max = 4.25 m/s² is accepted.
  - (−) `min_speed: 0` in a YAML file fails at load with `ConfigError` naming `lanes[0].min_speed`.
  - (−) b_max = 6.5 m/s² with a_max = 4.25 m/s² fails at load with `ConfigError` naming `aircraft.b_max` and both values.
  - (+) Two hovering aircraft of radius 10 m: the D-15 value is about −2.79 m, so c_min = 0 with the flag set, and a 1 m body overlap counts as a collision and an airspace loss.

## 5. Model documentation (2026-11-09)

### D-17. `model.md` is the normative model and method
- **Decision.** `docs/model.md` ("Loom: model and method") describes, in the register of the methods section of a scientific article, the model Loom must implement: entities, assumptions, equations, capacity and admission, safety measures, invariants, verification and limitations. It is the reader's entry point. It is independent of the project's history: no decision ids, issue numbers, commit hashes or internal paths in its body, and the literature is cited where a construct comes from. `docs/model_conformance.md` maps every anchor of `model.md` (assumptions, equations, claims) to the implementing functions and the tests, with a verdict (conforming, unproven, divergent) and the commit checked. `docs/equations.md` remains the equation reference with implementation detail. `tests/test_model_doc.py` asserts every printed number of `model.md` against the code.
- **For (+).**
  - The code is checked against the author's intent, not the reverse: a divergence is a finding for the author (the text or the code is wrong), never a silent edit.
  - One document a reviewer of the thesis can read without the code.
  - Printed numbers cannot drift from the code.
- **Against (−).** Two documents to keep in step with the code (`model.md` for intent, `model_conformance.md` for the mapping), and the conformance table must be re-checked after every model change.
- **Trade-offs.** Implementation detail (tolerances, function names, iteration counts) stays out of `model.md` and lives in `equations.md` and `model_conformance.md`.
- **Rejected.**
  - Traceability tags inside `model.md`: they make the method read like a code index.
  - Describing the code as it is: it would make the text follow the code instead of checking it.
- **Examples.**
  - *Positive:* the conformance check found that `start_mission` admits a mission without the N_av and entry-spacing checks of Assumption 12; it is listed as divergent for the author to decide.
  - *Negative:* changing the text of Assumption 12 to "entries through admission" to make the row conforming.

## 6. Trust items and experiment toolset (2026-11-11)

### D-18. Repulsion kernel continuous at the cut-off
- **Decision.** The repulsion kernel of the compliant pilot is max(0, 2^(1 − c/d_safe) − 1) (option "rescaled"). It equals 1 at contact, like the earlier 2^(−c/d_safe), and 0 at c = d_safe, where the earlier kernel was ½.
- **For (+).** The command is continuous when a neighbor enters or leaves d_safe: the earlier kernel jumped by a_max/2 (2.83 m/s²) in one decision exactly when an intruder enters the perception range, the phase the crossing study measures. The close-range scale is unchanged.
- **Against (−).** The repulsion is weaker at every clearance between contact and d_safe (at d_safe/2: 0.414 instead of 0.707), so obstacles are approached more closely.
- **Measured change (golden scenarios, linux-x86_64, before and after).**
  - X1: bit-identical (one aircraft, no neighbor; the negative check).
  - X2 sequential: minimum clearance 33.99 m unchanged; peak acceleration 3.02 to 1.97 m/s² (the jump at the cut-off removed).
  - X2 desired gap: minimum clearance 10.13 m unchanged; peak deceleration 5.63 to 5.03 m/s².
  - X3 (both schemes): minimum clearance to the hovering obstacle 9.59 to 9.02 m; peak deceleration 5.66 m/s² unchanged.
  - M3 saturated, 120 s: 11 completions unchanged; minimum clearance 10.62 to 10.69 m; peak deceleration 5.66 to 4.78 m/s²; no overlap, no floor intrusion, before or after.
- **Golden masters recorded again (2026-12-05).** The masters of `darwin-arm64-py3.14-numpy2.5.3` were recorded at `60a490f`, before this decision. Before the new recording, X1 passed and exactly the other five scenarios failed. They were recorded again at `57dc1ee`: X1 is bit-identical (same SHA-256), the other five changed, and no scenario has an overlap or a floor intrusion.
- **Rejected.**
  - Shifted kernel 2^(−c/d_safe) − ½: zero at the cut-off but ½ at contact, so the close-range repulsion halves.
  - A taper only near d_safe: continuous, but adds a second length to the pilot law.
- **Examples.**
  - (+) A neighbor at c = d_safe − 10⁻⁹ m and one at d_safe + 10⁻⁹ m give commands that differ by less than 10⁻⁹ m/s².
  - (−) The earlier kernel: the same two positions differ by 2.83 m/s².

### D-19. Experiment toolset inside Loom (`loom.experiments`); Heddle retired
- **Decision.** The experiment toolset is the subpackage `src/loom/experiments/` (seeds, processes, measures, sinks, checkpoint, callbacks, runner, grid); concrete studies live in `experiments/<study>/`. The core never imports `loom.experiments` and holds no randomness; `tests/test_layers.py` enforces both. Heddle, planned as a separate package between SkyWeaver and Loom, is retired; SkyWeaver calls the Loom API directly. Heavy dependencies are optional extras (`experiments`: joblib, pandas, pyarrow; `tensorboard`: tensorboardX).
- **For (+).** One package and one test suite; the rule "Loom executes and measures, the experiment decides" is a module dependency rule, which holds inside one package (Layers pattern, Buschmann et al., 1996). Heddle had no code and no consumer other than this study.
- **Against (−).** Loom's scope widens from simulator to simulator plus experiment toolset; `architecture.md` §1.1 ("experiment repositories import Loom") is superseded for studies.
- **Rejected.** A separate Heddle package now (no second consumer); keeping studies in `examples/` (examples are verification and demos).
- **Examples.** (+) `loom.experiments.runner.Run(study, cell, root).execute()` resumes an interrupted cell from its checkpoint with identical results. (−) A module of `src/loom/models` importing `loom.experiments.seeds` fails `tests/test_layers.py`.

### D-20. Lane of the crossing study: 5000 m × 10 m
- **Decision.** The crossing study uses a lane of 5000 m and 10 m (`docs/model.md` §3.2): the length follows the range of the cargo multirotor (about 16 km at full payload), the width is a round value above twice the 4.17 m diameter. A 500 m variant (`study_500m.yaml`) serves pipeline checks and preliminary curves while the Python core is too slow for the full lane (`docs/analysis/performance_2026-11-11.md`).
- **Consequence.** With w = 10 m the critical speed exceeds the intruder's maximum (20 m/s) for R ≤ 0.4.

## 7. Network dispatch (2026-12-07)

Source: Loom issue #16 (D4a of the roadmap): a package carried A → B → C on two corridors, with empty returns, on one clock. Network baseline of 2026-10-17, decisions N7, N8 and N12 to N14.

### D-21. Aircraft re-use is opt-in; arrivals handed to the caller before dispatch; the recorder counts flights
- **Decision.**
  - `activate` and `start_mission` take `reuse_aircraft=False`. With `True`, the same object, registered and inactive, is activated again; another object with the same id, or an active one, is still rejected.
  - `decision_interval` takes `on_arrivals`, called with the missions completed at the boundary before `dispatch`.
  - `admit` removes an aircraft from its queue only after its mission starts, so a failed start leaves the queue as it was.
  - `TrafficRecorder` keys its per-mission records by flight (`flight_key`: the id for a first flight, `"<id>#<n>"` after), and tells two flights apart by the mission object.
- **For (+).** The network needs each aircraft to keep its identity and home (N13, N14): it flies a loaded leg and returns empty. Handing the arrivals to the caller lets the package be queued at the intermediate port and the next flight be requested in the same decision, with no wasted interval. Without the flag nothing changes: the six golden masters are bit-identical.
- **Against (−).** An arrival and the next admission of the same aircraft fall in one decision interval, so an observer that keys by aircraft id merges the two flights. The recorder did, and counted four flights as two (found by an independent check on 2026-12-07); it now keys by flight. Other observers written by callers must do the same.
- **Rejected.**
  - A new aircraft object for each flight: loses the identity of the aircraft and its home port.
  - Re-use by default: would silently change what existing experiments count.
  - Keying the recorder by aircraft id and resetting on re-entry: loses the first flight.
- **Examples.** (+) `a1` flies AB loaded and BA empty; the recorder has `a1` and `a1#2`, and the completion of the first equals the entry of the second. (−) Re-activating an aircraft that is still active raises "already registered".
- **Geometry, resolved by D-22.** With the 50 m lane of the test helpers 15 m apart, opposite lanes overlapped: each lane held the aircraft of the other as obstacles and nothing was delivered. A first reading on 2026-12-07 blamed the shared port; the lane overlap was the cause. D-22 makes the lanes adjacent and rejects any other layout; with adjacent lanes a shared port carries twelve packages in both directions (`tests/test_network.py::test_shared_port_with_adjacent_lanes_carries_traffic_both_ways`).

## 8. Crossing corridors (2026-12-07 and 2026-12-08)

Source: Loom issue #19 (D4b of the roadmap): two corridors crossing in one simulation. Decisions D1 of 2026-10-20 (derived obstacles; collisions possible and measured; one altitude layer), D2-ADJ, COL-LOSS and P10 of the thesis atlas.

### D-22. The two lanes of a corridor are adjacent and derived from its reference line
- **Decision.** `loom.two_way_corridors(a, b, width=..., ...)` builds the two directed corridors of a reference line; each lane runs half a lane width to the right of its direction of travel, so the axes are one lane width apart and the volumes touch without overlapping. `NetworkScene` rejects a leg whose lane is not placed this way. Supersedes the offset of D2 (2026-10-20), d_safe + 2r ≈ 60 m.
- **For (+).** Opposite lanes cannot overlap. With overlapping lanes each lane held the aircraft of the other as obstacles and the traffic stopped head-on (2b9dad0).
- **Against (−).** Aircraft of opposite lanes pass about 10 m apart, inside d_safe, and the pilot's repulsion acts between them. The port becomes shared: `entry_clear` counts every active aircraft near a lane entry, so a departure waits for an aircraft leaving on the adjacent lane (139 decisions in the D4a nominal case).
- **Rejected.** Lanes placed by the caller (allows overlap); the offset of D2 (wide corridors).
- **Right-hand traffic** is an engineering choice of D4b: the lane is on the right of its direction of travel.

### D-23. Counting rules of a network run
- **Decision** (rules by the author on 2026-12-07, numbers accepted on 2026-12-08; `loom.experiments.network_measures`):
  - arrivals of each lane are counted in windows of 60 s of simulated time;
  - a window is an abrupt drop when the lane delivers less than half of the same window of a paired run (same demand and seed, no crossing corridor) while work waits for the lane;
  - a lane is blocked in a window when it delivers nothing during the whole window while work waits at every boundary of it; two crossing lanes blocked in the same window are an interlock;
  - the delay of a flight is its time from admission to arrival minus its free time (length over operating speed); the impact of a crossing is the share of flights above the 95th percentile of the delays of the paired run;
  - collisions are onsets of contact, reported per thousand passages through the crossing and per flight hour.
- **For (+).** Blocking is read from what the network delivers, not counted as discrete events; the paired run separates the effect of the crossing from the demand; normalized rates compare runs with different traffic.
- **Against (−).** The window and the ratio are conventions; a blocking shorter than a window is seen only as a drop.
- **Rejected.** Counting blockings as events (when a wait becomes a blocking has no natural answer); a threshold of the mean plus one standard deviation on flight time (about 16% of flights exceed it with no blocking, and flight times have a long right tail); a raw count of collisions per period.

### D-24. A collision removes both aircraft from the flight
- **Decision.** Contact is a surface clearance below zero. The simulation records the onset of each contact (`Simulation.collisions`, one record per pair and episode) at the physics step where it starts. At the next decision boundary `decision_interval` takes both aircraft out of the flight (`Simulation.remove_lost`, `scenario.lose`) before completing arrivals, and hands them to `on_losses`. A lost aircraft stays registered (`AircraftRegistry.lost_ids`), is never active again and cannot be reused. A default of the engine, decided by the author (COL-LOSS). Supersedes the detect-only response of FR-W5 for contacts; `detect_overlaps` still records overlaps.
- **For (+).** Two drones that touch fall; they do not keep flying overlapped. The registry keeps them, as the arm and disarm toggle it came from: nothing is deleted.
- **Against (−).** Bodies overlap for at most one decision interval (1/15 s) before the removal, because activation and deactivation happen only at boundaries. Detection at every physics step costs time: +2% to +13% on the six golden scenarios, of the order of the spread of the machine; trajectories bit-identical.
- **Consequences.** `TrafficRecorder` records lost flights apart from completed ones; `StudyMeasures` counts losses apart from completions; `IntruderProcess` retires a lost intruder; `NetworkScene` counts the package of a lost carrier as lost (released = waiting + in flight + delivered + lost) and the fleet of its port shrinks.
- **Open finding for the author.** Two compliant aircraft that reach a crossing within about 0.3 s of each other touch: each enters the volume of the other's lane at the same boundary, too late to stop (`tests/test_crossing_network.py`, F2; under heavy traffic on both corridors, one contact between two empty returns in 300 s, `tests/test_network_measures.py`). D1 allows it. Whether the model should prevent it is not decided here.

## 9. Loom as a service (2026-12-09)

Source: Loom issue #21 (FF1 of the roadmap): the service of Loom for a network. Design decided with the author on 2026-12-05 (the service of Loom, LS-1 to LS-11 of the thesis atlas): Loom is a process of its own, commanded over HTTP, with frames over a WebSocket; Loom holds no geography.

### D-25. The service is a third layer, behind an optional extra
- **Decision.** The service lives in `loom.service`. It may import the core and the experiment toolset; neither imports it (`tests/test_layers.py`). The web packages (fastapi, uvicorn, websockets) are the optional extra `service`, and only `loom.service.app` and `loom.service.__main__` import them. `import loom` works without the extra.
- **For (+).** The core keeps numpy, pyyaml and scipy. The session, the description and the paced worker have no web dependency, so they are tested in process, fast and deterministic.
- **Against (−).** Three layers to keep apart instead of two.
- **Rejected.** A separate repository for the service (two repositories to version together for one protocol); the service inside `loom.experiments` (it would pull pandas and pyarrow into a server).

### D-26. A session is built from one description, and the toy demand is a policy of the service
- **Decision.** A client sends one JSON document: droneports in meters, two-way corridors with their lane parameters, the fleet at each end, the aircraft profile and the interval of a toy demand (`docs/service.md`). Every value comes from the client; an unknown key or an invalid value is rejected with the path of the entry. Each corridor carries its own capacity reserve. The session places the lanes with `two_way_corridors` (D-22) and puts every corridor in one simulation (D-24). The toy demand releases one package on each directed leg at the first decision boundary at or after each multiple of the interval.
- **For (+).** Loom stays a mechanism: which aircraft exist and what is released are policies of the code that uses it. The description is the first serializable form of a whole network.
- **Against (−).** The toy demand is not a demand model: every leg gets the same rate, whatever its length. With a long corridor and a small fleet the queue of a leg grows without bound.
- **Rejected.** A demand inside the core; lane values fixed by the service (they are study parameters).
- **Identifiers.** An aircraft is `origin>destination#n`; a package of the toy demand is `origin>destination:k`. A droneport name therefore holds none of `>`, `#`, `:`.

### D-27. Commands over HTTP, frames over a WebSocket, a paced clock that never owes time
- **Decision.**
  - Commands, each one answered: open, start with a rate, pause, reset, close, read the state. 404 for an unknown session, 409 for a command the mode does not allow, 422 with the path for an invalid description.
  - The paced clock advances one decision interval at a time, at the rate asked or as fast as the machine allows. When the machine is slower than the rate asked, the clock does not run faster afterwards to recover: after half a real second of delay it starts counting again from the present. A pause takes effect at the next decision boundary. The rate reached is measured over the last three real seconds.
  - The stream sends `hello`, then frames of the aircraft channel after `subscribe` with a period in simulated seconds. The sequence number counts the frames of that stream. Only the latest frame is kept for a client that does not read.
- **For (+).** A slow client never delays the run. The run is the same whatever the pacing: the clock decides when a decision interval runs, never what it computes, so two equal sessions give equal frames.
- **Against (−).** A client that falls behind loses frames; it sees the gap in the sequence numbers.
- **Threads.** While a run is running only the worker touches the session, and it takes no lock. A reader gets the state the worker published after its last decision interval. A first version held one lock around each decision interval: when the machine was slower than the rate asked the worker never slept, the readers starved, and the service stopped answering (found with the network of 16 corridors at rate 20; `tests/test_service_app.py::test_the_service_answers_while_the_run_is_slower_than_the_rate_asked`).
- **Not done here.** The stepped clock (advance N intervals), the log of commands with replay bit for bit, and channels other than aircraft.

### D-28. The pace of a network run (a measurement)
- **What was measured.** A session advanced in process with no pacing (`tools/service_pace.py`), on Linux x86_64 with two cores, Python 3.13.18, at the commit of this decision. The result is the highest rate the paced clock can reach, in simulated seconds for each real second. Lanes of 10 m, reserve 0.2, operating speed 15 m/s.

  | Network | Fleet at each end | Toy demand | Aircraft flying (mean, max) | Rate reached |
  |---|---|---|---|---|
  | 16 corridors, no aircraft | 0 | none | 0 | 36.5 (20 s simulated, one run) |
  | 1 corridor of 5 km | 2 | every 30 s | 2.5, 4 | 19.7 (40 s simulated, one run) |
  | 4 corridors of 2 to 5 km | 2 | every 30 s | 9.7, 16 | 4.5 (40 s simulated, one run) |
  | 16 corridors of 1.5 to 11 km, 17 droneports | 1 | every 600 s | 30.3, 32 | 1.14 median of three runs of 300 s simulated (1.17, 1.14, 1.13) |
  | The same | 2 | every 60 s | 57.4, 64 | 0.57 (one run of 300 s simulated) |

- **Reading.** The cost of one simulated second grows a little faster than the number of aircraft flying: about 0.05 s of processing with 2.5 aircraft, 0.22 s with 10, 0.9 s with 30 and 1.8 s with 57. A network with about 30 aircraft flying follows real time on this machine; about 8 aircraft give five times real time. The three runs of the fourth row released 32 packages and delivered 14 each, as determinism requires.
- **Where the time goes.** A profile of the fourth row (60 decision intervals): 48% of the time is `loom.simulation.obstacles.lane_obstacles`, which calls `occupies` once for every lane and every active aircraft at every physics step (32 lanes, 32 aircraft, 16 physics steps for each decision). The rest is the motion of the references and of the aircraft.
- **Not changed here.** The core is outside this issue. A proposal for a later one: skip, before `occupies`, the aircraft that are outside the bounding box of the lane. It changes no result if the box contains the volume of the lane, and the golden masters can confirm it.
- **Consequence for a client.** The toy demand and the fleet decide how many aircraft fly, and so the rate. The state reports the rate reached next to the rate asked.

## 10. Landing at the droneport (2026-12-10)

Source: the revision of the DASC 2027 study. Every conflict recorded in its runs (11 events, 9 runs) lay within 15 m of a droneport; the run with a collision (Clark, `E3_init2`, seed 1) had two empty returns of different corridors meeting at the destination point, one at s = L and the other 1.6 m before it. Section 4 of `architecture.md` already abstracts takeoff and landing: completion deactivates the aircraft.

### D-29. An aircraft lands when it has flown its corridor, and is absorbed in that physics step
- **Decision** (by the author, 2026-12-10). An aircraft has landed when it has flown the whole corridor (s >= L) or when its centre is within one aircraft size (2r, its diameter) of the destination point. It leaves the active set in the physics step where this happens: it is no longer moved, no longer an obstacle, and no longer tested for contact or separation. Its mission is completed at the next decision boundary (`complete_arrived` receives the landed ids). `SimulationConfig.landing` is True by default; False keeps the earlier completion at the boundary only. An aircraft marked by a contact in the same interval is not absorbed: the contact came first.
- **For (+).** A droneport receives the aircraft that reach it; two arrivals no longer touch at the port (`tests/test_landing.py`, with the negative case at `landing=False`). The circle of one aircraft size absorbs lanes of different corridors that converge on the same point in their last metres.
- **Against (−).** The flight ends up to 2r = 4.16 m before L; latency and arrival times move earlier by about 2r / v. A loss of separation can still occur between aircraft approaching one port from two corridors (the circle is smaller than the separation minimum), and departures still start at the port.
- **Consequences.** `Corridor.has_arrived(position, radius)`; `Simulation._land`; `tests/test_simulation.py` and `tests/test_lane_measures.py` read arrival through the landing criterion; `examples/x1/run.py` stops sampling at landing and reports the landing time. The rule changes four of the six golden masters (x1, both x2 cases and m3_saturated): an arriving aircraft now leaves the active set before the decision boundary where the traces sample it. The golden masters recorded before D-29 are kept as the historical regression contract: `tests/golden.py` runs them with `landing=False` (`historical_landing`), and they stay bit-identical; the landing rule is covered by `tests/test_landing.py`. (Corrected on 2026-12-10 after the independent verification; the first version of this entry said the golden masters were unchanged, which held only on a platform without golden masters.)
- **Rejected.** A pad zone with a radius of its own (the author: the corridor is flown to the end; the circle is the size of the aircraft); completion at the boundary only (the cause of the recorded conflicts).

## 11. Scale and pace (2026-12-10)

Source: item SP of the atlas. The author set the goal of 1,000 aircraft flying at once, at real time, on his machine, with the physics at 60 Hz (2026-12-10). The bench is `benchmarks/pace.py`; the convergence study is `benchmarks/convergence.py`.

### D-30. Physics at 60 Hz by default
- **Decision** (by the author, 2026-12-10). `SimulationConfig.physics_dt` defaults to 1/60 s: 4 physics steps per decision interval of 1/15 s. The example configurations and the golden masters keep the 1/240 s they write, and the test helper `tests/helpers.simulation` keeps 1/240 s, the step its expected values were derived at.
- **For (+).** Four times fewer physics steps. Against 240 Hz on the six golden scenarios, the largest position difference of an aircraft at a decision boundary is 0.076 m at 60 Hz and 0.043 m at 120 Hz, the largest speed difference 0.29 m/s (x3, the obstacle scenario); intrusion and overlap counts are equal (`benchmarks/convergence.py`, cloud machine, 2026-12-10). Wall time falls by 2.0 to 2.3 times on these scenarios, where the decisions do not change with the rate.
- **Against (−).** Trajectories differ from the 240 Hz runs in the centimetres; a run at the default rate is not bit-identical to an example run.
- **Rejected.** 120 Hz (half the gain, for an error already well below the 9.3 m separation minimum at 60 Hz).

### D-31. The physics phase runs in Rust on request, with the Python engine as the reference

*Superseded in part by D-33 (2026-12-11): the Rust kernel is the only physics engine; the option `engine` and the Python engine were removed. The text below records the decision as taken.*

- **Decision** (by the author on 2026-12-10, choices C1 to C6 of the SP briefing). `SimulationConfig.engine` is `"python"` (default) or `"rust"`. With `"rust"`, `Simulation.step` hands the physics substeps of a decision interval to the extension `loom_kernel` (`rust/loom_kernel`, PyO3 and maturin, float64, one thread): `loom.simulation.kernel` gathers the active aircraft, the lanes and their in-transit references into arrays, the kernel advances them through every substep, and the results and events are written back into the objects. The kernel ports `shape_acceleration`, `integrate_motion`, the landing test (D-29), contact detection (uniform grid of cell 2 r_max), lane occupancy and `LaneDynamics.advance` (leaders, IDM, stop at the floor, both reference updates, intrusions). Decisions (pilots), missions, admission and recording stay in Python. With `detect_overlaps` the Python engine runs.
- **For (+).** On the pace bench (cloud machine, 2 cores, 60 Hz, 32 lanes), the ratio of simulated to wall time at 1000 aircraft is 2.12 with Rust against 0.32 with Python (after D-30 and the obstacle index); at 300 aircraft 7.6 against 1.0. The equations stay one: `tests/test_engine_parity.py` runs the six golden scenarios and a crossing grid with contacts, losses and landings with both engines, with equal event lists and positions within 1 mm (observed: equal to the printed digits).
- **Build.** `uv pip install ./rust/loom_kernel`; `LOOM_REQUIRE_KERNEL=1` makes the parity tests fail instead of skipping when the extension does not import. The release profile does not strip the library: dyld on macOS 27 rejected the stripped build with "mis-aligned LINKEDIT string pool" (found by the independent verification on the author's Mac). Plain `cargo test` builds the core without the Python binding.
- **Measured on the author's Mac** (Apple M1 Pro, independent verification, 2026-12-10): 2.25 times real time at 1000 aircraft (32 lanes), 2.22 with 112 lanes, 2.26 over 600 s with 1000 aircraft kept in flight on parallel corridors with the recorder on.
- **Against (−).** Two implementations of the physics to keep in step: a change to an equation needs both, and the parity test fails until both agree. The extension must be built on each machine. Results of the two engines may differ in the last bits (operation order of the norms).
- **Rejected.** A GPU kernel (gate C6: the Rust engine already exceeds real time at 1000 aircraft; at this size a GPU round trip per step costs more than the step); a call per aircraft or per physics step (the boundary cost dominates); moving the decisions to Rust now (they take 63% of the Rust run at 1000 aircraft but the ratio already exceeds 2; this is the next step if the author's machine falls short).

## 12. Admission by lane (2026-12-11)

### D-32. The entry check of F5 can count only the aircraft of the admitting lane

F5 admits the first aircraft of a lane's queue when the lane holds fewer than N_av aircraft and the space between the entry and the rearmost aircraft of the lane is at least the design spacing s. `entry_clear` checked s against every active aircraft. Lanes that start at the same point (all lanes of a droneport, D2-ADJ) then shared one entry: a departure or an arrival on any lane held every other lane. The note of D4b (2026-12-07) recorded this as the way F5 acts on a shared port. In a city network it bounds a droneport to about one lane's design flow: in the DASC validation of 2026-12-10 (Clark, reserve 0.9) about 300 of 1,600 aircraft flew and the network delivered a fifth of its lane capacity.

Decision of the author on 2026-12-11: the check follows F5 as written. `entry_clear(..., scope)`, `admit(..., entry_scope)` and `NetworkScene(..., entry_scope)` take "lane" (only the aircraft whose mission is on the lane count) or "all" (every active aircraft, the behavior before). The default stays "all", so the golden masters and every earlier result reproduce; callers that want F5 as written pass "lane". No other rule is added: encounters between lanes near a port are not held back at entry, and the physics and the recorder measure them as losses of separation and collisions.

Tests: `test_admission_by_lane_ignores_the_return_on_the_adjacent_lane`, `test_admission_by_lane_still_waits_for_its_own_lane` (tests/test_network.py); both fail when the scope is ignored.

Note of 2026-12-11 (decision DA-49 of the DASC work): admission by lane is the rule of the model from now on; `entry_scope="all"` stays as the default only so that the golden masters and earlier results reproduce, and is kept as history.

## 13. One physics engine (2026-12-11)

### D-33. The Rust kernel is the only physics engine

Decision of the author on 2026-12-11 (issue #25), after the merge of SP: Loom keeps one physics engine, the Rust kernel `loom_kernel`. It supersedes the clause of D-31 that kept the Python engine as the default and the reference.

- **What changed.** `SimulationConfig.engine` and `ENGINES` are removed; `Simulation.step` always calls `loom.simulation.kernel`. Overlap detection (FR-W5, `detect_overlaps`) moved into the kernel, so no setting falls back to Python. The node functions `aircraft_motion.flow.advance` and `reference_motion.flow.advance` keep their signatures and call `loom_kernel.advance_aircraft` and `loom_kernel.advance_lane`; `dynamics.shape_acceleration` calls `loom_kernel.shape_acceleration`. The Python equations (`nodes/aircraft_motion/kinematics.py`, the arithmetic of `dynamics.py` and of `LaneDynamics`) are removed; `dynamics.py` keeps the derivation of the velocity envelope in its docstring and `lane_dynamics.py` keeps the shared names (`SEMI_IMPLICIT_EULER`, `BALLISTIC`, `INTRUSION_TOLERANCE`, `Intrusion`). `loom_kernel` is a required dependency, built by `uv sync`.
- **The power function.** Before the removal, the two engines were compared step by step on the crossing grid of the pace bench with 400 aircraft. They diverged at physics step 629 by one unit in the last place of one reference speed, and the lists of collisions differed after 60 s. The cause: the Python engine wrote `x ** 2` and `x ** 4`, which call the C library `pow`, and the compiler turned the kernel's `powf(2.0)` into `x * x`, which differs from `pow` in the last bit for rare arguments. The kernel now calls the C `pow` wherever the Python engine wrote a power (`vec3::pow`). With it the two engines were bit-identical at every one of 3,600 physics steps of that scene, and equal in overlaps (79) and collisions (32); with 300 aircraft for 40 s the kernel's node functions matched the Python ones at every step, for both reference updates. The six golden masters pass bit-identical with the kernel, with no re-recording.
- **Tests.** `tests/test_engine_parity.py` and `tests/verify_sp/test_engines.py` compared the two engines and are removed; the golden masters verify the kernel directly. The rule checks of `tests/verify_sp/test_rules.py` stay as `tests/test_landing_rules.py`. The tests of private Python methods moved to `cargo test` with the same values: `lane_operating_speed_caps_the_reference_speed`, `ballistic_update_stops_without_negative_speed`, `ballistic_update_matches_constant_acceleration_kinematics` and `leaders_match_the_scan_of_every_candidate` (the scan of every candidate, the reference implementation of the leaders). The suite on the cloud machine (2 cores) went from 955 s (463 passed, 2 skipped) to about 107 s. Negative check: changing the coefficient 0.5 of `integrate_motion` to 0.5000001 in the kernel makes all six golden masters fail, and reverting it makes them pass.
- **For (+).** One implementation of each equation; the suite runs each scene once; no option selects a slower engine by mistake.
- **Against (−).** Installing Loom compiles Rust (a Rust toolchain is needed; the GitHub runners have one). Reading an equation means reading Rust; the Python docstrings of the nodes still describe the model. Results of the Python engine (protocols v1 and v2 of the DASC work) reproduce with the kernel in the scenes checked; a run that differed only through the power function would now follow the C `pow`, as the Python engine did.
- **Rejected.** Keeping the Python engine as an optional reference (the author chose one engine); `x * x` in place of `pow` (it would change results of the Python engine in rare cases).

