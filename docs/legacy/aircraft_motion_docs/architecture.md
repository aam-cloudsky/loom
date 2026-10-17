# Flight Dynamics — Architecture, Diagnosis, and Research Roadmap

| Field | Value |
|---|---|
| Module | `loom.nodes.flight_dynamics` |
| Document status | Analytical baseline, 2026-09-26 |
| State analyzed | Working tree on top of commit `4c20415` ("in construction"), uncommitted |
| Companion document | [`readme.md`](readme.md) (design narrative; this document builds on it) |
| Evidence | Executable probes in `loom_workspace/loom-diagnosis/probes/fd_probes.py` (outside the repository) |

## How to read this document

This document has four layers, and each is kept separate so that a statement of fact is never mixed with an open question or a recommendation:

1. **Purpose and positioning** (Sections 1–2): what the module must do for Loom's research program, and where it sits in the scientific literature.
2. **Architecture as it exists today** (Section 3): a formal description of the current code, with equations taken from the source files.
3. **Diagnosis** (Sections 4–5): what is right, what is wrong, and why, with the evidence for each finding.
4. **Way forward** (Sections 6–10): open design decisions (options and trade-offs), labeled recommendations, a consolidation plan, a test plan, a demonstration example, and future work.

Every finding carries one evidence level:

- **Verified** — reproduced by running code (a probe or a test). The command and output are in Appendix A.
- **Observed** — read directly in the source, with `file:line`.
- **Inferred** — reasoning from verified or observed facts, not executed. Always flagged as such.

The `references/` folder of the workspace was used as context, not as specification. Its documents are exploratory and some contradict each other (Appendix C). When they conflict with the code or with each other, this document says so instead of choosing silently.

---

# 1. Purpose and Research Context

## 1.1 The research question the module serves

The most recent formulation of Loom's research program (`references/raw/research_proposal/2026.09.26 - ideas`) is:

> How does aircraft non-compliance propagate through collision-avoidance interactions in bidirectional UAM corridors, and how should operational capacity be reserved and controlled to preserve safe throughput?

The hypothesis behind it is a causal chain across three scales:

```text
microscopic   non-compliant Pilot ──► collision-avoidance interaction
                                              │
mesoscopic                          cross-lane propagation (AB → BA)
                                              │
macroscopic                    throughput / capacity degradation
                                              │
control                  capacity reserve + admission control ──► resilience
```

Flight Dynamics is the **microscopic layer** of this chain. Therefore every mesoscopic and macroscopic result Loom will report (for example `ΔQ_AB`, `ΔQ_BA`, `T_recovery`, `N_LOS`, the cross-lane propagation index `P_{AB→BA}`) is only as credible as the microscopic interactions produced here. This is why the module deserves a verification discipline stricter than the rest of the framework.

The earlier research proposal (`02.09.2026 - davi.aragao - research proposal.pdf`) framed the same corridor through demand–capacity balancing and a single scalar, the lane capacity reserve `R` (or the separation gain `β_ℓ = 1/(1 − R_ℓ)`). The two formulations are compatible at the macroscopic level, but they make **opposite microscopic assumptions**, which Section 1.3 records.

## 1.2 Requirements derived from the objectives

The table lists what Flight Dynamics must provide so that the experiments in the ideas document can be run. "Status" describes the current working tree.

| ID | Requirement | Source | Status |
|---|---|---|---|
| RQ1 | Propagate translational state `(p, v)` with explicit `Δt` | proposal Eq. 1; `equations.md` §1 | Met (`kinematics.py`) |
| RQ2 | Swappable pilot policies, so non-compliance is a behavioral perturbation, not a physics change | ideas §6; `readme.md` §14 | Met structurally (`Pilot` Protocol); only `CompliantPilot` exists |
| RQ3 | Leader following with a separation law | proposal Eqs. 10–13 | Partially met (IDM exists; see F1, F5) |
| RQ4 | Conflict prediction and an avoidance maneuver that produces lateral excursion | ideas Exp. 2 | Detection exists; the maneuver has no physical effect (F1) |
| RQ5 | Lane-relative motion in a two-lane corridor (AB/BA), with lateral separation `w` as a parameter | ideas §8 | Not met: no lane concept in the module (F2) |
| RQ6 | Speed envelope `v_min ≤ ‖v‖ ≤ v_max` | proposal Eq. 2 | Not met (F4) |
| RQ7 | Attributable events: conflict start/end, AVOID entries (initial vs secondary), loss of separation, lane tag | ideas §2, §8 | Not met: no event detection in the working tree (F7) |
| RQ8 | Deterministic, replayable runs with seeds as inputs; paired replays from an identical state | proposal Exp. 3 Eq. 62; `REED_REQUIREMENTS_FOR_LOOM.md` R7, R20 | Not met by construction (F3) |
| RQ9 | Common snapshot: all aircraft decide on the same state `X_t` | `not_to_do.md` I1–I2 | Delegated to the caller; no driver exists |
| RQ10 | Lane separation gain `β_ℓ` (reserve `R`) as an external, time-varying input | proposal Eqs. 4–5, 35–38 | Not met: no `β` input anywhere |
| RQ11 | Per-category performance limits (`v_min`, `v_max`, `a_max`, `b_max`) | proposal Exp. 8 | Partially: limits are call arguments, not an aircraft profile |
| RQ12 | Validation gate: saturated single lane reproduces the closed-form throughput `K(R)` | SkyCorridor design doc | Not possible yet (needs RQ5, RQ9, RQ10) |

## 1.3 Tension between the two formulations

**What exists today.** The proposal assumes "aircraft motion inside the skylane is centrally controlled and deterministic" (Assumption 1), that "aircraft collisions do not happen" (Remark 2), and that there is no overtaking. The ideas document requires the opposite: individual pilots, overtaking, lateral excursion, loss of separation, and stochastic behavior. The current code (`pilot.py`, `actuator.py`) follows the ideas document.

**What is still open.** Whether the proposal's deterministic, one-dimensional lane model survives as a *special case* of the new model (for validation) or is retired. Section 6 (D2) lays out the options.

---

# 2. Modeling Paradigm and Positioning in the Literature

## 2.1 Class of model

Flight Dynamics is a **microscopic, agent-based, discrete-time model of point-mass aircraft**. Each aircraft is a particle whose translational state evolves under an applied acceleration. The behavioral layer is a **hybrid automaton**: a discrete mode `q ∈ {NAVIGATE, AVOID}` selects which continuous law generates the velocity reference.

The decomposition Pilot → Control → Actuator → Kinematics mirrors the classical guidance–control–actuation–plant hierarchy of flight control. Each level answers one question (`readme.md` §1), which is the property that makes non-compliance expressible as a change in *one* level only.

## 2.2 Longitudinal interaction: car-following models

The Control stage uses the **Intelligent Driver Model (IDM)** of Treiber, Hennecke and Helbing (2000). IDM is a time-continuous car-following model. Its acceleration combines a free-road term that drives speed toward a desired value and an interaction term that keeps a dynamic desired gap `s*` to the leader.

Three properties of IDM from the traffic literature matter directly for Loom:

- **IDM controls a scalar speed along a one-dimensional road.** It has no notion of heading. Therefore, when it is used on vectors, direction must come from somewhere else. This is the root of finding F1.
- **IDM is not well-posed for all initial conditions.** Albeaik et al. (2022) show that speeds can become negative, or diverge to −∞ in finite time, when the gap is small relative to speed. They recommend fixing this in the acceleration function rather than with ad-hoc code. This is the root of finding F4.
- **Time integration matters.** Treiber and Kanagaraj (2015) compare update schemes for car-following models. They show that the "ballistic" update (constant acceleration within a step, which is what `kinematics.py` does) always beats explicit Euler, although both are first order, and that Heun's method is the best choice in many practical situations.

**A gap in the references.** None of the UAV and UAM papers in `references/` applies IDM to aircraft. The closest precedents are:

- Knoop and Hoogendoorn (2026), who use a three-dimensional social-force model: relaxation toward a desired velocity plus pairwise repulsion. They note that "changing direction goes via a different process than longitudinal acceleration" and that the thrust/braking asymmetry is "similar … as in car traffic".
- Pruekprasert and Nakadai (2025), who carry car-derived safe-distance rules (RSS) into UAM corridors.

Consequently, the transfer of IDM to aircraft is a **modeling hypothesis of Loom**. It needs to be stated as such in any publication, with the lane-constrained, in-trail setting as its justification.

## 2.3 Conflict detection and resolution (CD&R)

Kuchar and Yang (2000) classify CD&R methods by how they project the future (nominal, worst-case, probabilistic), how they detect conflicts, and how they resolve them. In that taxonomy, the current `CompliantPilot` is:

- **state-based**;
- **nominal projection** (straight-line extrapolation at current velocity);
- **pairwise CPA detection** over a finite horizon;
- **resolution by a heading change only**.

This is the same family as the **Modified Voltage Potential (MVP)** method of Hoekstra et al. (2002), which is implemented in the open-source BlueSky simulator (Hoekstra and Ellerbroek, 2016). MVP computes, from the predicted CPA, the minimal velocity change that pushes the miss distance out to the separation radius. The current `_avoid` does not compute a resolution from the CPA geometry; it turns perpendicular to the line of sight (Section 3.3). ORCA (van den Berg et al., 2011) is the main alternative from robotics. Tekaslan et al. (2026) note that it relies on a holonomic agent model and reciprocal responsibility, an assumption that non-compliant aircraft break by definition.

The readme cites Fiorio et al. (2025) for the CPA approach. That work uses CPA-based detection with a detection range derived from turn radius and latency, and horizontal avoidance turns constrained by the aircraft's dynamics. Loom's implementation shares the CPA principle but not the turn-constrained resolution.

## 2.4 Non-compliance and separation in UAM

- **Murthy et al. (2025)** model non-compliant aircraft that follow the corridor and nominal speed but ignore "wait" commands. They show that "even a small number of non-compliant aircraft can compromise the ability of shared scheduling protocols to guarantee safe separation". They also explicitly exclude the same-route overtaking conflicts that this module aims to produce.
- **Pruekprasert and Nakadai (2025)** show that fixed-distance (NMAC-style) spacing fails when a vehicle violates speed limits, while speed-dependent RSS spacing preserves safety at the cost of flow.
- **Mandapaka et al. (2025)** classify a UAS as non-cooperative when it travels too slowly, too quickly, or off its intended route.
- **Tekaslan et al. (2026)** use a *decoupled* well-clear definition, horizontal radius and vertical band. This is more appropriate for stacked or adjacent skylanes than a single sphere.

## 2.5 From microscopic interactions to macroscopic capacity

- Edie's (1963) generalized definitions of flow and density over a space–time region are the standard way to turn trajectories into macroscopic quantities.
- Knoop and Hoogendoorn (2026) and Zhou et al. (2026) apply them to UAV traffic.
- Haddad et al. (2021) build macroscopic fundamental diagrams (MFD) for low-altitude air traffic with feedback admission control. They explicitly call for studying how "different control algorithms at the micro level" shape the MFD.

That call is the gap Loom's microscopic layer addresses. Zhou et al. (2026) also report that physical drones show lower free-flow speed and capacity than simulation because of "finite control bandwidth, actuator limits, and non-negligible sensing and communication delays". This is empirical support for keeping a separate Actuator stage.

## 2.6 Verification and validation vocabulary

This document uses the standard simulation vocabulary of Sargent (2013):

- **Verification** asks whether the code implements the conceptual model correctly (equations, invariants, numerics).
- **Validation** asks whether the conceptual model is accurate enough for its intended purpose (reference behaviors, literature benchmarks, closed-form limits).

The diagnosis in Section 5 is mostly verification. The test plan in Section 8 adds validation gates.

---

# 3. Architecture As It Exists Today

This section describes the code, not the intent. Notation: `p, v, a ∈ ℝ³` are position, velocity and applied acceleration of the ownship; `N = {(p_j, v_j)}` is the set of other aircraft passed in by the caller; `Δt` is the step.

## 3.1 File map

| File | Responsibility | Key symbols |
|---|---|---|
| `flow.py` | Composition only | `flight_dynamics_step` (l. 62) |
| `pilot.py` | Behavior: navigation, leader selection, conflict prediction, avoidance | `PilotState`, `Pilot` (Protocol), `CompliantPilot` (l. 80), `_navigate` (l. 166), `_find_leader` (l. 183), `_find_conflict` (l. 234), `_time_to_conflict` (l. 273), `_avoid` (l. 317) |
| `control.py` | IDM acceleration | `velocity_control` (l. 49) |
| `actuator.py` | Saturation, jolt limit, disturbance | `shape_acceleration` (l. 17), `_limit_magnitude` (l. 46) |
| `kinematics.py` | Constant-acceleration propagation | `integrate_motion` (l. 41) |
| `quantities.py` | Semantic `NewType` aliases | `Position`, `Velocity`, `Acceleration`, `Time` (`Jolt` and `Gain` are defined but unused) |
| `perception.py` | — | Empty file (0 lines) |
| `../../models/disturbance.py` | Additive Gaussian noise | `Disturbance.apply` |

The module does not import `reed`, and it does not use the typed state classes in `loom.models.aircraft` (`Aircraft`, `AircraftState`, `AircraftStates`). State crosses the boundary as bare NumPy arrays.

## 3.2 The step function

`flight_dynamics_step` advances **one aircraft** by one step:

```text
(p, v, a_prev, p_dest, N, π, θ, Δt)  ─►  (p′, v′, a, q)
```

Here π is the pilot, `θ = (a_max, b, s₀, T, j_max, disturbance)`, and `q` is the pilot mode. The function is pure except for the disturbance, which draws from NumPy's global random state (Section 5, F3). Synchronizing several aircraft on a common snapshot is left to the caller.

## 3.3 Stage by stage

**Pilot (`CompliantPilot.__call__`).** The pilot runs conflict detection first:

- **If some intruder is in conflict** → `q = AVOID`. The desired velocity is the avoidance velocity, and **no leader is returned**.
- **Otherwise** → `q = NAVIGATE`. The desired velocity is the navigation velocity, and the nearest aircraft in the forward cone is returned as the leader.

In detail:

- **Navigation**: `v_des = v_cruise · (p_dest − p) / ‖p_dest − p‖`. This is zero only when exactly at the destination.
- **Leader**: among the aircraft with `‖r_ij‖ ≤ R` and `∠(r_ij, v̂) ≤ θ_FOV/2`, take the nearest by **Euclidean** distance. The cone is centered on the *current* velocity.
- **Conflict**: pairwise CPA with relative position `r = p_j − p` and relative velocity `v_r = v_j − v`:
  - `t_CPA = −(r·v_r)/(v_r·v_r)`;
  - a conflict exists if `r·v_r < 0`, `‖r + v_r t_CPA‖ < d_sep` and `t_CPA ≤ t_h`;
  - among all conflicts, the smallest `t_CPA` is selected.
- **Avoidance**: take the horizontal projection of the line of sight `r_h = (r_x, r_y, 0)`. The desired velocity has the ownship's **current speed** and points along the horizontal unit vector perpendicular to `r_h`, with its sign chosen so that `n·v ≥ 0`.

**Control (`velocity_control`).** Only speeds enter the free-road term: `v = ‖v‖` and `v_d = ‖v_des‖`. With a leader, the interaction term uses:

```text
s   = ‖p_L − p‖                       (Euclidean gap)
Δv  = v − v_L·v̂                        (closing speed along own heading)
s*  = s₀ + v·T + v·Δv / (2√(a_max·b))
```

The IDM magnitude is then applied along the desired direction:

```text
a_cmd = a_max · [1 − (v/v_d)^δ − (s*/s)²] · v_des / v_d        (δ = 4)
```

If `v_d = 0`, the function returns `a_cmd = 0`. The interaction term is evaluated only if `v > 0` and `s > 0` (`control.py` l. 75); otherwise it is zero, so an aircraft at rest ignores its leader.

**Actuator (`shape_acceleration`).** The actuator applies three operations in this order:

```text
a_tgt = sat(a_cmd, a_max)                           (magnitude saturation)
a_s   = a_prev + sat(a_tgt − a_prev, j_max·Δt)      (rate/jolt limit)
a     = a_s + ε,   ε ~ N(0, σ² I)                   (disturbance, drawn from np.random)
```

**Kinematics (`integrate_motion`).** The applied acceleration is held constant over the step (a zero-order hold), so the update below is exact within the step:

```text
p′ = p + v·Δt + ½·a·Δt²
v′ = v + a·Δt
```

## 3.4 Formal composition

Per aircraft `i`, with world information `W_t = {(p_j, v_j)}_{j≠i}` and the previous applied acceleration `a_i(t−Δt)` as the actuator's memory:

```text
(v_des, L, q)_i   = π_i(p_i, v_i, p_dest,i, W_t)
a_cmd,i           = C(p_i, v_i, v_des,i, L_i; θ_C)
a_i(t)            = A(a_i(t−Δt), a_cmd,i; θ_A, Δt, ε_i)
(p_i, v_i)(t+Δt)  = K(p_i, v_i, a_i(t); Δt)
```

The **state** of each aircraft is therefore `x_i = (p_i, v_i, a_i)`, not only `(p, v)`. The applied acceleration is persistent state because the jolt limit depends on it. This matters for any world model that stores or replays aircraft state.

---

# 4. What Is Right

These are strengths of the current design. Each is worth preserving through the consolidation.

- **S1 — The four-stage decomposition is the right abstraction for the research question.** Non-compliance is a *behavioral* perturbation (`readme.md` §14). Because Pilot, Control, Actuator and Kinematics are separate functions, a non-compliant aircraft can differ from a compliant one in the Pilot only, and every downstream stage is shared. Therefore any difference in outcomes can be attributed to behavior, which is exactly the causal isolation the experiments need.
- **S2 — The `Pilot` Protocol is a clean extension point.** New policies (the speeding, tailgating, overtaking, failure-to-yield and erratic variants in the ideas taxonomy) can be added without touching `flow.py`.
- **S3 — Stages are pure functions of explicit inputs** (except the RNG, F3). Pure functions are cheap to unit-test and are the natural target for property-based tests (Section 8).
- **S4 — Kinematics uses the ballistic (constant-acceleration) update.** Treiber and Kanagaraj (2015) show it always beats explicit Euler for car-following models, and it is exact for a given applied acceleration.
- **S5 — A separate Actuator stage is empirically motivated.** Zhou et al. (2026) attribute the gap between simulated and physical UAV fundamental diagrams to actuator limits, control bandwidth and delay. Loom has the right place to model this.
- **S6 — CPA-based, state-based detection is the standard family** for tactical CD&R (Kuchar and Yang, 2000; Hoekstra et al., 2002). The formulas in `_time_to_conflict` match the textbook definitions in `readme.md` §6.
- **S7 — Static quality is already good.** `mypy` with the project configuration reports no issues in the 14 source files (Verified, Appendix A).

---

# 5. Diagnosis

## 5.1 Summary

Severity scale:

- **Critical**: invalidates the physical meaning of a simulated interaction.
- **High**: blocks a required experiment or makes results non-reproducible.
- **Medium**: correctness or maintainability risk with a workaround.
- **Low**: hygiene.

| ID | Severity | Evidence | Finding |
|---|---|---|---|
| F1 | Critical | Verified (P1, P1b, P2, P2b) | Control ignores direction error: avoidance has no effect; heading is corrected only as a side effect of speed error |
| F2 | High | Observed | No lane-relative guidance; the corridor does not exist for Flight Dynamics |
| F3 | High | Verified (P4, P5) | Disturbance is applied after the physical limits and draws from the global RNG |
| F4 | High | Verified (P6) | Speed is unbounded: IDM braking reverses the velocity and enters a limit cycle |
| F5 | High | Verified (P7) | Leader selection is purely geometric: opposite-lane traffic becomes a leader |
| F6 | High | Verified (P7) | Separation standard is a single sphere, inconsistent with corridor geometry |
| F7 | High | Verified (P8), Observed | No event detection; an existing loss of separation is invisible |
| F8 | Medium | Verified (P3) | No arrival behavior: aircraft overshoot the destination and never stop |
| F9 | Medium | Observed, Inferred | Avoidance law has no resolution geometry, no exit criterion and no memory |
| F10 | Medium | Verified | The working tree has no tests; HEAD's suite targets the previous architecture |
| F11 | Medium | Observed | Documentation describes two different architectures |
| F12 | Low | Verified (P9) | Global convergence in `Δt` is first order (expected; must be documented) |
| F13 | Low | Verified, Observed | Interface and hygiene issues |

## 5.2 Findings

### F1 — Control ignores direction error (Critical)

**What exists today.** `velocity_control` computes a *scalar* IDM magnitude from speeds only and multiplies it by the unit vector of `v_des` (`control.py` l. 68, 101). When `‖v‖ = ‖v_des‖`, the free-road term `1 − (‖v‖/‖v_des‖)⁴` is exactly zero, whatever the angle between `v` and `v_des`.

**Cause → effect.**

1. `_avoid` returns a desired velocity with the ownship's *current* speed (`pilot.py` l. 354–356).
2. In AVOID, `CompliantPilot.__call__` returns no leader (`pilot.py` l. 130–135), so the interaction term is zero.
3. Therefore `a_cmd = 0`. Probe P1b: `v = (20,0,0)`, `v_des = (0,20,0)` gives `a_cmd = (0,0,0)`.
4. Therefore an avoiding aircraft never turns, because `_avoid` always sets `‖v_des‖ = ‖v‖`. In NAVIGATE the aircraft turns only while its speed differs from cruise, as a side effect of the speed error.

In the head-on probe P1, both aircraft spend 300 steps in AVOID (t = 20–50 s), keep their initial headings (0° and 180°), and reach a **minimum distance of 0.00 m**. The same mechanism freezes navigation: an aircraft at cruise speed pointed 90° away from its destination is still flying at 0° after 60 s (P2). Starting below cruise speed (10 m/s), the same case reaches only 60.7° before the turn freezes. Had the controller turned the aircraft, the geometry of `_avoid` would have sent them apart: each turns to its own left.

**Consequence for the research.** The central causal chain, non-compliance → AVOID → lateral excursion → cross-lane conflict, cannot occur. Any count of AVOID steps would measure detections, not maneuvers.

**Root cause (Inferred).** IDM is a one-dimensional speed controller (Section 2.2). The vector extension needs an explicit lateral or heading law. Knoop and Hoogendoorn (2026) make the same point: direction change is "a different process than longitudinal acceleration".

### F2 — No lane-relative guidance (High)

**What exists today.** The only guidance law is "fly straight toward a point" (`_navigate`). Flight Dynamics has no lane centerline, no along-track coordinate `s`, no cross-track error `e`, and no lane identity.

**Cause → effect.** Without a lane frame, several quantities cannot be defined:

- **"lateral excursion"** is not defined, because there is no reference line;
- **"return to lane"** is not defined either, since there is no lane to return to;
- **"leader in the same lane"** cannot be expressed, which is the cause of F5;
- the proposal's reference profile `v_ref(x) = min{v_acc(x), v_max, v_brake(x)}` cannot be evaluated, because it is a function of along-track position `x`.

**Consequence.** RQ5 and RQ12 are blocked. The AB/BA corridor exists in the research documents but not in the model.

### F3 — Disturbance placement and randomness (High)

**What exists today.** The actuator adds noise *after* saturation and the jolt limit (`actuator.py` l. 43). `Disturbance.apply` calls `np.random.normal` on the global generator (`models/disturbance.py` l. 15).

**Evidence.**

- With `σ = 0.5 m/s²`, `a_max = 2 m/s²` and `j_max·Δt = 0.1 m/s²`, the applied acceleration exceeds `a_max` in **2626 of 3000 steps**. It violates the jolt bound in **2996 of 3000 steps** (P4).
- Reproducibility holds only if the caller seeds the global NumPy state (P5). Two `Disturbance` instances share one stream.

**Cause → effect.** The readme defines the actuator as "what acceleration *can actually be applied*" (§1). Adding unbounded noise after the limits contradicts that definition: the jolt limit becomes cosmetic whenever `σ ≫ j_max·Δt`. The disturbed acceleration is then fed back as `a_prev` for the next step, so the noise accumulates across steps like a random walk that the jolt limit pulls back by only `j_max·Δt` per step. Independent noise alone would exceed `a_max` in only 1 of 3000 steps. And because the stream is global, the result for aircraft `i` depends on how many draws other aircraft made before it. Therefore:

- a paired replay (proposal Exp. 3) is not reproducible if the update order changes;
- runs in parallel processes cannot be made independent in a controlled way.

**What is still open.** Whether the disturbance represents an *actuator imperfection*, which should be bounded and therefore applied before the limits, or an *external force* such as wind, which may legitimately exceed the actuator envelope. See D5.

### F4 — Unbounded speed and IDM reversal (High)

**What exists today.** Nothing enforces `v_min ≤ ‖v‖ ≤ v_max` (proposal Eq. 2). The actuator caps braking at `a_max`, not at `b`.

**Evidence (P6).** A follower at 20 m/s approaches a stationary aircraft 400 m ahead, with CPA disabled to isolate IDM.

- The gap falls below `s₀ = 50 m`: the minimum is **37.2 m** in the first 90 s and **30.6 m** over 300 s.
- The follower's along-track velocity **reverses sign at t = 24.8 s**.
- The velocity then changes sign **87 times** in 300 s, oscillating between −1.29 and +1.44 m/s over the last 60 s.

**Cause → effect.**

1. When `s < s*`, IDM commands a strong deceleration along the desired direction.
2. The kinematic update integrates through `v = 0`, so the aircraft flies backward.
3. Once it flies backward, the forward cone (centered on current velocity) no longer contains the leader.
4. Therefore the free-road term accelerates it forward again, the leader reappears, and the cycle repeats.

This is the well-posedness failure described by Albeaik et al. (2022).

### F5 — Leader selection ignores lanes (High)

**What exists today.** The leader is the nearest aircraft inside a cone of half-angle `θ_FOV/2` around the current velocity (`pilot.py` l. 183–231). Lane membership and heading are not checked, and the gap is Euclidean rather than along-track.

**Evidence (P7).** Two aircraft fly in opposite directions with lateral offset `w = 100 m`, `θ_FOV = 60°` and `R = 1000 m`. The opposite-lane aircraft is inside the cone whenever its along-track distance is between about 173 m (`w/tan 30°`) and the perception range, and it is selected as the leader. Its projected speed is −20 m/s, so the closing speed is 40 m/s. The AB aircraft therefore brakes to **16.37 m/s** (cruise 20 m/s) with no conflict and no AVOID.

**Consequence.** In a bidirectional corridor this creates a spurious AB↔BA coupling on every crossing. This coupling would contaminate exactly the quantity the program wants to measure, the cross-lane propagation index `P_{AB→BA}`.

### F6 — Separation standard inconsistent with corridor geometry (High)

**What exists today.** The code uses two unrelated separation parameters:

- `separation_distance` (the pilot's CPA sphere);
- `minimum_separation` (IDM's `s₀`).

Neither is related to the lane gain `β_ℓ` or to the lateral lane spacing `w`.

**Evidence (P7, `w = 30 m`, `d_sep = 50 m`).** Two correctly-flying, opposite-lane aircraft are permanently "in conflict": 301 AVOID steps for one crossing. Because of F1, this has no physical effect today. Once F1 is fixed, every nominal crossing would trigger a maneuver.

**Consequence.** Unless the separation standard is defined per axis, the detection results are an artifact of the parameters. The axes are along-track (`d_β(v)`), cross-track (related to `w`) and vertical, following the decoupled well-clear logic of Tekaslan et al. (2026). Measured cascade sizes would then depend on the arbitrary ratio `w/d_sep` rather than on behavior.

### F7 — No events and no loss-of-separation detection (High)

**What exists today.** The previous `stages/event_detection.py` (linear-interpolation CPA between states) was deleted in the working tree, and nothing replaces it. `_time_to_conflict` returns `None` when the relative velocity is zero or the aircraft are diverging, even if they are *already* inside `d_sep`. Probe P8: an aircraft 10 m behind another at the same velocity is in `NAVIGATE`.

**Consequence.** `N_LOS`, `N_avoid` (initial vs secondary), `T_recovery` and `P_{AB→BA}` require time-stamped, attributable events. None can be computed from the step's outputs, which are position, velocity, acceleration and mode.

### F8 — No arrival behavior (Medium)

**Evidence (P3).** An aircraft with its destination 500 m ahead is at x = 1200 m after 60 s, still at 20 m/s. Two things cause this:

- `v_des` points backward only after the aircraft passes the destination, and then F1 prevents the turn;
- when `v_des = 0`, `velocity_control` returns zero acceleration instead of braking (`control.py` l. 65).

Mission completion is a World concern, but the pilot needs a terminal law, or the World needs an explicit "arrived" event, so that lanes can release aircraft.

### F9 — Avoidance law (Medium)

**What exists today.** `_avoid` turns perpendicular to the line of sight, ignores the intruder's velocity (`del intruder_velocity`, l. 324), and does not compute a miss distance. The pilot has no memory, so it leaves AVOID as soon as the predicted CPA clears.

**Inferred consequences** (to be verified once F1 is fixed):

- mode chattering at the detection boundary, because there is no hysteresis;
- no return-to-course phase;
- resolution efficiency that depends on encounter geometry, not on the separation deficit.

MVP (Hoekstra et al., 2002) is the natural next step within the same CPA family, because it uses the CPA vector directly to size the maneuver.

### F10 — Test suite (Medium)

**Verified.**

- The working tree deletes all 11 files under `tests/`, and `pyproject.toml` still points `testpaths` to `tests`.
- At commit `4c20415` the suite runs 90 tests: 87 passed, 2 failed, 1 skipped. The 2 failures are `test_package_import.py::test_package_tree_is_discoverable` and `::test_state_import_cycle_is_broken`. Both assert that `loom.legacy` exists.
- `implementation_state.md` describes fixes for these two failures, but the fixes are in no commit.
- The HEAD suite targets the previous architecture (artifacts/stages, `CarFollowingPilot`), so it cannot be reused as-is. It remains useful as a behavioral oracle for scenarios that both architectures can express.

### F11 — Documentation drift (Medium)

**Observed.**

- `docs/flight_dynamics_docs/` (taxonomy, flow architecture, `equations.md`, `implementation_state.md` "V1 COMPLETE") describes the artifact-based pipeline `Perception → Control → Kinematics → Trajectory → FinalState / EventDetection`.
- The code and `readme.md` describe `Pilot → Control → Actuator → Kinematics`.
- The project `README.md` presents Reed as the computational backbone, while this module does not import Reed.
- `readme.md` is untracked in git.
- The docstrings of `flow.py` and `control.py` call the controller output "desired acceleration". The variable names in `flow.py` and `actuator.py`, and `readme.md` (§1, §8, §9), call it "commanded acceleration".
- `equations.md` splits `a_max` and `b_max` and bounds `a ∈ [−b_max, a_max]`, but the code bounds the magnitude by `a_max` only.

### F12 — Numerical order (Low)

**Verified (P9).** On a car-following transient over 60 s, the error of the follower's position against a `Δt = 0.00625 s` reference is:

| Δt (s) | Error (m) |
|---|---|
| 0.4 | 0.035 |
| 0.2 | 0.017 |
| 0.1 | 0.008 |
| 0.05 | 0.004 |

The observed order is 1.05–1.11. This is expected. Kinematics is exact for a given acceleration, but the acceleration is re-evaluated only once per step (a zero-order hold), so the global scheme is first order (Treiber and Kanagaraj, 2015). The absolute errors are small, but the chosen `Δt` and this order should be documented with every published result.

### F13 — Interface and hygiene (Low)

- **The step signature is long.** `flight_dynamics_step` takes 14 parameters that mix aircraft performance (`max_acceleration`, `max_jolt`), controller tuning (`comfortable_deceleration`, `time_headway`, `minimum_separation`) and world data. There is no aircraft profile object, and `loom.models.Aircraft` (`v_max`, `a_max`, `b_max`) is not used.
- **Layering is inverted.** `loom.models.disturbance` imports `loom.nodes.flight_dynamics.quantities`, so the model layer depends on a node.
- **The pilot assumes z is up.** `_avoid` zeroes index 2, while `loom.models.geometry` locks z = 0 for "V1 (2D motion)". These are two conventions, and neither is enforced in the step.
- **Unused, empty or missing pieces:** `Jolt` and `Gain` are unused; `perception.py` is empty; `nodes/flight_dynamics/__init__.py` is deleted in the working tree, so the module is now an implicit namespace package; `main.py` prints "Hello from loom!".
- **Tooling (Verified):**
  - `ruff check`: 3 import-order findings (`disturbance.py`, `actuator.py`, `quantities.py`).
  - `ruff format --check`: 4 files would be reformatted.
  - `mypy --strict`: 1 error (`actuator.py:56`, `no-any-return`).
  - The `reed.*` mypy override is unused.

---

# 6. Open Design Decisions

Each decision is presented with its options and trade-offs only. Recommendations are kept separate, in Section 7.

### D1 — How is a vector velocity reference turned into acceleration?

| Option | Description | Preserves | Costs |
|---|---|---|---|
| A. Lane-frame decomposition | IDM acts on along-track speed; a separate cross-track law tracks a lateral reference `e_ref` (for example `a_e = −k_p(e − e_ref) − k_d ė`, saturated) | IDM semantics exactly where they hold (in-trail); proposal's 1-D model as the special case `e ≡ 0` | Requires a lane frame (D2); two sets of gains |
| B. Vector relaxation | `a = (v_des − v)/τ`, social-force style (Helbing and Molnár, 1995; Knoop and Hoogendoorn, 2026), with IDM supplying the speed of `v_des` or an additive longitudinal term | Simple, fully 3-D, no lane frame needed | IDM's equilibrium properties along the lane hold only approximately; one extra time constant `τ` |
| C. Turn-rate-limited heading plus IDM speed | Heading follows `v_des` with bounded turn rate, speed by IDM | Closest to fixed-wing behavior (cf. Fiorio et al., 2025) | Non-holonomic; more parameters; less relevant for multirotors |

### D2 — Does Flight Dynamics know about lanes?

- **A.** The World passes a lane descriptor (centerline, direction, width, `β_ℓ`), and the pilot and controller work in lane coordinates `(s, e, h)`.
- **B.** Lanes stay in the World. Flight Dynamics sees only waypoints, and lanes are used only to classify aircraft for metrics.

Option A makes the leader, the lateral excursion and `v_ref(s)` definable (F2, F5). Option B keeps the module generic, but then leader selection and separation remain purely geometric.

### D3 — Where does pilot memory live?

A non-compliant overtaker, an avoidance maneuver with hysteresis, and a return-to-lane phase all need memory: the current mode, the time the aircraft entered it, and the intruder being avoided.

- **A.** The pilot stays stateless, and its memory is explicit state in `x_i` that is passed in and returned. This preserves purity and replay.
- **B.** Pilot objects hold mutable state. This is simpler to write, but it breaks the "stateless transformations" principle (`readme.md` §1). It also has to be serialized for replay.

### D4 — What is the separation standard?

- **A.** A single sphere `d_sep`, which is the current design.
- **B.** Decoupled horizontal/vertical well-clear (Tekaslan et al., 2026).
- **C.** Lane-relative: along-track `d_β(v) = β_ℓ·(v·t_react + v²/(2b))` (proposal Eqs. 3–5), plus a cross-track band tied to `w`.

With B or C, IDM's `s₀` and the CPA threshold would come from one object instead of two independent parameters (F6).

### D5 — What does the disturbance represent?

- **A.** Actuator error, applied **before** saturation and the jolt limit, so it is bounded.
- **B.** External force (wind), applied **after** the limits, so it may exceed them.
- **C.** Both, as two separate channels.

Orthogonal to this choice:

- **The noise process:** white, or colored (Ornstein–Uhlenbeck, a proxy for gusts).
- **The random source:** the global NumPy state, or an injected `numpy.random.Generator` per aircraft (for example spawned from one `SeedSequence`). The per-aircraft generator makes results independent of update order.

### D6 — Which avoidance law?

1. The current perpendicular turn.
2. MVP (Hoekstra et al., 2002): minimal velocity change sized from the CPA vector.
3. Velocity obstacles or ORCA (van den Berg et al., 2011), which assume reciprocity.
4. Speed-only yielding (velocity-yield in Mandapaka et al., 2025; stop-and-yield in Zhou et al., 2026).
5. A lane-relative lateral offset with a return phase.

These differ in how much they rely on the intruder cooperating, which matters when the intruder is non-compliant by construction.

### D7 — Composition engine

- **A.** Plain function composition, as today.
- **B.** Reed flows now.

The owner has stated that Reed will support Loom later and that the current focus is the Loom logic.

### D8 — Fate of the proposal's deterministic lane model

- **A.** Keep it as a validation mode of the new model: compliant pilots, no lateral motion, no disturbance.
- **B.** Retire it.

---

# 7. Recommendations

These are recommendations, labeled as such. They follow from the findings but are not the only reading of them.

1. **D1 → Option A (lane-frame decomposition).**
   - *Because* IDM is only valid as a one-dimensional in-trail law (F1).
   - *Because* the proposal's lane model then becomes an exact special case, which gives a free validation gate (D8-A).
   - *Because* lateral excursion becomes a measured quantity `e(t)` instead of an emergent side effect.
2. **D2 → Option A.** Lane-aware Flight Dynamics is the precondition for F2, F5 and F6. The lane descriptor stays owned by the World and is passed in, so the World boundary of `readme.md` §13 is respected.
3. **D3 → Option A.** Pilot memory becomes explicit state. This keeps the snapshot and replay invariants (`not_to_do.md` I1, I7) and makes non-compliant policies testable as pure functions.
4. **D4 → Option C, with LOS defined per axis in the spirit of Option B.**
   - Along-track separation follows the proposal's physically derived `d_β(v)`.
   - Cross-track separation is tied to `w`.
   - A single `SeparationStandard` object feeds IDM, CPA and event detection.
5. **D5 → Option C, with an injected `Generator` per aircraft.** Actuator error is bounded and physical. Wind is an explicit, separately switchable external input. Order-independent randomness makes paired replays exact.
6. **D6 → Start with a lane-relative lateral offset (Option 5) sized from the CPA deficit (MVP-like), with hysteresis and a minimum dwell time.** Move to full MVP for three-dimensional encounters later. This keeps the maneuver interpretable for the cross-lane propagation metric.
7. **D7 → Plain functions until the physics passes the validation gates of Section 8.** Integrate Reed once the contracts are stable, consistent with the owner's current priority.
8. **D8 → Option A.** It is the cheapest strong validation available: the closed-form throughput `K(R)` of the SkyCorridor work.

---

# 8. Consolidation Plan

The plan is ordered so that every behavioral change is protected by a test written *before* it: red, then green. Each phase ends with verifiable outcomes.

### Phase 0 — Decisions and documentation

- [ ] D1–D8 decided and recorded as short decision records in `docs/`
- [ ] `docs/flight_dynamics_docs/` marked as describing the superseded artifact-based V1 (or updated), so that one architecture is documented
- [ ] `readme.md` and this document committed; project `README.md` wording on Reed aligned with D7

### Phase 1 — Characterization tests (expected to fail)

- [ ] One failing test per finding F1, F3, F4, F5, F6, F7 and F8, adapted from probes P1–P8 (Appendix A)
- [ ] `pytest` collects from `tests/` again; the `loom.legacy` assertions are removed

### Phase 2 — Physics core

- [ ] Lane frame `(s, e, h)` and lane descriptor as input (D2)
- [ ] Control split into longitudinal IDM plus lateral tracking (D1); P1b yields a non-zero lateral command
- [ ] Speed envelope enforced; IDM made well-posed (Albeaik et al., 2022); P6 shows no reversal and gap ≥ `s₀` at equilibrium
- [ ] Actuator channels and RNG injection (D5); P4 bound holds for the actuator-error channel; P5 replay is order-independent
- [ ] Braking bounded by `b_max` distinct from `a_max`, as `equations.md` already specifies

### Phase 3 — Pilot

- [ ] Lane-aware leader: same lane, ahead in `s`, along-track gap (F5); P7 with `w = 100 m` produces no braking
- [ ] `SeparationStandard` shared by IDM, CPA and events (D4, F6)
- [ ] Avoidance with explicit memory, hysteresis, dwell and return-to-lane (D3, D6, F9); P1 miss distance ≥ `d_sep`
- [ ] Arrival and terminal behavior (F8)

### Phase 4 — Events

- [ ] Event detection as a separate post-kinematics stage (it existed in V1; reuse its CPA-on-segment logic)
- [ ] Event types: `ConflictStarted`, `ConflictEnded`, `AvoidEntered`, `AvoidExited`, `LossOfSeparation`, `Collision`, `LaneExit`
- [ ] Each event carries the time, the aircraft, the counterpart, the lane, and a *cause* field (initiating event or aircraft), so that initial and secondary avoidances can be separated and `P_{AB→BA}` computed

### Phase 5 — Minimal World driver

- [ ] A synchronous driver: all aircraft decide on the same snapshot `X_t`, then all commit (RQ9)
- [ ] It outputs a trace (time series per aircraft plus events), not only the final state (`LOOM_REED_RISKS.md` R1, R18)

### Phase 6 — Validation gates

- [ ] Deterministic single-lane mode reproduces `K(R) = (1 − R)/h_min` within a stated tolerance (D8)
- [ ] Platoon converges to the IDM equilibrium gap
- [ ] `Δt` study reported with the observed order (F12)

### Phase 7 — Demonstration example (Section 10)

- [ ] Runnable in one command; shows the chain non-compliance → AVOID (AB) → AVOID (BA)

---

# 9. Test Plan

The suite is organized by what each layer proves. Names are proposals.

| Layer | Test | What it checks | Addresses |
|---|---|---|---|
| Unit | `test_idm_free_road_converges_to_desired_speed` | `a → 0` as `v → v_d`, no leader | RQ3 |
| Unit | `test_idm_equilibrium_gap` | at `Δv = 0`, `a = 0` ⇔ `s = (s₀ + vT)/√(1 − (v/v_d)^δ)` | RQ3 |
| Unit | `test_cpa_analytic_cases` | head-on, 90° crossing, parallel, diverging, already-in-LOS | F7 |
| Unit | `test_actuator_saturation_and_jolt` | `‖a‖ ≤ a_max`, `‖Δa‖ ≤ j_max·Δt` with the actuator-error channel | F3 |
| Unit | `test_kinematics_exact_for_constant_acceleration` | matches the closed form | S4 |
| Unit | `test_lateral_command_nonzero_for_heading_error` | the P1b case | F1 |
| Property (Hypothesis) | `test_step_outputs_finite` | no NaN or inf for random states, including gap → 0 | F4 |
| Property | `test_speed_envelope_invariant` | `v_min ≤ ‖v‖ ≤ v_max` after every step | F4, RQ6 |
| Property | `test_neighbor_order_invariance` | permuting the neighbor list does not change the result | RQ9 |
| Property | `test_update_order_invariance` | synchronous driver gives the same `X_{t+Δt}` for any aircraft order, with disturbance on | F3, RQ8 |
| Property | `test_replay_determinism` | same seed and inputs → bit-identical trace | RQ8 |
| Scenario | `test_platoon_no_los` | N compliant aircraft in one lane: no LOS, converge to equilibrium spacing | RQ3, RQ7 |
| Scenario | `test_head_on_same_lane_resolved` | miss distance ≥ `d_sep` | F1, F9 |
| Scenario | `test_opposite_lanes_nominal_no_interaction` | with `w` above the standard: no leader, no AVOID | F5, F6 |
| Scenario | `test_stopped_leader_no_reversal` | the P6 case | F4 |
| Scenario | `test_single_overtaker_triggers_chain` | ideas Exp. 2: at least one AVOID in AB whose cause is the overtaker | RQ2, RQ7 |
| Validation | `test_single_lane_throughput_matches_closed_form` | `K(R)` gate | RQ12, D8 |
| Validation | `test_dt_convergence_order` | observed order ≈ 1 | F12 |
| Tooling | CI | `ruff check`, `ruff format --check`, `mypy --strict`, `pytest` | F13 |

---

# 10. Demonstration Example (Proposal)

The purpose is to show that the idea works end to end. It is not meant to be a product. It is deliberately small.

**Location.** `examples/corridor_demo/`. It is outside `src/`, so it consumes Loom as a dependency, as the project `README.md` requires for experiments.

**Pieces.**

- `scenario.py` defines one AB/BA corridor: two parallel lanes, lateral spacing `w`, and length of a few kilometers. It places about 10 compliant aircraft per lane near the target utilization, plus **one non-compliant overtaker** in AB. This is the ideas document's Experiment 2.
- `run.py` runs the synchronous driver and writes `trace.json` with, per step, `t`, and per aircraft its `id`, `lane`, `p`, `v`, mode and events. It runs the scenario twice: with and without the non-compliant aircraft.
- `viewer.html` is a single, dependency-free HTML file with a canvas. It shows:
  - the two lanes, with aircraft as dots colored by mode (NAVIGATE / AVOID);
  - a ring on any loss of separation;
  - play, pause and a time slider;
  - a toggle between the baseline run and the non-compliant run;
  - live counters for `N_avoid` (AB, BA), `N_LOS` and exit throughput per lane.

**Acceptance.** In the non-compliant run the viewer shows AVOID first in AB, then in BA, with the BA events attributed to the AB overtaker. In the baseline run it shows none.

**Note.** The deleted `examples/flight_dynamics_viewer/` at commit `4c20415` already contains a dependency-free canvas player (`run_simulation.py`, `output.html`) that can be reused as a starting point. Running a demo *before* Phases 2–4 would only visualize F1: AVOID is shown, but no turn.

---

# 11. Future Work

These are research directions beyond consolidation. Each is tied to a question in the program.

1. **A non-compliant pilot family.** Parametrize the ideas taxonomy (speeding, tailgating, overtaking, failure-to-yield, erratic) as `Pilot` implementations with explicit parameters. Then ask which forms are most disruptive at a given utilization. The precedents are Murthy et al. (2025) for failure-to-yield, Pruekprasert and Nakadai (2025) for speed violation, and Mandapaka et al. (2025) for off-route flight.
2. **Stochastic and calibrated behavior.** Replace fixed IDM parameters with calibrated or regime-switching variants: Bayesian calibration (Zhang and Sun, 2024, already cited in `control.py`) and the Markov regime-switching IDM (Zhang, Wu and Sun, 2025, in the SkyCorridor bibliography). The "erratic" policy could then be a regime process instead of white noise.
3. **Environment and sensing.** Add wind fields as colored processes, sensing and communication latency, and a delayed actuator. Zhou et al. (2026) show that these effects measurably lower realized capacity, so they matter for the macroscopic results.
4. **Formal safety.** The Kinematics plus bounded additive disturbance is a discrete-time linear system with bounded disturbance, `ξ⁺ ∈ Aξ + Bu + W`. This is the setting of robust controlled invariant sets (Rungger and Tabuada, 2017). Computing the maximal safe headway set per `(v, β_ℓ)` would give a *provable* separation standard to compare with RSS-style rules (Pruekprasert and Nakadai, 2025).
5. **Vehicle classes and three dimensions.** Turn-rate-limited fixed-wing kinematics versus holonomic multirotors. Vertical separation between stacked lanes; the literature spans roughly 11 m to 137 m and it is not regulated (Park et al., 2026).
6. **Micro-to-macro linkage.**
   - Compute Edie (1963) flow and density on the corridor for every run, and build fundamental diagrams per behavior mix.
   - Test whether the diagrams show the build-up and breakdown reported for UAM traffic.
   - Couple the result to admission control (Haddad et al., 2021), closing the loop to the capacity reserve `R`.
7. **Uncertainty and sensitivity.** Global sensitivity analysis (for example Sobol indices) of `ΔQ`, `T_recovery` and `P_{AB→BA}` to microscopic parameters (`s₀`, `T`, `d_sep`, `w`, `σ`). This shows which conclusions are robust to modeling choices.
8. **Scaling.** The neighbor scan is `O(N)` per aircraft, so `O(N²)` per step. Spatial indexing and a vectorized batch step become relevant for corridor-network experiments.
9. **Reed integration.** Once contracts are stable, express the step, the driver and event detection as a Reed flow for provenance and replay (D7).

---

# Appendix A — Evidence

## A.1 Probes

The probe file is `loom_workspace/loom-diagnosis/probes/fd_probes.py`. It is outside the repository and imports the working tree read-only.

- **Common parameters:** `a_max = 2 m/s²`, `b = 3 m/s²`, `s₀ = 50 m`, `T = 1.5 s`, `j_max = 1 m/s³`, `Δt = 0.1 s`, `v_cruise = 20 m/s`, `R = 1000 m`, `θ_FOV = 60°`, `d_sep = 50 m`, `t_h = 30 s`.
- **Driver:** a synchronous (common-snapshot) loop written in the probe, because the working tree has none.

| ID | Scenario | Observed output |
|---|---|---|
| P1 | Head-on, same line, 2 km apart | AVOID steps = 300; final heading 0.00°; minimum distance 0.00 m |
| P1b | `velocity_control`, `v = (20,0,0)`, `v_des = (0,20,0)`, no leader | `a_cmd = (0, 0, 0)` |
| P2 | At cruise, destination 90° to the left | heading after 60 s = 0.00°; position (1200, 0, 0) |
| P2b | As P2, starting at 10 m/s | heading after 60 s = 60.7°, then frozen |
| P3 | Destination 500 m ahead | x after 60 s = 1200 m; speed 20 m/s |
| P4 | `σ = 0.5 m/s²`, 3000 steps | `‖a‖ > a_max` in 2626/3000; `‖Δa‖ > j_max·Δt` in 2996/3000 |
| P5 | Two draws after `np.random.seed(1)`, one unseeded | seeded draws equal; unseeded differs |
| P6 / P6b | Stopped aircraft 400 m ahead, CPA off (`t_h = 0`) | 90 s run (P6): min gap 37.16 m, min `v_x` −1.31 m/s. 300 s run (P6b): first reversal at 24.8 s; 87 sign changes; `v_x ∈ [−1.29, 1.44]` in the last 60 s; gap 35.8 m at the end; min gap 30.6 m |
| P7 | Opposite lanes, `w = 100 m` / `w = 30 m` | `w = 100`: min speed 16.37 m/s, 0 AVOID; `w = 30`: speed 20.00 m/s, 301 AVOID steps |
| P8 | Ownship 10 m behind, identical velocity | mode = NAVIGATE |
| P9 | Car-following transient, 60 s, reference `Δt = 0.00625 s` | errors 0.035 / 0.017 / 0.008 / 0.004 m for `Δt` = 0.4 / 0.2 / 0.1 / 0.05 s; observed order 1.05, 1.07, 1.11 |

## A.2 Commands

The probes and tools ran in a separate Linux environment (Python 3.12.14, NumPy 2.5.3). None of them touched the repository or its `.venv`. The 2-failure baseline in F10 comes from a `git archive` export of `4c20415`; running it needed only the `reed` sources copied from the installed package, plus `rich`.

```bash
# probes (from loom_workspace/loom-diagnosis/probes)
PYTHONPATH=../../Loom/src python fd_probes.py

# baseline suite at HEAD (exported copy)
PYTHONPATH=src:<reed-sources> python -m pytest      # 87 passed, 2 failed, 1 skipped

# static analysis on the working tree
ruff check src/           # 3 findings (I001)
ruff format --check src/  # 4 files would be reformatted
mypy loom                 # Success: no issues found in 14 source files
mypy --strict loom        # 1 error: actuator.py:56 no-any-return
```

**What has not been verified.** No probe has been run on macOS in the project's own `.venv`. The results depend on the stated parameters. The inferred consequences in F9 require F1 to be fixed before they can be tested.

# Appendix B — Mapping to Earlier Documents

| Concept | `flight_dynamics_docs/` (V1) | Current code / `readme.md` |
|---|---|---|
| Behavioral output | `ControlCommand` = commanded acceleration | Pilot → desired velocity; Control → commanded acceleration |
| Stages | Perception, Control, Kinematics, Final State, Event Detection | Pilot (incl. perception), Control, Actuator, Kinematics |
| Car-following law | In "pilot/control policy", scalar along lane | IDM on vectors |
| Separation | `d_β(v) = β_ℓ·d(v)` (`equations.md` §4) | `s₀` in IDM, `d_sep` in CPA; no `β` |
| Events | `CollisionEvent` by linear-interpolation CPA | None |
| State types | `AircraftState(s)` (typed, planar-enforced) | Bare arrays |

# Appendix C — Inconsistencies in the Reference Material

These inconsistencies were found while reading `references/`. They are listed so that future text does not inherit them unknowingly. They are not errors of the current code.

1. **The headway formula has a gap.** The proposal (Eq. 6) and `equations.md` §5 write `h(v) = d_β(v)/v = t_react + v/(2a_max)`. The second equality holds only for `β = 1`.
2. **Where `R` acts is inconsistent.**
   - The proposal applies `β` both at admission and inside the lane.
   - The SkyCorridor code (`skycorridor_core.py`, docstring) applies `R` only at admission and calls in-lane inflation a bug.
   - The published throughput table comes from the code, so it describes the admission-only model.
3. **The admission gate differs by source.** A spatial gate is used in the manuscript and in `server.py`. A time-scheduled gate is used in the experiment code, and the design document describes the spatial one.
4. **The speed floor differs by source.**
   - The proposal requires `v ≥ v_min` throughout the lane.
   - `server.py` clamps at 0.
   - The experiment code clamps to `[v_min, v_ceil]`.
5. **The integration scheme differs.** Exact constant acceleration is used in `server.py` and `equations.md`; semi-implicit Euler in the experiment code.
6. **Acceleration limits and units differ.**
   - The proposal and legacy documents use a single `a_max`; `equations.md` splits `a_max` and `b_max`.
   - The SkyCorridor code uses km/h and km/h² (for example `a_max = 7200 km/h² ≈ 0.556 m/s²`).
   - `equations.md` requires SI.
7. **The scope assumptions conflict.** The proposal assumes centrally controlled, collision-free flight without overtaking. The ideas program requires the opposite (Section 1.3).
8. **Notation differs.** The ideas document uses `ρ` and `Q_max`; the proposal uses `R` and `K_ℓ`. The experiment numbering differs between the two.

---

# References

- Albeaik, S., et al. (2022). Limitations and improvements of the Intelligent Driver Model (IDM). *SIAM Journal on Applied Dynamical Systems*, 21(3). https://doi.org/10.1137/21M1406477
- Edie, L. C. (1963). Discussion of traffic stream measurements and definitions. *Proc. 2nd International Symposium on the Theory of Traffic Flow*, London, 139–154.
- Fiorio, M., Galatolo, R., Di Rito, G. (2025). Development and experimental validation of a sense-and-avoid system for a mini-UAV. *Drones*, 9(2), 96. https://www.mdpi.com/2504-446X/9/2/96
- Haddad, J., Mirkin, B., Assor, K. (2021). Traffic flow modeling and feedback control for future low-altitude air city transport: An MFD-based approach. *Transportation Research Part C*, 133, 103380. https://doi.org/10.1016/j.trc.2021.103380
- Helbing, D., Molnár, P. (1995). Social force model for pedestrian dynamics. *Physical Review E*, 51, 4282. https://doi.org/10.1103/PhysRevE.51.4282
- Hoekstra, J. M., van Gent, R. N. H. W., Ruigrok, R. C. J. (2002). Designing for safety: the "free flight" air traffic management concept. *Reliability Engineering & System Safety*, 75(2), 215–232. https://www.sciencedirect.com/science/article/abs/pii/S0951832001000965
- Hoekstra, J. M., Ellerbroek, J. (2016). BlueSky ATC simulator project: an open data and open source approach. *Proc. 7th International Conference on Research in Air Transportation (ICRAT)*. https://pure.tudelft.nl/ws/files/10083831/Hoekstra_BlueSky_project.pdf
- Knoop, V. L., Hoogendoorn, S. P. (2026). On traffic interactions for unmanned aerial vehicles: traffic flow applied to three dimensional space. arXiv:2605.02573.
- Kuchar, J. K., Yang, L. C. (2000). A review of conflict detection and resolution modeling methods. *IEEE Transactions on Intelligent Transportation Systems*, 1(4), 179–189. https://doi.org/10.1109/6979.898217
- Mandapaka, J. S., et al. (2025). Collision avoidance strategies for advanced air mobility using UAS-to-UAS communications. *Drone Systems and Applications*, 13, 1–14. https://doi.org/10.1139/dsa-2024-0044
- Murthy, S., Ingebrand, T., Smith, S., Topcu, U., Wei, P., Neogi, N. (2025). Separation assurance in urban air mobility systems using shared scheduling protocols. *AIAA SciTech 2025 Forum*. https://doi.org/10.2514/6.2025-2116
- Park, J. H., Kam, J., Bulusu, V., Bayen, A., Sengupta, R. (2026). Dynamic lane allocation in UAM corridors for efficient multimodal door-to-door mobility. arXiv:2605.22726.
- Pruekprasert, S., Nakadai, S. (2025). Safe arrival scheduling at constraint waypoints in UAM corridors. *AIAA SciTech 2025 Forum*. https://doi.org/10.2514/6.2025-2232
- Rungger, M., Tabuada, P. (2017). Computing robust controlled invariant sets of linear systems. arXiv:1601.00416.
- Sargent, R. G. (2013). Verification and validation of simulation models. *Journal of Simulation*, 7(1), 12–24. https://doi.org/10.1057/jos.2012.20
- Tekaslan, H. E., Atkins, E. M., Neogi, N. A. (2026). Plan-and-Avoid: real-time aircraft trajectory coordination in a multi-agent environment. arXiv:2608.06648.
- Treiber, M., Hennecke, A., Helbing, D. (2000). Congested traffic states in empirical observations and microscopic simulations. *Physical Review E*, 62(2), 1805–1824. https://doi.org/10.1103/PhysRevE.62.1805
- Treiber, M., Kanagaraj, V. (2015). Comparing numerical integration schemes for time-continuous car-following models. *Physica A*, 419, 183–195. https://arxiv.org/abs/1403.4881
- van den Berg, J., Guy, S. J., Lin, M., Manocha, D. (2011). Reciprocal n-body collision avoidance. In *Robotics Research*, Springer, 3–19. https://doi.org/10.1007/978-3-642-19457-3_1
- Zhang, C., Sun, L. (2024). Bayesian calibration of the intelligent driver model. *IEEE Transactions on Intelligent Transportation Systems*, 25(8), 9308–9320.
- Zhang, C., Wu, C., Sun, L. (2025). Markov regime-switching intelligent driver model for interpretable car-following behavior. arXiv:2506.14762.
- Zhou, H., Zhai, Y., Shen, S., Ouyang, Y., Shi, X., Li, X. (2026). Developing fundamental diagrams for urban air mobility traffic based on physical experiments. arXiv:2512.21425.
