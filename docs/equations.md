# Loom — Model Equations (current)

**Status:** current. This is the single reference for the equations that the code on branch `x1-simulation-core` implements. Every equation names the function that implements it. The older `docs/legacy/flight_dynamics_docs/equations.md` is historical; §12 lists what changed.

**Units:** SI throughout (m, s, m/s, m/s², m/s³). Vectors are 3D (`numpy` arrays); lane equations are scalar along the lane axis.

---

## 1. Modelling hypotheses

| # | Hypothesis | Consequence |
|---|---|---|
| H1 | An aircraft is a **point mass** with a spherical body of radius r used only for clearance. | No attitude, aerodynamics, propulsion or wind (DEF-1, DEF-4). |
| H2 | Acceleration is **constant over each physics step** h. | Kinematics is exact for the applied acceleration (§2). |
| H3 | Commands are computed every decision period Δt_d and **held** for the Δt_d / h physics steps of the period (zero-order hold). | Pilots react at 15 Hz by default; physics runs at 240 Hz. |
| H4 | References move **only along the lane axis**. | Reference equations (§6–§8) are scalar. |
| H5 | A mission is complete when the aircraft's **longitudinal** progress reaches the corridor length. | Lateral and vertical offsets are ignored for arrival (§10). |
| H6 | Coupling is **sequential**: in each physics step, aircraft move first; references then read the aircraft at t + h. | Decided (D-11 in `decisions.md`): kept; first order in h. A simultaneous (Jacobi) scheme is the documented alternative. |
| H7 | **Homogeneous fleet**: every aircraft of a simulation is identical (size and performance), built from the single `aircraft` profile of the configuration (decision S13). | Lane capacity, spacing and operating speed are exact single numbers (§11). Mixed fleets are out of scope. |

---

## 2. Aircraft kinematics

`rust/loom_kernel/src/dynamics.rs::integrate_motion` (the kernel, D-33)

  v(t + h) = v(t) + a·h
  p(t + h) = p(t) + v(t)·h + ½·a·h²

a is the acceleration applied during the step, produced by §3.

## 3. Acceleration shaping (actuator limits)

`rust/loom_kernel/src/dynamics.rs::shape_acceleration` (the derivation is in the docstring of `nodes/aircraft_motion/dynamics.py`). It turns the commanded acceleration a_cmd into the applied acceleration a, in this order:

1. **Magnitude:** a_target = a_cmd · min(1, a_max / ‖a_cmd‖).
2. **Speed envelope** (skipped when ‖v‖ = 0). a_target is split into a tangential part a_∥ (along v) and a perpendicular part a_⊥. Only an upper bound applies, a_∥ ← min(a_∥, a_∥,lim), with a_∥,lim the smaller of:
   - the look-ahead limit, so that the speed can still stop growing before v_max under maximum opposing jolt:
     j_eff·(−h + √(h² + 2·max(0, v_max − ‖v‖)/j_eff)), with j_eff = max(j_max − ‖a_⊥‖²/‖v‖, ½·j_max);
   - the exact next-step limit (‖v + a·h‖ ≤ v_max): (√max(0, v_max² − (‖a_⊥‖h)²) − ‖v‖)/h.
3. **Jolt (jerk), isotropic:** a = a_prev + Δ·min(1, j_max·h/‖Δ‖), with Δ = a_target − a_prev.
4. **Tangential priority** (skipped when ‖v‖ = 0). If the jolt-limited a_∥ still exceeds a_∥,lim by more than 1e-10, set a_∥ = max(a_∥,lim, a_prev,∥ − j_max·h) and give the perpendicular change the remaining budget √((j_max·h)² − Δa_∥²); a_∥,lim is recomputed with the new ‖a_⊥‖, for at most 3 iterations.
5. **Check:** if ‖v + a·h‖ > v_max·(1 + 1e-9), a `RuntimeError` is raised (FR-D3).

Velocity is never clipped after integration.

**One acceleration limit in every direction (decision D-16).** a_max bounds the applied acceleration in every direction, braking included: a multirotor accelerates and brakes by tilting. b_max does not enter the actuator; it is the planning deceleration (§7).

**Why a jolt limit (physical justification, decision S1).** A multirotor changes its horizontal acceleration by tilting. Tilting takes time, so the acceleration cannot jump: its rate of change is bounded by the attitude response. The jolt limit is the point-mass stand-in for that response. Without it, a command could reverse the acceleration within one step. That would make tracking look better than any aircraft can fly, and that would flatter safety results.

**Why j_max = 20 m/s³ (numeric value, decision B5): an experimental hypothesis, not a measured value.** In this model, the time to go from zero to full acceleration is τ = a_max / j_max = 5.66 / 20 ≈ 0.28 s. Read as an attitude response time, it is typical of small agile multirotors and probably optimistic for passenger-size eVTOL aircraft. No source fixes the value for the fleet Loom represents. It stays an explicit hypothesis to be varied in sensitivity experiments.
- *Positive example:* a result reported as "with j_max = 20 m/s³ (τ ≈ 0.28 s)".
- *Negative example:* a result presented as independent of j_max when the limit binds (6–10 % of the steps in traffic, `architecture.md` §12.6).

## 4. Clearance

`nodes/aircraft_motion/neighborhood.py` (FR-W4); also `metrics.close_pairs` and `metrics.minimum_clearance` (k-d tree, used by the recorder), with `metrics.pairwise_clearances` (all pairs) kept as their test oracle.

  c_ij = ‖p_i − p_j‖ − r_i − r_j

c_ij < 0 means the bodies overlap.

## 5. Compliant pilot (APF)

`models/pilot/compliant.py::CompliantPilot(tracking_length=None)`. With reference state (p_r, v_r) and neighbors j within clearance d_safe:

  a_cmd = a_max · ( f_att + Σ_j f_rep,ij )

  f_att = −(p − p_r)/L − (v − v_r)/V,   V = ½·√(a_max·L)            (attraction; since 2026-10-17, `397d5de`)

  d_safe = v_max·t_react + v_max²/(2·b_max)                       (repulsion range; 55.32 m for the default aircraft)

  f_rep,ij = r̂_ji · max(0, 2^(1 − c_ij/d_safe) − 1) · [1 + (‖v_j − v_i‖/(‖v_i‖ + ‖v_j‖ + ε)) · max(0, cos θ_ij)]

The kernel max(0, 2^(1 − c/d_safe) − 1) equals 1 at contact and 0 at the cut-off c = d_safe, so the command is continuous when a neighbor enters or leaves the repulsion range (B2, 2026-11-11). The earlier kernel 2^(−c/d_safe) also equaled 1 at contact but 1/2 at the cut-off, a jump of a_max/2 (2.83 m/s² for the default aircraft) in one decision.

where r̂_ji = (p_i − p_j)/(‖p_i − p_j‖ + ε) points from j to i (unit up to ε), cos θ_ij = r̂_ji·(v_j − v_i)/(‖r̂_ji‖·‖v_j − v_i‖ + ε), and ε = 1e-10.

**The tracking length L** (default: the aircraft radius r = 2.08 m) is the only length of the attraction. In acceleration units k_p = a_max/L and k_d = a_max/V = 2√k_p, so the *ideal continuous linear loop* (no saturation, no sampling, no neighbours) is **critically damped** (ζ = 1) at every speed, with ω_n = √(a_max/L) = 1.65 rad/s for the default aircraft. The real closed loop differs: a_max, v_max and j_max saturate, decisions are held for Δt_d, and repulsions are added. Geometric readings:
- a position error of L commands full acceleration;
- when the reference accelerates at a_max, the steady lag of the ideal loop is a_max/k_p = L (the error constant of a PD loop on a double integrator);
- √(a_max·L) is the speed gained accelerating at a_max over L/2, which sets the velocity scale V.

**Properties that matter for the results:**
- **L is a gain scale, not a geometric bound** (decision B1). The repulsion of one neighbor is of order a_max (kernel max(0, 2^(1 − c/d_safe) − 1) ≤ 1 for c ≥ 0, times 1 + closing term), and an error of about L produces an attraction of the same size. So, against **one** neighbor in free flow, the error stays of order L. Nothing bounds ‖p − p_r‖ by L in general: repulsions of several neighbors add up, the reference can demand more than a_max or j_max allow, and decisions are discrete.
  - *Positive example:* X1 and X2 keep e_p within their pre-registered tolerances. This is evidence for those scenarios, not a bound.
  - *Negative example (measured, A0 blocked corridor):* the lead aircraft of a jammed formation ends 6.03 m (2.9 L) ahead of its stopped reference. The aircraft behind it push it, and it comes within 1.17 m of the obstacle (an airspace loss of separation, §11).
  - **Consequence:** the safety of a compliant aircraft rests on its reference being feasible **and** on the summed repulsion staying small. The second condition fails in a jam.
- **Previous law (until `720e1df`):** f_att = −(p − p_r)/d_safe − (v − v_r)/(‖v‖ + ‖v_r‖ + ε). Its proportional gain came from the safety distance (steady lag up to d_safe = 55 m) and its damping fell with speed (ζ ≈ 0.295 at 15 m/s); it failed X1 (`docs/analysis/x1_compliant_pilot.md`).
- Neighbors are taken within *surface* clearance d_safe = 55.3 m. At the operating spacing (M3 lane: s = 14.7 m centre to centre, a surface clearance of 10.5 m) every formation member is inside the neighbours' interaction distance, so compliant aircraft of a formation repel each other at nominal spacing. Decision S-02/F2: kept as is (each aircraft reacts to the others).
- Non-compliant pilots implement the same `Pilot` interface and receive `reference = None` (FR-P4).

## 6. Planned reference speed

`rust/loom_kernel/src/lane.rs::reference_speed`. At progress x along a lane of length L:

  v_ref(x) = min( √(v_min² + 2·a_max·x), v_max, v_op, √(v_min² + 2·b_max·max(0, L − x)) )

v_min is a lane parameter, with v_min > 0 (decision D-16: it divides the IDM ratio v/v_ref at x = 0 and sets the admission spacing; `Lane` and the configuration reject v_min ≤ 0); v_op is the lane's **operating speed**, derived from its capacity and reserve (§11, `Lane.operating_speed`); a_max, b_max, v_max are the reference's constants, copied from its aircraft at `start_mission` (decision D1).

## 7. Separation slot and reference acceleration (IDM)

`models/separation.py::slot`, `lane.rs::idm_acceleration` (desired gap included) (decisions S6–S8, 2026-10-17). For a reference at x with speed v and an effective leader at x_l with speed v_l:

  g = x_l − x                                                     (centre to centre, projected on the lane axis)
  Δv = v − v_l                                                    (positive when closing)
  **slot(v) = r_i + r_j + v_e·t_react + v_e²/(2·b_max),   v_e = max(v, v_min)**
  s* = slot(v) + max(0, v·Δv/(2√(a_max·b_max)))
  a = clip( a_max·[1 − (v/v_ref(x))⁴ − (s*/g)²], −b_max, a_max )

- The **slot** is the single separation function of Loom: both bodies (r_i, r_j; r_i is the reference's radius, copied from its aircraft) plus the reaction and braking distance. It is measured centre to centre.
- **Floor.** v_e = max(v, v_min): there is no d(0). Every desired gap is at least **slot(v_min)**, which is the IDM standstill term s0 (11.37 m for the default aircraft and v_min = 5 m/s).
- **No reserve in the gap.** The capacity reserve R enters only the count of aircraft (§11). (Until 2026-10-17 the gap was β·d(v), with β = 1/(1 − R), no bodies and no floor; that made s* → 0 as v → 0 and let references creep to an obstacle's centre, X3.)
- Without a leader the interaction term is 0. A leader always has g > 0 (§9).
- **b_max is the planning deceleration** (decision D-16): the braking that v_ref (§6), the IDM, the slot and d_safe (§5) assume. Invariant **b_max ≤ a_max** (`Aircraft` and the configuration reject b_max > a_max): the plan never assumes a braking the aircraft cannot deliver, since the actuator limits it by a_max in every direction (§3). b_max = a_max is the default parameter value in the configurations; no equation imposes it. An aircraft braking harder than b_max (up to a_max) is not a violation.

**Reading s\* and g.** g is the distance the reference *has* to its leader; s\* is the distance it *wants* at its current speed. The term (s\*/g)² brakes when g < s\* and fades when g ≫ s\*. The term (v/v₀)⁴ fades the acceleration as v approaches the free speed v₀ = v_ref. In a steady column both terms must add to 1, so the column's gap is s\*(v)/√(1 − (v/v₀)⁴), larger than the slot and unbounded at v = v₀: an IDM column runs below v_op.

Relation to the standard IDM (Treiber, Hennecke and Helbing 2000, [arXiv:cond-mat/0002177](https://arxiv.org/abs/cond-mat/0002177)): s0 + v·T is replaced by slot(v), which contains the bodies, the reaction distance and the braking distance, and is floored at v_min.

**Equilibrium flow.** With equal speeds, q(v) = v / slot(v) has a maximum at v\* = √(2r·2b) ≈ 6.9 m/s (≈ 1630 aircraft/h for the default aircraft): the lane's physical capacity (fundamental diagram). The IDM's own equilibrium, with free speed v₀ = v_op, has a larger gap, slot(v)/√(1 − (v/v₀)⁴), and therefore a lower flow (≈ 1305 /h at most for the M3 lane).

## 8. Reference integration

Selected by `SimulationConfig.reference_update`:

| Scheme | Update | Function |
|---|---|---|
| `semi_implicit_euler` (default) | v' = clip(v + a·h, 0, v_max); x' = x + v'·h | `lane.rs::integrate` |
| `ballistic` | x' = x + v·h + ½·a·h² if a·h ≥ −v, else x − v²/(2a); v' = clip(v + a·h, 0, v_max) | `lane.rs::integrate_ballistic` (MovSim stopping rule) |

The reference position is always put back on the lane axis: p_r = O_lane + x'·d.

## 9. Leader, obstacles, the floor and infeasibility

- **Effective leader** (`lane.rs::leaders`, decision F6; the scan of every candidate is the test oracle, `leaders_match_the_scan_of_every_candidate`; FR-R3): the nearest object strictly ahead (g > 0) along the axis among the in-transit references of the formation that lie within the lane, and the lane's obstacles. An object level with or behind the reference is never its leader.
- **Obstacles** (`simulation/obstacles.py`, FR-S5): active aircraft that occupy the lane and do not belong to its formation. Occupancy: 0 ≤ s ≤ L and lateral distance ≤ width/2 + r.
- **Stopping at the floor** (`lane.rs::limit_to_stop_at_floor`, decisions S11 and S14). The IDM gap is a soft target: alone, a reference reaches slot(v_min) behind a stopped leader still at ≈ 4.9 m/s. Before integrating, the acceleration is limited so that the next speed does not exceed the discrete stopping speed

  v_stop = v_l + v_b,   v_b²/(2·b_max) + (3/2)·h·v_b = x_floor − x,   x_floor = x_l − slot(v_min)

  (continuous limit √(2·b_max·(x_floor − x)), the same braking envelope as the destination in §6), and never below −b_max. The reference therefore brakes at most at b_max and stops at x_floor: it **brakes and waits**, and accelerates again by itself when the leader leaves.
- **Floor backstop** (in `lane.rs::next_states`): if an update would still end inside the floor (an obstacle appearing inside it, where braking at b_max is not enough), the reference stops at the floor, moving no faster than the leader; a reference already inside the floor **stays where it is, at rest**.
- **What the floor guarantees, and under which conditions** (decision B2):
  - a reference never moves deeper into the floor of its leader;
  - braking at b_max keeps it out whenever braking at b_max from its current state can stop it before the floor. This is tested from 5 to 20 m/s behind a stopped leader in both update schemes; it is not proven for every leader motion;
  - an object that *appears* inside the floor puts the reference there. The reference is then held at rest: a corrective intervention on a virtual object, not a manoeuvre an aircraft could fly.
  - The aircraft keeps its own limits (a_max, j_max) and does not follow the freeze instantly. Its safety is measured separately by the aircraft metrics (§11).
  - *Positive example:* X3, where a reference approaching a hovering aircraft stops 11.368 m from it, braking at most at b_max, and records no intrusion.
  - *Negative example:* an obstacle activated 6 m ahead of a reference. The intrusion is recorded once, and the reference freezes inside the floor.
- **Floor intrusions** (FR-R5; decisions F3 and A2): a geometric condition, independent of leader selection. With g = x_k − x_i the centre gap along the axis from the reference i (after its unconstrained update) to an object k (its leader, or any lane obstacle):

  −(r_i + r_k) < g < slot(v_min) − 10⁻⁶ m

  This covers an object ahead within the floor, an object level with the reference, and an object behind it whose body still overlaps the reference's along the axis. Leader selection stays strictly ahead (g > 0, the IDM divides by g), so a level or trailing obstacle is recorded but does not freeze the reference.
  - *Positive examples* (recorded): an obstacle 6 m ahead; an obstacle exactly level (g = 0); an obstacle 4.15 m behind (bodies overlap, r_i + r_k = 4.16 m).
  - *Negative examples* (not recorded): an obstacle 11.38 m ahead (outside the floor); an obstacle 4.17 m behind.
  - The event is **recorded, not raised**: `Simulation.floor_intrusions` holds one `FloorIntrusion(time, aircraft, leader, gap, floor)` per onset and pair (`leader` names the object k). References cannot collide; physical collisions are measured on aircraft (§4, §11). (`InfeasibleSeparation` was removed: with the floor it could no longer be reached.)
- **Destination** (`step.rs`, the arrival at the lane end, FR-R6): a reference with x ≥ L is placed at the lane destination with velocity v_min·d and is no longer propagated. Held references are not leaders (`architecture.md` §13, item 1: decided).

## 10. Arrival and mission completion

`models/corridor.py::Corridor.has_arrived`, `simulation/scenario.py::complete_arrived` (FR-S2):

  s = (p − O)·d ≥ L

Checked at decision boundaries; the mission is removed and the aircraft deactivated at the first boundary after the crossing.

**Entry.** `start_mission` puts the aircraft and its reference on the lane axis at the given progress (default 0) and speed, by default the lane's minimum speed v_min (the corridor model: aircraft enter at v_min; admission does the same). Starting at rest is still possible explicitly (speed 0).

## 11. Lane capacity, admission and traffic metrics

`models/separation.py::lane_capacity`, `simulation/admission.py` (FR-S1), `metrics.py` (FR-E1, FR-E5); decisions S8–S10 and S13.

**Capacity.** For a lane of length L, minimum speed v_min and reserve R (homogeneous fleet, radius r):

  N_max = ⌊L / slot(v_min)⌋          (maximum number of aircraft, all at the floor)
  N_av = ⌊(1 − R)·N_max⌋             (available; the reserve is a fraction of the count)
  s = L / N_av                        (uniform spacing of the available aircraft)
  slot(v_op) = s  →  v_op = b·(−t_react + √(t_react² + 2·(s − 2r)/b)), clipped to [v_min, v_max]

A lane with N_max = 0 or N_av = 0, or with v_max < v_min, is rejected. Example (M3 lane, 500 m, R = 0.2): N_max = 43, N_av = 34, s = 14.71 m, v_op = 6.65 m/s. Higher R means fewer aircraft at a higher speed (R = 0.5: 21 at 10.3 m/s).

**Admission** (decisions F5 and A1, 2026-10-17). The next aircraft in the queue enters only when both conditions hold:
1. **Capacity:** the lane holds fewer than N_av missions (`lane_has_capacity`; `lane_occupancy` counts the lane's references, including those held at the destination). The reserve R is an *operational occupancy limit*, not a separation guarantee.
2. **Entry spacing:** every active aircraft is at least the design spacing **s = L/N_av** from the lane origin, centre to centre (`admission_spacing`, `entry_clear`). Since N_av ≤ N_max, s ≥ slot(v_min).

*Positive example:* the A0 blocked corridor (M3 lane, hovering aircraft at 480 m, 3600 /h) holds at most 34 = N_av missions. Before A1 it reached 41: compressed traffic freed the entry while the lane was already full.
*Negative example:* a lane with room at the entry but N_av missions inside admits nobody. A lane below N_av with an aircraft 10 m from the origin admits nobody either.

Further rules:
- there is no time headway; s/v_op (design headway) and v_op/s (design flow) are reference values only;
- admitted aircraft start at the corridor origin at v_min.

**Metrics.**
- **collision:** c_ij < 0 in a sample; **minimum clearance:** min of c_ij over all pairs and samples;
- **formation loss of separation** (operational): consecutive members of one lane formation, ordered by progress, whose centre gap is below the follower's slot(v), with its own lane's v_min;
- **airspace loss of separation** (physical, decision A3): any two active aircraft, with or without a mission, in any lane or none, with c_ij < c_min. By default (decision D-15) c_min = v_min·t_react + v_min²/(2·b_max) − r: the floor clearance slot(v_min) − 2r, with the smallest lane v_min, less one tracking length L = r. For the default aircraft at v_min = 5 m/s this is 7.21 − 2.08 = 5.13 m. References hold the floor clearance exactly in a jam, and aircraft track them with errors of order L, so a smaller breach is tracking noise. A policy value can replace it (`TrafficRecorder.separation_minimum`). Invariant **c_min ≥ 0** (decision D-16): a configured negative value is rejected; a derived value that comes out negative (a large r against a small floor clearance) is clamped to 0 and the summary key `separation_minimum_clamped` is true. The tracking-length discount is a convention of the metric, not a bound on pilot error, so a collision is always an airspace loss.
  - **Units:** `*_losses_of_separation` and `collisions` count *pair-samples* (one per pair and decision interval, so they scale with the decision rate). `*_loss_events` count *onsets*: a pair that stays in breach counts once.
  - **Known behavior of the formation metric:** in a jam, followers sit at the floor slot(v_min) and their tracking jitter crosses it, so formation losses are counted at the floor (106 onsets in a 90 s jammed 300 m lane). Read them together with the airspace metric (1 onset in the same run: the lead aircraft near the obstacle).
  - The three levels nest: a collision (c < 0) is also an airspace loss. A formation loss is speed-dependent and can occur without a physical loss.
  - *Positive examples* (counted as airspace losses): a cooperative aircraft 5.1 m from a hovering one; two cooperative aircraft of different formations 1 m apart.
  - *Negative example:* the earlier definition, which counted only consecutive missions of one corridor. A cooperative aircraft 1 m from a non-cooperative one gave zero losses (second external review, point 3).
- **mean travel speed:** Σ (L − s_first) / Σ (t_removed − t_first), from the mission's first sample to its removal boundary; the distance is to the arrival line, not the path flown;
- entry and completion times are stamped at the decision boundary where the mission starts or is removed.
- **records** (2026-11-11): every onset is also appended to `TrafficRecorder.events` as a `SafetyEvent(time, kind, first, second, value, position)`, kind `collision`, `airspace_loss` or `formation_loss`, with the clearance (or the formation gap) and the midpoint of the two centers; `collision_events` counts collision onsets. Mean speed and occupancy are running statistics (`RunningStat`, Welford), so the recorder's memory does not grow with the number of samples; the summary keys are unchanged and the means equal the earlier `np.mean` up to rounding in the last bits;
- **cost:** the airspace and collision pairs come from `close_pairs` and the minimum from `minimum_clearance` (k-d tree, O(N log N + k) per sample), equal to the all-pairs computation.

**Analytical baselines used in M3:** N_max, N_av, s, v_op; the design flow 3600·v_op/s; the flow peak 3600·v\*/slot(v\*) with v\* = max(√(4rb), v_min).

## 11b. Crossing geometry (2026-11-11)

`models/crossing.py::Crossing(lane, at, distance)`. The path of a non-compliant aircraft is horizontal and orthogonal to the lane axis at the axis point p_c = o + at·L·û (0 < at < 1):

  n̂ = (ẑ × û)/‖ẑ × û‖,   A = p_c − distance·n̂,   B = p_c + distance·n̂,   distance > w/2

A body of radius r on the path occupies the lane volume while its center is within w/2 + r of the axis (§9), so it blocks the lane over

  B_len = w + 2r   (14.16 m for w = 10 m and the default aircraft),   T_b = B_len / v

`beyond_perception(d_safe, r)` holds when distance > d_safe + 2r + w/2: A and B are outside the repulsion range of every aircraft inside the lane (64.48 m for w = 10 m). The distance is absolute, not a multiple of w: with w = 10 m a multiple such as 1.5·w/2 would place A inside the perception region.

## 12. Relation to the legacy equations

`docs/legacy/flight_dynamics_docs/equations.md` (research proposal, Eq. 1–13):

| Legacy | Status now |
|---|---|
| Eq. 1, kinematics | **unchanged** (§2) |
| Eq. 2, persistent bound v_min ≤ v ≤ v_max | **not enforced.** Aircraft: only ‖v‖ ≤ v_max (§3). References: v ∈ [0, v_max] (§8); v_min appears only in v_ref (§6), at the destination (§9) and at admission (§11). |
| Eq. 3, d(v) | **extended** into the slot: + both radii, speed floored at v_min (§7) |
| Eq. 4–5, β | **removed from the gap.** The reserve R now applies to the count of aircraft (N_av, §11), as the reserve η of SkyCorridor |
| Eq. 6, headway h(v) | **replaced**: admission is by space (the origin clear by s = L/N_av, §11); s/v_op is only a design value |
| Eq. 7–9, v_ref(x) | **unchanged** form; the cruise cap is the derived v_op (§6) |
| Eq. 10–13, IDM | **changed** desired gap: s* = slot(v) + closing term (§7) |
| collision guard: g ≤ 0 → a = −b_max | **replaced** by stopping at the floor (§9) |
| aircraft-level IDM and NAVIGATE/AVOID pilot (`docs/legacy/aircraft_motion_docs/`) | **replaced** by the reference particle (IDM) plus the APF pilot (§5) |
