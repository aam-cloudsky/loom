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
| H6 | Coupling is **sequential**: in each physics step, aircraft move first; references then read the aircraft at t + h. | Provisional (open decision FR-T3). |

---

## 2. Aircraft kinematics

`nodes/aircraft_motion/kinematics.py::integrate_motion`

  v(t + h) = v(t) + a·h
  p(t + h) = p(t) + v(t)·h + ½·a·h²

a is the acceleration applied during the step, produced by §3.

## 3. Acceleration shaping (actuator limits)

`nodes/aircraft_motion/dynamics.py::shape_acceleration`. It turns the commanded acceleration a_cmd into the applied acceleration a, in this order:

1. **Magnitude:** a_target = a_cmd · min(1, a_max / ‖a_cmd‖).
2. **Speed envelope** (skipped when ‖v‖ = 0). a_target is split into a tangential part a_∥ (along v) and a perpendicular part a_⊥. Only an upper bound applies, a_∥ ← min(a_∥, a_∥,lim), with a_∥,lim the smaller of:
   - the look-ahead limit, so that the speed can still stop growing before v_max under maximum opposing jolt:
     j_eff·(−h + √(h² + 2·max(0, v_max − ‖v‖)/j_eff)), with j_eff = max(j_max − ‖a_⊥‖²/‖v‖, ½·j_max);
   - the exact next-step limit (‖v + a·h‖ ≤ v_max): (√max(0, v_max² − (‖a_⊥‖h)²) − ‖v‖)/h.
3. **Jolt (jerk), isotropic:** a = a_prev + Δ·min(1, j_max·h/‖Δ‖), with Δ = a_target − a_prev.
4. **Tangential priority** (skipped when ‖v‖ = 0). If the jolt-limited a_∥ still exceeds a_∥,lim by more than 1e-10, set a_∥ = max(a_∥,lim, a_prev,∥ − j_max·h) and give the perpendicular change the remaining budget √((j_max·h)² − Δa_∥²); a_∥,lim is recomputed with the new ‖a_⊥‖, for at most 3 iterations.
5. **Check:** if ‖v + a·h‖ > v_max·(1 + 1e-9), a `RuntimeError` is raised (FR-D3).

Velocity is never clipped after integration.

## 4. Clearance

`nodes/aircraft_motion/neighborhood.py` (FR-W4); also `metrics.pairwise_clearances`.

  c_ij = ‖p_i − p_j‖ − r_i − r_j

c_ij < 0 means the bodies overlap.

## 5. Compliant pilot (APF)

`models/pilot/compliant.py::CompliantPilot(tracking_length=None)`. With reference state (p_r, v_r) and neighbors j within clearance d_safe:

  a_cmd = a_max · ( f_att + Σ_j f_rep,ij )

  f_att = −(p − p_r)/L − (v − v_r)/V,   V = ½·√(a_max·L)            (attraction; since 2026-10-17, `397d5de`)

  d_safe = v_max·t_react + v_max²/(2·b_max)                       (repulsion range; 55.32 m for the default aircraft)

  f_rep,ij = r̂_ji · 2^(−c_ij/d_safe) · [1 + (‖v_j − v_i‖/(‖v_i‖ + ‖v_j‖ + ε)) · max(0, cos θ_ij)]

where r̂_ji = (p_i − p_j)/(‖p_i − p_j‖ + ε) points from j to i (unit up to ε), cos θ_ij = r̂_ji·(v_j − v_i)/(‖r̂_ji‖·‖v_j − v_i‖ + ε), and ε = 1e-10.

**The tracking length L** (default: the aircraft radius r = 2.08 m) is the only length of the attraction. In acceleration units k_p = a_max/L and k_d = a_max/V = 2√k_p, so the tracker is **critically damped** (ζ = 1) at every speed, with ω_n = √(a_max/L) = 1.65 rad/s for the default aircraft. Geometric readings:
- a position error of L commands full acceleration;
- when the reference accelerates at a_max, the steady lag is a_max/k_p = L (the error constant of a PD loop on a double integrator), so with L = r the aircraft stays within its own body of the reference;
- √(a_max·L) is the speed gained accelerating at a_max over L/2, which sets the velocity scale V.

**Properties that matter for the results:**
- The repulsion of one neighbor is of order a_max (factor 2^(−c/d_safe) ≤ 1, times 1 + closing term). An error of about L already produces an attraction of the same size, so **L bounds how far avoidance can push a compliant aircraft away from its reference**. With L = r compliant aircraft follow their references almost rigidly; their safety then rests on the reference being feasible (X3, `architecture.md` §12.4).
- **Previous law (until `720e1df`):** f_att = −(p − p_r)/d_safe − (v − v_r)/(‖v‖ + ‖v_r‖ + ε). Its proportional gain came from the safety distance (steady lag up to d_safe = 55 m) and its damping fell with speed (ζ ≈ 0.295 at 15 m/s); it failed X1 (`docs/analysis/x1_compliant_pilot.md`).
- Neighbors are taken within *surface* clearance d_safe = 55.3 m. At cruise, the formation spacing s* = 43.6 m centre to centre is a surface clearance of 43.6 − 2·2.08 = 39.4 m < d_safe, so compliant aircraft repel each other at nominal spacing (open decision S-02; 39.4 m is the minimum clearance measured in X2).
- Non-compliant pilots implement the same `Pilot` interface and receive `reference = None` (FR-P4).

## 6. Planned reference speed

`nodes/reference_motion/lane_dynamics.py::_reference_speed`. At progress x along a lane of length L:

  v_ref(x) = min( √(v_min² + 2·a_max·x), v_max, v_cruise, √(v_min² + 2·b_max·max(0, L − x)) )

v_min and v_cruise are lane parameters; a_max, b_max, v_max are the reference's constants, copied from its aircraft at `start_mission` (decision D1).

## 7. Reference acceleration (IDM)

`_idm_acceleration`, `_desired_gap`. For a reference at x with speed v and an effective leader at x_l with speed v_l:

  g = x_l − x                                                     (centre to centre, projected on the lane axis)
  Δv = v − v_l                                                    (positive when closing)
  d(v) = v·t_react + v²/(2·b_max)                                  (physical separation)
  β = 1/(1 − R)                                                    (`Lane.separation_gain`, R = `capacity_reserved`)
  s* = β·d(v) + max(0, v·Δv/(2√(a_max·b_max)))
  a = clip( a_max·[1 − (v/v_ref(x))⁴ − (s*/g)²], −b_max, a_max )

Without a leader the interaction term is 0. A leader always has g > 0 (§9), so the interaction term is finite.

**Differences from the standard IDM** (Treiber, Hennecke and Helbing 2000, [arXiv:cond-mat/0002177](https://arxiv.org/abs/cond-mat/0002177)):
- **no standstill distance s0**, so s* → 0 as v → 0;
- the gap is **centre to centre**, without the body sizes;
- the time-gap term v·T is replaced by β·d(v), which also includes the braking distance.

The first two explain the X3 failure: a reference stopping behind an obstacle creeps to the obstacle's centre (`docs/architecture.md` §12.4). Changing this is open decision 11 of the requirements.

## 8. Reference integration

Selected by `SimulationConfig.reference_update`:

| Scheme | Update | Function |
|---|---|---|
| `semi_implicit_euler` (default) | v' = clip(v + a·h, 0, v_max); x' = x + v'·h | `_integrate` |
| `ballistic` | x' = x + v·h + ½·a·h² if a·h ≥ −v, else x − v²/(2a); v' = clip(v + a·h, 0, v_max) | `_integrate_ballistic` (MovSim stopping rule) |

The reference position is always put back on the lane axis: p_r = O_lane + x'·d.

## 9. Leader, obstacles and infeasibility

- **Effective leader** (`_find_leader`, FR-R3): the nearest object strictly ahead (g > 0) along the axis among the in-transit references of the formation that lie within the lane, and the lane's obstacles. An object level with or behind the reference is never its leader.
- **Obstacles** (`simulation/obstacles.py`, FR-S5): active aircraft that occupy the lane and do not belong to its formation. Occupancy: 0 ≤ s ≤ L and lateral distance ≤ width/2 + r.
- **Infeasibility** (FR-R5): `InfeasibleSeparation` is raised when the updated reference position reaches its leader's position *before* the update, x'(t + h) ≥ x_l(t). (The leader's own update in the same step is not considered, because all states are committed together afterwards.) The state is never silently corrected. A guard for g ≤ 0 also exists in `_idm_acceleration`, but it cannot be reached, because such an object is never a leader.
- **Destination** (`_update_destinations`, FR-R6): a reference with x ≥ L is placed at the lane destination with velocity v_min·d and is no longer propagated. Held references are not leaders (open question 1).

## 10. Arrival and mission completion

`models/corridor.py::Corridor.has_arrived`, `simulation/scenario.py::complete_arrived` (FR-S2):

  s = (p − O)·d ≥ L

Checked at decision boundaries; the mission is removed and the aircraft deactivated at the first boundary after the crossing.

**Entry.** `start_mission` puts the aircraft and its reference on the lane axis at the given progress (default 0) and speed, by default the lane's minimum speed v_min (the corridor model: aircraft enter at v_min; admission does the same). Starting at rest is still possible explicitly (speed 0).

## 11. Admission and traffic metrics

`simulation/admission.py` (FR-S1), `metrics.py` (FR-E1, FR-E5):

- admission headway: h_adm = β·(d(v_min) + buffer)/v_min, with t_react and b_max of the entering aircraft; with buffer = 0 it is the legacy headway h(v) = β·d(v)/v at the entry speed. Entry is blocked while now < t_last_entry + h_adm − 1e-9 s;
- entry check: every active aircraft satisfies ‖p − O_lane‖ − r − r_new ≥ d(v_min) + buffer;
- **collision:** c_ij < 0 in a sample; **minimum clearance:** min of c_ij over all pairs and samples;
- **loss of separation:** consecutive aircraft of a corridor (by progress) whose longitudinal surface gap is below d(v) of the follower;
- **mean travel speed:** Σ (L − s_first) / Σ (t_removed − t_first), where s_first and t_first are the progress and time at the mission's first sample (end of its first interval) and t_removed is the removal boundary. The distance is to the arrival line, not the path flown;
- entry and completion times are stamped at the decision boundary where the mission starts or is removed.

Analytical baselines used in M3: admission capacity 3600/h_adm; kinematic capacity 3600·v/d(v); IDM desired-gap flow 3600·v/(β·d(v)).

## 12. Relation to the legacy equations

`docs/legacy/flight_dynamics_docs/equations.md` (research proposal, Eq. 1–13):

| Legacy | Status now |
|---|---|
| Eq. 1, kinematics | **unchanged** (§2) |
| Eq. 2, persistent bound v_min ≤ v ≤ v_max | **not enforced.** Aircraft: only ‖v‖ ≤ v_max (§3). References: v ∈ [0, v_max] (§8); v_min appears only in v_ref (§6), at the destination (§9) and at admission (§11). |
| Eq. 3, d(v) | **unchanged** (§7) |
| Eq. 4–5, β | form d_β = β·d(v) **unchanged**; **parametrization changed**: β is no longer a lane input (`separation_gain ≥ 1`) but derived, β = 1/(1 − R) from `capacity_reserved` R ∈ [0, 1) |
| Eq. 6, headway h(v) | **implemented** at admission, at v = v_min (§11) |
| Eq. 7–9, v_ref(x) | **unchanged**, plus v_cruise (§6) |
| Eq. 10–13, IDM | **unchanged** formula (§7) |
| collision guard: g ≤ 0 → a = −b_max | **replaced** by `InfeasibleSeparation` (§9) |
| aircraft-level IDM and NAVIGATE/AVOID pilot (`docs/legacy/aircraft_motion_docs/`) | **replaced** by the reference particle (IDM) plus the APF pilot (§5) |
