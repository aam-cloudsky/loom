# Loom: model conformance (traceability of `docs/model.md`)

This file maps every anchor of [`model.md`](model.md) ("Loom: model and method") to the functions that implement it and to the tests that prove it. `model.md` carries no code references on purpose; this file is where they live. Each row was checked by reading the code, not by its names.

- **Commit checked:** `a9b2b74` (working tree: `docs/model.md` is uncommitted; no source or test file differs from the commit).
- **Revision:** re-checked on 2026-11-09 against the writer's revision of `model.md`, which changed Section 1 (scope), Section 2 (last paragraph), Section 4 step 2, Section 6 (after Eq. 14), Section 8 (admission), Section 9 (units), Section 10 and Section 11 (X3, M3). The affected rows were re-read against the code. Former rows 10.C5 and 10.C6 are now 10.R1 and 10.R2 ("Rules of the step"). Row 7.5b is new.
- **Date:** 2026-11-09.
- **Suite at the check:** `uv run pytest` passes, with 7 skips. The 6 golden-master tests (`tests/test_golden.py::test_golden_master_is_bit_identical[...]`) skip on this platform (`linux-x86_64-py3.13`), because masters exist only for `darwin-arm64-py3.14-numpy2.5.3`. The viewer test skips because pygame is not installed. A row whose only evidence is a golden master is marked *(golden only)* in its note.
- **Paths:** code is given as `path/relative/to/src/loom.py:function`; tests as `tests/file.py::test_name`; golden scenarios by their names in `tests/golden.py::SCENARIOS` (`x1`, `x2_sequential`, `x2_desired_gap`, `x3_semi_implicit_euler`, `x3_ballistic`, `m3_saturated`).

**Verdict legend**

- **conforming**: the code does what the sentence says, and a test or golden master exercises it.
- **unproven**: the code appears to do it, but no test checks it.
- **divergent**: the code does something different from the text.

Abbreviations used in the code column: `LD` = `nodes/reference_motion/lane_dynamics.py:LaneDynamics`, `dyn` = `nodes/aircraft_motion/dynamics.py`, `sim` = `simulation/simulation.py`, `adm` = `simulation/admission.py`, `scn` = `simulation/scenario.py`, `sep` = `models/separation.py`, `rec` = `metrics.py:TrafficRecorder`, `CP` = `models/pilot/compliant.py:CompliantPilot`.

---

## Section 1. Introduction (operational claims)

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 1.1 | Scope: one or more corridors, each with one lane | `models/corridor.py:Corridor.__post_init__`; `config.py:_corridor` | `tests/test_domain_objects.py::test_corridor_rejects_degenerate_geometry` | divergent | A corridor accepts any number ≥ 1 of lanes (the config accepts a list). Missions and admission use only `lanes[0]` (`scn.start_mission`, `adm.admit`). |
| 1.2 | The model provides one operational rule, admission, which the experiment invokes at decision boundaries | `adm.admit` (called from the experiment's dispatch); `sim.decision_interval` calls `dispatch` at each boundary | `tests/test_admission_and_metrics.py::test_queue_is_fifo_and_admits_by_space`, `tests/test_acceptance.py::test_fr_s1_a_blocked_lane_never_holds_more_than_n_av` | conforming | M3 and golden `m3_saturated` call `admit` at every boundary. X1 to X3 never invoke it; they start missions with `start_mission` (see A12). |
| 1.3 | Other decisions (requests, non-compliant appearance, stop) belong to the experiment | `sim.DispatchPolicy`, `sim.run(duration, dispatch)` | `tests/test_simulation.py::test_dispatch_happens_after_completion_and_before_decisions` | conforming | |

## Section 2. Entities and ownership

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 2.1 | Aircraft: point mass, radius r, state (p,v,a), limits v_max, a_max, j_max, t_react, b_max, pilot, held command | `models/aircraft.py:Aircraft` | `tests/test_scenario.py::test_start_mission_activates_and_creates_reference` | conforming | `t_react` defaults to 0.0 in the dataclass. All configs set 1.0. |
| 2.2 | Aircraft is created on entry, deactivated on leaving, kept for measurement | `scn.activate`, `scn.complete_mission`, `scn.deactivate`; `models/registry.py` | `tests/test_scenario.py::test_complete_mission_removes_reference_and_deactivates`, `::test_deactivated_aircraft_cannot_be_reactivated`, `::test_reuse_is_explicit_and_only_for_an_inactive_aircraft` | conforming | Re-use is opt-in (D-21): the same inactive object, with `reuse_aircraft=True`; a lost aircraft (D-24) is never activated again (`tests/test_collision_loss.py`). The recorder counts each flight (`tests/test_network.py::test_recorder_counts_every_flight_of_a_reused_aircraft`). |
| 2.3 | Pilot reads aircraft, reference and neighbourhood, and returns a command | `models/pilot/base.py:Pilot.__call__`; `nodes/piloting/flow.py:decide` | `tests/test_motion.py::test_decide_writes_only_commands` | conforming | |
| 2.4 | A non-compliant pilot does not use the reference | `nodes/piloting/flow.py:decide` (passes `reference_of`, None without mission) | `tests/test_motion.py::test_non_compliant_pilot_receives_no_reference_and_moves` | conforming | |
| 2.5 | Reference: axis point (x, v). It copies a_max, b_max, v_max, t_react, r from its aircraft at mission start | `models/reference_particle.py:ReferenceParticle`; `scn.start_mission` | `tests/test_scenario.py::test_start_mission_activates_and_creates_reference` | conforming | The test checks four of the five copies; `radius` is copied but not asserted. "Constant" is not enforced (the dataclass is mutable). |
| 2.6 | A reference never moves an aircraft and is never moved by one | `LD.advance` writes only references; `nodes/aircraft_motion/flow.py:advance` writes only aircraft | `tests/test_motion.py::test_obstacle_is_a_leader_and_is_not_moved`, `::test_decide_writes_only_commands` | conforming | |
| 2.7 | Mission links one aircraft, one corridor and one reference; at most one mission per aircraft; a reference belongs to exactly one mission | `models/mission.py:Mission`; `scn.start_mission` (rejects a second); `simulation/invariants.py:check_invariants` | `tests/test_scenario.py::test_operations_reject_inconsistent_requests`, `::test_invariants_catch_a_reference_held_twice` | conforming | |
| 2.8 | Formation: in-transit references ordered by progress, and references at destination held at the lane end | `models/formation.py:Formation` (`insert` with `insort`) | `tests/test_leader_order.py::test_start_mission_keeps_the_formation_ordered`, `tests/test_motion.py::test_reference_reaching_destination_is_held` | conforming | |
| 2.9 | Lane: axis origin to destination, L, w, v_min, R, derived v_op; holds one formation | `models/lane.py:Lane` | `tests/test_config.py::test_operating_speed_is_derived_from_capacity_and_reserve` | conforming | `operating_speed` is a stored field. It defaults to +∞ when a lane is built by hand; see 2.15. |
| 2.10 | Corridor: directional route with its lanes; one lane in the present model | `models/corridor.py:Corridor` | `tests/test_domain_objects.py::test_corridor_rejects_lanes_off_its_axis` | divergent | Same as 1.1: several lanes are accepted, and only the first is used. |
| 2.11 | Registry: all aircraft and the active subset | `models/registry.py:AircraftRegistry` | `tests/test_domain_objects.py::test_registry_active_order_is_stable_by_id` | conforming | |
| 2.12 | Cooperative = with mission and reference; non-cooperative = without mission, no reference, same physics, a derived obstacle while overlapping a lane | `scn.activate` / `scn.start_mission`; `simulation/obstacles.py:lane_obstacles` | `tests/test_scenario.py::test_non_cooperative_activation_without_mission`, `tests/test_obstacles_and_schemes.py::test_formation_members_are_not_obstacles_of_their_lane` | conforming | |
| 2.13 | Ownership table: p, v, a initialised by activation, evolved by aircraft motion; held command by piloting; active status by (de)activation; aircraft↔reference by mission start/completion; reference↔lane by mission start, reference motion and completion; reference p, v by reference motion; kinematic parameters never evolved | `scn.activate`; `nodes/aircraft_motion/flow.py:advance`; `nodes/piloting/flow.py:decide`; `scn.start_mission`/`complete_mission`; `LD._update_particles`, `LD._update_destinations` | `tests/test_motion.py::test_decide_writes_only_commands`, `tests/test_scenario.py::test_start_mission_activates_and_creates_reference`, `::test_complete_mission_removes_reference_and_deactivates` | conforming | The single writer is a convention of the modules. Nothing enforces it at runtime. |
| 2.14 | Obstacles, arrival and lane of a mission are derived when needed | `simulation/obstacles.py:lane_obstacles`; `models/corridor.py:Corridor.has_arrived`; `models/mission.py:lane_of` | `tests/test_domain_objects.py::test_reference_of_and_lane_of`, `tests/test_scenario.py::test_complete_arrived_uses_longitudinal_progress` | conforming | |
| 2.15 | State is never duplicated; state-derived quantities are derived when needed (obstacles every physics step); configuration-only quantities (v_op of a lane, c_min) are computed once at set-up | `config.py:_build_corridor` (sets `Lane.operating_speed` from `lane.capacity`); `rec.airspace_separation_minimum`; `simulation/obstacles.py:lane_obstacles` in `sim.Simulation.step` | `tests/test_config.py::test_operating_speed_is_derived_from_capacity_and_reserve`, `tests/test_admission_and_metrics.py::test_default_separation_minimum_is_not_clamped` | conforming | v_op is computed once, when `build_simulation` sets the lane up. A `Lane` built by hand does not compute it: it keeps the default +∞ unless the caller sets it, and Eq. 8 then has no v_op cap. c_min is computed lazily at the **first sample with ≥ 2 active aircraft**, from those aircraft's profiles (max over them), not at recorder construction. Its value is the same for a homogeneous fleet. |

## Section 3. Modelling assumptions

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| A1 | Point mass; r used only for clearances; no attitude, aero or wind | `models/aircraft.py:Aircraft`; `nodes/aircraft_motion/kinematics.py` | `tests/test_dynamics.py::*` | conforming | r also enters the slot (bodies) and lane occupancy, both of which are clearance-type uses. |
| A2 | Acceleration is piecewise constant over h, so kinematics are exact | `nodes/aircraft_motion/kinematics.py:integrate_motion` | `tests/test_motion.py::test_non_compliant_pilot_receives_no_reference_and_moves`; golden `x1` | conforming | |
| A3 | Zero-order hold for Δt_d / h steps; Δt_d an integer multiple of h | `sim.SimulationConfig.__post_init__` (ratio check, rel. tol. 1e-9); `sim.Simulation.step` | `tests/test_simulation.py::test_commands_are_held_for_sixteen_physics_steps`, `::test_config_rejects_non_integer_ratio` | conforming | |
| A4 | Reference moves only along the axis; scalar x, v ≥ 0 | `LD._integrate`, `LD._integrate_ballistic` (clip at 0, rebuild on axis) | `tests/test_obstacles_and_schemes.py::test_ballistic_update_stops_without_negative_speed` | conforming | |
| A5 | Arrival when s = (p − O)·d̂ ≥ L; lateral and vertical offsets ignored | `models/corridor.py:Corridor.progress`, `has_arrived` | `tests/test_scenario.py::test_complete_arrived_uses_longitudinal_progress`, `tests/test_domain_objects.py::test_corridor_progress_and_arrival` | conforming | |
| A6 | Within a physics step all aircraft move first; references then move, reading aircraft at t + h | `sim.Simulation.step` (advance aircraft, then `lane_obstacles` and `reference_motion.advance` per lane) | golden `x3_*`, `m3_saturated` | conforming | *(golden only)* No unit test checks the order. |
| A6-R | Among references the coupling is simultaneous (all advanced from the start-of-step state) | `LD._next_particle_states` (all states computed), then `LD._update_particles` (commit) | golden `m3_saturated`, `x2_*` | conforming | *(golden only)* No unit test isolates simultaneity. |
| A7 | Homogeneous fleet: one profile; spacing, capacity and c_min are single numbers | `config.py:make_aircraft` (the single profile); `sep.AircraftProfile`; `rec.airspace_separation_minimum` | `tests/test_config.py::test_x1_yaml_builds_the_same_world_as_code` | conforming | Homogeneity holds by construction through the config. The engine does not reject mixed hand-built aircraft (`slot` takes r_i and r_j; c_min takes the max over active aircraft). |
| A8 | Deterministic engine; randomness belongs to the experiment | `sim.*` (no RNG); `models/registry.py:active` (sorted ids) | `tests/test_simulation.py::test_runs_are_deterministic_and_insertion_order_independent` | conforming | |
| A9 | Overlaps, floor intrusions and losses are recorded as events; the run continues | `sim.Simulation._record_overlaps`, `_record_intrusions`; `rec.on_interval` | `tests/test_admission_and_metrics.py::test_overlaps_are_detected_every_physics_step_when_enabled`, `tests/test_separation_model.py::test_an_obstacle_appearing_inside_the_floor_is_recorded_once` | conforming | Separately, `dyn._validate_velocity_feasibility` can raise and stop a run; see 5.S5. |
| A10 | Reference motion is fully determined by the lane law; aircraft by the pilot within limits | `LD.advance`; `nodes/aircraft_motion/flow.py:advance` | `tests/test_motion.py::test_obstacle_is_a_leader_and_is_not_moved` | conforming | |
| A11 | Reserve on the count: N_av = ⌊(1 − R)·N_max⌋; it never multiplies a spacing | `sep.lane_capacity`; `LD._desired_gap` (no R) | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` | conforming | |
| A11-R | The reserve appears as a larger design spacing and a higher v_op | `sep.lane_capacity` (s = L/N_av, `speed_for_slot`) | `tests/test_separation_model.py::test_operating_speed_is_capped_and_floored` | conforming | |
| A12 | An aircraft enters a lane only when the lane holds fewer than N_av missions and no active aircraft is closer to the origin than s = L/N_av; no time headway | `adm.lane_has_capacity`, `adm.entry_clear`, `adm.admit`; but `scn.start_mission` (public) starts a mission with neither check | `tests/test_admission_and_metrics.py::test_entry_is_blocked_while_the_origin_is_occupied`, `::test_admission_caps_occupancy_at_available_aircraft` | divergent | Text: every entry obeys both conditions. Code: only entries through `admit` do. `start_mission` checks neither capacity nor entry clearance and accepts any progress and speed. X1 to X3 and most tests enter this way; for example, X2 `desired_gap` starts two aircraft mid-lane at one slot apart, which is below s. The 3-D Euclidean distance in `entry_clear` covers all active aircraft. |
| A13 | v_min > 0; b_max ≤ a_max; c_min ≥ 0 | `models/lane.py:Lane.__post_init__`; `models/aircraft.py:Aircraft.__post_init__`, `config.py:_aircraft`; `rec.__post_init__`, `rec.airspace_separation_minimum` | `tests/test_domain_objects.py::test_lane_rejects_a_non_positive_min_speed`, `::test_aircraft_rejects_a_planning_deceleration_above_a_max`, `tests/test_admission_and_metrics.py::test_negative_policy_separation_minimum_is_rejected` | conforming | |
| A13-R | a_max limits every direction including braking; b_max = a_max is the default value; braking harder than b_max is not a violation | `dyn._limit_magnitude` (isotropic Eq. 3) | `tests/test_config.py::test_planning_deceleration_up_to_a_max_is_accepted` | conforming | `b_max` has no code default (a required field). b_max = a_max is the value of every YAML (`b_max: *a_max`). |
| 3.H1 | Hypothesis: j_max = 20 m/s³ | `examples/m3_flow/flow.yaml` (`j_max: 20.0`) | `tests/test_config.py::test_x1_yaml_builds_the_same_world_as_code` | conforming | |
| 3.H2 | Hypothesis: λ = r by default | `CP.__init__(tracking_length=None)`, `CP._attractive_field` | `tests/test_compliant_pilot.py::test_position_error_of_one_tracking_length_commands_full_acceleration` | conforming | |
| 3.H3 | Hypothesis: c_min discounts one tracking length λ = r | `rec.airspace_separation_minimum` | `tests/test_admission_and_metrics.py::test_default_separation_minimum_is_not_clamped` | conforming | |
| 3.H4 | Hypothesis: cruise RMS tolerances 0.10 m and 0.05 m/s | `examples/x1/x1.yaml` `criteria` | `tests/test_examples.py::test_x1_runs_and_reports_every_criterion` | conforming | |

## Section 4. Time structure

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 4.1 | Δt_d = 1/15 s, h = 1/240 s, 16 substeps; the ratio must be an integer | `sim.SimulationConfig` (defaults and `__post_init__`) | `tests/test_simulation.py::test_config_rejects_non_integer_ratio` | conforming | |
| 4.2 | Time = number of physics steps × h | `sim.Simulation.time` | `tests/test_simulation.py::test_commands_are_held_for_sixteen_physics_steps` | conforming | |
| 4.3 | Step 1, Completion: missions with s ≥ L are completed (mission removed, reference leaves its formation, aircraft deactivated) | `sim.decision_interval` → `scn.complete_arrived` → `scn.complete_mission` | `tests/test_simulation.py::test_mission_completes_when_the_aircraft_passes_the_end` | conforming | |
| 4.4 | Completion happens before dispatch | `sim.decision_interval` (lines 253 to 256) | `tests/test_admission_and_metrics.py::test_recorder_counts_collisions_and_arrivals` (the dispatch sees the mission already removed) | conforming | |
| 4.5 | Step 2, Dispatch: the experiment acts; it may request entries, apply admission (which starts the missions it allows), and (de)activate non-cooperative aircraft | `sim.decision_interval` calls `dispatch(simulation)`; admission = `adm.admit` called inside the dispatch | `tests/test_simulation.py::test_dispatch_happens_after_completion_and_before_decisions`, `tests/test_acceptance.py::test_fr_s1_a_blocked_lane_never_holds_more_than_n_av` | conforming | |
| 4.6 | Step 3, Decision: every active pilot decides from one snapshot; commands stored as held | `nodes/piloting/flow.py:decide` (compute all, then write) with `Neighborhood(active)` | `tests/test_motion.py::test_decide_writes_only_commands`, `::test_motion_is_independent_of_aircraft_order` | conforming | |
| 4.7 | Step 4, Motion: substeps run | `sim.Simulation.step` | `tests/test_simulation.py::test_commands_are_held_for_sixteen_physics_steps` | conforming | |
| 4.8 | Step 5, Observation: observers sample at the end of the interval and never write | `sim.run(on_interval=...)` after `decision_interval` | `tests/test_acceptance.py::test_q10_observers_do_not_change_the_state` | conforming | "Never write" is a contract. It is not enforced. |
| 4.9 | Physics phase 1: shape held commands, integrate, all from one pre-step state, commit together | `nodes/aircraft_motion/flow.py:advance` | `tests/test_motion.py::test_motion_is_independent_of_aircraft_order` | conforming | |
| 4.10 | Body overlaps detected after the move | `sim.Simulation.step` → `_record_overlaps` after `aircraft_motion.advance` | `tests/test_admission_and_metrics.py::test_overlaps_are_detected_every_physics_step_when_enabled` | conforming | Only when `detect_overlaps` is on (off by default; on in `flow.yaml`). |
| 4.11 | Physics phase 2: obstacles at t + h, leaders, planned speed, IDM, floor cap, integration, floor, intrusions, moves to destination | `sim.Simulation.step` → `simulation/obstacles.py:lane_obstacles` → `LD.advance` (`_leaders`, `_reference_speed`, `_idm_acceleration`, `_limit_to_stop_at_floor`, `_integrate*`, `_obstacle_intrusions`, `_respect_floor`, `_update_particles`, `_update_destinations`) | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader`; golden `x3_*` | conforming | Intrusions are detected on the capped update, before the floor clamp. |
| 4.12 | Order independence ("decide everything, then move everything") | `nodes/piloting/flow.py:decide`; `nodes/aircraft_motion/flow.py:advance` | `tests/test_motion.py::test_motion_is_independent_of_aircraft_order`, `tests/test_simulation.py::test_runs_are_deterministic_and_insertion_order_independent` | conforming | |
| 4.13 | Entities enter and leave only at decision boundaries | API convention: `scn.*` are called from `dispatch`; `sim.decision_interval` | none | unproven | Nothing enforces or checks it. An `on_physics_step` observer could call `scn.activate`, and `Simulation.step` re-reads `registry.active()` at every substep. |
| 4.14 | Coupling of aircraft to references is first order in h | `sim.Simulation.step` (sequential) | none | unproven | No convergence test in h for the coupled system. |

## Section 5. Aircraft kinematics and acceleration shaping

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| Eq. 1 | v(t+h) = v + a·h | `nodes/aircraft_motion/kinematics.py:integrate_velocity` | `tests/test_motion.py::test_non_compliant_pilot_receives_no_reference_and_moves`; golden `x1` | conforming | |
| Eq. 2 | p(t+h) = p + v·h + ½·a·h² | `nodes/aircraft_motion/kinematics.py:integrate_position` | golden `x1`, `x2_*` | conforming | *(golden only)* No unit test of the formula. |
| 5.1 | Velocity never clipped after integration; the limit is enforced by shaping | `nodes/aircraft_motion/flow.py:advance` (no clip) | `tests/test_dynamics.py::test_ramp_to_v_max_never_raises_or_exceeds` | conforming | |
| 5.2 | Five shaping stages applied in order | `dyn.shape_acceleration` | `tests/test_dynamics.py::test_random_commands_respect_all_invariants` | conforming | The order is Eq. 3 → envelope → Eq. 6 → tangential priority → feasibility check. |
| Eq. 3 | Magnitude cap a_target = a_cmd·min(1, a_max/‖a_cmd‖), the same in every direction | `dyn._limit_magnitude` (called with `max_acceleration`) | `tests/test_dynamics.py::test_random_commands_respect_all_invariants` | conforming | |
| 5.S2 | Envelope: when ‖v‖ > 0, split into a_∥ and a_⊥; only an upper bound a_∥ ← min(a_∥, a_∥,lim) | `dyn._limit_velocity_envelope` | `tests/test_dynamics.py::test_turning_at_v_max_never_raises_or_exceeds` | conforming | |
| Eq. 4 | Look-ahead limit j_eff(−h + √(h² + 2·max(0, v_max − ‖v‖)/j_eff)), j_eff = max(j_max − ‖a_⊥‖²/‖v‖, ½j_max) | `dyn._maximum_tangential_acceleration` (`effective_jolt`, `look_ahead_limit`) | `tests/test_dynamics.py::test_ramp_to_v_max_never_raises_or_exceeds`, `::test_sustained_turn_while_accelerating_never_raises` | conforming | Matches term by term. The tests check the outcome (speed ≤ v_max), not the formula. |
| Eq. 5 | Exact next-step limit (√max(0, v_max² − (‖a_⊥‖h)²) − ‖v‖)/h; a_∥,lim = min(Eq. 4, Eq. 5) | `dyn._maximum_tangential_acceleration` (`next_step_limit`, `min`) | `tests/test_dynamics.py::test_turning_at_v_max_never_raises_or_exceeds` | conforming | |
| Eq. 6 | Isotropic jolt limit a = a_prev + Δ·min(1, j_max h/‖Δ‖) | `dyn.shape_acceleration` (`_limit_magnitude(acceleration_change, max_jolt*delta_t)`) | `tests/test_dynamics.py::test_random_commands_respect_all_invariants` | conforming | |
| 5.S4 | Tangential priority: if the jolt-limited a_∥ > a_∥,lim then a_∥ = max(a_∥,lim, a_prev,∥ − j_max h), the perpendicular change gets √((j_max h)² − Δa_∥²), and a_∥,lim is recomputed with the new ‖a_⊥‖ for a bounded number of iterations | `dyn._prioritize_tangential_limit` | `tests/test_dynamics.py::test_sustained_turn_while_accelerating_never_raises` | conforming | The bound is **3 iterations**. The trigger compares against a_∥,lim + 1e-10 (`EPSILON`). The perpendicular change is measured from a_prev,⊥ toward the jolt-limited a_⊥. |
| 5.S5 | Feasibility stage: the applied acceleration satisfies ‖v + a h‖ ≤ v_max | `dyn._validate_velocity_feasibility` | `tests/test_dynamics.py::*` (no case reaches the raise) | divergent | It is a **check, not a stage**. It changes nothing, raises `RuntimeError` (which stops the run) if ‖v + a h‖ > v_max·(1 + 1e-9), and so tolerates a relative excess of 1e-9. |
| 5.3 | Time to full acceleration a_max/j_max ≈ 0.28 s | values in `flow.yaml` | computed here: 0.2831 s | conforming | |
| Eq. 7 | c_ij = ‖p_i − p_j‖ − r_i − r_j | `nodes/aircraft_motion/neighborhood.py:Neighborhood._clearance`; `metrics.py:pairwise_clearances`; `CP._repulsion` | `tests/test_motion.py::test_neighborhood_matches_brute_force`, `tests/test_admission_and_metrics.py::test_minimum_clearance_is_global_not_cut_off` | conforming | |

## Section 6. The reference particle and the lane

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 6.1 | The leader may be another reference or an aircraft occupying the lane | `LD._leaders` | `tests/test_obstacles_and_schemes.py::test_a_hovering_aircraft_becomes_the_leader_of_a_reference` | conforming | |
| Eq. 8 | v_ref(x) = min(√(v_min² + 2 a_max x), v_max, v_op, √(v_min² + 2 b_max max(0, L − x))) | `LD._reference_speed` | `tests/test_motion.py::test_lane_operating_speed_caps_reference_speed`; golden `x1` | conforming | It uses the reference's copied a_max, b_max and v_max, and `lane.operating_speed` (+∞ on a hand-built lane, see 2.15). The unit test covers only the v_op and v_max terms. |
| Eq. 9 | slot(v) = r_i + r_j + v_e t_react + v_e²/(2 b_max), v_e = max(v, v_min) | `sep.slot` | `tests/test_separation_model.py::test_slot_has_bodies_reaction_braking_and_a_floor` | conforming | |
| Eq. 10 | s0 = slot(v_min) = 11.37 m; floor clearance slot(v_min) − 2r = 7.21 m | `sep.slot`; `LD._floor_position` | `tests/test_separation_model.py::test_slot_has_bodies_reaction_braking_and_a_floor` | conforming | Computed here: 11.3678 m and 7.2078 m. |
| Eq. 11 | s* = slot(v) + max(0, v Δv/(2√(a_max b_max))), Δv = v − v_l, centre to centre | `LD._desired_gap`, `LD._idm_acceleration` | golden `x2_*`, `m3_saturated`; `tests/test_obstacles_and_schemes.py::test_a_hovering_aircraft_becomes_the_leader_of_a_reference` | conforming | The closing-speed term has no unit test. |
| Eq. 12 | a = clip(a_max[1 − (v/v_ref)⁴ − (s*/g)²], −b_max, a_max); no leader → interaction 0 | `LD._idm_acceleration` | `tests/test_motion.py::test_obstacle_is_a_leader_and_is_not_moved`; golden `x1` | conforming | |
| 6.2 | The capacity reserve does not appear in the gap | `LD._desired_gap` | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` (indirect) | conforming | |
| 6.3 | A steady IDM column has gap s*/√(1 − (v/v₀)⁴) and runs below v_op; design values are upper references | analytic property of `LD._idm_acceleration` | none | unproven | An analytic remark. No test compares the column speed with v_op. |
| 6.4 | The leader is the nearest object strictly ahead (g > 0) among in-transit references and derived obstacles | `LD._leaders` (`bisect_right`, `positions[ahead] <= position` skipped); reference scan `LD._find_leader` | `tests/test_leader_order.py::test_ordered_leaders_match_the_reference_scan` | conforming | On a tie between a reference and an obstacle, the reference wins. In-transit references must also be laterally within w/2 (always true, since references sit on the axis). |
| 6.5 | An object level with or behind the reference is never its leader | `LD._leaders` (strict >), `LD._find_leader` (`gap <= 0` skipped) | `tests/test_separation_model.py::test_a_level_obstacle_is_recorded_once_and_the_reference_moves_on`, `::test_intrusion_is_geometric_not_tied_to_the_leader` | conforming | |
| 6.6 | References held at the destination lead nobody | `LD._leaders` (iterates `formation.in_transit` only) | none | unproven | Holds by code reading. No test has a held reference ahead of an in-transit one. |
| 6.7 | Occupies: 0 ≤ s ≤ L and lateral distance ≤ w/2 + r | `simulation/obstacles.py:occupies` | `tests/test_obstacles_and_schemes.py::test_occupancy_uses_the_aircraft_volume` | conforming | |
| Eq. 13 | O_ℓ = active aircraft that occupy ℓ and are not the aircraft of a reference in ℓ's formation | `simulation/obstacles.py:lane_obstacles`, `formation_members` | `tests/test_obstacles_and_schemes.py::test_formation_members_are_not_obstacles_of_their_lane` | conforming | Members include aircraft whose reference is held at the destination. |
| 6.8 | Obstacles are derived every physics step, never stored; a non-cooperative aircraft is seen exactly while it overlaps the lane | `sim.Simulation.step` (calls `lane_obstacles` in the substep loop) | `tests/test_obstacles_and_schemes.py::test_a_hovering_aircraft_becomes_the_leader_of_a_reference`; `tests/test_examples.py::test_x2_and_x3_run_and_report_their_criteria` (X3 departure) | conforming | Formation membership is computed once per `step()` call; it changes only at boundaries. |
| 6.9 | Formation order: insertion at position; no overtaking; order maintained by events, not re-sorted | `models/formation.py:Formation.insert` (`insort`); `LD._respect_floor` (no passing the leader) | `tests/test_leader_order.py::test_start_mission_keeps_the_formation_ordered`, `::test_an_unordered_formation_breaks_the_invariant` | conforming | `LD._leaders` also keeps a defensive one-off re-sort for formations built out of order by hand. It never triggers in an API-built run. |
| Eq. 14 | The next speed is capped at v_stop = v_l + v_b with v_b²/(2 b_max) + (3/2) h v_b = x_floor − x (semi-implicit); for ballistic, v_b²/(2 b_max) + h v_b = max(0, x_floor − x − v h/2); x_floor = x_l − slot(v_min) | `LD._limit_to_stop_at_floor`, `LD._floor_position` | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader[semi_implicit_euler-*]`, `[ballistic-*]` | conforming | Both branches match. The code computes room = max(0, x_floor − x) first; for the ballistic branch, max(0, room − v h/2) equals the text's max(0, x_floor − x − v h/2). v_l = max(0, leader's axial speed). |
| 6.10 | The capped acceleration is never below −b_max | `LD._limit_to_stop_at_floor` (`max(limited, -b_max)`) | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader` (braking ≤ b_max) | conforming | |
| 6.11 | The reference brakes at most at b_max, stops at the floor, waits, and accelerates again when the leader leaves | `LD._limit_to_stop_at_floor`; `LD._idm_acceleration` | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader`, `::test_the_reference_resumes_when_the_obstacle_leaves` | conforming | |
| 6.12 | If an update would still end inside the floor ("which happens only when an obstacle appears inside it"), the reference stops at the floor, moving no faster than its leader | `LD._respect_floor` (stop = floor, speed = min(v', max(0, v_l))) | none directly | unproven | This branch (reference outside the floor, update ending inside, leader moving) has no unit test. "Only when an obstacle appears inside it" is not proven. The backstop fires on any update that would end inside the floor, for example also when an obstacle leader moves backward along the axis (the cap uses max(0, v_l) and the current x_l). |
| 6.13 | A reference already inside the floor stays where it is, at rest | `LD._respect_floor` (`position >= floor_position` → same x, v = 0) | `tests/test_separation_model.py::test_an_obstacle_inside_the_floor_freezes_the_reference`, `tests/test_obstacles_and_schemes.py::test_an_obstacle_appearing_at_the_reference_freezes_it` | conforming | |
| 6.R | Remark: the freeze acts on the virtual object only; the aircraft keeps its limits | `LD.*` writes references only | `tests/test_separation_model.py::test_an_obstacle_appearing_inside_the_floor_is_recorded_once` | conforming | |
| Eq. 15 | Semi-implicit Euler: v' = clip(v + a h, 0, v_max), x' = x + v' h | `LD._integrate` | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader[semi_implicit_euler-*]`; golden `x1` | conforming | |
| Eq. 16 | Ballistic: x' = x + v h + ½ a h² if a h ≥ −v, else x − v²/(2a); v' = clip(v + a h, 0, v_max) | `LD._integrate_ballistic` | `tests/test_obstacles_and_schemes.py::test_ballistic_update_stops_without_negative_speed`, `::test_ballistic_update_matches_constant_acceleration_kinematics` | conforming | |
| 6.14 | After either update, the reference is put back on the axis p_r = O + x' d̂ | `LD._integrate`, `LD._integrate_ballistic`, `LD._respect_floor` | `tests/test_motion.py::test_reference_reaching_destination_is_held` (indirect) | conforming | |
| Eq. 17 | Floor intrusion: −(r_i + r_k) < g < slot(v_min), g = x_k − x_i after the unconstrained update, k = the leader or any derived obstacle | `LD._obstacle_intrusions` (non-leader obstacles); `LD._next_particle_states` (leader branch) | `tests/test_separation_model.py::test_intrusion_is_geometric_not_tied_to_the_leader`, `::test_intrusion_search_matches_brute_force_with_mixed_obstacles` | conforming | Tolerance: the upper bound is slot(v_min) − **1e-6 m** (`INTRUSION_TOLERANCE`). The leader branch applies no lower bound (any g < floor − 1e-6). The gap is taken after the Eq. 14 cap and before the floor clamp. |
| 6.15 | Covers ahead within the floor, level, and behind with axial body overlap | `LD._obstacle_intrusions` | `tests/test_separation_model.py::test_intrusion_is_geometric_not_tied_to_the_leader` (five offsets) | conforming | |
| 6.16 | Recorded once per onset and pair, with time, both objects, gap and floor; nothing is raised | `sim.Simulation._record_intrusions` (set of (owner, object) pairs, previous step); `sim.FloorIntrusion` | `tests/test_separation_model.py::test_an_obstacle_appearing_inside_the_floor_is_recorded_once`, `::test_a_level_obstacle_is_recorded_once_and_the_reference_moves_on` | conforming | Pairs are keyed by aircraft ids (references through their owners). The stamp is t + h. |
| 6.17 | References cannot collide with one another; collisions are measured on aircraft | no reference-reference collision test exists; `rec.on_interval` | `tests/test_admission_and_metrics.py::test_recorder_counts_collisions_and_arrivals` | conforming | |
| 6.18 | Arrival: a reference reaching x ≥ L is placed at the destination with speed v_min and no longer propagated | `LD._update_destinations` | `tests/test_motion.py::test_reference_reaching_destination_is_held` | conforming | |
| 6.19 | The mission completes when the aircraft reaches s ≥ L, checked at boundaries | `scn.complete_arrived` in `sim.decision_interval` | `tests/test_simulation.py::test_mission_completes_when_the_aircraft_passes_the_end` | conforming | |
| 6.20 | Entry: aircraft and reference start on the axis at the origin and v_min unless requested otherwise | `scn.start_mission` (defaults progress = 0, speed = `lane.min_speed`) | `tests/test_compliant_pilot.py::test_missions_start_at_the_lane_minimum_speed_by_default` | conforming | |

## Section 7. Pilots

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 7.1 | Pilot = function(aircraft, reference or None, neighbourhood) → command; reads and does not write; the simulator stores the held command | `models/pilot/base.py:Pilot`; `nodes/piloting/flow.py:decide` | `tests/test_motion.py::test_decide_writes_only_commands` | conforming | |
| 7.2 | Compliant and non-compliant pilots share the interface and physics | `nodes/aircraft_motion/flow.py:advance` (pilot-agnostic) | `tests/test_motion.py::test_non_compliant_pilot_receives_no_reference_and_moves` | conforming | |
| Eq. 18 | a_cmd = a_max(f_att + Σ f_rep,ij) | `CP.__call__`, `CP._potential_field` | `tests/test_compliant_pilot.py::test_position_error_of_one_tracking_length_commands_full_acceleration`, `tests/test_motion.py::test_compliant_pilots_repel_a_neighbor_ahead` | conforming | A compliant pilot without a reference raises (`tests/test_motion.py::test_compliant_pilot_without_reference_is_an_error`). |
| Eq. 19 | f_att = −(p − p_r)/λ − (v − v_r)/V, V = ½√(a_max λ); k_p = a_max/λ, k_d = 2√k_p | `CP._attractive_field` | `tests/test_compliant_pilot.py::test_position_error_of_one_tracking_length_commands_full_acceleration`, `::test_derivative_gain_gives_critical_damping` | conforming | |
| 7.3 | ω_n = √(a_max/λ) = 1.65 rad/s; an error of λ commands full acceleration | `CP._attractive_field` | `tests/test_compliant_pilot.py::test_position_error_of_one_tracking_length_commands_full_acceleration` | conforming | ω_n computed here: 1.6499 rad/s. |
| 7.4 | The steady lag of the ideal loop at reference acceleration a_max is λ | analytic property of `CP._attractive_field` | none | unproven | An analytic remark with no test. |
| Eq. 20 | f_rep,ij = r̂_ji max(0, 2^(1 − c_ij/d_safe) − 1)[1 + (‖v_j − v_i‖/(‖v_i‖ + ‖v_j‖ + ε)) max(0, cos θ_ij)], r̂_ji from j to i, cos θ between r̂_ji and v_j − v_i | `CP._repulsion` | `tests/test_motion.py::test_compliant_pilots_repel_a_neighbor_ahead`; golden `x2_*`, `m3_saturated` | conforming | Gains, kernel and closing factor match. ε = 1e-10 is also added to the distance in r̂ and to the cosine denominator. The test checks only the sign and size of the push from one neighbour (closing case). Since 2026-11-11 (D-18) the kernel is zero at the cut-off; `tests/test_compliant_pilot.py` checks its values (1 at contact, √2 − 1 at d_safe/2) and continuity. |
| Eq. 21 | d_safe = v_max t_react + v_max²/(2 b_max) = 55.32 m | `CP._safety_distance` | golden `x2_*`; computed here: 55.324 m | conforming | *(golden only)* No unit test of the value. |
| 7.5 | Neighbours beyond d_safe do not contribute; the range is in surface clearance | `nodes/aircraft_motion/neighborhood.py:Neighborhood.nearby` (k-d query, then `_clearance <= distance`) | `tests/test_motion.py::test_neighborhood_matches_brute_force` | conforming | The range is surface clearance and inclusive (c ≤ d_safe). The kernel is 0 at the cut-off since 2026-11-11 (D-18); before, it was ½ there and the force dropped from ½ to 0. The neighbourhood holds all active aircraft, cooperative or not. |
| 7.5b | Observation: the repulsion is continuous at c = d_safe | `CP._repulsion` (`max(0, 2^(1 − c/d_safe) − 1)`); `Neighborhood.nearby` (cut-off) | `tests/test_compliant_pilot.py::test_repulsion_vanishes_at_the_cut_off` | conforming | Resolved by D-18 (2026-11-11): the kernel 2^(−c/d_safe), ½ at the cut-off, was replaced by one that is 0 there and 1 at contact. |
| 7.6 | The sum is then capped by the shaping | `nodes/aircraft_motion/flow.py:advance` → `dyn.shape_acceleration` | `tests/test_dynamics.py::test_random_commands_respect_all_invariants` | conforming | |
| 7.7 | λ is a gain scale; at operating spacing every formation member lies within its neighbours' repulsion range (s − 2r = 10.55 m < 55.32 m) | `CP._repulsion` via `Neighborhood.nearby` | none | unproven | Descriptive. The numbers check (10.55 < 55.32), but no test asserts the mutual repulsion at nominal spacing. |
| 7.8 | A non-compliant pilot receives no reference; its aircraft obeys the same physics and is a derived obstacle and a metric subject | `nodes/piloting/flow.py:decide`; `simulation/obstacles.py:lane_obstacles`; `rec.on_interval` | `tests/test_motion.py::test_non_compliant_pilot_receives_no_reference_and_moves`, `tests/test_admission_and_metrics.py::test_airspace_loss_of_separation_covers_aircraft_without_mission` | conforming | |
| 7.9 | The simplest non-compliant pilot commands zero: it hovers at rest, or flies straight at constant speed | none in `src/loom` (only `HoverPilot` in tests and examples) | `tests/test_obstacles_and_schemes.py::test_a_hovering_aircraft_becomes_the_leader_of_a_reference` (hover case) | conforming | The package ships no zero pilot; tests and examples define one. The "straight line at constant speed" case is not tested. |
| 7.10 | Non-compliant behaviour is set by the experiment | `examples/*` dispatch policies | `tests/test_examples.py::test_x2_and_x3_run_and_report_their_criteria` | conforming | |

## Section 8. Capacity, reserve and admission

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| Eq. 22 | N_max = ⌊L/slot(v_min)⌋ | `sep.lane_capacity` | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed`, `tests/test_admission_and_metrics.py::test_admission_spacing_spreads_the_available_capacity` | conforming | The code computes `floor(L/slot + 1e-9)` (`COUNT_TOLERANCE`, a round-off guard). |
| Eq. 23 | N_av = ⌊(1 − R) N_max⌋ | `sep.lane_capacity` | same | conforming | The same 1e-9 guard applies. R must satisfy 0 ≤ R < 1. |
| Eq. 24 | s = L/N_av | `sep.lane_capacity`; `adm.admission_spacing` | same | conforming | |
| Eq. 25 | v_op = b_max(−t_react + √(t_react² + 2(s − 2r)/b_max)), clipped to [v_min, v_max] | `sep.speed_for_slot`; `sep.lane_capacity` | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` (bisection oracle), `::test_operating_speed_is_capped_and_floored`, `::test_speed_for_slot_inverts_the_slot` | conforming | |
| 8.1 | Invalid lane: N_max = 0, N_av = 0, or v_max < v_min | `sep.lane_capacity` (raises) | `tests/test_separation_model.py::test_lanes_without_an_available_slot_are_rejected`, `tests/test_config.py::test_lanes_without_capacity_are_errors` | conforming | Raised by `lane_capacity` (which `build_simulation` and admission call), not by `Lane()`. The v_max < v_min branch has no test. |
| 8.2 | Design headway s/v_op and design flow v_op/s are reference values; nothing schedules entries in time | `sep.LaneCapacity.headway`, `entry_flow_per_hour` | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` | conforming | |
| 8.3 | Default lane: N_max 43, N_av 34, s 14.71 m, v_op 6.65 m/s, headway 2.21 s, flow 1627/h | `sep.lane_capacity` | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` | conforming | Recomputed here: 43, 34, 14.706, 6.65, 2.21, 1627. |
| Eq. 26 | v* = max(√(2r·2b_max), v_min) = 6.86 m/s maximises v/slot(v) | not in `src/loom`; `examples/m3_flow/run.py:baselines` | none | unproven | The derivation is correct (dq/dv = 0 ⇔ v² = 4 r b). Computed here: 6.863 m/s. It exists only in the M3 example, with no test. |
| 8.4 | Table of N_av, s, v_op and design flow for R = 0 to 0.9 | `sep.lane_capacity` | `tests/test_separation_model.py::test_operating_speed_is_capped_and_floored` (R = 0, 0.8), `::test_lane_capacity_counts_slots_and_derives_the_operating_speed` (R = 0.2) | conforming | All 40 values were recomputed from the code here and match. Tests cover R = 0, 0.2 and 0.8 only. |
| 8.5 | Without disturbance the design-flow optimum is interior (about 0.2) | `sep.lane_capacity` | none | unproven | Confirmed by recomputation (the maximum is 1627/h at R = 0.2). No test. |
| 8.6 | Admission: an origin queue, FIFO | `adm.OriginQueue` (deque), `adm.admit` (head only, stops at the first refusal) | `tests/test_admission_and_metrics.py::test_queue_is_fifo_and_admits_by_space` | conforming | |
| 8.7 | The queue is retried at every decision boundary at which the experiment applies admission | `adm.admit` (head of the queue, stops at the first refusal; the queue persists between calls) | `tests/test_admission_and_metrics.py::test_queue_is_fifo_and_admits_by_space` (calls `admit` each interval) | conforming | |
| 8.8 | Capacity condition: fewer than N_av missions, counting in-transit and held references | `adm.lane_occupancy`, `adm.lane_has_capacity` | `tests/test_admission_and_metrics.py::test_occupancy_counts_references_held_at_the_destination`, `::test_admission_caps_occupancy_at_available_aircraft` | conforming | |
| 8.9 | Entry clear: every active aircraft is at least s from the origin, centre to centre | `adm.entry_clear` | `tests/test_admission_and_metrics.py::test_entry_is_blocked_while_the_origin_is_occupied` (s ± 0.01 m) | conforming | 3-D Euclidean distance to the lane origin, over all active aircraft (also those behind the origin or in other corridors). |
| 8.10 | Since N_av ≤ N_max, s is never below the floor | `sep.lane_capacity` | implied by `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` | conforming | Up to the 1e-9 round-off guard of Eq. 22. |
| 8.11 | An admitted aircraft starts at the origin at v_min | `adm.admit` → `scn.start_mission(..., 0.0, lane.min_speed)` | `tests/test_compliant_pilot.py::test_missions_start_at_the_lane_minimum_speed_by_default` (default path); golden `m3_saturated` | conforming | No admission test asserts the entry speed. |
| 8.12 | Departure delay = entry time − request time | `adm.AdmissionRecord.depart_delay` | `tests/test_admission_and_metrics.py::test_queue_is_fifo_and_admits_by_space` | conforming | |
| 8.13 | Under saturated demand admission is the only constraint and throughput is governed by the reserve | `adm.admit`; golden `m3_saturated` dispatch | golden `m3_saturated` | unproven | An experimental claim. The golden pins the trajectories but asserts nothing about throughput against R. |
| 8.14 | The reserve is an occupancy limit, not a separation guarantee | `adm.lane_has_capacity` | `tests/test_acceptance.py::test_fr_s1_a_blocked_lane_never_holds_more_than_n_av` | conforming | |

## Section 9. Safety events and metrics

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 9.1 | Safety is measured on all pairs of active aircraft, cooperative or not, any lane or none | `rec.on_interval` (`close_pairs` and `minimum_clearance` over `sim.registry.active()`, equal to all pairs) | `tests/test_admission_and_metrics.py::test_airspace_loss_of_separation_covers_aircraft_without_mission`, `::test_airspace_loss_of_separation_counts_two_cooperative_formations` | conforming | |
| 9.2 | Collision: c_ij < 0 | `rec.on_interval` (`clearances < 0.0`) | `tests/test_admission_and_metrics.py::test_recorder_counts_collisions_and_arrivals` | conforming | |
| 9.3 | Airspace LoS: c_ij < c_min | `rec.on_interval` (`clearances < minimum`) | `tests/test_admission_and_metrics.py::test_airspace_loss_of_separation_covers_aircraft_without_mission` | conforming | |
| Eq. 27 | c_min = v_min t_react + v_min²/(2 b_max) − r with the smallest v_min = 5.13 m; or a policy value | `rec.airspace_separation_minimum` | `tests/test_admission_and_metrics.py::test_default_separation_minimum_is_not_clamped`, `::test_airspace_loss_of_separation_counts_two_cooperative_formations` | conforming | Computed at the first sample with ≥ 2 active aircraft, as the max over those aircraft, then fixed. |
| 9.4 | c_min is never negative: a configured negative value is invalid; a negative derived value is set to 0 and flagged, so every collision is an airspace LoS | `rec.__post_init__`; `rec.airspace_separation_minimum` (`max(derived, 0)`, `separation_minimum_clamped`) | `tests/test_admission_and_metrics.py::test_negative_policy_separation_minimum_is_rejected`, `::test_derived_separation_minimum_is_clamped_at_zero`, `::test_collision_is_an_airspace_loss_when_the_minimum_is_clamped` | conforming | |
| 9.5 | Formation LoS: consecutive members of one formation, ordered by progress, with axial centre gap < the follower's slot(v) at its current speed and its lane's v_min | `rec.on_interval` (formation block) | `tests/test_admission_and_metrics.py::test_recorder_counts_formation_losses_of_separation_and_clearance` | conforming | Measured on the **aircraft** of the missions, including those whose reference is held at the destination. They are ordered by aircraft progress, and v = ‖v‖ of the follower aircraft. |
| 9.6 | The levels nest: collision ⊂ airspace LoS; formation LoS is separate | `rec.on_interval` | `tests/test_admission_and_metrics.py::test_airspace_loss_of_separation_covers_aircraft_without_mission[-0.5-1-1]` | conforming | |
| 9.7 | Units: collisions in pair-samples (one per pair and interval in overlap); losses in pair-samples and onsets | `rec.collisions` (pair-samples); `rec.airspace_losses_of_separation`, `rec.formation_losses_of_separation` (pair-samples); `rec.airspace_loss_events`, `rec.formation_loss_events` (onsets) | `tests/test_admission_and_metrics.py::test_loss_events_count_onsets_not_samples`, `::test_recorder_counts_collisions_and_arrivals` | conforming | `Simulation.overlaps` adds a separate per-physics-step record. |
| 9.8 | Overlap events: every pair with c < 0 at every physics step, when detection is on | `sim.Simulation._record_overlaps` (`Neighborhood.nearby(0.0, ...)`) | `tests/test_admission_and_metrics.py::test_overlaps_are_detected_every_physics_step_when_enabled` | conforming | The code records c ≤ 0 (touching bodies included), a measure-zero difference. |
| 9.9 | Floor intrusion events (Eq. 17) are recorded during motion | `sim.Simulation._record_intrusions` | see Eq. 17 and 6.16 | conforming | |
| 9.10 | The recorder samples at the end of every decision interval and never modifies the state | `rec.on_interval` (passed as `run(on_interval=...)`) | `tests/test_acceptance.py::test_q10_observers_do_not_change_the_state` | conforming | |
| 9.11 | Missions are stamped entered and completed at the boundary that opens their interval | `rec.on_interval` (`boundary = sim.time - decision_dt`) | `tests/test_admission_and_metrics.py::test_recorder_counts_collisions_and_arrivals` | conforming | |
| 9.12 | Throughput: completions after warm-up per hour of the measured window | `rec.summary` (`arrivals` with t ≥ warmup; window = time − warmup) | `tests/test_admission_and_metrics.py::test_recorder_counts_collisions_and_arrivals` | conforming | Tested only with warm-up = 0. |
| 9.13 | Traversal time: completion − entry per mission | `rec.summary` (`mean_traversal_time_s`) | same | conforming | Reported as a mean. |
| 9.14 | Mean travel speed: total distance from the first sample to the arrival line over total time, over completed missions | `rec.summary` (`distance_to_arrival`, `entry_progress`) | `tests/test_admission_and_metrics.py::test_travel_speed_uses_each_mission_corridor` | conforming | The end time is the completion stamp (the boundary at which s ≥ L was detected). |
| 9.15 | Mean instant speed over the samples | `rec.on_interval` (`speed_samples` over `current_aircraft`) | `tests/test_admission_and_metrics.py::test_recorder_counts_formation_losses_of_separation_and_clearance` | conforming | Covers only aircraft **with a mission**; non-cooperative aircraft are excluded. The text does not say which aircraft count. |
| 9.16 | Lane occupancy over the samples | `rec.on_interval` (`occupancy_samples = len(sim.missions)`) | `tests/test_admission_and_metrics.py::test_recorder_counts_formation_losses_of_separation_and_clearance` (`max_occupancy`) | conforming | The count is missions in the whole simulation, not per lane. It equals lane occupancy with one corridor and one lane. |
| 9.17 | Minimum clearance over all pairs and samples | `rec.on_interval`, `metrics.py:minimum_clearance` (oracle `pairwise_clearances`) | `tests/test_admission_and_metrics.py::test_minimum_clearance_is_global_not_cut_off` | conforming | |
| 9.18 | Counts in both units, and the separation minimum used, are reported | `rec.summary` | `tests/test_admission_and_metrics.py::test_loss_events_count_onsets_not_samples`, `::test_airspace_loss_of_separation_counts_two_cooperative_formations` | conforming | Collisions are reported in pair-samples, as 9.7 now states. |

## Section 10. Invariants and guarantees

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 10.B1 | By construction: speed ≤ v_max, ‖a‖ ≤ a_max, ‖Δa‖ ≤ j_max h per step | `dyn.shape_acceleration` | `tests/test_dynamics.py::test_random_commands_respect_all_invariants`; X1/X2 criterion "physical limits every step" (`tests/test_examples.py`) | conforming | The speed bound has a relative tolerance of 1e-9 (`SPEED_TOLERANCE`). It is enforced by raising if violated (see 5.S5). |
| 10.B2a | A reference never moves deeper into the floor of its leader | `LD._respect_floor` | `tests/test_separation_model.py::test_an_obstacle_inside_the_floor_freezes_the_reference` | conforming | |
| 10.B2b | A reference brakes at no more than b_max, except when the backstop holds it at the floor after an obstacle appears inside it | `LD._limit_to_stop_at_floor` (≥ −b_max); `LD._respect_floor` (backstop: v' = 0 or min(v', v_l)) | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader` (≤ b_max), `tests/test_obstacles_and_schemes.py::test_an_obstacle_appearing_at_the_reference_freezes_it` (backstop, 15 → 0 m/s in one step) | conforming | The exception covers every backstop action, including the freeze of a reference already inside the floor. On the trigger, see 6.12: the backstop fires on any update ending inside the floor, not only when an obstacle appears. |
| 10.B2c | Whenever braking at b_max can stop it before the floor, it stops at the floor; verified 5 to 20 m/s behind a stopped leader in both schemes | `LD._limit_to_stop_at_floor` | `tests/test_separation_model.py::test_a_reference_stops_at_the_floor_behind_a_stopped_leader` (5, 10, 15, 20 m/s × 2 schemes) | conforming | |
| 10.B3 | Admission never lets a lane hold more than N_av missions | `adm.admit` → `adm.lane_has_capacity` (occupancy < N_av before each start) | `tests/test_acceptance.py::test_fr_s1_a_blocked_lane_never_holds_more_than_n_av`, `tests/test_admission_and_metrics.py::test_admission_caps_occupancy_at_available_aircraft` | conforming | True of `admit`. Missions started with `start_mission` bypass it, and nothing else caps the count (see A12). |
| 10.B4 | The order of in-transit references by progress is maintained | `models/formation.py:Formation.insert`; `LD._respect_floor`; checked by `simulation/invariants.py:check_invariants` (item 6) | `tests/test_leader_order.py::test_start_mission_keeps_the_formation_ordered`, `::test_an_unordered_formation_breaks_the_invariant` | conforming | |
| 10.C0 | "Checked" invariants may be verified, optionally, at every decision boundary | `sim.decision_interval` → `check_invariants` when `SimulationConfig.check_invariants` | `tests/test_simulation.py::test_invariants_hold_over_a_long_run_with_arrivals` | conforming | Off by default; on in `x1.yaml`, `x2.yaml`, `x3.yaml` and the test helpers. It runs after dispatch and before decisions. The code checks more than items 1 to 4: registry keys, held commands, every formation reference owned by a mission, and in-transit order. |
| 10.C1 | Every active aircraft is registered | `check_invariants` (active ids ⊂ registry) | `tests/test_scenario.py::test_invariant_violations_are_detected[unregistered]` | conforming | The code also checks that registry keys match ids and that every active aircraft has a held command. |
| 10.C2 | Every mission's aircraft is active; active aircraft without a mission are allowed | `check_invariants` | `tests/test_scenario.py::test_invariant_violations_are_detected[inactive]` | conforming | |
| 10.C3 | Every mission's reference belongs to exactly one lane of the mission's corridor | `check_invariants` (`places`) | `tests/test_scenario.py::test_invariants_catch_a_reference_held_twice`, `::test_invariants_catch_a_corridor_outside_the_simulation` | conforming | |
| 10.C4 | At most one mission per aircraft and per reference | `check_invariants` (keying, `owned`) | `tests/test_scenario.py::test_invariants_catch_a_mismatched_registry_key`, `::test_invariants_catch_a_reference_held_twice` | conforming | |
| 10.R1 | Rule of the step (not checked at run time): formation membership changes only through mission start, mission completion and the transit → destination move | `models/formation.py:Formation.insert` (via `scn.start_mission`), `Formation.remove` (via `scn.complete_mission`), `LD._update_destinations`; no other writer in `src/loom` | none | unproven | The code respects the rule; I found no other membership writer (the `LD._leaders` re-sort reorders but does not change membership). No test checks the rule, and it is not checked at run time, as the text now says. |
| 10.R2 | Rule of the step (not checked at run time): activation, deactivation, mission start and completion happen only at decision boundaries; experiments respect it by acting only in dispatch | `scn.*` called from `dispatch` (`sim.decision_interval`) | none | unproven | Same as 4.13. It holds when experiments act only in dispatch. Nothing prevents an `on_physics_step` observer from calling `scn.*`, and no test checks it. |
| 10.C7 | Domain invariants (v_min > 0, b_max ≤ a_max, c_min ≥ 0) are rejected at construction with a message naming the value | `models/lane.py:Lane.__post_init__`; `models/aircraft.py:Aircraft.__post_init__`; `config.py:_aircraft`, `_lane`; `rec.__post_init__` | `tests/test_domain_objects.py::test_lane_rejects_a_non_positive_min_speed`, `::test_aircraft_rejects_a_planning_deceleration_above_a_max`, `tests/test_config.py::test_lane_min_speed_must_be_positive`, `::test_planning_deceleration_above_a_max_is_rejected`, `tests/test_admission_and_metrics.py::test_negative_policy_separation_minimum_is_rejected` | conforming | |
| 10.M | Measured, not guaranteed: aircraft clearance, tracking error, safety events | `rec.*`; `examples/x1/metrics.py` | `tests/test_admission_and_metrics.py::*` | conforming | |

## Section 11. Verification of the model

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| 11.X1a | X1: 2 km lane, R = 0.2, N_max = 175, N_av = 140, v_op = 6.45 m/s | `examples/x1/x1.yaml`; `sep.lane_capacity` | `tests/test_admission_and_metrics.py::test_admission_spacing_spreads_the_available_capacity` (175, 140) | conforming | v_op recomputed here: 6.45 m/s. |
| 11.X1b | X1: seven criteria (limits; max error < r; cruise RMS 0.10 m / 0.05 m/s; no growth; overshoot ≤ 10 %; completion ≤ T_ref + 10 s) all pass | `examples/x1/metrics.py`, `examples/x1/run.py` | `tests/test_examples.py::test_x1_runs_and_reports_every_criterion`, `::test_x1_metrics_on_known_signals`; golden `x1` | conforming | |
| 11.X2 | X2: two cases (both at v_op spaced at the slot; both from the origin 6 s apart); clearance > 0, limits hold, both complete; both pass | `examples/x2/run.py:run_case`, `desired_gap` | `tests/test_examples.py::test_x2_and_x3_run_and_report_their_criteria`; golden `x2_sequential`, `x2_desired_gap` | conforming | |
| 11.X3a | X3: hovering obstacle on the axis, each scheme, plus a departure case | `examples/x3/run.py:run_scheme` | `tests/test_examples.py::test_x2_and_x3_run_and_report_their_criteria`; golden `x3_semi_implicit_euler`, `x3_ballistic` | conforming | |
| 11.X3b | X3 criteria: the reference never reaches the obstacle's body (final gap to centre ≥ 2r) and comes to rest; observed: stops at slot(v_min) = 11.37 m with no floor intrusion in both schemes | `examples/x3/run.py:run_scheme` (criteria: `gap.min() > 0`, `gap[-1] >= r_aircraft + r_obstacle`, `v_ref[-1] <= rest_speed` = 0.1 m/s; 11.37 m and the intrusion count reported) | `tests/test_examples.py::test_x2_and_x3_run_and_report_their_criteria`; golden `x3_semi_implicit_euler`, `x3_ballistic` | conforming | The code has a fourth criterion, "never reaches or passes the obstacle" (min gap to centre > 0). "At rest" means ≤ 0.1 m/s. Outcome rerun here: final gap 11.3678 m, speed 0, 0 intrusions in both schemes. The test asserts intrusions = 0 only for ballistic; the goldens pin both. |
| 11.X3c | X3: the aircraft keeps a positive clearance; after the obstacle leaves, the reference resumes and the mission completes | `examples/x3/run.py:_departure_result` | `tests/test_examples.py::test_x2_and_x3_run_and_report_their_criteria` | conforming | |
| 11.M3a | M3: demand at increasing rates, admission rule, recorder measures throughput, delay, occupancy, speed, clearance and events; no pass criterion | `examples/m3_flow/run.py:run_level`, `PoissonDemand`, `report` | `tests/test_examples.py::test_m3_flow_runs_a_short_demand_level`, `::test_m3_flow_short_demand_level_outcomes`; golden `m3_saturated` | conforming | |
| 11.M3b | M3 has no pass criterion; the occupancy cap at N_av is verified separately, on a lane blocked by a hovering aircraft under heavy demand | `examples/m3_flow/run.py` (no occupancy check); acceptance scenario in `tests/test_acceptance.py` | `tests/test_acceptance.py::test_fr_s1_a_blocked_lane_never_holds_more_than_n_av` | conforming | The test: a 150 m lane blocked at 140 m, one request per interval for 60 s; the peak equals N_av and the queue stays non-empty. |
| 11.T1 | Unit tests check equations against independent oracles (v_op vs bisection; event leaders vs full scan) |: | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed`, `tests/test_leader_order.py::test_ordered_leaders_match_the_reference_scan` | conforming | |
| 11.T2 | Regression: outcomes pinned; golden masters pin X1, X2, X3 and a saturated M3 bit for bit at every decision boundary | `tests/golden.py` (`sampling`, `SCENARIOS`) | `tests/test_golden.py::test_golden_master_is_bit_identical`, `tests/test_examples.py::*` | conforming | Masters exist only for `darwin-arm64-py3.14-numpy2.5.3`. On any other platform the six golden tests **skip** (they did here). |
| 11.T3 | Acceptance: occupancy cap; observers leave the state unchanged |: | `tests/test_acceptance.py::test_fr_s1_a_blocked_lane_never_holds_more_than_n_av`, `::test_q10_observers_do_not_change_the_state` | conforming | |
| 11.T4 | Experiments report outcomes and never gate the suite | `tests/test_examples.py` (snapshots of outcomes, not pass requirements) | `tests/test_examples.py::*` | conforming | |

## Appendix. Default parameters

Configuration table against `examples/m3_flow/flow.yaml` (the default lane and aircraft) and the code defaults.

| anchor | statement | code | tests | verdict | note |
|---|---|---|---|---|---|
| App.1 | Δt_d = 1/15 s | `flow.yaml` `decision_dt: 1/15`; `sim.SimulationConfig.decision_dt` default | `tests/test_config.py::test_fractions_are_exact_and_sections_pass_through` | conforming | |
| App.2 | h = 1/240 s | `flow.yaml` `physics_dt: 1/240`; `SimulationConfig.physics_dt` default | same | conforming | |
| App.3 | Substeps 16 | `SimulationConfig.substeps` | `tests/test_simulation.py::test_config_rejects_non_integer_ratio` | conforming | |
| App.4 | r = 2.08 m | `flow.yaml` `radius: 2.08` | `tests/test_config.py::test_x1_yaml_builds_the_same_world_as_code` | conforming | No code default. |
| App.5 | v_max = 20 m/s | `flow.yaml` `v_max: 20.0` | same | conforming | |
| App.6 | a_max = 5.6619 m/s² (g·tan 30°) | `flow.yaml` `a_max: 5.6618720173484425` | same | conforming | Equal to 9.80665·tan 30° to the last digit. |
| App.7 | b_max = a_max (default value) | `flow.yaml` `b_max: *a_max` | same | conforming | A required field with no code default (see A13-R). |
| App.8 | j_max = 20 m/s³ | `flow.yaml` `j_max: 20.0` | same | conforming | |
| App.9 | t_react = 1 s | `flow.yaml` `t_react: 1.0` | same | conforming | `Aircraft.t_react` defaults to **0.0** in the dataclass. Configs require the key, so it is 1.0 on the config path. |
| App.10 | λ = r = 2.08 m | `CP.__init__` default `None` → radius | `tests/test_compliant_pilot.py::test_position_error_of_one_tracking_length_commands_full_acceleration` | conforming | |
| App.11 | L = 500 m | `flow.yaml` corridor `[0,0,0] → [500,0,0]` | `tests/test_examples.py::test_m3_flow_runs_a_short_demand_level` | conforming | X1 to X3 use 2000 m. |
| App.12 | w = 50 m | `flow.yaml` `width: 50.0` | same | conforming | |
| App.13 | v_min = 5 m/s | `flow.yaml` `min_speed: 5.0` | same | conforming | |
| App.14 | R = 0.2 | `flow.yaml` `capacity_reserved: 0.2` | same | conforming | |
| App.D1 | floor 11.37 m; floor clearance 7.21 m; c_min 5.13 m | `sep.slot`; `rec.airspace_separation_minimum` | `tests/test_separation_model.py::test_slot_has_bodies_reaction_braking_and_a_floor`, `tests/test_admission_and_metrics.py::test_default_separation_minimum_is_not_clamped` | conforming | Recomputed: 11.3678, 7.2078, 5.1278. |
| App.D2 | d_safe 55.32 m; ω_n 1.65 rad/s; V 1.72 m/s; a_max/j_max 0.28 s | `CP._safety_distance`, `CP._attractive_field` | `tests/test_compliant_pilot.py::test_derivative_gain_gives_critical_damping` | conforming | Recomputed: 55.324, 1.6499, 1.7159, 0.2831. |
| App.D3 | N_max 43; N_av 34; s 14.71 m; v_op 6.65 m/s; headway 2.21 s; flow 1627/h | `sep.lane_capacity` | `tests/test_separation_model.py::test_lane_capacity_counts_slots_and_derives_the_operating_speed` | conforming | Recomputed: all match. |
| App.D4 | v* 6.86 m/s | `examples/m3_flow/run.py:baselines` | none | unproven | Recomputed: 6.8634 m/s. Same as Eq. 26. |

---

## Summary

**Counts per verdict** (rows above, 194 in total, after the revision of `model.md`):

| verdict | rows |
|---|---|
| conforming | 177 |
| unproven | 13 |
| divergent | 4 |

Before the revision the counts were 168 conforming, 11 unproven and 14 divergent, over 193 rows.

Four conforming rows rest only on golden masters, which skip on this platform: A6, A6-R, Eq. 2 and Eq. 21. The closing-speed term of Eq. 11 is also exercised only by goldens.

### Divergent rows

| anchor | the text says | the code does |
|---|---|---|
| 1.1 / 2.10 | A corridor has one lane (the scope, the Corridor entity, and Limitation 2). | `Corridor` and the config accept any number ≥ 1 of lanes. Missions and admission silently use `lanes[0]`, and the other lanes still get reference motion and obstacles. |
| A12 | An aircraft enters a lane only when the lane holds fewer than N_av missions and the origin is clear by s. | Only entries through `admit` are checked. The public `scn.start_mission` starts a mission with neither check, at any progress and speed. X1 to X3 and most tests enter this way (X2 `desired_gap` starts two aircraft one slot apart mid-lane). With it, a lane can hold more than N_av missions. 10.B3 is now worded as a property of admission and conforms. |
| 5.S5 | Stage 5 of the shaping makes the applied acceleration satisfy ‖v + a h‖ ≤ v_max. | Stage 5 changes nothing. It checks the bound with a relative tolerance of 1e-9 and, if the check fails, raises `RuntimeError`, which stops the run. Under Assumption 9 the run otherwise continues through unsafe outcomes. |

(1.1 and 2.10 are two rows with the same finding, so the table lists 3 findings for 4 divergent rows.)

### Rows resolved by the revision

These rows were re-read against the code and are now conforming:

- **1.2 and 4.5:** the experiment invokes admission inside dispatch.
- **2.15:** v_op and c_min are computed once at set-up. Two notes remain: a hand-built `Lane` keeps v_op = +∞ unless the caller sets it, and c_min is computed at the first sample with two aircraft rather than at recorder construction.
- **Eq. 14:** the ballistic relation now matches `_limit_to_stop_at_floor`.
- **8.7:** the queue is retried whenever the experiment applies admission.
- **9.7 and 9.18:** collisions are counted in pair-samples only.
- **10.B2b:** the backstop exception is now stated.
- **10.B3:** the cap is now a property of admission.
- **11.X3b:** the text now gives the coded criteria (final gap ≥ 2r, at rest ≤ 0.1 m/s); the code also has a "min gap > 0" criterion. The 11.37 m stop and zero intrusions are the observed outcome, confirmed by a rerun in both schemes.
- **11.M3b:** the occupancy cap is verified by the acceptance test on a blocked lane.

Former 10.C5 and 10.C6 are now 10.R1 and 10.R2, the rules of the step, which are not checked at run time. They are unproven: the code respects them, but no test checks them.

### Unproven rows

There are thirteen unproven rows. Two conforming rows also contain an untested part (7.9 and 8.1, marked "partly" below).

- 4.13 / 10.R2: entities enter and leave only at decision boundaries. This holds by convention; an `on_physics_step` observer could break it, and no test checks it.
- 10.R1: formation membership changes only through start, completion and the transit → destination move. No other writer was found in the code, and no test checks it.
- 4.14: the coupling of aircraft to references is first order in h (no convergence test).
- 6.3: an IDM column runs below v_op (analytic remark).
- 6.6: **references held at the destination lead nobody** (true by code reading; no test has a held reference ahead of an in-transit one).
- 6.12: **stop at the floor, "moving no faster than its leader"**. The branch is not exercised by a test. The claim "only when an obstacle appears inside it" is not proven: the backstop fires on any update ending inside the floor, for example when an obstacle leader moves backward.
- 7.4: the steady lag of the ideal loop is λ (analytic).
- 7.7: formation members repel each other at nominal spacing (descriptive; no test).
- 7.9 (partly): the zero pilot "keeps a straight line at constant speed" (only the hover case is tested; the package ships no zero pilot).
- 8.1 (partly): the v_max < v_min lane rejection is untested.
- Eq. 26 / App.D4: **v\* = max(√(4 r b_max), v_min)** exists only in `examples/m3_flow/run.py:baselines`, with no test.
- 8.5: the design-flow optimum is interior (about R = 0.2); confirmed by recomputation, no test.
- 8.13: under saturated demand, throughput is governed by the reserve (an experimental claim; the golden asserts nothing about it).

### Observation added

- **7.5b:** the repulsion kernel 2^(−c/d_safe) equals ½ at c = d_safe, and the repulsion is zero beyond. The force therefore drops abruptly, from ½·a_max·(1 + closing term) to 0. The text states only that neighbours beyond d_safe do not contribute, which holds. The row is conforming; it records the discontinuity.

### Notes on details asked for specifically

- **Eq. 4 and Eq. 5:** both match term by term, including j_eff = max(j_max − ‖a_⊥‖²/‖v‖, ½j_max) and the min of the two limits. The tests check the outcome (speed ≤ v_max), not the formulas.
- **Eq. 6:** isotropic, as stated.
- **Tangential priority:** 3 iterations, with an EPSILON of 1e-10 on the trigger.
- **Eq. 8:** matches the code.
- **Eq. 9 to 12:** match, centre to centre, with the slot speed floored at v_min.
- **Eq. 14:** both scheme relations match.
- **Eq. 17 tolerance:** the upper bound is slot(v_min) − 1e-6 m. The leader branch has no lower bound.
- **Eq. 19 to 21:** gains, the 2^(−c/d_safe) kernel and the closing factor match. The cut-off is inclusive and uses surface clearance (`Neighborhood.nearby`).
- **Eq. 22 to 25:** match, with a 1e-9 round-off guard inside both floors. The clip of Eq. 25 is applied.
- **Eq. 27:** matches, with the clamp to 0 and the flag.
- **Reference-to-reference coupling:** simultaneous, as stated (all states are computed, then committed).
- **Decision interval order:** completion → dispatch (admission inside it, when the experiment applies it) → optional invariant check → decision → substeps → observer.
- **Recorder definitions:** match, with three scope notes. Mean instant speed covers aircraft with a mission only. Occupancy is the simulation-wide mission count. Formation LoS uses aircraft positions and speeds.
