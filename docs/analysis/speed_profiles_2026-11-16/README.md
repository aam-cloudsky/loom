# Speed profiles without intruders (2026-11-16)

**Question.** Do the aircraft of an undisturbed saturated lane follow the planned speed profile of `docs/model.md` Section 2.1, and does the simulator behave as the model says?

**Run.** 500 m × 10 m lane (`experiments/reserve_under_crossings/study_500m.yaml`), R = 0.2 (v_op = 6.65 m/s, N_av = 34), saturated demand, no intruder, 400 s, every aircraft and its reference particle sampled at every decision boundary (128 aircraft). Script: `experiments/reserve_under_crossings/speed_profiles.py`. Numbers: `checks.json`. Preliminary (500 m variant, Python core).

## Figures

| File | Content |
|---|---|
| `speed_vs_position.png` | aircraft speed (top) and reference speed (bottom) against position, every aircraft in gray, the first one in blue, with the planned profile v_ref(x), v_op and v_min |
| `time_space.png` | position against time for the first 150 s, one line per aircraft, colored by speed |
| `speed_vs_time.png` | speed against time of three aircraft (first, middle, last) and of their references |
| `tracking_error.png` | distance from each aircraft to its reference along the lane |
| `speed_vs_position_without_formation_repulsion.png` | diagnostic only: the same run with the repulsion between aircraft switched off |

## Checks

| Check | Result | Reading |
|---|---|---|
| Speed never above v_max (20 m/s) | max 7.68 m/s | pass |
| References enter at v_min | entry speeds 4.95 to 5.00 m/s | pass |
| First reference follows v_ref(x) | cruise at v_op = 6.65 m/s; up to 1.0 m/s below v_ref in the first 10 m | as designed: the IDM free term 1 − (v/v₀)⁴ reaches v₀ asymptotically, it does not track the square-root ramp |
| References never above v_ref(x) | up to 0.88 m/s above, only in the last 2 m (x > 498.3 m) | expected: v_ref drops from 6.65 to 5 m/s in the last 1.7 m, steeper than the IDM can brake before the arrival line removes the mission |
| Gap between references ≥ slot(v_min) = 11.37 m | minimum 16.29 m | pass |
| Followers cruise speed | references at 5.59 m/s, 84 % of v_op | IDM equilibrium: with a finite gap the interaction term keeps the speed below v₀. This is why the measured throughput stays at 60 to 75 % of the design flow |
| Aircraft speed ≥ v_min | **minimum 3.45 m/s, at x = 2.3 m** | finding 1 |
| Aircraft speed ≤ v_op away from the ends | **first aircraft 7.68 m/s at x = 19.4 m; followers up to 7.3 m/s near x = 480 m** | finding 1 |
| Tracking error of order r (2.08 m) | maximum 2.20 m | at the entry and near the arrival (finding 1) |
| Lane containment | lateral offset 0 | pass: the column flies on the axis |

## Findings

1. **The repulsion between compliant aircraft of the same formation distorts the speed at the two ends of the column.** At nominal spacing (14.7 m, a surface clearance of 10.5 m) every aircraft is inside its neighbors' repulsion range (d_safe = 55.3 m), which the model keeps on purpose (`docs/equations.md` §5). In the middle of the column the push from the follower and the push from the leader cancel. At the ends they do not:
   - an aircraft that has just entered has a leader 14.7 m ahead and no follower yet: it is pushed back and drops to 3.45 m/s while its reference stays at 4.8 to 5 m/s;
   - the first aircraft is pushed forward by each newly entered follower (peaks at x ≈ 20 m and 40 m, when the second and third aircraft enter) and reaches 7.68 m/s against a reference at v_op;
   - near the arrival, an aircraft whose leader has just been removed is pushed forward by its follower, up to 7.3 m/s.

   The diagnostic run without repulsion between aircraft confirms the cause. The minimum aircraft speed is 4.84 m/s, the maximum 6.83 m/s, the largest speed change 2.17 m/s² (against 4.78) and the largest tracking error 0.43 m (against 2.20). The side effect also shows in admission: with the repulsion, the entering aircraft lingers near the origin and 128 aircraft enter in 400 s; without it, 139 do.

2. **References dip slightly below v_min right after entry (4.80 m/s).** At x = 0 the planned speed equals v_min, so the IDM free term is zero and any interaction term decelerates. The dip is small (0.2 m/s) and lasts a few meters.

3. **The simulator otherwise behaves as the model specifies.** Entry at v_min, cruise capped by v_op, the column order, the floor and the arrival all match. The time-space diagram shows a regular, periodic column with no shock wave.

## Decision for Davi

Finding 1 is a property of the pilot law, not a bug. It affects latency and safety measures at the ends of the column, and the crossing study measures the cascade in the middle of the lane. The options are:

- keep it, and report the boundary effect;
- exclude members of the same formation from each other's repulsion, since the references already separate them;
- reduce the repulsion range between formation members.

The last two change the golden masters and need a decision record.

## All reserves (R = 0 to 0.9)

Same run for every reserve (`speed_profiles.py --reserves 0 0.1 ... 0.9 --jobs 2`). Figures in `all_R/`: `speed_vs_position_all_R.png` (aircraft), `reference_speed_vs_position_all_R.png` (references), `speeds_against_R.png`; numbers in `all_R/checks_all_R.json`. Each reserve also has its own four figures in `runs/speed_profiles/R*/` when the script is run.

| R | v_op (m/s) | reference cruise (m/s) | cruise / v_op | min reference speed (m/s) | min aircraft speed (m/s) | max aircraft speed (m/s) | max tracking error (m) |
|---|---|---|---|---|---|---|---|
| 0.0 | 5.14 | 4.17 | 81 % | 3.66 | 2.06 | 6.21 | 2.83 |
| 0.1 | 5.91 | 4.96 | 84 % | 4.58 | 3.01 | 6.97 | 2.50 |
| 0.2 | 6.65 | 5.59 | 84 % | 4.80 | 3.45 | 7.68 | 2.20 |
| 0.3 | 7.52 | 6.35 | 84 % | 4.88 | 3.82 | 8.55 | 1.85 |
| 0.4 | 8.88 | 7.57 | 85 % | 4.94 | 4.15 | 9.88 | 1.63 |
| 0.5 | 10.29 | 8.87 | 86 % | 4.97 | 4.43 | 11.23 | 1.43 |
| 0.6 | 12.17 | 10.66 | 88 % | 5.00 | 4.61 | 13.00 | 1.38 |
| 0.7 | 15.71 | 14.06 | 90 % | 5.02 | 4.83 | 16.16 | 1.25 |
| 0.8 | 20.00 | 18.33 | 92 % | 5.03 | 5.00 | 20.00 | 1.75 |
| 0.9 | 20.00 | 19.37 | 97 % | 5.04 | 5.00 | 20.00 | 1.75 |

4. **The column cruises at 81 % to 97 % of v_op**, closer to v_op as R grows (larger gaps weaken the IDM interaction term).
5. **At R = 0 the references cruise below v_min (4.17 m/s).** With N_av = N_max the design spacing (11.63 m) is barely above the floor slot(v_min) = 11.37 m, and the IDM equilibrium at that gap lies below v_min. The model states that a reference goes below v_min only when a leader forces it; at R = 0 the whole column is forced by its own spacing. A model statement or a rule (no reserve below some R, or a floor on the planned speed) is needed.
6. **The boundary effect of finding 1 shrinks as R grows** and disappears at R ≥ 0.8 (aircraft never below v_min or above v_max there), because the spacing exceeds the range where the repulsion is strong.
