# Analysis: why the compliant pilot fails X1

**Status:** analysis of the pilot law up to commit `720e1df`. No code was
changed by this analysis.

> **Outcome (2026-10-17, `397d5de`).** Davi decided to make aircraft enter at
> v_min (the corridor model) and to replace the attraction by a critically
> damped law with a geometric tracking length L (default: the aircraft
> radius). With the X1 criteria unchanged, X1 now passes 7/7 (max e_p 1.16 m).
> See `docs/architecture.md` §12.6 and `docs/equations.md` §5. The law
> analysed below is no longer the one in the code.
**Data:** `examples/x1/run.py` at `physics_dt = 1/240 s`, 32 432 samples, one aircraft and its reference starting at rest at the corridor origin.

---

## 1. The control law

`CompliantPilot` (`src/loom/models/pilot/compliant.py`) commands, with no neighbors:

  a_cmd = a_max · [ −(p_a − p_r) / d_safe − (v_a − v_r) / (‖v_a‖ + ‖v_r‖) ]

with d_safe = v_max·t_react + v_max²/(2 b_max) = 20·1 + 400/(2·5.662) = **55.32 m**.

Shaping (`shape_acceleration`) then limits ‖a‖ ≤ a_max, ‖Δa‖ ≤ j_max·dt and ‖v‖ ≤ v_max.

---

## 2. Linearized error dynamics

Along the corridor axis, let e = x_a − x_r be the longitudinal error and S = ‖v_a‖ + ‖v_r‖ the speed scale. While shaping does not bind, the error obeys

  ë + (a_max / S) ė + (a_max / d_safe) e = −a_r

where a_r is the reference acceleration. This is a forced second-order system with:

| Quantity | Formula | Value (cruise, S ≈ 30 m/s) |
|---|---|---|
| natural frequency | ω_n = √(a_max / d_safe) | 0.320 rad/s (period 19.6 s) |
| damping coefficient | c = a_max / S | 0.189 s⁻¹ |
| damping ratio | ζ = c / (2 ω_n) | **0.295** |
| damped frequency | ω_d = ω_n √(1 − ζ²) | 0.306 rad/s (half period 10.27 s) |
| overshoot per half period | exp(−π ζ / √(1 − ζ²)) | **0.379** |
| e-folding time of the envelope | 1 / (ζ ω_n) = 2 S / a_max | 10.6 s |

ω_n depends only on a_max / d_safe, so it decreases as v_max or t_react grow. The damping ratio depends on the current speeds through S: a **speed-dependent** damping.

---

## 3. Prediction against the X1 data

| Property | Linear prediction | Measured in X1 |
|---|---|---|
| half period between extrema | 10.27 s | 10.12, 10.30, 10.21, 10.24, 10.23, 10.23 s |
| ratio of successive extrema | 0.379 | 0.433, 0.363, 0.393, 0.382, 0.386, 0.385 |
| time to decay from 20 m to 0.1 m | ln(200) · 10.6 ≈ 56 s | about 60 s (extrema: 20.5 → 8.9 → 3.2 → 1.3 → 0.48 → 0.19 → 0.07 m) |

The match is close. The X1 transient is the **free response of a lightly damped linear second-order system**. It is not caused by numerical integration, which is consistent with the dt-sensitivity result.

---

## 4. Why the error grows to 20 m: four candidate causes, ranked

| # | Candidate | Evidence | Verdict |
|---|---|---|---|
| 1 | **Speed-normalized derivative term** caps the acceleration the pilot asks for while the reference accelerates | The velocity term is a_max·(v_r − v_a)/(v_r + v_a), a ratio below 1 that shrinks as both speeds grow. During 0.5–6 s the commanded and applied ‖a‖ stay at **2.3–2.7 m/s²**, while the reference accelerates at up to **5.66 m/s²** (= a_max). | **Dominant cause of the lag** |
| 2 | **Weak position gain** (1 / d_safe = 1 / 55 m) | a 20 m error adds only a_max·20/55 ≈ 2.0 m/s² | Contributes; sets ω_n = 0.32 rad/s |
| 3 | **Reference profile uses the aircraft's full capability** | The IDM reference accelerates with a_max·(1 − (v/v_ref)⁴) from rest, up to 5.66 m/s², reaching 15 m/s by about 6 s. A pursuer limited to about 2.5 m/s² cannot keep up, so e grows to −20.5 m at 6.1 s. | Structural: the reference leaves no margin for tracking |
| 4 | **Saturation (a_max) and jolt limit (j_max)** | ‖a‖ reaches 4.0 m/s² only during the first 0.27 s (jolt ramp). Afterwards ‖a‖ ≤ 2.7 m/s², far below a_max. The jolt limit binds only at the start. | **Not the cause** |

**Reading.** Once the reference reaches cruise, the accumulated lag of about 20 m is released through an under-damped response (ζ ≈ 0.3). That produces the 8.9 m overshoot (ratio 0.43, against ≤ 0.10 required) and the slow decay. The decay is still visible inside the cruise window (27–134 s), which explains why the cruise RMS criteria fail even though the error converges.

---

## 5. Why the aircraft arrives before its reference

- In the last 15–18 m the reference brakes along the envelope v_brake(x) = √(v_min² + 2 b_max (L − x)): from 15 m/s at about 1983 m down to v_min = 5 m/s at L.
- The pilot follows the deceleration with the same lag mechanism (cause 1, now with opposite sign). The aircraft ends up ahead: e = +0.34 m at 134.5 s and +1.81 m at 135.0 s.
- At 135.08 s the aircraft crosses s = L. Its reference is still at x ≈ 1998.4 m, moving at about 10 m/s.
- The mission completes by the arrival criterion (s ≥ L) and the reference is removed before it reaches the destination.

This is the tracking lag seen at the end of the trip, not a fault of the mission logic. The arrival criterion measures the *aircraft*, as intended (FR-S2). Note that the held reference at the destination (velocity v_min·d at a fixed point) never acts in X1.

---

## 6. Options (not applied; modelling decisions for Davi)

| Option | Effect on the second-order model | Notes |
|---|---|---|
| Fixed derivative gain k_d (not normalized by speed) | ζ = k_d·a_max / (2 ω_n), independent of speed; choose ζ ≈ 0.7–1 | removes the speed dependence of the damping |
| Feed-forward of the reference acceleration (a_cmd += a_r) | cancels the forcing −a_r, so the lag no longer builds while the reference accelerates | standard in trajectory tracking; needs the reference acceleration, which reference motion already computes |
| Reference profile with a tracking margin (a_ref ≤ η·a_max, η < 1) | reduces the forcing | IDM parameter choice, not a law change |
| Position gain from a different scale (d_track < d_safe) | raises ω_n and shortens the transient | d_safe is a safety scale, not a tracking scale |
| Start-up policy (the reference waits until the aircraft is up to speed) | removes the start transient | scenario policy |

Choosing among these changes the *model* (the pilot law or the reference profile). It must be decided explicitly, then re-tested in X1 with the same criteria.
