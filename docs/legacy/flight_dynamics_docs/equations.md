# Flight Dynamics Equations

> **Historical (superseded 2026-10-17).** The current equations are in `docs/equations.md`; its §12 lists what changed (notably: the persistent bound v_min ≤ v is not enforced, and the g ≤ 0 guard was replaced by `InfeasibleSeparation`). File paths below refer to the old code.

## Status
Recovered and frozen in Slice 4. Primary source: the research proposal
`references/raw/research_proposal/02.09.2026 - davi.aragao - research
proposal.pdf`, §4.3 "Kinematic UAV Performance Model" (its Eq. 1-13).
Symbols reconciled against `src/loom/nodes/flight_dynamics/kinematics.py`
as it existed through Slice 3 (the pre-decomposition implementation).

## 1. Kinematic state (Eq. 1, CURRENT)
Constant acceleration over one step:

    v(t+dt) = v(t) + a(t) dt
    p(t+dt) = p(t) + v(t) dt + 1/2 a(t) dt^2

Confirmed against the existing implementation: `new_position`/
`new_velocity` in `kinematics.py` already compute exactly this. Not
changed. Implemented in Slice 5 (kinematics.py, physics stage).

## 2. Persistent velocity bound (Eq. 2, CURRENT)
    v_min <= v(t) <= v_max
A particle never comes to rest while occupying a lane. Enforced by
construction for the reference profile (§3 below); Slice 5 additionally
guards the *propagated* velocity against overshoot within one `delta_t`.

## 3. Minimum longitudinal separation d(v) (Eq. 3, CURRENT)
    d(v) = v * t_react + v^2 / (2 * b_max)

**Symbol reconciliation (equations.md's own "VERIFY naming" instruction,
now resolved).** The proposal's single `a_max` is deceleration in this
equation. Loom's accepted project decision
(`docs/flight_dynamics_docs/implementation_state.md`, "Accepted decision
--- asymmetric acceleration and braking limits") keeps `a_max`
(acceleration) and `b_max` (braking) as distinct symbols throughout,
obtaining the proposal's numbers by setting `a_max = b_max` in the
`Aircraft` **definition**, never inside an equation. `d(v)` is a braking
distance, so it uses `b_max`. This matches the pre-existing
`minimum_longitudinal_separation(velocity, b_max, reaction_time)`
unchanged.

## 4. Separation gain β_ℓ (Eq. 4-5, CURRENT)
    β_ℓ >= 1
    d_β(v) = β_ℓ * d(v)

**Resolved conflict.** The pre-decomposition code (`dynamic_interaction_
separation`) computed `base_separation = max(d(v), longitudinal_
separation)`, treating the lane's operational input as an absolute
*distance floor* competing with `d(v)`. The proposal defines it as a
dimensionless *multiplicative gain* on `d(v)`, "imposed by the operating
regime of the lane... external to the particle model" (§4.3.1). Per
source-of-truth precedence (`AGENTS.md`: authoritative paper ranks above
existing implementation), the paper's form is adopted. `OperatingConditions.
longitudinal_separation: float` is renamed to `separation_gain: float =
1.0` (β_ℓ = 1 is the physical minimum, matching the paper: "For β_ℓ = 1,
the particle operates at its minimum longitudinal separation"),
validated `>= 1.0` in `__post_init__`.

## 5. Headway h(v) (Eq. 6, CURRENT) --- not implemented in V1
    h(v) = d_β(v) / v = t_react + v / (2 * b_max)
Per this file's own "not required by FlightDynamicsFlow" guidance
(§9-10 below): headway is a corridor-level metric, not consumed by any
V1 propagation equation. Documented, not coded.

## 6-8. Flow/capacity, travel time, occupancy, regime metrics --- CURRENT, not implemented in V1
K(v), T(l), M(v), τ_max, η_min (proposal §4, corridor-level). None is an
input to `FlightDynamicsFlow`'s ownership boundary
(`flight_dynamics_flow_architecture.md`: "does not own... mission
planning, routing, scheduling"). Left to a future corridor-analysis
layer, consistent with `not_to_do.md`.

## 9. Planning: reference velocity profile v_ref(x) (Eq. 7-9, CURRENT)
    v_acc(x)   = sqrt(v_min^2 + 2 a_max x)                    -- Eq.7
    v_brake(x) = sqrt(v_min^2 + 2 b_max (l - x))               -- Eq.8
    v_ref(x)   = min(v_acc(x), v_max, v_brake(x))              -- Eq.9

Matches `velocity_in_acceleration`/`velocity_in_braking`/
`velocity_reference` unchanged, with the `a_max`/`b_max` symbols already
correctly split in the pre-decomposition code (Eq.7 uses `a_max`, Eq.8
uses `b_max` -- verified, no swap present).

## 10. Interaction: gap, closing speed, desired separation, acceleration (Eq. 10-13, CURRENT)
    g_i(t)  = x_{i-1}(t) - x_i(t)                               -- Eq.10, leader minus follower
    dv_i(t) = v_i(t) - v_{i-1}(t)                                -- Eq.11, positive = closing
    s*_i    = d_β(v_i) + max(0, v_i * dv_i / (2 * sqrt(a_max * b_max)))   -- Eq.12 (general form, see below)
    a_i(t)  = a_max [ 1 - (v_i / v_ref(x_i))^4 - (s*_i / g_i)^2 ]         -- Eq.13
    a_i(t) in [-b_max, a_max]                                    -- bound, see below

**Eq.12 denominator, resolved.** The proposal writes `2 * a_max` in Eq.12
because it has already collapsed `a = b` (its own stated assumption).
The pre-decomposition code's `dynamic_interaction_separation` instead
used `2 * sqrt(a_max * b_max)` -- this is *not* a bug against the paper;
it is the general asymmetric Intelligent Driver Model desired-gap term
(Treiber, M., Hennecke, A., & Helbing, D. (2000). "Congested traffic
states in empirical observations and microscopic simulations." Physical
Review E, 62(2), 1805-1824. DOI: 10.1103/PhysRevE.62.1805), which
specializes to the proposal's `2 * a_max` exactly when `a_max = b_max`.
Kept as the general form, consistent with Loom's accepted decision to
keep `a_max`/`b_max` distinct.

**Acceleration bound, resolved.** The proposal states `a_i(t) in
[-a_max, a_max]` under its `a = b` collapse; the natural asymmetric
generalization -- and the one adopted here -- is `[-b_max, a_max]`
(cannot decelerate harder than the braking limit, cannot accelerate past
the acceleration limit). This also collapses exactly to the proposal's
stated bound when `a_max = b_max`. The pre-decomposition code had *no*
explicit clamp at all, which is the defect this equation fixes.

**Collision guard, resolved (external evidence, deterministic, V1
scope).** `g_i(t) -> 0` (or `g_i(t) <= 0`, an already-violated
separation) makes `(s*_i/g_i)^2 -> infinity` and is undefined at exactly
`g_i = 0`. This is the same pathology documented by Albeaik, S., Bayen,
A., Chiri, M. T., Gong, X., Hayat, A., Kardous, N., Keimer, A., McQuade,
S. T., Piccoli, B., & You, Y. (2022). "Limitations and Improvements of
the Intelligent Driver Model (IDM)." SIAM Journal on Applied Dynamical
Systems, 21(3). DOI: 10.1137/21M1406477 (arXiv:2104.02583) -- *"for
certain initial conditions, vehicle velocities become negative or
diverge to -infinity in finite time"* under the unmodified IDM
acceleration law. Their simplest fix, "Acceleration Projected IDM"
(Definition 5.6), bounds deceleration to a fixed floor rather than
letting it diverge: `a(t) = max(Acc(...), -a_min)`.

Loom's V1 adopts exactly that shape, folded into the bound above: for
`g_i <= 0` the interaction term is not evaluated (division by zero is
never attempted); acceleration is set directly to `-b_max`, the
strongest deceleration the aircraft has. This is:

* **deterministic** -- a pure function of the current state, no
  randomness;
* **the simplest documented fix** -- one extra branch, no new symbols,
  no new dataclass;
* **the collision-avoidance mechanism for V1.** The research proposal's
  own scope assumption (§3, Remark 2: *"Aircrafts collision do not
  happen"*) treats collision-freedom as a modeling assumption satisfied
  by a correctly parameterized car-following law, not as a separate
  active-avoidance system. The full "Improved IDM" / "Constant-
  Acceleration Heuristic" apparatus (Treiber, M., & Kesting, A. (2013).
  *Traffic Flow Dynamics: Data, Models and Simulation*. Springer. DOI:
  10.1007/978-3-642-32460-4, §11.3) is more elaborate than V1 needs and
  is recorded here as the documented next step if empirical testing in
  Slice 9 finds this guard insufficient -- not implemented now, per the
  V1 design principle (smallest complete implementation) and
  `not_to_do.md` ("do not implement future capabilities merely because
  the architecture could support them").

For the front-most particle (no leader), `g_i = infinity`, the
interaction term vanishes exactly as the proposal states, and `a_i(t) =
a_max [1 - (v_i/v_ref(x_i))^4]`, still subject to the same `[-b_max,
a_max]` bound (this is also where an unmodified free-flow term could, in
principle, diverge if `v_i >> v_ref`, per Albeaik et al.; the bound
applies uniformly to both branches, not only the interaction branch).

## 11. Physical bounds (Eq. 2, VERIFY -> resolved above)
Resolved by §10's bound: `v_min <= v <= v_max` (Eq.2, enforced by
construction of `v_ref` and checked post-propagation in Slice 5);
`a_i(t) in [-b_max, a_max]` (this section).

## Validation checklist status
* Units: all quantities SI-consistent (m, m/s, m/s^2, s); no unit
  conversion anywhere in this model.
* Zero/boundary cases: `g_i = infinity` (front-most), `g_i <= 0`
  (collision guard) both tested in Slice 4.
* Saturation: `a_i(t)` clamp tested at both bounds in Slice 4.
* Sign conventions: `g_i` positive when leader ahead; `dv_i` positive
  when follower closing -- both explicit above, both tested.
* Scalar vs vector: every equation in this file is scalar, evaluated
  along the lane's longitudinal direction; the 3D position/velocity
  vectors are projected onto that direction before any equation here is
  applied (unchanged from the pre-decomposition code).
* Numerical tolerance: `1e-9` for floating-point equality in tests,
  matching `loom.models.geometry.PLANAR_TOLERANCE`.
