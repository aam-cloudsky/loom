# Loom: model and method

Davi Guanabara de Aragão

November 2026

---

## 1. Introduction

Advanced Air Mobility is allowing the exploration of a low-altitude airspace (LOA) in urban areas for passenger and freight transportation, also known as low-altitude economy.
As an volume in LOA is a scarce resource that can only be accupied by one Aerial Vehicle at a time, many studies suggests the creation of a pathway structure, aiming to segregate the manned and unmanned aerial vehicles (MAV and UAV), for a safe operational space.

The pathway structure, like air lane, for future autonomous operation, enforce policies that each drone must obey. However, non-compliant drone pilots can disrupt the drone flow by occuping an airspace volume aready reserved by lane operation. 

This scenario leads to the following research question:
> **When non-compliant aircraft cross a saturated lane at a given rate and speed, which capacity reserve maximizes the lane's long-run throughput, and at what cost in safety?**


The objective of this work is to simulate and optimize an air lane throughput to minimize the impact of an intrusive non-compliant drone. The specific objectives are:

1. model the lane policy;
1.1. admission policy
1.2. safe policy
1.3. drone formation
2. model the compliant aircraft;
3. model the non-compliant intrusive aircraft;
4. optimize the lane policy for max throughput.


The rest of this paper is divided by following:
method.... results and discussion... conclusion...




## 2. Air Lane Model

The air lane is modeled as a unidirectional volume of airspace around a straight axis of length L, from an origin to a destination, with width w. Its purpose is to turn a finite volume into an ordered flow of unmanned aerial vehicles (UAVs). To do so, the lane enforces three operational policies, each answering one question: how much space each aircraft requires (separation), how many aircraft the lane may hold at once (capacity), and when a new aircraft may enter (admission). The three are linked by a single parameter, the capacity reserve R, the fraction of the lane's capacity that is deliberately kept unused. A larger reserve admits fewer aircraft but lets them travel faster and leaves room for the unexpected; a smaller reserve fills the lane but leaves no margin. This trade-off is the subject of the study.

#### 2.1. Reference Trajectory

Each admitted UAV is assigned a **reference particle**: a virtual point that moves along the lane axis and defines where the aircraft should be at each instant. The reference particle separates the trajectory planned by the lane from the trajectory flown by the aircraft. A compliant aircraft tracks its reference; a non-compliant aircraft ignores it. The distance between the two is therefore a direct measure of compliance.

The longitudinal motion of each reference particle follows the Intelligent Driver Model (IDM) [4]. Its acceleration depends on its speed v, on the gap g to the particle ahead and on their relative speed Δv:

$$
a = a_{\max}\left[1 - \left(\frac{v}{v_{\mathrm{ref}}(x)}\right)^{4} - \left(\frac{s^{*}(v,\Delta v)}{g}\right)^{2}\right],
\qquad
s^{*} = \mathrm{slot}(v) + \frac{v\,\Delta v}{2\sqrt{a_{\max} b}},
$$

where the desired gap s* is built on the separation function of Section 2.1.2. Without a leader, the particle accelerates toward its desired speed v_ref(x), which the lane prescribes along its length:

$$
v_{\mathrm{ref}}(x) = \min\!\left(\sqrt{v_{\min}^{2} + 2 a_{\max} x},\; v_{\mathrm{op}},\; \sqrt{v_{\min}^{2} + 2 b\,(L - x)}\right).
$$

Every aircraft enters and leaves the lane at the minimum speed v_min, accelerates after the entry, cruises at the operating speed v_op (Section 2.1.3), and brakes before the destination.

#### 2.1.2. Separation Policy

The separation policy states the minimum distance between consecutive aircraft. Following the safe-distance principle of car-following models [3], the distance a follower needs behind its leader is the sum of both bodies, the distance travelled during its reaction time t_r, and the distance needed to brake to rest:

$$
\mathrm{slot}(v) = 2r + v_e\, t_r + \frac{v_e^{2}}{2b}, \qquad v_e = \max(v, v_{\min}),
$$

where r is the aircraft radius and b the deceleration the lane assumes for planning. The speed is floored at v_min, so the separation never falls below slot(v_min), the distance at which a reference particle stops behind a stopped leader. A particle approaching that distance brakes at no more than b and waits until its leader moves away.

#### 2.1.3. Capacity and Reserve

Capacity follows from separation. Packed at the minimum separation, a lane of length L holds at most

$$
N_{\max} = \left\lfloor \frac{L}{\mathrm{slot}(v_{\min})} \right\rfloor
$$

aircraft. The capacity reserve R withholds a fraction of that count, so the lane admits at most

$$
N_{\mathrm{av}} = \left\lfloor (1 - R)\, N_{\max} \right\rfloor
$$

aircraft. The reserve acts on the number of aircraft, not on the separation: the space it frees is shared among the admitted aircraft as a larger design spacing s = L / N_av. The operating speed v_op is the speed at which the separation equals that spacing, slot(v_op) = s. A larger reserve therefore means fewer aircraft at a higher speed. Because the equilibrium flow v / slot(v) has a maximum at an intermediate speed, the design flow v_op / s is not monotonic in R: even without disturbance, the reserve that maximizes the flow lies strictly between 0 and 1. This undisturbed optimum is the baseline against which the effect of non-compliant aircraft is measured.

#### 2.1.4. Admission Policy

UAVs that request access wait in a first-in, first-out queue at the lane's origin. The first aircraft in the queue is admitted when two conditions hold: the lane holds fewer than N_av aircraft, and no aircraft is closer to the origin than the design spacing s. The admitted aircraft enters at v_min, and the time it waited is its departure delay. Admission is decided by space, not by a fixed time headway, so that a lane slowed down by a disturbance admits fewer aircraft by itself. Under saturated demand, when the queue is never empty, admission is the only constraint on entry, and the lane's throughput is governed by the reserve.

#### 2.1.5. Formation

The admitted aircraft form an ordered column. Reference particles never overtake one another, so their order along the lane is the order of admission. The leader of each particle is the nearest object ahead of it on the axis. Usually that object is another reference particle; it can also be any aircraft that occupies the lane without belonging to it. This is how a non-compliant aircraft enters the model: while its body overlaps the lane, the particles behind it treat it as a leader that no lane policy controls, and they brake and wait (Section 2.3).


#### 2.3. Non-compliant Crossing

A non-compliant aircraft has the same physical profile as a compliant one but obeys no lane policy: it has no reference particle, requests no admission and ignores every other aircraft. In this study it crosses the lane in a straight line at a constant speed v_int, along a horizontal path orthogonal to the lane axis at the lane's midpoint, x = L/2. The path runs from a point A to a point B, placed symmetrically on either side of the axis and outside the lane. Each non-compliant aircraft appears at A, flies to B and leaves the airspace there.

While its body overlaps the lane volume, the non-compliant aircraft is the leader of the reference particles behind it (Section 2.1.5), and they brake and wait as behind a stopped leader. The lane has no anticipatory perception: it reacts to the intruder only once the intruder occupies the lane. Compliant aircraft perceive it earlier, through their own collision avoidance, as soon as it comes within their perception distance d_safe.

The intruder blocks the lane over a crossing length B = w + 2r, the lane width plus its own body, so each crossing blocks the lane for

$$
T_b = \frac{B}{v_{\mathrm{int}}}.
$$

Arrivals follow a Poisson process. All intruders share one path and one speed, so consecutive intruders never reach one another, and the arrival process is described by the mean distance D between consecutive intruders along the path, with arrival rate f = v_int / D. The duty cycle, the fraction of time the lane would be blocked if crossings never overlapped, is

$$
d = f\,T_b = \frac{B}{D}.
$$

The duty cycle depends on D alone: the same mean spacing blocks the lane for the same fraction of time at any intruder speed. D sets the intensity of the disturbance and v_int sets its nature, and the two vary independently. Under Poisson arrivals crossings sometimes overlap, so the fraction of time with at least one intruder inside the lane is p = 1 − e^(−d), the probability that an M/G/∞ queue with service time T_b is not empty [8].

The speed of the intruder determines whether a crossing costs only throughput or also safety. A compliant aircraft at the crossing point has, to react, the time the intruder takes to travel from the edge of its perception region to the edge of the lane, a distance Δ = d_safe + r − w/2. Stopping from the operating speed takes t_r + v_op / b. When the first time is shorter than the second, the aircraft cannot stop before the intruder enters its path. This defines a critical intruder speed

$$
v_c = \frac{\Delta}{t_r + v_{\mathrm{op}} / b}.
$$

The operating speed grows with the reserve (Section 2.1.3), so v_c decreases with R: a larger reserve makes the lane faster, its aircraft need longer to stop, and a slower intruder suffices to cause a loss of separation. The reserve that raises flow and lowers latency can therefore cost safety. The estimate ignores the avoidance maneuver and the aircraft already at the crossing point when the intruder arrives; the experiment measures the actual threshold.

## 3. Experimental Design

The experiment answers the research question in one scenario: a saturated lane crossed at its midpoint by non-compliant aircraft. For each disturbance, defined by the mean distance D between intruders and their speed v_int, the capacity reserve R is varied from 0 to 0.9, and three outcomes are measured: throughput, latency and collisions.

#### 3.1. Questions

1. **Baseline.** Without intruders, the throughput Q₀(R) is measured over the range of R, and its maximizing reserve R*(0) is reported with a confidence set. No location is predicted; Section 2.1.3 only establishes that it lies strictly between 0 and 1.
2. **Displacement of the optimal reserve.** The queueing reference Q₀(R)·(1 − p) scales the whole baseline by a constant, so it predicts a maximizing reserve independent of the disturbance. A reserve R*(D, v_int) whose confidence set does not overlap that of R*(0) shows a mechanism the reference omits: the cascade of braking behind the intruder and the time the column takes to reopen.
3. **Cost of the cascade.** The measured throughput Q̄(R, D, v_int) is compared with Q₀(R)·(1 − p). The relative gap is the throughput lost to the cascade, and the question is whether it grows as R decreases.
4. **Safety.** Collisions and losses of separation are expected above a critical intruder speed that decreases with R (Section 2.3). The experiment measures that speed for each reserve and compares it with the estimate v_c.
5. **Latency.** A larger reserve shortens the time each aircraft spends in the lane. The throughput and latency of each R form a trade-off frontier, and the question is how the disturbance displaces it.

The null result is that the confidence sets of R*(D, v_int) and R*(0) overlap for every D and v_int: the cascade may exist (question 3) without changing the policy.

#### 3.2. Scenario

The lane has length L = 5000 m and width w = 10 m. The length matches the range of the cargo multirotor the aircraft profile follows (about 16 km with full payload), which leaves margin for a return. The width is a round value above twice the aircraft diameter: the radius r = 2.08 m is half the diagonal of a 2.80 m by 3.09 m footprint, so the diameter is 4.17 m. The other parameters are v_min = 5 m/s, v_max = 20 m/s, reaction time t_r = 1 s and planning deceleration b = 5.66 m/s², so the blocking length is B = 14.16 m and the perception distance d_safe = 55.32 m. Demand is saturated: the queue at the origin is never empty, and admission (Section 2.1.4) is the only constraint on entry. The crossing path is orthogonal to the axis at x = 2500 m, with A and B 75 m from the axis on either side, beyond the perception distance of an aircraft on the axis.

The reserve sets the operating point of the lane:

| R | 0 | 0.1 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 |
|---|---|---|---|---|---|---|---|---|---|---|
| N_av | 439 | 395 | 351 | 307 | 263 | 219 | 175 | 131 | 87 | 43 |
| v_op (m/s) | 5.01 | 5.66 | 6.43 | 7.35 | 8.49 | 9.94 | 11.90 | 14.76 | 19.55 | 20.00 |
| nominal latency L / v_op (s) | 998 | 883 | 777 | 680 | 589 | 503 | 420 | 339 | 256 | 250 |
| design flow (per hour) | 1584 | 1611 | 1625 | 1625 | 1607 | 1568 | 1500 | 1392 | 1225 | 619 |
| critical speed v_c (m/s) | 27.8 | 26.2 | 24.5 | 22.8 | 21.0 | 19.0 | 16.9 | 14.5 | 11.8 | 11.6 |

With Δ = d_safe + r − w/2 = 52.40 m, the critical speed exceeds the intruder's maximum speed of 20 m/s for R ≤ 0.4: by the estimate of Section 2.3, at low reserves no intruder outruns the reaction of the compliant aircraft.

#### 3.3. Factors

| Factor | Role | Levels |
|---|---|---|
| R, capacity reserve | lane policy | 0, 0.1, ..., 0.9 |
| D, mean distance between intruders | intensity of the disturbance | no intruder; 1416, 708, 283, 142, 71 and 47 m (d = 0.01, 0.02, 0.05, 0.1, 0.2, 0.3) |
| v_int, intruder speed | nature of the disturbance | 2.5 to 20 m/s in steps of 2.5 m/s |
| seed | replication | 3 per cell |

The cells without intruders depend neither on v_int nor on the seed, so the grid has 10 × (1 + 6 × 8 × 3) = 1450 runs. After this pass, R is refined in steps of 0.02 around each maximum of throughput, the undisturbed cells included.

#### 3.4. Procedure per Run

1. Build the lane with reserve R; N_av and v_op follow from Section 2.1.3.
2. Warm up with saturated demand and no intruders. The length of the warm-up is not fixed in advance: pilot runs determine it (below).
3. Run until a stopping criterion holds: a horizon long enough for every disturbed cell to hold at least 30 intrusions on average, or a target precision of the throughput estimate.
4. Draw the intruder arrival times from the run's seed, outside the simulator. The simulator is deterministic given its inputs, so the seed and the configuration reproduce the run.
5. Record the data of Section 3.5 from the end of the warm-up.

**Pilot runs.** Without intruders a run is deterministic, so one long run per R suffices. Its series of throughput and occupancy show when the transient from the empty lane ends (at least two traversals of the lane, 1995 s at R = 0) and how much throughput varies from window to window. The warm-up and the horizon for a target precision follow from these series [9].

**Durability.** Every run writes its data in segments while it proceeds and saves a checkpoint of the whole state at the end of each segment. An interrupted run resumes from its last checkpoint, and the resumed run is identical to an uninterrupted one.

#### 3.5. Recorded Data

- **Per aircraft:** lane entry time (an admitted aircraft enters at once, so it is also the admission time), lane exit time, whether its reference fell below v_min behind the crossing between an intruder's lane entry and 120 s after its lane exit (braked behind an intruder), the mean and maximum distance to its reference, and the maximum lateral offset from the axis.
- **Per intruder:** appearance at A, lane entry, lane exit and removal at B, the recovery time of the flow at the crossing after it, and the number of aircraft that braked behind it.
- **Per safety event:** onset time, kind (collision or loss of separation), the two aircraft, the clearance, the position, the class (involving an intruder, between two compliant aircraft, or between two intruders) and the location (at the crossing or elsewhere along the lane).
- **Per run:** the configuration, the factor levels, the seed, the warm-up, the horizon, the stopping reason and the measured blocked fraction p.

#### 3.6. Measures

**Primary.**

1. **Throughput** Q̄: deliveries per hour after the warm-up.
2. **Latency** T_lane: for each aircraft admitted after the warm-up, the time from lane entry to lane exit. It is reported as mean and 95th percentile, separately for aircraft that braked behind an intruder and for the others. Throughput and latency are linked by Little's law, Q = N / T_lane, with N the mean number of aircraft in the lane; latency adds the distribution over aircraft. Under saturated demand the queue at the origin grows without bound, so the departure delay is not a measure.
3. **Collisions:** onsets of body overlap, reported with the onsets of loss of separation, the precursor of a collision. A loss of separation is counted at the separation minimum c_min, with contact and slot(v_min) − 2r as sensitivity thresholds. Both counts are split by class: events involving an intruder are the direct effect, and events between two compliant aircraft are the effect of the cascade. Two intruders born less than 2r / v_int apart overlap from birth (Poisson arrivals allow it); their events form a third class, reported apart and excluded from the totals of the study.

**Control.** The measured blocked fraction p, the input of the queueing reference.

**Secondary.**

1. **Tracking error:** the distance between each aircraft and its reference particle, the direct measure of compliance (Section 2.1).
2. **Lane containment:** the time each aircraft's body spends outside the lane volume and its maximum lateral offset. It tests the assumption that compliant aircraft stay inside a lane of 10 m.

#### 3.7. Analysis

The analysis of the results is defined after the pilot runs: the estimator of each measure, the confidence intervals and the figures.


## References

[1] A. Bauranov and J. Rakas, "Designing airspace for urban air mobility: a review of concepts and approaches," *Progress in Aerospace Sciences*, vol. 125, art. 100726, 2021.

[2] P. A. Lopez, M. Behrisch, L. Bieker-Walz, J. Erdmann, Y.-P. Flötteröd, R. Hilbrich, L. Lücken, J. Rummel, P. Wagner and E. Wießner, "Microscopic traffic simulation using SUMO," in *Proc. 21st IEEE International Conference on Intelligent Transportation Systems (ITSC)*, 2018, pp. 2575 to 2582.

[3] P. G. Gipps, "A behavioural car-following model for computer simulation," *Transportation Research Part B: Methodological*, vol. 15, no. 2, pp. 105 to 111, 1981.

[4] M. Treiber, A. Hennecke and D. Helbing, "Congested traffic states in empirical observations and microscopic simulations," *Physical Review E*, vol. 62, no. 2, pp. 1805 to 1824, 2000.

[5] M. Treiber and V. Kanagaraj, "Comparing numerical integration schemes for time-continuous car-following models," *Physica A: Statistical Mechanics and its Applications*, vol. 419, pp. 183 to 195, 2015.

[6] O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots," *The International Journal of Robotics Research*, vol. 5, no. 1, pp. 90 to 98, 1986.

[7] M. Treiber and A. Kesting, *Traffic Flow Dynamics: Data, Models and Simulation*. Berlin: Springer, 2013.

[8] L. Kleinrock, *Queueing Systems, Volume 1: Theory*. New York: Wiley, 1975.

[9] A. M. Law, *Simulation Modeling and Analysis*, 5th ed. New York: McGraw-Hill, 2015.
