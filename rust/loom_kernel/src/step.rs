//! The physics phase of one decision interval (`Simulation.step` without observers).
//!
//! Each physics step, in this order:
//! 1. advance every active aircraft from one snapshot (held commands);
//! 2. land the aircraft that reached their droneport (D-29);
//! 3. record overlapping bodies when asked (FR-W5, detect only), then detect contacts
//!    among the active aircraft (uniform grid, COL-LOSS);
//! 4. for each lane, derive its obstacles and advance its references (IDM);
//!    then move references that reached the lane end to the destination.

use std::collections::{HashMap, HashSet};

use crate::dynamics::{integrate_motion, shape_acceleration, Limits};
use crate::lane::{next_states, order, Bodies, Intrusion, Lane, RefParams};
use crate::vec3::V3;

/// The corridor an aircraft flies, for the landing test (`Corridor.has_arrived`).
#[derive(Clone, Copy, Debug)]
pub struct Arrival {
    pub origin: V3,
    pub direction: V3,
    pub length: f64,
    pub destination: V3,
}

pub struct Aircraft {
    pub pos: Vec<V3>,
    pub vel: Vec<V3>,
    pub acc: Vec<V3>,
    pub cmd: Vec<V3>,
    pub radius: Vec<f64>,
    pub limits: Vec<Limits>,
    pub active: Vec<bool>,
    pub doomed: Vec<bool>,
    pub arrival: Vec<Option<Arrival>>,
}

pub struct References {
    pub pos: Vec<V3>,
    pub vel: Vec<V3>,
    pub par: Vec<RefParams>,
    /// In-transit references of each lane, in formation order (indices into the arrays).
    pub lanes: Vec<Vec<usize>>,
    /// References that reached their lane end in this interval, with their lane.
    pub arrived: Vec<(usize, usize)>,
    /// Lanes whose in-transit order was sorted again (rare; `_leaders`).
    pub reordered: HashSet<usize>,
}

/// Events of one physics step (index `step` within the interval).
#[derive(Default)]
pub struct Events {
    pub landed: Vec<(usize, usize)>,
    pub onsets: Vec<(usize, usize, usize, f64)>,
    pub intrusions: Vec<(usize, Intrusion)>,
    /// Pairs of active aircraft whose bodies overlap (clearance at most zero), every step.
    pub overlaps: Vec<(usize, usize, usize, f64)>,
}

/// Run `substeps` physics steps. `members[l]` are the aircraft of lane l's formation;
/// `touching` is the set of pairs in contact at the start, updated in place.
#[allow(clippy::too_many_arguments)]
pub fn advance_interval(
    substeps: usize,
    dt: f64,
    ballistic: bool,
    landing: bool,
    detect_overlaps: bool,
    lanes: &[Lane],
    members: &[HashSet<usize>],
    ac: &mut Aircraft,
    refs: &mut References,
    touching: &mut HashSet<(usize, usize)>,
) -> Result<Events, String> {
    let mut events = Events::default();
    let n = ac.pos.len();
    for step in 0..substeps {
        let active: Vec<usize> = (0..n).filter(|&i| ac.active[i]).collect();

        // 1. Aircraft motion from one snapshot.
        let mut updates = Vec::with_capacity(active.len());
        for &i in &active {
            let a = shape_acceleration(ac.vel[i], ac.acc[i], ac.cmd[i], ac.limits[i], dt)
                .map_err(|e| e.to_string())?;
            let (p, v) = integrate_motion(ac.pos[i], ac.vel[i], a, dt);
            updates.push((i, p, v, a));
        }
        for (i, p, v, a) in updates {
            ac.pos[i] = p;
            ac.vel[i] = v;
            ac.acc[i] = a;
        }

        // 2. Landing (D-29).
        let mut active = active;
        if landing {
            for &i in &active {
                if ac.doomed[i] {
                    continue;
                }
                if let Some(c) = ac.arrival[i] {
                    let p = ac.pos[i];
                    let r = 2.0 * ac.radius[i];
                    let d = p - c.destination;
                    if (p - c.origin).dot(c.direction) >= c.length || (r > 0.0 && d.dot(d) <= r * r)
                    {
                        ac.active[i] = false;
                        events.landed.push((step, i));
                    }
                }
            }
            active.retain(|&i| ac.active[i]);
        }

        // 3. Overlaps (FR-W5, detect only), then contacts.
        if detect_overlaps {
            for (i, j, clearance) in overlaps(&active, &ac.pos, &ac.radius) {
                events.overlaps.push((step, i, j, clearance));
            }
        }
        let now = contacts(&active, &ac.pos, &ac.radius);
        for (&(i, j), &clearance) in &now {
            if !touching.contains(&(i, j)) {
                events.onsets.push((step, i, j, clearance));
                ac.doomed[i] = true;
                ac.doomed[j] = true;
            }
        }
        *touching = now.keys().copied().collect();

        // 4. References of each lane (sequential coupling: they see aircraft at t + h).
        let ac_radius: Vec<f64> = ac.radius.clone();
        let mut new_states: Vec<(usize, V3, V3)> = Vec::new();
        for (l, lane) in lanes.iter().enumerate() {
            let obstacles: Vec<usize> = active
                .iter()
                .copied()
                .filter(|&i| !members[l].contains(&i) && lane.occupies(ac.pos[i], ac.radius[i]))
                .collect();
            let bodies = Bodies {
                ref_pos: &refs.pos,
                ref_vel: &refs.vel,
                ref_par: &refs.par,
                ac_pos: &ac.pos,
                ac_vel: &ac.vel,
                ac_radius: &ac_radius,
            };
            if let Some(perm) = order(lane, &refs.lanes[l], &bodies) {
                let sorted: Vec<usize> = perm.iter().map(|&k| refs.lanes[l][k]).collect();
                refs.lanes[l] = sorted;
                refs.reordered.insert(l);
            }
            let bodies = Bodies {
                ref_pos: &refs.pos,
                ref_vel: &refs.vel,
                ref_par: &refs.par,
                ac_pos: &ac.pos,
                ac_vel: &ac.vel,
                ac_radius: &ac_radius,
            };
            let (states, found) =
                next_states(lane, &refs.lanes[l], &obstacles, dt, ballistic, &bodies);
            for (&r, (p, v)) in refs.lanes[l].iter().zip(states) {
                new_states.push((r, p, v));
            }
            events
                .intrusions
                .extend(found.into_iter().map(|x| (step, x)));
        }
        // Each lane commits its own references before the next lane reads them in Python;
        // lanes do not share references, so committing after the loop is the same.
        for (r, p, v) in new_states {
            refs.pos[r] = p;
            refs.vel[r] = v;
        }
        for (l, lane) in lanes.iter().enumerate() {
            let (done, keep): (Vec<usize>, Vec<usize>) = refs.lanes[l]
                .iter()
                .partition(|&&r| lane.longitudinal(refs.pos[r]) >= lane.length);
            for r in done {
                refs.pos[r] = lane.destiny;
                refs.vel[r] = lane.direction.scale(lane.min_speed);
                refs.arrived.push((r, l));
            }
            refs.lanes[l] = keep;
        }
    }
    Ok(events)
}

/// One physics step of a list of aircraft from one snapshot (`aircraft_motion.advance`).
pub fn advance_aircraft(ac: &mut Aircraft, dt: f64) -> Result<(), String> {
    let mut updates = Vec::with_capacity(ac.pos.len());
    for i in 0..ac.pos.len() {
        let a = shape_acceleration(ac.vel[i], ac.acc[i], ac.cmd[i], ac.limits[i], dt)
            .map_err(|e| e.to_string())?;
        let (p, v) = integrate_motion(ac.pos[i], ac.vel[i], a, dt);
        updates.push((p, v, a));
    }
    for (i, (p, v, a)) in updates.into_iter().enumerate() {
        ac.pos[i] = p;
        ac.vel[i] = v;
        ac.acc[i] = a;
    }
    Ok(())
}

/// Result of one step of one lane (`reference_motion.advance`).
pub struct LaneStep {
    /// New formation order of the in-transit references, as indices into the input.
    pub order: Vec<usize>,
    /// The references (input indices) that reached the lane end and move to the destination.
    pub arrived: Vec<usize>,
    pub intrusions: Vec<Intrusion>,
}

/// One physics step of the references of one lane with its obstacles.
///
/// References `0..n` of `bodies` are the in-transit references in formation order; the
/// aircraft of `bodies` are the obstacles, in the caller's order. Positions and velocities
/// of the references are written in place.
#[allow(clippy::too_many_arguments)]
pub fn advance_lane(
    lane: &Lane,
    ref_pos: &mut [V3],
    ref_vel: &mut [V3],
    ref_par: &[RefParams],
    ob_pos: &[V3],
    ob_vel: &[V3],
    ob_radius: &[f64],
    dt: f64,
    ballistic: bool,
) -> LaneStep {
    let mut refs: Vec<usize> = (0..ref_pos.len()).collect();
    let obstacles: Vec<usize> = (0..ob_pos.len()).collect();
    let bodies = Bodies {
        ref_pos,
        ref_vel,
        ref_par,
        ac_pos: ob_pos,
        ac_vel: ob_vel,
        ac_radius: ob_radius,
    };
    if let Some(perm) = order(lane, &refs, &bodies) {
        refs = perm;
    }
    let (states, intrusions) = next_states(lane, &refs, &obstacles, dt, ballistic, &bodies);
    for (&r, (p, v)) in refs.iter().zip(states) {
        ref_pos[r] = p;
        ref_vel[r] = v;
    }
    let arrived: Vec<usize> = refs
        .iter()
        .copied()
        .filter(|&r| lane.longitudinal(ref_pos[r]) >= lane.length)
        .collect();
    for &r in &arrived {
        ref_pos[r] = lane.destiny;
        ref_vel[r] = lane.direction.scale(lane.min_speed);
    }
    LaneStep {
        order: refs,
        arrived,
        intrusions,
    }
}

/// Rows of the active aircraft by cell of a uniform grid of side `reach`.
fn grid(active: &[usize], pos: &[V3], reach: f64) -> HashMap<(i64, i64, i64), Vec<usize>> {
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for &i in active {
        grid.entry(cell(pos[i], reach)).or_default().push(i);
    }
    grid
}

fn cell(p: V3, reach: f64) -> (i64, i64, i64) {
    (
        (p.0 / reach).floor() as i64,
        (p.1 / reach).floor() as i64,
        (p.2 / reach).floor() as i64,
    )
}

/// Pairs (i, j) of active aircraft, i < j, whose surface clearance
/// `|p_i - p_j| - r_i - r_j` is at most zero (`Simulation._record_overlaps`, FR-W5),
/// sorted by row.
fn overlaps(active: &[usize], pos: &[V3], radius: &[f64]) -> Vec<(usize, usize, f64)> {
    let mut out = Vec::new();
    if active.len() < 2 {
        return out;
    }
    let reach = 2.0 * active.iter().map(|&i| radius[i]).fold(0.0_f64, f64::max);
    if reach <= 0.0 {
        return out;
    }
    let cells = grid(active, pos, reach);
    for &i in active {
        let (cx, cy, cz) = cell(pos[i], reach);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(list) = cells.get(&(cx + dx, cy + dy, cz + dz)) else {
                        continue;
                    };
                    for &j in list {
                        if j <= i {
                            continue;
                        }
                        let gap = pos[i] - pos[j];
                        let clearance = gap.dot(gap).sqrt() - radius[i] - radius[j];
                        if clearance <= 0.0 {
                            out.push((i, j, clearance));
                        }
                    }
                }
            }
        }
    }
    out.sort_by_key(|&(i, j, _)| (i, j));
    out
}

/// Pairs of active aircraft whose bodies touch (clearance below zero), with the clearance.
fn contacts(active: &[usize], pos: &[V3], radius: &[f64]) -> HashMap<(usize, usize), f64> {
    let mut out = HashMap::new();
    if active.len() < 2 {
        return out;
    }
    let reach = 2.0 * active.iter().map(|&i| radius[i]).fold(0.0_f64, f64::max);
    if reach <= 0.0 {
        return out;
    }
    let cell = |p: V3| {
        (
            (p.0 / reach).floor() as i64,
            (p.1 / reach).floor() as i64,
            (p.2 / reach).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for &i in active {
        grid.entry(cell(pos[i])).or_default().push(i);
    }
    for &i in active {
        let (cx, cy, cz) = cell(pos[i]);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(list) = grid.get(&(cx + dx, cy + dy, cz + dz)) else {
                        continue;
                    };
                    for &j in list {
                        if j <= i {
                            continue;
                        }
                        let gap = pos[i] - pos[j];
                        let reach_ij = radius[i] + radius[j];
                        let distance_sq = gap.dot(gap);
                        if distance_sq >= reach_ij * reach_ij {
                            continue;
                        }
                        out.insert((i, j), distance_sq.sqrt() - reach_ij);
                    }
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_overlaps_equal_all_pairs() {
        let mut seed: u64 = 11;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 11) as f64) / ((1u64 << 53) as f64)
        };
        let mut pos: Vec<V3> = (0..400)
            .map(|_| V3(rnd() * 200.0 - 100.0, rnd() * 200.0 - 100.0, rnd() * 10.0))
            .collect();
        // Two bodies exactly in touch (clearance 0) are an overlap and not a contact.
        pos[0] = V3(500.0, 0.0, 0.0);
        pos[1] = V3(504.0, 0.0, 0.0);
        let radius: Vec<f64> = (0..400)
            .map(|k| {
                if k < 2 {
                    2.0
                } else if k % 3 == 0 {
                    3.0
                } else {
                    2.08
                }
            })
            .collect();
        let active: Vec<usize> = (0..400).collect();
        let got = overlaps(&active, &pos, &radius);
        let mut brute = Vec::new();
        for i in 0..400 {
            for j in i + 1..400 {
                let g = pos[i] - pos[j];
                let c = g.dot(g).sqrt() - radius[i] - radius[j];
                if c <= 0.0 {
                    brute.push((i, j, c));
                }
            }
        }
        assert_eq!(got.len(), brute.len());
        for (a, b) in got.iter().zip(&brute) {
            assert_eq!((a.0, a.1), (b.0, b.1));
            assert_eq!(a.2.to_bits(), b.2.to_bits());
        }
        assert!(got.contains(&(0, 1, 0.0)));
        assert!(!contacts(&active, &pos, &radius).contains_key(&(0, 1)));
    }

    #[test]
    fn grid_contacts_equal_all_pairs() {
        let mut seed: u64 = 7;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 11) as f64) / ((1u64 << 53) as f64)
        };
        let pos: Vec<V3> = (0..400)
            .map(|_| V3(rnd() * 200.0 - 100.0, rnd() * 200.0 - 100.0, rnd() * 10.0))
            .collect();
        let radius: Vec<f64> = (0..400)
            .map(|k| if k % 3 == 0 { 3.0 } else { 2.08 })
            .collect();
        let active: Vec<usize> = (0..400).collect();
        let got = contacts(&active, &pos, &radius);
        let mut brute = 0;
        for i in 0..400 {
            for j in i + 1..400 {
                let g = pos[i] - pos[j];
                if g.dot(g) < (radius[i] + radius[j]).powi(2) {
                    brute += 1;
                    assert!(got.contains_key(&(i, j)));
                }
            }
        }
        assert_eq!(got.len(), brute);
        assert!(brute > 0);
    }
}
