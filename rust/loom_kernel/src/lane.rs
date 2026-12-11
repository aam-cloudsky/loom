//! Lane dynamics of the reference particles (IDM with floor), and obstacle occupancy.
//!
//! Port of `loom.nodes.reference_motion.lane_dynamics.LaneDynamics.advance` and
//! of `loom.simulation.obstacles.occupies`. Names follow the Python methods.
//! Range tests are written as negations (`!(a <= x && x <= b)`) as in Python, so that a
//! NaN falls outside the range there too.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::vec3::V3;

pub const INTRUSION_TOLERANCE: f64 = 1e-6;

/// Geometry and speeds of one lane.
#[derive(Clone, Copy, Debug)]
pub struct Lane {
    pub origin: V3,
    pub direction: V3,
    pub destiny: V3,
    pub length: f64,
    pub width: f64,
    pub min_speed: f64,
    pub operating_speed: f64,
}

/// Constants of a reference particle (copied from its aircraft, decision D1).
#[derive(Clone, Copy, Debug)]
pub struct RefParams {
    pub v_max: f64,
    pub a_max: f64,
    pub b_max: f64,
    pub t_react: f64,
    pub radius: f64,
}

/// A body seen by a reference: a reference of the lane or an obstacle aircraft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Object {
    Reference(usize),
    Aircraft(usize),
}

/// One floor intrusion found in a step (detect only).
#[derive(Clone, Copy, Debug)]
pub struct Intrusion {
    pub reference: usize,
    pub leader: Object,
    pub gap: f64,
    pub floor: f64,
}

/// Centre-to-centre separation needed behind a leader at `speed` (`separation.slot`).
pub fn slot(
    speed: f64,
    min_speed: f64,
    t_react: f64,
    b_max: f64,
    radius: f64,
    leader_radius: f64,
) -> f64 {
    let v = speed.max(min_speed);
    radius + leader_radius + v * t_react + v * v / (2.0 * b_max)
}

impl Lane {
    pub fn longitudinal(&self, p: V3) -> f64 {
        (p - self.origin).dot(self.direction)
    }

    pub fn point(&self, s: f64) -> V3 {
        self.origin + self.direction.scale(s)
    }

    /// `obstacles.occupies`: the body overlaps the lane region.
    pub fn occupies(&self, p: V3, radius: f64) -> bool {
        let d = p - self.origin;
        let s = d.dot(self.direction);
        if !(0.0 <= s && s <= self.length) {
            return false;
        }
        (d - self.direction.scale(s)).norm() <= self.width / 2.0 + radius
    }

    /// `_is_within_lane`: the centre lies in the lane region (no radius).
    fn is_within(&self, p: V3) -> bool {
        let d = p - self.origin;
        let s = d.dot(self.direction);
        if !(0.0 <= s && s <= self.length) {
            return false;
        }
        (d - self.direction.scale(s)).norm() <= self.width / 2.0
    }
}

/// State of the bodies a lane reads: its references and the aircraft.
pub struct Bodies<'a> {
    pub ref_pos: &'a [V3],
    pub ref_vel: &'a [V3],
    pub ref_par: &'a [RefParams],
    pub ac_pos: &'a [V3],
    pub ac_vel: &'a [V3],
    pub ac_radius: &'a [f64],
}

impl Bodies<'_> {
    fn pos(&self, o: Object) -> V3 {
        match o {
            Object::Reference(i) => self.ref_pos[i],
            Object::Aircraft(i) => self.ac_pos[i],
        }
    }
    fn vel(&self, o: Object) -> V3 {
        match o {
            Object::Reference(i) => self.ref_vel[i],
            Object::Aircraft(i) => self.ac_vel[i],
        }
    }
    fn radius(&self, o: Object) -> f64 {
        match o {
            Object::Reference(i) => self.ref_par[i].radius,
            Object::Aircraft(i) => self.ac_radius[i],
        }
    }
}

/// Order of the in-transit references by progress, `None` when already ordered (`_leaders`).
pub fn order(lane: &Lane, refs: &[usize], b: &Bodies) -> Option<Vec<usize>> {
    let positions: Vec<f64> = refs
        .iter()
        .map(|&r| lane.longitudinal(b.ref_pos[r]))
        .collect();
    if positions.windows(2).all(|w| !(w[1] < w[0])) {
        return None;
    }
    let mut idx: Vec<usize> = (0..refs.len()).collect();
    idx.sort_by(|&a, &c| {
        positions[a]
            .partial_cmp(&positions[c])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    Some(idx)
}

/// Effective leader of every in-transit reference (decision F6).
fn leaders(
    lane: &Lane,
    refs: &[usize],
    obstacles: &[usize],
    ranked: &[(f64, usize)],
    b: &Bodies,
) -> Vec<Option<Object>> {
    let positions: Vec<f64> = refs
        .iter()
        .map(|&r| lane.longitudinal(b.ref_pos[r]))
        .collect();
    let within: Vec<bool> = refs.iter().map(|&r| lane.is_within(b.ref_pos[r])).collect();
    let count = refs.len();
    let mut out = Vec::with_capacity(count);
    for (index, &position) in positions.iter().enumerate() {
        let mut leader = None;
        let mut nearest = f64::INFINITY;
        let mut ahead = index + 1;
        while ahead < count && (positions[ahead] <= position || !within[ahead]) {
            ahead += 1;
        }
        if ahead < count {
            leader = Some(Object::Reference(refs[ahead]));
            nearest = positions[ahead] - position;
        }
        let first = ranked.partition_point(|&(p, _)| p <= position);
        if first < ranked.len() && ranked[first].0 - position < nearest {
            leader = Some(Object::Aircraft(obstacles[ranked[first].1]));
        }
        out.push(leader);
    }
    out
}

fn reference_speed(p: &RefParams, lane: &Lane, position: f64) -> f64 {
    let acceleration_speed = (lane.min_speed * lane.min_speed + 2.0 * p.a_max * position).sqrt();
    let remaining = (lane.length - position).max(0.0);
    let braking_speed = (lane.min_speed * lane.min_speed + 2.0 * p.b_max * remaining).sqrt();
    // Python: min(acceleration_speed, v_max, operating_speed, braking_speed) with NaN kept first.
    let mut m = acceleration_speed;
    for v in [p.v_max, lane.operating_speed, braking_speed] {
        if v < m {
            m = v;
        }
    }
    m
}

fn clip(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

fn idm_acceleration(
    p: &RefParams,
    leader: Option<Object>,
    lane: &Lane,
    speed: f64,
    vref: f64,
    position: f64,
    b: &Bodies,
) -> f64 {
    let mut interaction = 0.0;
    if let Some(l) = leader {
        let gap = lane.longitudinal(b.pos(l)) - position;
        let leader_speed = b.vel(l).dot(lane.direction);
        let closing = speed - leader_speed;
        let separation = slot(
            speed,
            lane.min_speed,
            p.t_react,
            p.b_max,
            p.radius,
            b.radius(l),
        );
        let closing_distance = (speed * closing / (2.0 * (p.a_max * p.b_max).sqrt())).max(0.0);
        interaction = ((separation + closing_distance) / gap).powf(2.0);
    }
    let acceleration = p.a_max * (1.0 - (speed / vref).powf(4.0) - interaction);
    clip(acceleration, -p.b_max, p.a_max)
}

fn floor_position(p: &RefParams, lane: &Lane, leader: Object, b: &Bodies) -> f64 {
    lane.longitudinal(b.pos(leader))
        - slot(
            0.0,
            lane.min_speed,
            p.t_react,
            p.b_max,
            p.radius,
            b.radius(leader),
        )
}

#[allow(clippy::too_many_arguments)]
fn limit_to_stop_at_floor(
    p: &RefParams,
    lane: &Lane,
    leader: Object,
    position: f64,
    speed: f64,
    acceleration: f64,
    dt: f64,
    ballistic: bool,
    b: &Bodies,
) -> f64 {
    let room = (floor_position(p, lane, leader, b) - position).max(0.0);
    let leader_speed = b.vel(leader).dot(lane.direction).max(0.0);
    let bm = p.b_max;
    let stop_speed = if !ballistic {
        leader_speed + bm * (-1.5 * dt + (2.25 * dt * dt + 2.0 * room / bm).sqrt())
    } else {
        let usable = (room - 0.5 * speed * dt).max(0.0);
        leader_speed + bm * (-dt + (dt * dt + 2.0 * usable / bm).sqrt())
    };
    acceleration.min((stop_speed - speed) / dt).max(-p.b_max)
}

/// Next state of every in-transit reference of a lane, and the floor intrusions of the step.
///
/// `refs` are the in-transit references in formation order; `obstacles` are the indices of
/// the aircraft that occupy the lane without belonging to it, in the order of the active set.
pub fn next_states(
    lane: &Lane,
    refs: &[usize],
    obstacles: &[usize],
    dt: f64,
    ballistic: bool,
    b: &Bodies,
) -> (Vec<(V3, V3)>, Vec<Intrusion>) {
    let mut ranked: Vec<(f64, usize)> = obstacles
        .iter()
        .enumerate()
        .map(|(k, &a)| (lane.longitudinal(b.ac_pos[a]), k))
        .collect();
    ranked.sort_by(|x, y| {
        x.0.partial_cmp(&y.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(x.1.cmp(&y.1))
    });
    let leads = leaders(lane, refs, obstacles, &ranked, b);
    let reach = obstacles
        .iter()
        .map(|&a| b.ac_radius[a])
        .fold(0.0_f64, f64::max);
    let mut states = Vec::with_capacity(refs.len());
    let mut intrusions = Vec::new();

    for (&r, &leader) in refs.iter().zip(leads.iter()) {
        let p = &b.ref_par[r];
        let position = lane.longitudinal(b.ref_pos[r]);
        let speed = b.ref_vel[r].dot(lane.direction);
        let vref = reference_speed(p, lane, position);
        let mut acceleration = idm_acceleration(p, leader, lane, speed, vref, position, b);
        if let Some(l) = leader {
            acceleration =
                limit_to_stop_at_floor(p, lane, l, position, speed, acceleration, dt, ballistic, b);
        }
        let (mut next_position, mut next_velocity) = if !ballistic {
            let next_speed = clip(speed + acceleration * dt, 0.0, p.v_max);
            (
                lane.point(position + next_speed * dt),
                lane.direction.scale(next_speed),
            )
        } else {
            let advance = if acceleration * dt >= -speed {
                speed * dt + 0.5 * acceleration * dt * dt
            } else {
                -0.5 * speed * speed / acceleration
            };
            let next_speed = clip(speed + acceleration * dt, 0.0, p.v_max);
            (
                lane.point(position + advance),
                lane.direction.scale(next_speed),
            )
        };

        if !ranked.is_empty() {
            let reached = lane.longitudinal(next_position);
            let lower = reached - p.radius - reach;
            let first = ranked.partition_point(|&(q, _)| q < lower);
            for &(q, k) in &ranked[first..] {
                let a = obstacles[k];
                let floor = slot(
                    0.0,
                    lane.min_speed,
                    p.t_react,
                    p.b_max,
                    p.radius,
                    b.ac_radius[a],
                );
                let gap = q - reached;
                if gap >= floor + 2.0 * reach {
                    break;
                }
                if leader == Some(Object::Aircraft(a)) {
                    continue;
                }
                if -(p.radius + b.ac_radius[a]) < gap && gap < floor - INTRUSION_TOLERANCE {
                    intrusions.push(Intrusion {
                        reference: r,
                        leader: Object::Aircraft(a),
                        gap,
                        floor,
                    });
                }
            }
        }

        if let Some(l) = leader {
            let floor_at = floor_position(p, lane, l, b);
            let reached = lane.longitudinal(next_position);
            if reached - floor_at > INTRUSION_TOLERANCE {
                let leader_position = lane.longitudinal(b.pos(l));
                intrusions.push(Intrusion {
                    reference: r,
                    leader: l,
                    gap: leader_position - reached,
                    floor: leader_position - floor_at,
                });
            }
            // `_respect_floor`
            if reached > floor_at {
                if position >= floor_at {
                    next_position = lane.point(position);
                    next_velocity = lane.direction.scale(0.0);
                } else {
                    let leader_speed = b.vel(l).dot(lane.direction).max(0.0);
                    let s = next_velocity.dot(lane.direction).min(leader_speed);
                    next_position = lane.point(floor_at);
                    next_velocity = lane.direction.scale(s);
                }
            }
        }
        states.push((next_position, next_velocity));
    }
    (states, intrusions)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lane() -> Lane {
        Lane {
            origin: V3::ZERO,
            direction: V3(1.0, 0.0, 0.0),
            destiny: V3(2000.0, 0.0, 0.0),
            length: 2000.0,
            width: 50.0,
            min_speed: 5.0,
            operating_speed: 15.0,
        }
    }
    const P: RefParams = RefParams {
        v_max: 20.0,
        a_max: 5.6618720173484425,
        b_max: 5.6618720173484425,
        t_react: 1.0,
        radius: 2.08,
    };

    #[test]
    fn free_reference_accelerates_towards_the_planned_speed() {
        let (rp, rv) = ([V3(100.0, 0.0, 0.0)], [V3(5.0, 0.0, 0.0)]);
        let b = Bodies {
            ref_pos: &rp,
            ref_vel: &rv,
            ref_par: &[P],
            ac_pos: &[],
            ac_vel: &[],
            ac_radius: &[],
        };
        let (s, i) = next_states(&lane(), &[0], &[], 1.0 / 60.0, false, &b);
        assert!(i.is_empty());
        assert!(s[0].1 .0 > 5.0 && s[0].0 .0 > 100.0);
    }

    #[test]
    fn follower_never_enters_the_floor_of_a_stopped_leader() {
        let l = lane();
        let rp = vec![V3(100.0, 0.0, 0.0), V3(140.0, 0.0, 0.0)];
        let rv = vec![V3(15.0, 0.0, 0.0), V3(0.0, 0.0, 0.0)];
        let mut pos = rp.clone();
        let mut vel = rv.clone();
        for _ in 0..600 {
            let b = Bodies {
                ref_pos: &pos,
                ref_vel: &vel,
                ref_par: &[P, P],
                ac_pos: &[],
                ac_vel: &[],
                ac_radius: &[],
            };
            let (s, _) = next_states(&l, &[0, 1], &[], 1.0 / 60.0, false, &b);
            pos[0] = s[0].0;
            vel[0] = s[0].1;
        }
        let floor = 140.0 - slot(0.0, 5.0, 1.0, P.b_max, P.radius, P.radius);
        assert!(pos[0].0 <= floor + 1e-9);
    }

    #[test]
    fn occupancy_counts_the_body_radius() {
        let l = lane();
        assert!(l.occupies(V3(10.0, 25.0 + 2.0, 0.0), 2.08));
        assert!(!l.occupies(V3(10.0, 25.0 + 2.1, 0.0), 2.08));
        assert!(!l.occupies(V3(-0.1, 0.0, 0.0), 2.08));
    }
}
