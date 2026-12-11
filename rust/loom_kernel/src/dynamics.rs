//! Reduced-order aircraft dynamics and kinematics.
//!
//! The held command is limited by the acceleration bound, the velocity envelope (with
//! one-step look-ahead under bounded jolt) and the jolt bound, then integrated under
//! constant acceleration. The derivation of the envelope is in the docstring of
//! `loom.nodes.aircraft_motion.dynamics`. This code was ported from the Python engine
//! (item SP, D-31), which was removed in issue #25 (D-33); names follow its functions.

use crate::vec3::{pow, V3};

const EPSILON: f64 = 1e-10;
const SPEED_TOLERANCE: f64 = 1e-9;

/// Performance limits of one aircraft.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub v_max: f64,
    pub a_max: f64,
    pub j_max: f64,
}

/// The applied acceleration, or an error when the velocity limit cannot hold.
pub fn shape_acceleration(
    velocity: V3,
    acceleration: V3,
    command: V3,
    lim: Limits,
    dt: f64,
) -> Result<V3, &'static str> {
    let target = limit_magnitude(command, lim.a_max);
    let target = limit_velocity_envelope(velocity, target, lim, dt);
    let change = limit_magnitude(target - acceleration, lim.j_max * dt);
    let feasible = acceleration + change;
    let feasible = prioritize_tangential_limit(velocity, acceleration, feasible, lim, dt);
    let next_speed = (velocity + feasible.scale(dt)).norm();
    if next_speed > lim.v_max * (1.0 + SPEED_TOLERANCE) {
        return Err("Aircraft dynamics reached an infeasible state: the velocity limit cannot be satisfied without violating the current acceleration or jolt constraints");
    }
    Ok(feasible)
}

fn limit_velocity_envelope(velocity: V3, acceleration: V3, lim: Limits, dt: f64) -> V3 {
    let speed = velocity.norm();
    if speed == 0.0 {
        return acceleration;
    }
    let direction = velocity / speed;
    let tangential = acceleration.dot(direction);
    let perpendicular = acceleration - direction.scale(tangential);
    let limited = tangential.min(maximum_tangential_acceleration(
        speed,
        perpendicular.norm(),
        lim,
        dt,
    ));
    perpendicular + direction.scale(limited)
}

/// Admissible tangential acceleration: look-ahead under the effective jolt and exact next-step speed.
pub fn maximum_tangential_acceleration(
    speed: f64,
    perpendicular: f64,
    lim: Limits,
    dt: f64,
) -> f64 {
    let remaining = (lim.v_max - speed).max(0.0);
    let effective_jolt = (lim.j_max - pow(perpendicular, 2.0) / speed).max(0.5 * lim.j_max);
    let look_ahead =
        effective_jolt * (-dt + (pow(dt, 2.0) + 2.0 * remaining / effective_jolt).sqrt());
    let pd = perpendicular * dt;
    let next_step = ((pow(lim.v_max, 2.0) - pow(pd, 2.0)).max(0.0).sqrt() - speed) / dt;
    look_ahead.min(next_step)
}

fn prioritize_tangential_limit(
    velocity: V3,
    previous: V3,
    mut acceleration: V3,
    lim: Limits,
    dt: f64,
) -> V3 {
    let speed = velocity.norm();
    if speed == 0.0 {
        return acceleration;
    }
    let direction = velocity / speed;
    let budget = lim.j_max * dt;
    let previous_tangential = previous.dot(direction);
    let previous_perpendicular = previous - direction.scale(previous_tangential);
    for _ in 0..3 {
        let tangential = acceleration.dot(direction);
        let perpendicular = acceleration - direction.scale(tangential);
        let maximum = maximum_tangential_acceleration(speed, perpendicular.norm(), lim, dt);
        if tangential <= maximum + EPSILON {
            return acceleration;
        }
        let new_tangential = maximum.max(previous_tangential - budget);
        let change = new_tangential - previous_tangential;
        let perpendicular_budget = (pow(budget, 2.0) - pow(change, 2.0)).max(0.0).sqrt();
        let perpendicular_change =
            limit_magnitude(perpendicular - previous_perpendicular, perpendicular_budget);
        acceleration =
            previous_perpendicular + perpendicular_change + direction.scale(new_tangential);
    }
    acceleration
}

fn limit_magnitude(vector: V3, maximum: f64) -> V3 {
    let magnitude = vector.norm();
    if magnitude <= maximum || magnitude == 0.0 {
        return vector;
    }
    vector.scale(maximum / magnitude)
}

/// Constant-acceleration integration: (position, velocity) after dt.
pub fn integrate_motion(position: V3, velocity: V3, acceleration: V3, dt: f64) -> (V3, V3) {
    let new_velocity = velocity + acceleration.scale(dt);
    let new_position = position + velocity.scale(dt) + acceleration.scale(0.5).scale(pow(dt, 2.0));
    (new_position, new_velocity)
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIM: Limits = Limits {
        v_max: 20.0,
        a_max: 5.6618720173484425,
        j_max: 20.0,
    };

    #[test]
    fn command_is_limited_to_a_max() {
        let a = shape_acceleration(
            V3(5.0, 0.0, 0.0),
            V3(5.0, 0.0, 0.0),
            V3(100.0, 0.0, 0.0),
            LIM,
            1.0 / 60.0,
        )
        .unwrap();
        assert!(a.norm() <= LIM.a_max + 1e-12);
    }

    #[test]
    fn jolt_bounds_the_change() {
        let dt = 1.0 / 60.0;
        let a =
            shape_acceleration(V3(5.0, 0.0, 0.0), V3::ZERO, V3(5.0, 0.0, 0.0), LIM, dt).unwrap();
        assert!((a.norm() - LIM.j_max * dt).abs() < 1e-12);
    }

    #[test]
    fn speed_never_exceeds_v_max_under_full_thrust() {
        let dt = 1.0 / 60.0;
        let (mut p, mut v, mut a) = (V3::ZERO, V3(1.0, 0.0, 0.0), V3::ZERO);
        for _ in 0..2000 {
            a = shape_acceleration(v, a, V3(10.0, 3.0, 0.0), LIM, dt).unwrap();
            (p, v) = integrate_motion(p, v, a, dt);
            assert!(v.norm() <= LIM.v_max * (1.0 + 1e-9));
        }
        assert!(p.0 > 0.0);
    }

    #[test]
    fn integration_matches_the_closed_form() {
        let (p, v) = integrate_motion(V3(1.0, 0.0, 0.0), V3(2.0, 0.0, 0.0), V3(4.0, 0.0, 0.0), 0.5);
        assert_eq!(p, V3(1.0 + 1.0 + 0.5, 0.0, 0.0));
        assert_eq!(v, V3(4.0, 0.0, 0.0));
    }
}
