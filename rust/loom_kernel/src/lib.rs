//! The physics engine of Loom (item SP, D-31; the only engine since D-33).
//!
//! `lib.rs` only translates between NumPy arrays and the plain Rust types of
//! `dynamics`, `lane` and `step`. The Python side (`loom.simulation.kernel`)
//! gathers the state of a simulation into arrays, calls `advance_interval`
//! once per decision interval, and writes the results back. The node functions
//! `aircraft_motion.advance` and `reference_motion.advance` call `advance_aircraft`
//! and `advance_lane`.

pub mod dynamics;
pub mod lane;
pub mod step;
pub mod vec3;

#[cfg(feature = "python")]
mod python {
    use std::collections::HashSet;

    use numpy::{PyReadonlyArray1, PyReadonlyArray2, PyReadwriteArray1, PyReadwriteArray2};
    use pyo3::exceptions::PyRuntimeError;
    use pyo3::prelude::*;
    use pyo3::types::PyDict;

    use crate::dynamics::Limits;
    use crate::lane::{Lane, Object, RefParams};
    use crate::step::{self, Aircraft, Arrival, References};
    use crate::vec3::V3;

    fn rows(a: &numpy::ndarray::ArrayView2<f64>) -> Vec<V3> {
        a.rows().into_iter().map(|r| V3(r[0], r[1], r[2])).collect()
    }

    fn write_rows(dst: &mut numpy::ndarray::ArrayViewMut2<f64>, src: &[V3]) {
        for (mut row, v) in dst.rows_mut().into_iter().zip(src) {
            row[0] = v.0;
            row[1] = v.1;
            row[2] = v.2;
        }
    }

    fn limits(par: &numpy::ndarray::ArrayView2<f64>) -> (Vec<f64>, Vec<Limits>) {
        (
            par.column(0).to_vec(),
            par.rows()
                .into_iter()
                .map(|r| Limits {
                    v_max: r[1],
                    a_max: r[2],
                    j_max: r[3],
                })
                .collect(),
        )
    }

    fn lane_of(r: &numpy::ndarray::ArrayView1<f64>) -> Lane {
        Lane {
            origin: V3(r[0], r[1], r[2]),
            direction: V3(r[3], r[4], r[5]),
            destiny: V3(r[6], r[7], r[8]),
            length: r[9],
            width: r[10],
            min_speed: r[11],
            operating_speed: r[12],
        }
    }

    fn ref_params(rp: &numpy::ndarray::ArrayView2<f64>) -> Vec<RefParams> {
        rp.rows()
            .into_iter()
            .map(|r| RefParams {
                v_max: r[0],
                a_max: r[1],
                b_max: r[2],
                t_react: r[3],
                radius: r[4],
            })
            .collect()
    }

    /// The applied acceleration for one aircraft (`dynamics.shape_acceleration`).
    /// `limits` holds (v_max, a_max, j_max).
    #[pyfunction]
    fn shape_acceleration(
        velocity: [f64; 3],
        acceleration: [f64; 3],
        command: [f64; 3],
        limits: [f64; 3],
        dt: f64,
    ) -> PyResult<[f64; 3]> {
        let a = crate::dynamics::shape_acceleration(
            V3::from_slice(&velocity),
            V3::from_slice(&acceleration),
            V3::from_slice(&command),
            Limits {
                v_max: limits[0],
                a_max: limits[1],
                j_max: limits[2],
            },
            dt,
        )
        .map_err(PyRuntimeError::new_err)?;
        Ok([a.0, a.1, a.2])
    }

    /// One physics step of a list of aircraft from one snapshot (`aircraft_motion.advance`).
    /// `pos`, `vel`, `acc` (n x 3) are written in place; `cmd` (n x 3); `par` (n x 4:
    /// radius, v_max, a_max, j_max).
    #[pyfunction]
    fn advance_aircraft<'py>(
        mut pos: PyReadwriteArray2<'py, f64>,
        mut vel: PyReadwriteArray2<'py, f64>,
        mut acc: PyReadwriteArray2<'py, f64>,
        cmd: PyReadonlyArray2<'py, f64>,
        par: PyReadonlyArray2<'py, f64>,
        dt: f64,
    ) -> PyResult<()> {
        let (radius, lims) = limits(&par.as_array());
        let n = radius.len();
        let mut ac = Aircraft {
            pos: rows(&pos.as_array()),
            vel: rows(&vel.as_array()),
            acc: rows(&acc.as_array()),
            cmd: rows(&cmd.as_array()),
            radius,
            limits: lims,
            active: vec![true; n],
            doomed: vec![false; n],
            arrival: vec![None; n],
        };
        step::advance_aircraft(&mut ac, dt).map_err(PyRuntimeError::new_err)?;
        write_rows(&mut pos.as_array_mut(), &ac.pos);
        write_rows(&mut vel.as_array_mut(), &ac.vel);
        write_rows(&mut acc.as_array_mut(), &ac.acc);
        Ok(())
    }

    /// One physics step of the references of one lane (`reference_motion.advance`).
    /// `lane` (13 values, as `lane_par` of `advance_interval`); `ref_pos`, `ref_vel` (n x 3,
    /// the in-transit references in formation order, written in place); `ref_par` (n x 5);
    /// obstacles `ob_pos`, `ob_vel` (m x 3), `ob_radius` (m). Returns the new order, the
    /// arrived references and the intrusions (reference, is_aircraft, leader, gap, floor).
    #[pyfunction]
    #[allow(clippy::too_many_arguments)]
    fn advance_lane<'py>(
        py: Python<'py>,
        lane: PyReadonlyArray1<'py, f64>,
        mut ref_pos: PyReadwriteArray2<'py, f64>,
        mut ref_vel: PyReadwriteArray2<'py, f64>,
        ref_par: PyReadonlyArray2<'py, f64>,
        ob_pos: PyReadonlyArray2<'py, f64>,
        ob_vel: PyReadonlyArray2<'py, f64>,
        ob_radius: PyReadonlyArray1<'py, f64>,
        dt: f64,
        ballistic: bool,
    ) -> PyResult<Bound<'py, PyDict>> {
        let lane = lane_of(&lane.as_array());
        let mut pos = rows(&ref_pos.as_array());
        let mut vel = rows(&ref_vel.as_array());
        let par = ref_params(&ref_par.as_array());
        let result = step::advance_lane(
            &lane,
            &mut pos,
            &mut vel,
            &par,
            &rows(&ob_pos.as_array()),
            &rows(&ob_vel.as_array()),
            &ob_radius.as_array().to_vec(),
            dt,
            ballistic,
        );
        write_rows(&mut ref_pos.as_array_mut(), &pos);
        write_rows(&mut ref_vel.as_array_mut(), &vel);
        let out = PyDict::new(py);
        out.set_item("order", result.order)?;
        out.set_item("arrived", result.arrived)?;
        let intrusions: Vec<(usize, bool, usize, f64, f64)> = result
            .intrusions
            .iter()
            .map(|x| match x.leader {
                Object::Reference(k) => (x.reference, false, k, x.gap, x.floor),
                Object::Aircraft(k) => (x.reference, true, k, x.gap, x.floor),
            })
            .collect();
        out.set_item("intrusions", intrusions)?;
        Ok(out)
    }

    /// One decision interval of physics. Arrays are written in place; events are returned.
    ///
    /// Aircraft (n rows, the active set in registry order): `ac_pos`, `ac_vel`, `ac_acc`
    /// (n x 3, read and written), `ac_cmd` (n x 3), `ac_par` (n x 4: radius, v_max, a_max,
    /// j_max), `ac_active` and `ac_doomed` (n, read and written), `ac_arrival` (n x 11:
    /// has_mission, origin, direction, length, destination of the corridor).
    /// Lanes (m rows): `lane_par` (m x 13: origin, direction, destiny, length, width,
    /// min_speed, operating_speed), `lane_refs` (m + 1 offsets into `ref_order`),
    /// `ref_order` (in-transit references in formation order), `lane_members` (m + 1
    /// offsets into `member_ids`), `member_ids` (aircraft rows of each formation).
    /// References (r rows): `ref_pos`, `ref_vel` (r x 3, read and written), `ref_par`
    /// (r x 5: v_max, a_max, b_max, t_react, radius). `touching`: pairs in contact (k x 2).
    /// `detect_overlaps`: also return every overlapping pair at every step (FR-W5).
    #[pyfunction]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (substeps, dt, ballistic, landing, ac_pos, ac_vel, ac_acc, ac_cmd, ac_par, ac_active, ac_doomed, ac_arrival, lane_par, lane_refs, ref_order, lane_members, member_ids, ref_pos, ref_vel, ref_par, touching, detect_overlaps=false))]
    fn advance_interval<'py>(
        py: Python<'py>,
        substeps: usize,
        dt: f64,
        ballistic: bool,
        landing: bool,
        mut ac_pos: PyReadwriteArray2<'py, f64>,
        mut ac_vel: PyReadwriteArray2<'py, f64>,
        mut ac_acc: PyReadwriteArray2<'py, f64>,
        ac_cmd: PyReadonlyArray2<'py, f64>,
        ac_par: PyReadonlyArray2<'py, f64>,
        mut ac_active: PyReadwriteArray1<'py, bool>,
        mut ac_doomed: PyReadwriteArray1<'py, bool>,
        ac_arrival: PyReadonlyArray2<'py, f64>,
        lane_par: PyReadonlyArray2<'py, f64>,
        lane_refs: PyReadonlyArray1<'py, i64>,
        ref_order: PyReadonlyArray1<'py, i64>,
        lane_members: PyReadonlyArray1<'py, i64>,
        member_ids: PyReadonlyArray1<'py, i64>,
        mut ref_pos: PyReadwriteArray2<'py, f64>,
        mut ref_vel: PyReadwriteArray2<'py, f64>,
        ref_par: PyReadonlyArray2<'py, f64>,
        touching: PyReadonlyArray2<'py, i64>,
        detect_overlaps: bool,
    ) -> PyResult<Bound<'py, PyDict>> {
        let par = ac_par.as_array();
        let arr = ac_arrival.as_array();
        let mut ac = Aircraft {
            pos: rows(&ac_pos.as_array()),
            vel: rows(&ac_vel.as_array()),
            acc: rows(&ac_acc.as_array()),
            cmd: rows(&ac_cmd.as_array()),
            radius: par.column(0).to_vec(),
            limits: par
                .rows()
                .into_iter()
                .map(|r| Limits {
                    v_max: r[1],
                    a_max: r[2],
                    j_max: r[3],
                })
                .collect(),
            active: ac_active.as_array().to_vec(),
            doomed: ac_doomed.as_array().to_vec(),
            arrival: arr
                .rows()
                .into_iter()
                .map(|r| {
                    (r[0] != 0.0).then(|| Arrival {
                        origin: V3(r[1], r[2], r[3]),
                        direction: V3(r[4], r[5], r[6]),
                        length: r[7],
                        destination: V3(r[8], r[9], r[10]),
                    })
                })
                .collect(),
        };
        let lanes: Vec<Lane> = lane_par
            .as_array()
            .rows()
            .into_iter()
            .map(|r| Lane {
                origin: V3(r[0], r[1], r[2]),
                direction: V3(r[3], r[4], r[5]),
                destiny: V3(r[6], r[7], r[8]),
                length: r[9],
                width: r[10],
                min_speed: r[11],
                operating_speed: r[12],
            })
            .collect();
        let offsets = lane_refs.as_array();
        let order = ref_order.as_array();
        let moff = lane_members.as_array();
        let mids = member_ids.as_array();
        let members: Vec<HashSet<usize>> = (0..lanes.len())
            .map(|l| {
                (moff[l]..moff[l + 1])
                    .map(|k| mids[k as usize] as usize)
                    .collect()
            })
            .collect();
        let rp = ref_par.as_array();
        let mut refs = References {
            pos: rows(&ref_pos.as_array()),
            vel: rows(&ref_vel.as_array()),
            par: rp
                .rows()
                .into_iter()
                .map(|r| RefParams {
                    v_max: r[0],
                    a_max: r[1],
                    b_max: r[2],
                    t_react: r[3],
                    radius: r[4],
                })
                .collect(),
            lanes: (0..lanes.len())
                .map(|l| {
                    (offsets[l]..offsets[l + 1])
                        .map(|k| order[k as usize] as usize)
                        .collect()
                })
                .collect(),
            arrived: Vec::new(),
            reordered: HashSet::new(),
        };
        let mut pairs: HashSet<(usize, usize)> = touching
            .as_array()
            .rows()
            .into_iter()
            .map(|r| (r[0] as usize, r[1] as usize))
            .collect();

        let events = py
            .allow_threads(|| {
                step::advance_interval(
                    substeps,
                    dt,
                    ballistic,
                    landing,
                    detect_overlaps,
                    &lanes,
                    &members,
                    &mut ac,
                    &mut refs,
                    &mut pairs,
                )
            })
            .map_err(PyRuntimeError::new_err)?;

        write_rows(&mut ac_pos.as_array_mut(), &ac.pos);
        write_rows(&mut ac_vel.as_array_mut(), &ac.vel);
        write_rows(&mut ac_acc.as_array_mut(), &ac.acc);
        for (dst, &v) in ac_active.as_array_mut().iter_mut().zip(&ac.active) {
            *dst = v;
        }
        for (dst, &v) in ac_doomed.as_array_mut().iter_mut().zip(&ac.doomed) {
            *dst = v;
        }
        write_rows(&mut ref_pos.as_array_mut(), &refs.pos);
        write_rows(&mut ref_vel.as_array_mut(), &refs.vel);

        let out = PyDict::new(py);
        out.set_item("landed", events.landed)?;
        out.set_item("onsets", events.onsets)?;
        out.set_item("overlaps", events.overlaps)?;
        let intrusions: Vec<(usize, usize, bool, usize, f64, f64)> = events
            .intrusions
            .iter()
            .map(|(s, x)| match x.leader {
                Object::Reference(k) => (*s, x.reference, false, k, x.gap, x.floor),
                Object::Aircraft(k) => (*s, x.reference, true, k, x.gap, x.floor),
            })
            .collect();
        out.set_item("intrusions", intrusions)?;
        out.set_item("arrived", refs.arrived)?;
        out.set_item("lanes", refs.lanes)?;
        let mut touching_now: Vec<(usize, usize)> = pairs.into_iter().collect();
        touching_now.sort_unstable();
        out.set_item("touching", touching_now)?;
        Ok(out)
    }

    #[pymodule]
    fn loom_kernel(m: &Bound<'_, PyModule>) -> PyResult<()> {
        m.add_function(wrap_pyfunction!(advance_interval, m)?)?;
        m.add_function(wrap_pyfunction!(advance_aircraft, m)?)?;
        m.add_function(wrap_pyfunction!(advance_lane, m)?)?;
        m.add_function(wrap_pyfunction!(shape_acceleration, m)?)?;
        Ok(())
    }
}
