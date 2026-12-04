//! Cinemática directa, Jacobiano geométrico y cinemática inversa numérica.
//!
//! Convención: Denavit–Hartenberg clásica.
//! `A_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i)`
//! con `theta_i = q_i + theta_offset_i`.
//! Unidades: milímetros y radianes.

use std::time::Instant;

use nalgebra::{Matrix3, Matrix4, Rotation3, SMatrix, SVector, UnitQuaternion, Vector3};

use crate::robot::{DhRow, Robot, N};

pub type Mat4 = Matrix4<f64>;
pub type Mat3 = Matrix3<f64>;
pub type Mat6 = SMatrix<f64, 6, 6>;
pub type Vec6 = SVector<f64, 6>;

pub const TRACE_MAX: usize = 64;

#[derive(Clone, Copy, Debug)]
pub struct FkResult {
    /// `frames[0]` es la base y `frames[6]` el efector final.
    pub frames: [Mat4; N + 1],
    pub end: Mat4,
}

#[derive(Clone, Copy, Debug)]
pub struct IkOptions {
    pub max_iters: usize,
    pub pos_tol: f64,
    pub ori_tol: f64,
    pub damping: f64,
    pub max_step: f64,
    pub ori_weight: f64,
}

impl Default for IkOptions {
    fn default() -> Self {
        Self {
            max_iters: 48,
            pos_tol: 0.05,
            ori_tol: 0.001,
            damping: 20.0,
            max_step: 0.55,
            ori_weight: 250.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct IkResult {
    pub q: [f64; N],
    pub iterations: usize,
    pub converged: bool,
    pub pos_error: f64,
    pub ori_error: f64,
    /// Norma ponderada usada por el solver (mm).
    pub error_norm: f64,
    pub trace: [f64; TRACE_MAX],
    pub trace_len: usize,
    pub elapsed_us: f64,
}

#[derive(Clone, Copy)]
struct Eval {
    fk: FkResult,
    weighted: Vec6,
    pos_error: f64,
    ori_error: f64,
    norm: f64,
    converged: bool,
}

/// Matriz de transformación de un eslabón DH.
pub fn dh_transform(row: &DhRow, theta: f64) -> Mat4 {
    let (st, ct) = theta.sin_cos();
    let (sa, ca) = row.alpha.sin_cos();
    let (d, a) = (row.d, row.a);

    Mat4::new(
        ct,
        -st * ca,
        st * sa,
        a * ct,
        st,
        ct * ca,
        -ct * sa,
        a * st,
        0.0,
        sa,
        ca,
        d,
        0.0,
        0.0,
        0.0,
        1.0,
    )
}

pub fn forward(robot: &Robot, q: &[f64; N]) -> FkResult {
    let mut frames = [Mat4::identity(); N + 1];
    for i in 0..N {
        let theta = q[i] + robot.dh[i].theta_offset;
        frames[i + 1] = frames[i] * dh_transform(&robot.dh[i], theta);
    }
    FkResult {
        frames,
        end: frames[N],
    }
}

fn rotation(m: &Mat4) -> Mat3 {
    m.fixed_view::<3, 3>(0, 0).into_owned()
}

fn translation(m: &Mat4) -> Vector3<f64> {
    Vector3::new(m[(0, 3)], m[(1, 3)], m[(2, 3)])
}

/// Jacobiano geométrico 6×6 del efector final, en el marco del mundo.
/// Filas 0..3: velocidad lineal (mm/rad); filas 3..6: velocidad angular (rad/rad).
pub fn geometric_jacobian(fk: &FkResult) -> Mat6 {
    let p_end = translation(&fk.end);
    let mut j = Mat6::zeros();

    for i in 0..N {
        let z = rotation(&fk.frames[i]) * Vector3::z();
        let origin = translation(&fk.frames[i]);
        let linear = z.cross(&(p_end - origin));

        j[(0, i)] = linear.x;
        j[(1, i)] = linear.y;
        j[(2, i)] = linear.z;
        j[(3, i)] = z.x;
        j[(4, i)] = z.y;
        j[(5, i)] = z.z;
    }

    j
}

/// Rotación a partir de ángulos roll-pitch-yaw: `Rz(yaw) * Ry(pitch) * Rx(roll)`.
pub fn rpy_to_matrix(rpy: [f64; 3]) -> Mat3 {
    let (sr, cr) = rpy[0].sin_cos();
    let (sp, cp) = rpy[1].sin_cos();
    let (sy, cy) = rpy[2].sin_cos();

    let rx = Mat3::new(1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr);
    let ry = Mat3::new(cp, 0.0, sp, 0.0, 1.0, 0.0, -sp, 0.0, cp);
    let rz = Mat3::new(cy, -sy, 0.0, sy, cy, 0.0, 0.0, 0.0, 1.0);
    rz * ry * rx
}

/// Extrae roll-pitch-yaw (ZYX) de una matriz de rotación.
pub fn matrix_to_rpy(r: &Mat3) -> [f64; 3] {
    let sp = (-r[(2, 0)]).clamp(-1.0, 1.0);
    let pitch = sp.asin();

    if pitch.cos().abs() > 1e-8 {
        [
            r[(2, 1)].atan2(r[(2, 2)]),
            pitch,
            r[(1, 0)].atan2(r[(0, 0)]),
        ]
    } else {
        // Configuración singular (gimbal lock).
        [0.0, pitch, (-r[(0, 1)]).atan2(r[(1, 1)])]
    }
}

pub fn matrix_from_rpy(pos: [f64; 3], rpy: [f64; 3]) -> Mat4 {
    let mut t = Mat4::identity();
    t.fixed_view_mut::<3, 3>(0, 0)
        .copy_from(&rpy_to_matrix(rpy));
    t[(0, 3)] = pos[0];
    t[(1, 3)] = pos[1];
    t[(2, 3)] = pos[2];
    t
}

fn rotation_vector(r: &Mat3) -> Vector3<f64> {
    let rot = Rotation3::from_matrix_unchecked(*r);
    let mut q = UnitQuaternion::from_rotation_matrix(&rot);
    if q.w < 0.0 {
        q = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(-q.w, -q.i, -q.j, -q.k));
    }
    q.scaled_axis()
}

fn evaluate(robot: &Robot, target: &Mat4, q: &[f64; N], opts: &IkOptions) -> Eval {
    let fk = forward(robot, q);
    let target_p = translation(target);
    let current_p = translation(&fk.end);
    let dp = target_p - current_p;
    let r_err = rotation(target) * rotation(&fk.end).transpose();
    let rotvec = rotation_vector(&r_err);

    let pos_error = dp.norm();
    let ori_error = rotvec.norm();

    let mut weighted = Vec6::zeros();
    weighted.fixed_rows_mut::<3>(0).copy_from(&dp);
    weighted
        .fixed_rows_mut::<3>(3)
        .copy_from(&(rotvec * opts.ori_weight));

    let norm = weighted.norm();
    let converged = pos_error <= opts.pos_tol && ori_error <= opts.ori_tol;

    Eval {
        fk,
        weighted,
        pos_error,
        ori_error,
        norm,
        converged,
    }
}

/// Resuelve cinemática inversa mediante mínimos cuadrados amortiguados (DLS)
/// con búsqueda de línea y límites articulares.
pub fn solve_ik(robot: &Robot, target: &Mat4, seed: &[f64; N], opts: IkOptions) -> IkResult {
    let start = Instant::now();
    let mut q = *seed;
    robot.clamp_q(&mut q);

    let mut trace = [0.0; TRACE_MAX];
    let mut trace_len = 1;

    let mut eval = evaluate(robot, target, &q, &opts);
    trace[0] = eval.norm;

    let mut iterations = 0usize;

    for _ in 0..opts.max_iters {
        if eval.converged {
            break;
        }

        let raw_j = geometric_jacobian(&eval.fk);
        let mut j = raw_j;
        for row in 3..6 {
            for col in 0..N {
                j[(row, col)] *= opts.ori_weight;
            }
        }

        let mut a = j * j.transpose();
        let lambda = opts.damping;
        for i in 0..6 {
            a[(i, i)] += lambda * lambda;
        }

        let Some(y) = a.lu().solve(&eval.weighted) else {
            break;
        };
        let mut dq = j.transpose() * y;
        let dq_norm = dq.norm();

        if !dq_norm.is_finite() || dq_norm < 1e-14 {
            break;
        }
        if dq_norm > opts.max_step {
            dq *= opts.max_step / dq_norm;
        }

        let mut alpha = 1.0;
        let mut accepted = false;
        let mut best_q = q;
        let mut best_eval = eval;

        for _ in 0..7 {
            let mut candidate = q;
            for joint in 0..N {
                candidate[joint] =
                    (q[joint] + alpha * dq[joint]).clamp(robot.q_min[joint], robot.q_max[joint]);
            }

            let candidate_eval = evaluate(robot, target, &candidate, &opts);
            if candidate_eval.norm < eval.norm {
                best_q = candidate;
                best_eval = candidate_eval;
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }

        if !accepted {
            break;
        }

        q = best_q;
        eval = best_eval;
        iterations += 1;

        if trace_len < TRACE_MAX {
            trace[trace_len] = eval.norm;
            trace_len += 1;
        }
    }

    let elapsed_us = start.elapsed().as_secs_f64() * 1_000_000.0;

    IkResult {
        q,
        iterations,
        converged: eval.converged,
        pos_error: eval.pos_error,
        ori_error: eval.ori_error,
        error_norm: eval.norm,
        trace,
        trace_len,
        elapsed_us,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot::Robot;

    fn deg(v: f64) -> f64 {
        v.to_radians()
    }

    #[test]
    fn fk_frames_are_finite_and_chained() {
        let robot = Robot::default_robot();
        let q = [
            deg(10.0),
            deg(30.0),
            deg(-20.0),
            deg(45.0),
            deg(15.0),
            deg(-5.0),
        ];
        let fk = forward(&robot, &q);

        for frame in fk.frames {
            for value in frame.iter() {
                assert!(value.is_finite());
            }
        }
        assert!((fk.frames[0] - Mat4::identity()).norm() < 1e-12);
        assert!((fk.frames[6] - fk.end).norm() < 1e-12);
    }

    #[test]
    fn ik_roundtrip_reaches_generated_pose() {
        let robot = Robot::default_robot();
        let q_goal = [
            deg(20.0),
            deg(-40.0),
            deg(55.0),
            deg(30.0),
            deg(-20.0),
            deg(70.0),
        ];
        let target = forward(&robot, &q_goal).end;
        let seed = [0.0; N];

        let result = solve_ik(&robot, &target, &seed, IkOptions::default());
        assert!(result.converged, "no convergió: {:?}", result);
        assert!(
            result.pos_error < 0.1,
            "error de posición: {}",
            result.pos_error
        );
        assert!(
            result.ori_error < 0.002,
            "error de orientación: {}",
            result.ori_error
        );

        let check = forward(&robot, &result.q).end;
        let pos_diff = (check.fixed_view::<3, 1>(0, 3) - target.fixed_view::<3, 1>(0, 3)).norm();
        assert!(pos_diff < 0.1);
    }

    #[test]
    fn ik_respects_joint_limits() {
        let mut robot = Robot::default_robot();
        robot.q_min = [-0.2; N];
        robot.q_max = [0.2; N];
        let target = forward(&robot, &[0.1; N]).end;
        let result = solve_ik(&robot, &target, &[0.0; N], IkOptions::default());
        for value in result.q {
            assert!((-0.2001..=0.2001).contains(&value));
        }
    }

    #[test]
    fn rpy_roundtrip() {
        let rpy = [deg(12.0), deg(-33.0), deg(78.0)];
        let matrix = rpy_to_matrix(rpy);
        let back = matrix_to_rpy(&matrix);
        for i in 0..3 {
            assert!((rpy[i] - back[i]).abs() < 1e-10, "{rpy:?} vs {back:?}");
        }
    }

    #[test]
    fn default_pose_is_reachable() {
        let robot = Robot::default_robot();
        let home = Robot::home_q();
        let target = forward(&robot, &home).end;
        let result = solve_ik(&robot, &target, &[0.0; N], IkOptions::default());
        assert!(result.converged);
    }
}
