//! Modelo del robot de 6 ejes y operaciones de alto nivel.

use std::path::Path;

use crate::geometry::{self, Part};
use crate::kinematics::{self, FkResult, IkOptions, IkResult, Mat4, Mat6};
use crate::step::{self, StepReport};

pub const N: usize = 6;

#[derive(Clone, Copy, Debug, Default)]
pub struct DhRow {
    /// Offset angular del joint (rad). `theta = q + theta_offset`.
    pub theta_offset: f64,
    pub d: f64,
    pub a: f64,
    pub alpha: f64,
}

/// Robot 6R descrito con Denavit–Hartenberg clásico.
/// Longitudes en milímetros, ángulos en radianes.
#[derive(Clone, Copy, Debug)]
pub struct Robot {
    pub dh: [DhRow; N],
    pub q_min: [f64; N],
    pub q_max: [f64; N],
}

impl Robot {
    pub fn default_robot() -> Self {
        let dh = [
            dh_row(0.0, 150.0, 0.0, 90.0),
            dh_row(0.0, 0.0, 400.0, 0.0),
            dh_row(0.0, 0.0, 40.0, -90.0),
            dh_row(0.0, 400.0, 0.0, 90.0),
            dh_row(0.0, 0.0, 0.0, -90.0),
            dh_row(0.0, 80.0, 0.0, 0.0),
        ];
        let limit = 170.0f64.to_radians();
        Self {
            dh,
            q_min: [-limit; N],
            q_max: [limit; N],
        }
    }

    /// Pose articulada de inicio, pensada para que la silueta se lea bien.
    pub fn home_q() -> [f64; N] {
        [
            0.0,
            45.0f64.to_radians(),
            -120.0f64.to_radians(),
            0.0,
            45.0f64.to_radians(),
            0.0,
        ]
    }

    pub fn is_valid(&self) -> bool {
        for i in 0..N {
            let row = &self.dh[i];
            if !row.theta_offset.is_finite()
                || !row.d.is_finite()
                || !row.a.is_finite()
                || !row.alpha.is_finite()
                || !self.q_min[i].is_finite()
                || !self.q_max[i].is_finite()
                || self.q_min[i] >= self.q_max[i]
            {
                return false;
            }
        }
        true
    }

    pub fn clamp_q(&self, q: &mut [f64; N]) {
        for i in 0..N {
            q[i] = q[i].clamp(self.q_min[i], self.q_max[i]);
        }
    }

    pub fn fk(&self, q: &[f64; N]) -> FkResult {
        kinematics::forward(self, q)
    }

    pub fn ik(&self, target: &Mat4, seed: &[f64; N], opts: IkOptions) -> IkResult {
        kinematics::solve_ik(self, target, seed, opts)
    }

    pub fn jacobian(&self, fk: &FkResult) -> Mat6 {
        kinematics::geometric_jacobian(fk)
    }

    pub fn parts(&self, q: &[f64; N]) -> Vec<Part> {
        let fk = self.fk(q);
        geometry::build_parts(&fk)
    }

    pub fn export_step_assembly(&self, q: &[f64; N], path: &Path) -> Result<StepReport, String> {
        if !self.is_valid() {
            return Err("Parámetros del robot inválidos".to_string());
        }
        let parts = self.parts(q);
        step::write_assembly(path, "RobotCraft", &parts)
    }

    pub fn export_step_parts(
        &self,
        q: &[f64; N],
        directory: &Path,
    ) -> Result<Vec<StepReport>, String> {
        if !self.is_valid() {
            return Err("Parámetros del robot inválidos".to_string());
        }
        let parts = self.parts(q);
        step::write_parts(directory, &parts)
    }
}

fn dh_row(theta_offset_deg: f64, d: f64, a: f64, alpha_deg: f64) -> DhRow {
    DhRow {
        theta_offset: theta_offset_deg.to_radians(),
        d,
        a,
        alpha: alpha_deg.to_radians(),
    }
}
