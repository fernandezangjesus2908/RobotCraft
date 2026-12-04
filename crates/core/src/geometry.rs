//! Geometría simplificada para visualización y exportación STEP.
//!
//! Cada eslabón se compone de un cilindro de articulación y una barra cilíndrica.
//! Todo se genera en coordenadas del mundo y con caras convexas orientadas
//! hacia fuera, de modo que pueda exportarse como B-Rep facetado.

use std::collections::HashMap;

use nalgebra::Vector3;

use crate::kinematics::FkResult;

pub const SEGMENTS: usize = 24;
pub const GROUND_Z: f64 = -120.0;

#[derive(Clone, Debug)]
pub struct Mesh {
    pub vertices: Vec<[f64; 3]>,
    /// Caras convexas con índices en sentido antihorario visto desde fuera.
    pub faces: Vec<Vec<u32>>,
}

impl Mesh {
    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty() || self.faces.is_empty()
    }

    /// Comprueba que sea una superficie cerrada, manifiold y orientable.
    pub fn validate_closed(&self) -> Result<(), String> {
        if self.faces.len() < 4 {
            return Err("La malla tiene demasiadas pocas caras".to_string());
        }

        for vertex in &self.vertices {
            if !vertex.iter().all(|v| v.is_finite()) {
                return Err("La malla contiene vértices no finitos".to_string());
            }
        }

        let mut directed: HashMap<(u32, u32), usize> = HashMap::new();
        for face in &self.faces {
            if face.len() < 3 {
                return Err("Una cara tiene menos de tres vértices".to_string());
            }
            for index in face {
                if *index as usize >= self.vertices.len() {
                    return Err("Índice de vértice fuera de rango".to_string());
                }
            }
            for i in 0..face.len() {
                let a = face[i];
                let b = face[(i + 1) % face.len()];
                if a == b {
                    return Err("Cara con arista degenerada".to_string());
                }
                *directed.entry((a, b)).or_insert(0) += 1;
            }
        }

        for (&(a, b), &count) in &directed {
            if count != 1 {
                return Err(format!("Arista dirigida duplicada {a}->{b}"));
            }
            if directed.get(&(b, a)) != Some(&1) {
                return Err(format!("Arista {a}->{b} sin opuesta; malla abierta"));
            }
        }

        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct Part {
    pub name: String,
    pub color: [u8; 3],
    pub solids: Vec<Mesh>,
}

pub fn build_parts(fk: &FkResult) -> Vec<Part> {
    let mut parts = Vec::with_capacity(7);

    let base = Part {
        name: "Base".to_string(),
        color: [62, 59, 54],
        solids: vec![
            cylinder(Vector3::new(0.0, 0.0, -100.0), Vector3::z(), 130.0, 40.0),
            cylinder(Vector3::new(0.0, 0.0, -40.0), Vector3::z(), 70.0, 80.0),
        ],
    };
    parts.push(base);

    let colors = [
        [91, 91, 214],
        [118, 118, 224],
        [142, 135, 196],
        [196, 154, 108],
        [94, 135, 128],
        [62, 124, 107],
    ];
    let hub_radii = [46.0, 40.0, 34.0, 32.0, 28.0, 24.0];
    let hub_lengths = [78.0, 70.0, 64.0, 60.0, 56.0, 48.0];
    let bar_radii = [25.0, 23.0, 20.0, 22.0, 18.0, 14.0];

    for i in 0..6 {
        let start = translation(&fk.frames[i]);
        let end = translation(&fk.frames[i + 1]);
        let axis = rotation(&fk.frames[i]) * Vector3::z();
        let mut solids = Vec::with_capacity(3);

        let hub = cylinder(start, axis, hub_radii[i], hub_lengths[i]);
        if !hub.is_empty() {
            solids.push(hub);
        }

        let delta = end - start;
        let length = delta.norm();
        if length > 2.0 {
            if let Some(direction) = delta.try_normalize(1e-9) {
                let bar = cylinder(start + delta * 0.5, direction, bar_radii[i], length);
                if !bar.is_empty() {
                    solids.push(bar);
                }
            }
        }

        if i == 5 {
            let tool_axis = rotation(&fk.frames[6]) * Vector3::z();
            let tip = end + tool_axis * 9.0;
            let flange = cylinder(tip, tool_axis, 25.0, 18.0);
            if !flange.is_empty() {
                solids.push(flange);
            }
        }

        parts.push(Part {
            name: format!("Link_{}", i + 1),
            color: colors[i],
            solids,
        });
    }

    parts
}

fn rotation(m: &crate::kinematics::Mat4) -> nalgebra::Matrix3<f64> {
    m.fixed_view::<3, 3>(0, 0).into_owned()
}

fn translation(m: &crate::kinematics::Mat4) -> Vector3<f64> {
    Vector3::new(m[(0, 3)], m[(1, 3)], m[(2, 3)])
}

/// Cilindro cerrado con tapas poligonales, orientado según `axis`.
pub fn cylinder(center: Vector3<f64>, axis: Vector3<f64>, radius: f64, length: f64) -> Mesh {
    if radius <= 0.0 || length <= 1e-6 || !radius.is_finite() || !length.is_finite() {
        return Mesh {
            vertices: Vec::new(),
            faces: Vec::new(),
        };
    }

    let Some(axis) = axis.try_normalize(1e-9) else {
        return Mesh {
            vertices: Vec::new(),
            faces: Vec::new(),
        };
    };

    let reference = if axis.z.abs() < 0.9 {
        Vector3::z()
    } else {
        Vector3::x()
    };
    let u = reference.cross(&axis).normalize();
    let v = axis.cross(&u).normalize();

    let bottom_center = center - axis * (length * 0.5);
    let top_center = center + axis * (length * 0.5);

    let mut vertices = Vec::with_capacity(SEGMENTS * 2);
    for i in 0..SEGMENTS {
        let angle = std::f64::consts::TAU * i as f64 / SEGMENTS as f64;
        let (sin, cos) = angle.sin_cos();
        let radial = u * cos + v * sin;
        vertices.push((bottom_center + radial * radius).into());
    }
    for i in 0..SEGMENTS {
        let angle = std::f64::consts::TAU * i as f64 / SEGMENTS as f64;
        let (sin, cos) = angle.sin_cos();
        let radial = u * cos + v * sin;
        vertices.push((top_center + radial * radius).into());
    }

    let n = SEGMENTS as u32;
    let mut faces = Vec::with_capacity(SEGMENTS + 2);

    for i in 0..n {
        let next = (i + 1) % n;
        faces.push(vec![i, next, next + n, i + n]);
    }

    // Tapa inferior: orden inverso para que la normal apunte hacia -axis.
    let mut bottom = Vec::with_capacity(SEGMENTS);
    bottom.push(0);
    for i in (1..n).rev() {
        bottom.push(i);
    }
    faces.push(bottom);

    // Tapa superior: orientación directa, normal +axis.
    faces.push((n..2 * n).collect());

    Mesh { vertices, faces }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot::Robot;

    #[test]
    fn cylinder_is_closed() {
        let mesh = cylinder(Vector3::zeros(), Vector3::z(), 30.0, 100.0);
        assert!(mesh.validate_closed().is_ok());
    }

    #[test]
    fn every_robot_solid_is_closed() {
        let robot = Robot::default_robot();
        let parts = robot.parts(&Robot::home_q());
        for part in parts {
            for solid in part.solids {
                solid
                    .validate_closed()
                    .unwrap_or_else(|e| panic!("{}: {e}", part.name));
            }
        }
    }
}
