//! Exportador STEP AP203 con sólidos facetados.
//!
//! Se genera un `FACETED_BREP` por cada sólido cerrado. Es un STEP válido para
//! intercambio y visualización, pero las superficies curvas se representan con
//! caras planas (no son NURBS). Unidades: milímetros.

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::geometry::{Mesh, Part};

#[derive(Clone, Debug)]
pub struct StepReport {
    pub path: PathBuf,
    pub solids: usize,
    pub faces: usize,
    pub bytes: usize,
}

struct Writer {
    next_id: u64,
    data: String,
}

impl Writer {
    fn new() -> Self {
        Self {
            next_id: 1,
            data: String::new(),
        }
    }

    fn add(&mut self, body: &str) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        let _ = writeln!(self.data, "#{id}={body};");
        id
    }

    fn point(&mut self, v: [f64; 3]) -> u64 {
        self.add(&format!(
            "CARTESIAN_POINT('',({},{},{}))",
            real(v[0]),
            real(v[1]),
            real(v[2])
        ))
    }

    fn direction(&mut self, v: [f64; 3]) -> u64 {
        self.add(&format!(
            "DIRECTION('',({},{},{}))",
            real(v[0]),
            real(v[1]),
            real(v[2])
        ))
    }
}

pub fn write_assembly(
    path: &Path,
    product_name: &str,
    parts: &[Part],
) -> Result<StepReport, String> {
    let mut solids = 0usize;
    let mut faces = 0usize;
    for part in parts {
        if part.solids.is_empty() {
            return Err(format!("La pieza {} no contiene sólidos", part.name));
        }
        for solid in &part.solids {
            solid
                .validate_closed()
                .map_err(|e| format!("{}: {e}", part.name))?;
            solids += 1;
            faces += solid.faces.len();
        }
    }
    if solids == 0 {
        return Err("No hay sólidos que exportar".to_string());
    }

    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("No se pudo crear la carpeta {}: {e}", parent.display()))?;
        }
    }

    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("robotcraft.step");
    let timestamp = utc_timestamp();
    let product = escape_step_string(product_name);

    let mut w = Writer::new();
    let app_context = w.add(
        "APPLICATION_CONTEXT('configuration controlled 3d designs of mechanical parts and assemblies')",
    );
    w.add(&format!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','config_control_design',1994,#{app_context})"
    ));
    let product_context = w.add(&format!("PRODUCT_CONTEXT('',#{app_context},'mechanical')"));
    let product_id = w.add(&format!(
        "PRODUCT('{}','{}','',(#{product_context}))",
        product, product
    ));
    let formation = w.add(&format!(
        "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#{product_id},.NOT_KNOWN.)"
    ));
    let definition_context = w.add(&format!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',#{app_context},'design')"
    ));
    let definition = w.add(&format!(
        "PRODUCT_DEFINITION('design','',#{formation},#{definition_context})"
    ));
    let definition_shape = w.add(&format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));

    let length_unit = w.add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))");
    let angle_unit = w.add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))");
    let solid_unit = w.add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())");
    let uncertainty = w.add(&format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0E-4),#{length_unit},'distance_accuracy_value','confusion accuracy')"
    ));
    let context = w.add(&format!(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length_unit},#{angle_unit},#{solid_unit})) REPRESENTATION_CONTEXT('',''))"
    ));

    let origin_point = w.point([0.0, 0.0, 0.0]);
    let axis_dir = w.direction([0.0, 0.0, 1.0]);
    let ref_dir = w.direction([1.0, 0.0, 0.0]);
    let axis = w.add(&format!(
        "AXIS2_PLACEMENT_3D('',#{origin_point},#{axis_dir},#{ref_dir})"
    ));

    let mut breps = Vec::with_capacity(solids);
    for part in parts {
        for (solid_index, solid) in part.solids.iter().enumerate() {
            let solid_name = if part.solids.len() > 1 {
                format!("{}_{}", part.name, solid_index + 1)
            } else {
                part.name.clone()
            };
            let id = write_solid(&mut w, &solid_name, solid)?;
            breps.push(id);
        }
    }

    let mut items = String::new();
    for brep in &breps {
        let _ = write!(items, "#{brep},");
    }
    let _ = write!(items, "#{axis}");

    let shape_rep = w.add(&format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{}',({items}),#{context})",
        product
    ));
    w.add(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{definition_shape},#{shape_rep})"
    ));

    let text = format!(
        "ISO-10303-21;\n\
         HEADER;\n\
         FILE_DESCRIPTION(('RobotCraft faceted B-Rep export'),'2;1');\n\
         FILE_NAME('{}','{}',('RobotCraft'),('RobotCraft'),'RobotCraft {}','RobotCraft','');\n\
         FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));\n\
         ENDSEC;\n\
         DATA;\n\
         {}ENDSEC;\n\
         END-ISO-10303-21;\n",
        escape_step_string(file_name),
        timestamp,
        env!("CARGO_PKG_VERSION"),
        w.data
    );

    fs::write(path, text.as_bytes())
        .map_err(|e| format!("No se pudo escribir {}: {e}", path.display()))?;

    Ok(StepReport {
        path: path.to_path_buf(),
        solids,
        faces,
        bytes: text.len(),
    })
}

fn write_solid(w: &mut Writer, name: &str, mesh: &Mesh) -> Result<u64, String> {
    if mesh.is_empty() {
        return Err(format!("{name}: malla vacía"));
    }

    let mut point_ids = Vec::with_capacity(mesh.vertices.len());
    for vertex in &mesh.vertices {
        point_ids.push(w.point(*vertex));
    }

    let mut face_ids = Vec::with_capacity(mesh.faces.len());
    for face in &mesh.faces {
        if face.len() < 3 {
            return Err(format!("{name}: cara degenerada"));
        }
        let mut refs = String::new();
        for index in face {
            let id = point_ids
                .get(*index as usize)
                .ok_or_else(|| format!("{name}: índice de vértice inválido"))?;
            let _ = write!(refs, "#{id},");
        }
        refs.pop();

        let poly_loop = w.add(&format!("POLY_LOOP('',({refs}))"));
        let bound = w.add(&format!("FACE_OUTER_BOUND('',#{poly_loop},.T.)"));
        let face_id = w.add(&format!("FACE('',(#{bound}))"));
        face_ids.push(face_id);
    }

    let mut shells = String::new();
    for face in &face_ids {
        let _ = write!(shells, "#{face},");
    }
    shells.pop();

    let shell = w.add(&format!("CLOSED_SHELL('',({shells}))"));
    let safe_name = sanitize_step_name(name);
    Ok(w.add(&format!("FACETED_BREP('{}',#{shell})", safe_name)))
}

pub fn write_parts(directory: &Path, parts: &[Part]) -> Result<Vec<StepReport>, String> {
    fs::create_dir_all(directory)
        .map_err(|e| format!("No se pudo crear {}: {e}", directory.display()))?;

    let mut reports = Vec::with_capacity(parts.len());
    for part in parts {
        let file_base = sanitize_file_name(&part.name);
        let path = directory.join(format!("{file_base}.step"));
        reports.push(write_assembly(
            &path,
            &part.name,
            std::slice::from_ref(part),
        )?);
    }
    Ok(reports)
}

fn sanitize_step_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' || c == ' ' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

fn sanitize_file_name(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c);
        } else if c == '_' || c == '-' || c == ' ' {
            out.push('_');
        }
    }
    let out = out.trim_matches('_').to_string();
    if out.is_empty() {
        "part".to_string()
    } else {
        out
    }
}

fn escape_step_string(value: &str) -> String {
    value.replace('\'', "''")
}

fn real(value: f64) -> String {
    if !value.is_finite() {
        return "0.0".to_string();
    }
    if value == 0.0 {
        return "0.0".to_string();
    }
    let abs = value.abs();
    if (1.0e-4..1.0e7).contains(&abs) {
        let mut text = format!("{value:.9}");
        while text.ends_with('0') {
            text.pop();
        }
        if text.ends_with('.') {
            text.push('0');
        }
        text
    } else {
        format!("{value:.9E}")
    }
}

/// Fecha UTC en formato ISO 8601 sin dependencias externas.
fn utc_timestamp() -> String {
    let (year, month, day, hour, minute, second) = utc_parts();
    format!("{year:04}-{month:02}-{day:02}T{hour:02}:{minute:02}:{second:02}")
}

/// Marca de tiempo compacta para nombres de archivo: `YYYYMMDD_HHMMSS`.
pub fn timestamp_slug() -> String {
    let (year, month, day, hour, minute, second) = utc_parts();
    format!("{year:04}{month:02}{day:02}_{hour:02}{minute:02}{second:02}")
}

fn utc_parts() -> (i64, u32, u32, u64, u64, u64) {
    let seconds = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);

    let days = seconds.div_euclid(86_400);
    let day_seconds = seconds.rem_euclid(86_400);
    let (year, month, day) = civil_from_days(days);
    let hour = (day_seconds / 3600) as u64;
    let minute = ((day_seconds % 3600) / 60) as u64;
    let second = (day_seconds % 60) as u64;
    (year, month, day, hour, minute, second)
}

fn civil_from_days(days_since_epoch: i64) -> (i64, u32, u32) {
    let z = days_since_epoch + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let mut year = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = mp + if mp < 10 { 3 } else { -9 };
    if month <= 2 {
        year += 1;
    }
    (year, month as u32, day as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot::Robot;

    #[test]
    fn exports_valid_looking_step() {
        let robot = Robot::default_robot();
        let dir = std::env::temp_dir().join(format!("robotcraft-step-test-{}", std::process::id()));
        let path = dir.join("assembly.step");

        let report = robot
            .export_step_assembly(&Robot::home_q(), &path)
            .expect("exportación");
        assert!(report.solids >= 13);
        assert!(report.faces > 50);

        let text = fs::read_to_string(&path).expect("leer step");
        assert!(text.starts_with("ISO-10303-21;"));
        assert!(text.contains("FACETED_BREP"));
        assert!(text.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"));
        assert!(text.contains("CONFIG_CONTROL_DESIGN"));
        assert!(text.ends_with("END-ISO-10303-21;\n"));

        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn exports_individual_parts() {
        let robot = Robot::default_robot();
        let dir =
            std::env::temp_dir().join(format!("robotcraft-parts-test-{}", std::process::id()));
        let reports = robot
            .export_step_parts(&Robot::home_q(), &dir)
            .expect("exportación");
        assert_eq!(reports.len(), 7);
        let names: Vec<String> = reports
            .iter()
            .map(|report| {
                report
                    .path
                    .file_name()
                    .expect("nombre de archivo")
                    .to_string_lossy()
                    .into_owned()
            })
            .collect();
        assert_eq!(
            names,
            [
                "Base.step",
                "Link_1.step",
                "Link_2.step",
                "Link_3.step",
                "Link_4.step",
                "Link_5.step",
                "Link_6.step"
            ]
        );
        for report in reports {
            assert!(report.path.exists());
        }
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn real_numbers_are_step_friendly() {
        assert_eq!(real(0.0), "0.0");
        assert_eq!(real(12.5), "12.5");
        assert_eq!(real(-0.00001), "-1.000000000E-5");
        assert!(!real(1.0).contains('+'));
    }
}
