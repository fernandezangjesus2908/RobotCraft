//! RobotCraft Studio: banco de cinemática 6R con interfaz nativa.
//!
//! Sin argumentos abre la interfaz gráfica. También incluye un modo headless
//! para exportar STEP o comprobar la cinemática desde scripts y CI.

mod app;
mod link;
mod theme;
mod viewport;

use std::path::PathBuf;
use std::process::ExitCode;

use eframe::egui;
use robotcraft_core::{Robot, N};

const HELP: &str = "\
RobotCraft Studio — banco de cinemática 6R y exportación STEP

USO
    robotcraft                         Abre la interfaz gráfica.
    robotcraft --export-step <archivo> Exporta el ensamblaje STEP.
    robotcraft --export-parts <carpeta> Exporta las 7 piezas STEP.
    robotcraft --fk                     Imprime la pose del efector.
    robotcraft --version                Muestra la versión.
    robotcraft --help                   Muestra esta ayuda.

OPCIONES
    --q <q1,...,q6>    Ángulos articulares en grados (por defecto, pose home).
    --silent           No imprime el resumen de la operación.

EJEMPLOS
    robotcraft --export-step salida/robot.step
    robotcraft --export-parts salida/piezas --q 0,45,-90,0,30,0
    robotcraft --fk --q 0,60,-90,0,30,0
";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        return match launch_gui() {
            Ok(()) => ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("No se pudo iniciar RobotCraft: {error}");
                ExitCode::FAILURE
            }
        };
    }

    match run_cli(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("Error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn launch_gui() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("RobotCraft Studio")
            .with_app_id("robotcraft")
            .with_icon(egui::IconData {
                rgba: include_bytes!("../../../assets/branding/robotcraft-128.rgba").to_vec(),
                width: 128,
                height: 128,
            })
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1120.0, 720.0]),
        multisampling: 4,
        ..Default::default()
    };

    eframe::run_native(
        "RobotCraft Studio",
        options,
        Box::new(|cc| Ok(Box::new(app::RobotCraftApp::new(cc)))),
    )
}

fn run_cli(args: &[String]) -> Result<(), String> {
    if args.iter().any(|arg| arg == "--help" || arg == "-h") {
        print!("{HELP}");
        return Ok(());
    }
    if args.iter().any(|arg| arg == "--version" || arg == "-V") {
        println!("RobotCraft {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }

    let mut q = Robot::home_q();
    let mut silent = false;
    let mut action: Option<(String, Option<String>)> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--silent" => silent = true,
            "--q" | "--pose" => {
                i += 1;
                let value = args
                    .get(i)
                    .ok_or_else(|| "Falta el valor de --q (q1,...,q6)".to_string())?;
                q = parse_q(value)?;
            }
            "--export-step" => {
                i += 1;
                let path = args
                    .get(i)
                    .ok_or_else(|| "Falta la ruta de --export-step".to_string())?;
                action = Some(("export-step".to_string(), Some(path.clone())));
            }
            "--export-parts" => {
                i += 1;
                let path = args
                    .get(i)
                    .ok_or_else(|| "Falta la carpeta de --export-parts".to_string())?;
                action = Some(("export-parts".to_string(), Some(path.clone())));
            }
            "--fk" => action = Some(("fk".to_string(), None)),
            other => {
                return Err(format!(
                    "argumento desconocido «{other}». Usa --help para ver las opciones"
                ));
            }
        }
        i += 1;
    }

    let action = action.ok_or_else(|| {
        "no se indicó ninguna acción. Usa --help para ver las opciones".to_string()
    })?;
    let robot = Robot::default_robot();
    robot.clamp_q(&mut q);

    match action.0.as_str() {
        "export-step" => {
            let path = PathBuf::from(action.1.unwrap());
            let report = robot.export_step_assembly(&q, &path)?;
            if !silent {
                println!(
                    "Ensamblaje STEP: {} sólidos · {} caras · {:.1} KB → {}",
                    report.solids,
                    report.faces,
                    report.bytes as f64 / 1024.0,
                    report.path.display()
                );
            }
        }
        "export-parts" => {
            let directory = PathBuf::from(action.1.unwrap());
            let reports = robot.export_step_parts(&q, &directory)?;
            if !silent {
                let solids: usize = reports.iter().map(|report| report.solids).sum();
                let bytes: usize = reports.iter().map(|report| report.bytes).sum();
                println!(
                    "Piezas STEP: {} archivos · {} sólidos · {:.1} KB → {}",
                    reports.len(),
                    solids,
                    bytes as f64 / 1024.0,
                    directory.display()
                );
                for report in &reports {
                    println!(
                        "  · {} ({} caras, {:.1} KB)",
                        report
                            .path
                            .file_name()
                            .unwrap_or_default()
                            .to_string_lossy(),
                        report.faces,
                        report.bytes as f64 / 1024.0
                    );
                }
            }
        }
        "fk" => {
            let fk = robot.fk(&q);
            if silent {
                return Ok(());
            }
            println!("# Pose del efector (fila mayor, mm)");
            for row in 0..4 {
                let values: Vec<String> = (0..4)
                    .map(|col| format!("{:>12.6}", fk.end[(row, col)]))
                    .collect();
                println!("{}", values.join(" "));
            }
            println!(
                "# TCP: {:.3} {:.3} {:.3} mm",
                fk.end[(0, 3)],
                fk.end[(1, 3)],
                fk.end[(2, 3)]
            );
        }
        _ => return Err("acción no soportada".to_string()),
    }

    Ok(())
}

fn parse_q(text: &str) -> Result<[f64; N], String> {
    let parts: Vec<&str> = text
        .split([',', ';', ' '])
        .filter(|part| !part.trim().is_empty())
        .collect();
    if parts.len() != N {
        return Err(format!(
            "se esperaban 6 ángulos separados por comas, llegaron {}",
            parts.len()
        ));
    }
    let mut q = [0.0; N];
    for (i, part) in parts.iter().enumerate() {
        let value: f64 = part
            .trim()
            .parse()
            .map_err(|_| format!("«{part}» no es un número válido"))?;
        if !value.is_finite() {
            return Err(format!("«{part}» no es finito"));
        }
        q[i] = value.to_radians();
    }
    Ok(q)
}
