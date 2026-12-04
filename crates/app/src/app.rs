//! Interfaz principal de RobotCraft.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align, Align2, Color32, CornerRadius, Layout, Margin, RichText, Sense, Stroke, Ui,
};
use robotcraft_core::{
    geometry::build_parts, matrix_from_rpy, matrix_to_rpy, FkResult, IkOptions, IkResult, Mat4,
    Mat6, Part, Robot, StepReport, N,
};

use crate::link::{LinkClient, LinkEvent, DEFAULT_PORT};
use crate::theme;
use crate::viewport::{self, Camera, SceneOptions};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Fk,
    Ik,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Tab {
    Calculos,
    Jacobiano,
    Step,
    Enlace,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum LinkStatus {
    Disconnected,
    Connecting,
    Connected,
}

struct LinkUi {
    client: LinkClient,
    host: String,
    port: u16,
    status: LinkStatus,
    device: Option<String>,
    peer: Option<String>,
    actual: Option<[f64; N]>,
    state_at: Option<Instant>,
    sent: u64,
    received: u64,
    auto_send: bool,
    follow_feedback: bool,
    last_send_at: Option<Instant>,
    last_sent_q: Option<[f64; N]>,
    log: Vec<LogEntry>,
}

impl LinkUi {
    fn new() -> Self {
        Self {
            client: LinkClient::new(),
            host: "192.168.1.50".to_string(),
            port: DEFAULT_PORT,
            status: LinkStatus::Disconnected,
            device: None,
            peer: None,
            actual: None,
            state_at: None,
            sent: 0,
            received: 0,
            auto_send: false,
            follow_feedback: false,
            last_send_at: None,
            last_sent_q: None,
            log: Vec::new(),
        }
    }

    fn is_connected(&self) -> bool {
        self.status == LinkStatus::Connected
    }

    fn is_active(&self) -> bool {
        self.status != LinkStatus::Disconnected
    }

    fn connect(&mut self) -> Result<(), String> {
        self.client.connect(&self.host, self.port)?;
        self.status = LinkStatus::Connecting;
        self.device = None;
        self.peer = None;
        self.actual = None;
        self.state_at = None;
        self.last_sent_q = None;
        self.push_log(
            true,
            format!("Conectando con {}:{}…", self.host.trim(), self.port),
        );
        Ok(())
    }

    fn disconnect(&mut self) {
        self.client.disconnect();
        self.status = LinkStatus::Disconnected;
        self.device = None;
        self.peer = None;
        self.actual = None;
        self.state_at = None;
        self.last_sent_q = None;
        self.push_log(true, "Desconectado".to_string());
    }

    /// Procesa eventos pendientes y devuelve la última telemetría recibida.
    fn poll(&mut self) -> Option<[f64; N]> {
        let mut latest = None;
        for event in self.client.poll() {
            match event {
                LinkEvent::Connected { peer } => {
                    self.status = LinkStatus::Connected;
                    self.peer = Some(peer.clone());
                    self.push_log(true, format!("Conectado con {peer}"));
                }
                LinkEvent::Disconnected { reason } => {
                    self.status = LinkStatus::Disconnected;
                    self.device = None;
                    self.peer = None;
                    self.actual = None;
                    self.state_at = None;
                    self.last_sent_q = None;
                    self.push_log(false, reason);
                }
                LinkEvent::Device { name } => {
                    self.device = Some(name.clone());
                    self.push_log(true, format!("Dispositivo: {name}"));
                }
                LinkEvent::State { q_deg } => {
                    self.actual = Some(q_deg);
                    self.state_at = Some(Instant::now());
                    self.received += 1;
                    latest = Some(q_deg);
                }
                LinkEvent::Ack { command } => {
                    if command == "STOP" {
                        self.push_log(true, "ACK STOP".to_string());
                    }
                }
                LinkEvent::Pong => self.push_log(true, "PONG recibido".to_string()),
                LinkEvent::Error { message } => self.push_log(false, message),
            }
        }
        latest
    }

    fn send_pose_deg(&mut self, q_deg: [f64; N]) -> bool {
        if !self.is_connected() || !self.client.send_pose(q_deg) {
            return false;
        }
        self.sent += 1;
        self.last_send_at = Some(Instant::now());
        self.last_sent_q = Some(q_deg);
        true
    }

    fn stop_motion(&mut self) -> bool {
        self.client.stop_motion()
    }

    fn push_log(&mut self, ok: bool, text: String) {
        self.log.insert(0, LogEntry { ok, text });
        self.log.truncate(10);
    }
}

#[derive(Clone, Debug)]
struct LogEntry {
    ok: bool,
    text: String,
}

#[derive(Clone, Debug)]
struct Toast {
    ok: bool,
    text: String,
    at: Instant,
}

pub struct RobotCraftApp {
    robot: Robot,
    q: [f64; N],
    target: Mat4,
    target_pos: [f64; 3],
    target_rpy: [f64; 3],
    mode: Mode,
    ik: Option<IkResult>,
    fk: FkResult,
    parts: Vec<Part>,
    jacobian: Mat6,
    dirty: bool,
    solve_us: f64,
    fk_us: f64,
    export_dir: String,
    export_log: Vec<LogEntry>,
    last_export_dir: Option<PathBuf>,
    open_after_export: bool,
    tab: Tab,
    camera: Camera,
    scene_options: SceneOptions,
    show_dh: bool,
    toast: Option<Toast>,
    link: LinkUi,
    rss: Option<u64>,
    stats_at: Instant,
    frames: u64,
    capture_path: Option<String>,
}

impl RobotCraftApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        theme::install_fonts(&cc.egui_ctx);
        theme::apply_style(&cc.egui_ctx);

        let robot = Robot::default_robot();
        let q = Robot::home_q();
        let fk = robot.fk(&q);
        let target = fk.end;
        let (target_pos, target_rpy) = pose_to_ui(&target);
        let parts = build_parts(&fk);
        let jacobian = robot.jacobian(&fk);
        let ik = Some(robot.ik(&target, &q, IkOptions::default()));
        let solve_us = ik.map(|value| value.elapsed_us).unwrap_or(0.0);

        let mut camera = Camera::default();
        camera.fit(&parts);

        Self {
            robot,
            q,
            target,
            target_pos,
            target_rpy,
            mode: Mode::Ik,
            ik,
            fk,
            parts,
            jacobian,
            dirty: false,
            solve_us,
            fk_us: 0.0,
            export_dir: default_export_dir(),
            export_log: Vec::new(),
            last_export_dir: None,
            open_after_export: true,
            tab: Tab::Calculos,
            camera,
            scene_options: SceneOptions::default(),
            show_dh: false,
            toast: None,
            link: LinkUi::new(),
            rss: memory_stats::memory_stats().map(|stats| stats.physical_mem as u64),
            stats_at: Instant::now(),
            frames: 0,
            capture_path: std::env::var("ROBOTCRAFT_CAPTURE").ok(),
        }
    }

    fn recompute(&mut self) {
        self.robot.clamp_q(&mut self.q);
        self.target = matrix_from_rpy(self.target_pos, self.target_rpy);

        let mut solve_us = 0.0;
        let ik = if self.mode == Mode::Ik {
            let result = self.robot.ik(&self.target, &self.q, IkOptions::default());
            self.q = result.q;
            solve_us = result.elapsed_us;
            Some(result)
        } else {
            None
        };

        let fk_start = Instant::now();
        self.fk = self.robot.fk(&self.q);
        self.fk_us = fk_start.elapsed().as_secs_f64() * 1_000_000.0;
        self.jacobian = self.robot.jacobian(&self.fk);
        self.parts = build_parts(&self.fk);
        self.ik = ik;
        self.solve_us = solve_us;
        self.dirty = false;
    }

    fn sync_target_to_current(&mut self) {
        let fk = self.robot.fk(&self.q);
        self.fk = fk;
        self.target = fk.end;
        let (pos, rpy) = pose_to_ui(&self.target);
        self.target_pos = pos;
        self.target_rpy = rpy;
        self.dirty = true;
    }

    fn reset_robot(&mut self) {
        self.robot = Robot::default_robot();
        self.q = Robot::home_q();
        self.fk = self.robot.fk(&self.q);
        self.target = self.fk.end;
        let (pos, rpy) = pose_to_ui(&self.target);
        self.target_pos = pos;
        self.target_rpy = rpy;
        self.mode = Mode::Ik;
        self.dirty = true;
        self.recompute();
        self.camera.fit(&self.parts);
        self.toast(Ok("Robot restablecido".to_string()));
    }

    fn toast(&mut self, result: Result<String, String>) {
        match result {
            Ok(text) => {
                self.toast = Some(Toast {
                    ok: true,
                    text,
                    at: Instant::now(),
                });
            }
            Err(text) => {
                self.toast = Some(Toast {
                    ok: false,
                    text,
                    at: Instant::now(),
                });
            }
        }
    }

    fn push_log(&mut self, ok: bool, text: String) {
        self.export_log.insert(0, LogEntry { ok, text });
        self.export_log.truncate(12);
    }

    fn export_assembly(&mut self) {
        let dir = PathBuf::from(self.export_dir.trim());
        if self.export_dir.trim().is_empty() {
            self.toast(Err("Indica una carpeta de exportación".to_string()));
            return;
        }

        let stamp = robotcraft_core::step::timestamp_slug();
        let path = dir.join(format!("robotcraft_assembly_{stamp}.step"));
        match self.robot.export_step_assembly(&self.q, &path) {
            Ok(report) => {
                let text = export_summary("Ensamblaje", &report);
                self.push_log(true, text.clone());
                self.last_export_dir = Some(dir.clone());
                self.toast(Ok(text));
                if self.open_after_export {
                    open_folder(&dir);
                }
            }
            Err(error) => {
                self.push_log(false, format!("Ensamblaje: {error}"));
                self.toast(Err(error));
            }
        }
    }

    fn export_parts(&mut self) {
        let base = PathBuf::from(self.export_dir.trim());
        if self.export_dir.trim().is_empty() {
            self.toast(Err("Indica una carpeta de exportación".to_string()));
            return;
        }

        let stamp = robotcraft_core::step::timestamp_slug();
        let dir = base.join(format!("piezas_{stamp}"));
        match self.robot.export_step_parts(&self.q, &dir) {
            Ok(reports) => {
                let solids: usize = reports.iter().map(|report| report.solids).sum();
                let text = format!(
                    "Piezas: {} archivos · {} sólidos en {}",
                    reports.len(),
                    solids,
                    dir.display()
                );
                self.push_log(true, text.clone());
                self.last_export_dir = Some(dir.clone());
                self.toast(Ok(text));
                if self.open_after_export {
                    open_folder(&dir);
                }
            }
            Err(error) => {
                self.push_log(false, format!("Piezas: {error}"));
                self.toast(Err(error));
            }
        }
    }

    fn open_export_folder(&mut self) {
        let path = self
            .last_export_dir
            .clone()
            .unwrap_or_else(|| PathBuf::from(self.export_dir.trim()));
        open_folder(&path);
    }

    fn logo(&self, ui: &mut Ui) {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(38.0, 38.0), Sense::hover());
        let painter = ui.painter();
        painter.rect_filled(rect, CornerRadius::same(11), theme::ACCENT);

        let base = egui::pos2(rect.left() + 10.0, rect.bottom() - 10.0);
        let elbow = egui::pos2(rect.left() + 17.0, rect.top() + 15.0);
        let wrist = egui::pos2(rect.right() - 10.0, rect.top() + 20.0);
        let stroke = Stroke::new(2.4_f32, theme::WHITE);
        painter.line_segment([base, elbow], stroke);
        painter.line_segment([elbow, wrist], stroke);
        painter.circle_filled(base, 3.2, theme::WHITE);
        painter.circle_filled(elbow, 2.4, theme::WHITE);
        painter.circle_filled(wrist, 2.4, theme::WHITE);

        let tool = egui::pos2(wrist.x + 3.0, wrist.y - 8.0);
        painter.line_segment([wrist, tool], Stroke::new(1.7_f32, theme::WHITE));
        painter.circle_filled(tool, 2.0, Color32::from_rgb(255, 220, 160));
    }

    fn top_bar(&mut self, ctx: &egui::Context) {
        let mut export_clicked = false;

        egui::TopBottomPanel::top("rc_header")
            .exact_height(72.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(Margin::symmetric(20, 12)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    self.logo(ui);
                    ui.add_space(8.0);
                    ui.vertical(|ui| {
                        ui.add_space(2.0);
                        ui.label(
                            RichText::new("RobotCraft")
                                .font(theme::semi(19.0))
                                .color(theme::TEXT),
                        );
                        ui.label(
                            RichText::new("banco de cinemática · STEP")
                                .size(10.5)
                                .color(theme::MUTED),
                        );
                    });

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if theme::add_accent_button(ui, "Exportar STEP").clicked() {
                            export_clicked = true;
                        }
                        ui.add_space(10.0);
                        if self.link.is_connected() {
                            let label = self
                                .link
                                .device
                                .clone()
                                .unwrap_or_else(|| "ESP32 conectado".to_string());
                            theme::pill(ui, &label, theme::SUCCESS, theme::SUCCESS_SOFT);
                            ui.add_space(8.0);
                        } else if self.link.status == LinkStatus::Connecting {
                            theme::pill(
                                ui,
                                "ESP32 · conectando",
                                theme::WARNING,
                                theme::WARNING_SOFT,
                            );
                            ui.add_space(8.0);
                        }
                        match self.mode {
                            Mode::Ik => match self.ik {
                                Some(result) if result.converged => theme::pill(
                                    ui,
                                    "Tiempo real · IK",
                                    theme::SUCCESS,
                                    theme::SUCCESS_SOFT,
                                ),
                                Some(_) => theme::pill(
                                    ui,
                                    "Objetivo fuera de alcance",
                                    theme::WARNING,
                                    theme::WARNING_SOFT,
                                ),
                                None => theme::pill(
                                    ui,
                                    "Tiempo real · IK",
                                    theme::ACCENT_DARK,
                                    theme::ACCENT_SOFT,
                                ),
                            },
                            Mode::Fk => theme::pill(
                                ui,
                                "Tiempo real · FK",
                                theme::ACCENT_DARK,
                                theme::ACCENT_SOFT,
                            ),
                        }
                    });
                });
            });

        if export_clicked {
            self.tab = Tab::Step;
            self.export_assembly();
        }
    }

    fn sidebar(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("rc_sidebar")
            .exact_width(286.0)
            .resizable(false)
            .frame(
                egui::Frame::new()
                    .fill(theme::SIDEBAR)
                    .inner_margin(Margin::symmetric(16, 14)),
            )
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("rc_sidebar_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.spacing_mut().slider_width = 132.0;
                        ui.set_width(ui.available_width());

                        self.mode_switch(ui);
                        ui.add_space(10.0);
                        theme::hairline(ui);

                        theme::section_label(ui, "Articulaciones");
                        ui.add_space(4.0);
                        self.joints_editor(ui);

                        if self.mode == Mode::Ik {
                            ui.add_space(10.0);
                            theme::hairline(ui);
                            self.target_editor(ui);
                        }

                        ui.add_space(10.0);
                        theme::hairline(ui);
                        theme::section_label(ui, "Robot");
                        ui.add_space(5.0);
                        ui.label(
                            RichText::new("6R didáctico · DH clásico")
                                .size(11.5)
                                .color(theme::TEXT),
                        );
                        ui.label(
                            RichText::new("Eslabones simplificados para práctica")
                                .size(10.5)
                                .color(theme::MUTED),
                        );
                        ui.add_space(7.0);
                        if theme::add_outline_button(ui, "Editar parámetros DH").clicked() {
                            self.show_dh = true;
                        }
                        ui.add_space(5.0);
                        if theme::add_outline_button(ui, "Restablecer robot").clicked() {
                            self.reset_robot();
                        }

                        ui.add_space(10.0);
                        theme::hairline(ui);
                        theme::section_label(ui, "Vista");
                        ui.add_space(3.0);
                        ui.checkbox(&mut self.scene_options.show_grid, "Rejilla");
                        ui.checkbox(&mut self.scene_options.show_target, "Objetivo");
                        ui.checkbox(&mut self.scene_options.show_axes, "Ejes");
                        ui.add_space(5.0);
                        if theme::add_outline_button(ui, "Encuadrar robot").clicked() {
                            self.camera.fit(&self.parts);
                        }

                        ui.add_space(16.0);
                        theme::hairline(ui);
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("AP203 · mm")
                                    .font(theme::semi(9.0))
                                    .color(theme::FAINT),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.label(
                                    RichText::new(format!("v{}", env!("CARGO_PKG_VERSION")))
                                        .font(theme::mono(9.0))
                                        .color(theme::FAINT),
                                );
                            });
                        });
                    });
            });
    }

    fn mode_switch(&mut self, ui: &mut Ui) {
        theme::section_label(ui, "Movimiento");
        ui.add_space(5.0);

        let mut next = None;
        ui.horizontal(|ui| {
            let width = (ui.available_width() - 10.0) * 0.5;
            for (mode, label) in [(Mode::Fk, "Directa"), (Mode::Ik, "Inversa")] {
                let selected = self.mode == mode;
                let button = egui::Button::new(
                    RichText::new(label)
                        .font(theme::semi(11.5))
                        .color(if selected { theme::WHITE } else { theme::TEXT }),
                )
                .fill(if selected { theme::ACCENT } else { theme::CARD })
                .stroke(if selected {
                    Stroke::NONE
                } else {
                    Stroke::new(1.0_f32, theme::BORDER)
                })
                .corner_radius(8)
                .min_size(egui::vec2(width, 30.0));

                if ui.add(button).clicked() {
                    next = Some(mode);
                }
            }
        });

        if let Some(mode) = next {
            if mode != self.mode {
                self.mode = mode;
                self.ik = None;
                if mode == Mode::Ik {
                    self.sync_target_to_current();
                }
                self.dirty = true;
            }
        }
    }

    fn joints_editor(&mut self, ui: &mut Ui) {
        let editable = self.mode == Mode::Fk;
        for i in 0..N {
            let min = self.robot.q_min[i].to_degrees();
            let max = self.robot.q_max[i].to_degrees();
            let mut degrees = self.q[i].to_degrees();
            let mut changed = false;

            ui.horizontal(|ui| {
                ui.add_sized(
                    [22.0, 18.0],
                    egui::Label::new(
                        RichText::new(format!("J{}", i + 1))
                            .font(theme::semi(10.0))
                            .color(theme::MUTED),
                    ),
                );
                let response = ui.add_enabled(
                    editable,
                    egui::Slider::new(&mut degrees, min..=max)
                        .show_value(false)
                        .fixed_decimals(1),
                );
                if response.changed() {
                    changed = true;
                }
                ui.label(
                    RichText::new(format!("{degrees:>6.1}°"))
                        .font(theme::mono(10.0))
                        .color(if editable {
                            theme::TEXT
                        } else {
                            theme::ACCENT_DARK
                        }),
                );
            });

            if changed {
                self.q[i] = degrees.to_radians();
                self.dirty = true;
            }
        }

        if !editable {
            ui.add_space(3.0);
            theme::muted(ui, "Resueltas por IK · usa el modo Directa para editarlas");
        }
    }

    fn target_editor(&mut self, ui: &mut Ui) {
        theme::section_label(ui, "Objetivo");
        ui.add_space(4.0);

        let mut changed = false;
        changed |= slider_row(
            ui,
            "X",
            theme::DANGER,
            &mut self.target_pos[0],
            -1000.0,
            1000.0,
            " mm",
        );
        changed |= slider_row(
            ui,
            "Y",
            theme::SUCCESS,
            &mut self.target_pos[1],
            -1000.0,
            1000.0,
            " mm",
        );
        changed |= slider_row(
            ui,
            "Z",
            theme::ACCENT,
            &mut self.target_pos[2],
            -200.0,
            1300.0,
            " mm",
        );

        ui.add_space(5.0);
        ui.label(
            RichText::new("roll · pitch · yaw")
                .size(10.0)
                .color(theme::FAINT),
        );

        let mut rpy_deg = [
            self.target_rpy[0].to_degrees(),
            self.target_rpy[1].to_degrees(),
            self.target_rpy[2].to_degrees(),
        ];
        changed |= slider_row(ui, "R", theme::MUTED, &mut rpy_deg[0], -180.0, 180.0, "°");
        changed |= slider_row(ui, "P", theme::MUTED, &mut rpy_deg[1], -90.0, 90.0, "°");
        changed |= slider_row(ui, "Y", theme::MUTED, &mut rpy_deg[2], -180.0, 180.0, "°");

        if changed {
            for i in 0..3 {
                self.target_rpy[i] = rpy_deg[i].to_radians();
            }
            self.dirty = true;
        }

        ui.add_space(5.0);
        if ui
            .add(
                egui::Button::new(RichText::new("Usar pose actual").size(11.0))
                    .fill(theme::CARD)
                    .stroke(Stroke::new(1.0_f32, theme::BORDER))
                    .corner_radius(8)
                    .min_size(egui::vec2(ui.available_width(), 27.0)),
            )
            .clicked()
        {
            self.sync_target_to_current();
        }
    }

    fn right_panel(&mut self, ctx: &egui::Context) {
        egui::SidePanel::right("rc_calc")
            .default_width(382.0)
            .min_width(320.0)
            .max_width(460.0)
            .resizable(true)
            .frame(
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(Margin::symmetric(16, 14)),
            )
            .show(ctx, |ui| {
                self.tabs(ui);
                ui.add_space(12.0);
                egui::ScrollArea::vertical()
                    .id_salt("rc_calc_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| match self.tab {
                        Tab::Calculos => self.calculations_tab(ui),
                        Tab::Jacobiano => self.jacobian_tab(ui),
                        Tab::Step => self.step_tab(ui),
                        Tab::Enlace => self.link_tab(ui),
                    });
            });
    }

    fn tabs(&mut self, ui: &mut Ui) {
        let mut next = self.tab;
        let width = (ui.available_width() - 18.0) / 4.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            for (tab, label) in [
                (Tab::Calculos, "Cálculos"),
                (Tab::Jacobiano, "Jacobiano"),
                (Tab::Step, "STEP"),
                (Tab::Enlace, "Enlace"),
            ] {
                let selected = self.tab == tab;
                let button = egui::Button::new(
                    RichText::new(label)
                        .font(theme::semi(11.0))
                        .color(if selected { theme::TEXT } else { theme::MUTED }),
                )
                .fill(if selected {
                    theme::CARD
                } else {
                    Color32::TRANSPARENT
                })
                .stroke(if selected {
                    Stroke::new(1.0_f32, theme::BORDER)
                } else {
                    Stroke::NONE
                })
                .corner_radius(8)
                .min_size(egui::vec2(width, 30.0));

                if ui.add(button).clicked() {
                    next = tab;
                }
            }
        });
        self.tab = next;
    }

    fn calculations_tab(&mut self, ui: &mut Ui) {
        let mode = self.mode;
        let ik = self.ik;
        let fk = self.fk;

        card(ui, "Estado del solver", |ui| {
            if mode == Mode::Ik {
                if let Some(result) = ik {
                    if result.converged {
                        theme::pill(ui, "Convergido", theme::SUCCESS, theme::SUCCESS_SOFT);
                    } else {
                        theme::pill(ui, "Sin converger", theme::WARNING, theme::WARNING_SOFT);
                    }
                    ui.add_space(8.0);
                    theme::stat_row(
                        ui,
                        "Iteraciones",
                        &result.iterations.to_string(),
                        theme::TEXT,
                        true,
                    );
                    theme::stat_row(
                        ui,
                        "Error posición",
                        &format!("{:.4} mm", result.pos_error),
                        theme::TEXT,
                        true,
                    );
                    theme::stat_row(
                        ui,
                        "Error orientación",
                        &format!("{:.4}°", result.ori_error.to_degrees()),
                        theme::TEXT,
                        true,
                    );
                    theme::stat_row(
                        ui,
                        "Tiempo de resolución",
                        &format_duration(result.elapsed_us),
                        theme::ACCENT_DARK,
                        false,
                    );
                    ui.add_space(6.0);
                    trace_chart(ui, &result.trace, result.trace_len);
                } else {
                    theme::muted(ui, "Esperando la primera resolución...");
                }
            } else {
                theme::pill(
                    ui,
                    "Cinemática directa",
                    theme::ACCENT_DARK,
                    theme::ACCENT_SOFT,
                );
                ui.add_space(8.0);
                theme::stat_row(
                    ui,
                    "Tiempo FK",
                    &format_duration(self.fk_us),
                    theme::ACCENT_DARK,
                    false,
                );
                ui.add_space(4.0);
                theme::muted(ui, "Cambia a Inversa para resolver la pose objetivo.");
            }
        });

        let matrix_copy = matrix_string(&fk.end);
        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::card_title(ui, "Pose del efector");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    theme::copy_button(ui, "Copiar", &matrix_copy);
                });
            });
            ui.add_space(8.0);
            matrix_grid(ui, "tcp_matrix", &fk.end);
        });
        ui.add_space(12.0);

        card(ui, "Posición y orientación", |ui| {
            let rotation = fk.end.fixed_view::<3, 3>(0, 0).into_owned();
            let rpy = matrix_to_rpy(&rotation);
            ui.columns(2, |columns| {
                theme::section_label(&mut columns[0], "Posición");
                theme::stat_row(
                    &mut columns[0],
                    "X",
                    &format!("{:.2} mm", fk.end[(0, 3)]),
                    theme::TEXT,
                    true,
                );
                theme::stat_row(
                    &mut columns[0],
                    "Y",
                    &format!("{:.2} mm", fk.end[(1, 3)]),
                    theme::TEXT,
                    true,
                );
                theme::stat_row(
                    &mut columns[0],
                    "Z",
                    &format!("{:.2} mm", fk.end[(2, 3)]),
                    theme::TEXT,
                    true,
                );

                theme::section_label(&mut columns[1], "Orientación");
                theme::stat_row(
                    &mut columns[1],
                    "R",
                    &format!("{:.2}°", rpy[0].to_degrees()),
                    theme::TEXT,
                    true,
                );
                theme::stat_row(
                    &mut columns[1],
                    "P",
                    &format!("{:.2}°", rpy[1].to_degrees()),
                    theme::TEXT,
                    true,
                );
                theme::stat_row(
                    &mut columns[1],
                    "Yaw",
                    &format!("{:.2}°", rpy[2].to_degrees()),
                    theme::TEXT,
                    true,
                );
            });
        });

        card(ui, "Articulaciones", |ui| {
            egui::Grid::new("joint_readout_grid")
                .num_columns(3)
                .spacing([18.0, 9.0])
                .show(ui, |ui| {
                    for (i, &q) in self.q.iter().enumerate().take(3) {
                        joint_cell(ui, i, q);
                    }
                    ui.end_row();
                    for (i, &q) in self.q.iter().enumerate().skip(3) {
                        joint_cell(ui, i, q);
                    }
                    ui.end_row();
                });
        });

        card(ui, "Rendimiento y memoria", |ui| {
            let rss = self
                .rss
                .map(format_bytes)
                .unwrap_or_else(|| "—".to_string());
            theme::stat_row(
                ui,
                "Tiempo FK",
                &format_duration(self.fk_us),
                theme::TEXT,
                false,
            );
            theme::stat_row(
                ui,
                "Tiempo IK",
                &if self.mode == Mode::Ik {
                    format_duration(self.solve_us)
                } else {
                    "—".to_string()
                },
                theme::TEXT,
                false,
            );
            theme::stat_row(ui, "Memoria RSS", &rss, theme::TEXT, false);
            theme::stat_row(
                ui,
                "Precisión",
                "f64 · DLS amortiguado",
                theme::MUTED,
                false,
            );
        });
    }

    fn jacobian_tab(&mut self, ui: &mut Ui) {
        let jacobian = self.jacobian;
        let jacobian_copy = jacobian_string(&jacobian);

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::card_title(ui, "Jacobiano geométrico");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    theme::copy_button(ui, "Copiar", &jacobian_copy);
                });
            });
            ui.label(
                RichText::new("6×6 · columnas J1–J6 · filas v (mm/rad) y ω (rad/rad)")
                    .size(10.5)
                    .color(theme::MUTED),
            );
            ui.add_space(9.0);
            jacobian_grid(ui, &jacobian);
        });
        ui.add_space(12.0);

        card(ui, "Lectura del Jacobiano", |ui| {
            let lines = [
                "Cada columna representa cuánto se mueve el TCP al girar una articulación.",
                "Las tres primeras filas son velocidad lineal en mm por radián.",
                "Las tres últimas son velocidad angular en radianes por radián.",
                "El solver DLS usa este Jacobiano y una amortiguación para evitar saltos en singularidades.",
            ];
            for line in lines {
                ui.label(
                    RichText::new(format!("· {line}"))
                        .size(11.0)
                        .color(theme::MUTED),
                );
                ui.add_space(4.0);
            }
        });

        card(ui, "Estado", |ui| {
            theme::stat_row(
                ui,
                "Modo",
                if self.mode == Mode::Ik {
                    "Inversa (objetivo)"
                } else {
                    "Directa (articulaciones)"
                },
                theme::TEXT,
                false,
            );
            theme::stat_row(
                ui,
                "Jacobiano",
                &format!("{:.3e} norm", jacobian.norm()),
                theme::TEXT,
                true,
            );
            theme::stat_row(
                ui,
                "Recomputado",
                &format_duration(self.fk_us),
                theme::MUTED,
                false,
            );
        });
    }

    fn step_tab(&mut self, ui: &mut Ui) {
        let mut export_assembly = false;
        let mut export_parts = false;
        let mut open_folder_clicked = false;

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::card_title(ui, "Exportar geometría");
            ui.add_space(5.0);
            ui.label(
                RichText::new("STEP AP203 · sólidos facetados · unidades mm")
                    .size(11.0)
                    .color(theme::MUTED),
            );
            ui.add_space(9.0);
            ui.label(
                RichText::new("Carpeta de salida")
                    .font(theme::semi(10.0))
                    .color(theme::MUTED),
            );
            ui.add(
                egui::TextEdit::singleline(&mut self.export_dir)
                    .font(theme::mono(10.5))
                    .text_color(theme::TEXT)
                    .background_color(theme::CARD_ALT)
                    .margin(Margin::symmetric(8, 5))
                    .desired_width(f32::INFINITY),
            );
            ui.add_space(4.0);
            ui.label(
                RichText::new("La carpeta se crea automáticamente si no existe.")
                    .size(10.0)
                    .color(theme::FAINT),
            );
            ui.add_space(9.0);

            ui.horizontal(|ui| {
                let width = (ui.available_width() - 8.0) * 0.5;
                let button = egui::Button::new(
                    RichText::new("Ensamblaje")
                        .font(theme::semi(11.0))
                        .color(theme::WHITE),
                )
                .fill(theme::ACCENT)
                .stroke(Stroke::NONE)
                .corner_radius(8)
                .min_size(egui::vec2(width, 31.0));
                if ui.add(button).clicked() {
                    export_assembly = true;
                }

                let button = egui::Button::new(
                    RichText::new("7 piezas")
                        .font(theme::semi(11.0))
                        .color(theme::TEXT),
                )
                .fill(theme::CARD_ALT)
                .stroke(Stroke::new(1.0_f32, theme::BORDER_STRONG))
                .corner_radius(8)
                .min_size(egui::vec2(width, 31.0));
                if ui.add(button).clicked() {
                    export_parts = true;
                }
            });

            ui.add_space(6.0);
            ui.checkbox(&mut self.open_after_export, "Abrir carpeta al exportar");
        });
        ui.add_space(12.0);

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::card_title(ui, "Registro");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if self.last_export_dir.is_some()
                        && theme::add_outline_button(ui, "Abrir carpeta").clicked()
                    {
                        open_folder_clicked = true;
                    }
                });
            });
            ui.add_space(8.0);
            if self.export_log.is_empty() {
                theme::muted(ui, "Aún no has exportado ninguna pieza.");
            } else {
                for entry in &self.export_log {
                    ui.horizontal(|ui| {
                        let (rect, _) =
                            ui.allocate_exact_size(egui::vec2(7.0, 7.0), Sense::hover());
                        ui.painter().circle_filled(
                            rect.center(),
                            3.2,
                            if entry.ok {
                                theme::SUCCESS
                            } else {
                                theme::DANGER
                            },
                        );
                        ui.label(RichText::new(&entry.text).size(10.5).color(if entry.ok {
                            theme::TEXT
                        } else {
                            theme::DANGER
                        }));
                    });
                    ui.add_space(4.0);
                }
            }
        });
        ui.add_space(12.0);

        card(ui, "Formato de intercambio", |ui| {
            for (label, value) in [
                ("Esquema", "AP203 · CONFIG_CONTROL_DESIGN"),
                ("Geometría", "B-Rep facetado"),
                ("Unidades", "milímetros"),
                ("Contenido", "ensamblaje o 7 piezas"),
            ] {
                theme::stat_row(ui, label, value, theme::TEXT, false);
            }
            ui.add_space(5.0);
            ui.label(
                RichText::new(
                    "Los cilindros se aproximan con caras planas. Se abre en FreeCAD, SolidWorks o Inventor; no es un diseño fabricable.",
                )
                .size(10.5)
                .color(theme::MUTED),
            );
        });

        if export_assembly {
            self.export_assembly();
        }
        if export_parts {
            self.export_parts();
        }
        if open_folder_clicked {
            self.open_export_folder();
        }
    }

    fn link_tab(&mut self, ui: &mut Ui) {
        let mut connect = false;
        let mut disconnect = false;
        let mut send = false;
        let mut stop = false;
        let mut clear_log = false;

        let connected = self.link.is_connected();
        let connecting = self.link.status == LinkStatus::Connecting;

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::card_title(ui, "Conexión ESP32");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    match self.link.status {
                        LinkStatus::Connected => {
                            theme::pill(ui, "Conectado", theme::SUCCESS, theme::SUCCESS_SOFT)
                        }
                        LinkStatus::Connecting => {
                            theme::pill(ui, "Conectando", theme::WARNING, theme::WARNING_SOFT)
                        }
                        LinkStatus::Disconnected => {
                            theme::pill(ui, "Sin conexión", theme::MUTED, theme::CARD_ALT)
                        }
                    }
                });
            });
            ui.add_space(4.0);
            ui.label(
                RichText::new("WiFi · protocolo de texto sobre TCP")
                    .size(10.5)
                    .color(theme::MUTED),
            );
            ui.add_space(9.0);

            ui.add_enabled_ui(!connected && !connecting, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Host").size(11.0).color(theme::MUTED));
                    ui.add(
                        egui::TextEdit::singleline(&mut self.link.host)
                            .font(theme::mono(10.5))
                            .desired_width(168.0),
                    );
                    ui.label(RichText::new("Puerto").size(11.0).color(theme::MUTED));
                    ui.add(
                        egui::DragValue::new(&mut self.link.port)
                            .range(1..=65535)
                            .speed(1.0),
                    );
                });
            });

            ui.add_space(8.0);
            let label = if connected {
                "Desconectar"
            } else if connecting {
                "Conectando…"
            } else {
                "Conectar"
            };
            let button = egui::Button::new(
                RichText::new(label)
                    .font(theme::semi(12.0))
                    .color(if connected { theme::TEXT } else { theme::WHITE }),
            )
            .fill(if connected {
                theme::CARD_ALT
            } else {
                theme::ACCENT
            })
            .stroke(if connected {
                Stroke::new(1.0_f32, theme::BORDER_STRONG)
            } else {
                Stroke::NONE
            })
            .corner_radius(9)
            .min_size(egui::vec2(ui.available_width(), 31.0));
            if ui.add_enabled(!connecting, button).clicked() {
                if connected {
                    disconnect = true;
                } else {
                    connect = true;
                }
            }

            if let Some(device) = &self.link.device {
                ui.add_space(7.0);
                ui.label(
                    RichText::new(format!("Dispositivo: {device}"))
                        .font(theme::semi(10.5))
                        .color(theme::TEXT),
                );
            }
            if let Some(peer) = &self.link.peer {
                ui.label(
                    RichText::new(format!("Sesión TCP: {peer}"))
                        .font(theme::mono(9.5))
                        .color(theme::FAINT),
                );
            }

            ui.add_space(7.0);
            theme::stat_row(
                ui,
                "Poses enviadas",
                &self.link.sent.to_string(),
                theme::TEXT,
                true,
            );
            theme::stat_row(
                ui,
                "Tramas de estado",
                &self.link.received.to_string(),
                theme::TEXT,
                true,
            );
        });
        ui.add_space(12.0);

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::card_title(ui, "Control");
            ui.add_space(7.0);
            ui.add_enabled_ui(!self.link.follow_feedback, |ui| {
                ui.checkbox(
                    &mut self.link.auto_send,
                    "Enviar automáticamente al mover el robot",
                );
            });
            ui.checkbox(
                &mut self.link.follow_feedback,
                "Seguir la telemetría del ESP32",
            );
            if self.link.follow_feedback {
                theme::muted(
                    ui,
                    "La telemetría sustituye la pose actual y cambia a modo Directa.",
                );
            }
            ui.add_space(7.0);

            ui.horizontal(|ui| {
                let width = (ui.available_width() - 8.0) * 0.5;
                let send_button = egui::Button::new(
                    RichText::new("Enviar pose")
                        .font(theme::semi(11.0))
                        .color(theme::WHITE),
                )
                .fill(theme::ACCENT)
                .stroke(Stroke::NONE)
                .corner_radius(8)
                .min_size(egui::vec2(width, 31.0));
                if ui.add_enabled(connected, send_button).clicked() {
                    send = true;
                }

                let stop_button = egui::Button::new(
                    RichText::new("STOP")
                        .font(theme::semi(11.0))
                        .color(theme::DANGER),
                )
                .fill(theme::CARD_ALT)
                .stroke(Stroke::new(1.0_f32, theme::DANGER))
                .corner_radius(8)
                .min_size(egui::vec2(width, 31.0));
                if ui.add_enabled(connected, stop_button).clicked() {
                    stop = true;
                }
            });
            ui.add_space(5.0);
            theme::muted(
                ui,
                "STOP detiene el movimiento en la placa. Mantén una parada de emergencia física.",
            );
        });
        ui.add_space(12.0);

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::card_title(ui, "Objetivo y telemetría");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if let Some(at) = self.link.state_at {
                        let age = at.elapsed().as_millis();
                        let (color, text) = if age < 1200 {
                            (theme::SUCCESS, format!("hace {age} ms"))
                        } else {
                            (
                                theme::WARNING,
                                format!("sin datos · {:.1} s", age as f64 / 1000.0),
                            )
                        };
                        ui.label(RichText::new(text).font(theme::mono(9.0)).color(color));
                    }
                });
            });
            ui.add_space(7.0);

            egui::Grid::new("rc_link_grid")
                .num_columns(4)
                .spacing([10.0, 6.0])
                .show(ui, |ui| {
                    for header in ["", "Objetivo", "Real", "Δ"] {
                        ui.label(
                            RichText::new(header)
                                .font(theme::semi(9.0))
                                .color(theme::FAINT),
                        );
                    }
                    ui.end_row();

                    for i in 0..N {
                        ui.label(
                            RichText::new(format!("J{}", i + 1))
                                .font(theme::semi(9.5))
                                .color(theme::MUTED),
                        );
                        let target = self.q[i].to_degrees();
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.label(
                                RichText::new(format!("{target:>7.1}°"))
                                    .font(theme::mono(10.0))
                                    .color(theme::TEXT),
                            );
                        });
                        if let Some(actual) = self.link.actual {
                            let real = actual[i];
                            let delta = real - target;
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.label(
                                    RichText::new(format!("{real:>7.1}°"))
                                        .font(theme::mono(10.0))
                                        .color(theme::ACCENT_DARK),
                                );
                            });
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.label(
                                    RichText::new(format!("{delta:>+6.1}°"))
                                        .font(theme::mono(9.5))
                                        .color(if delta.abs() > 2.0 {
                                            theme::WARNING
                                        } else {
                                            theme::FAINT
                                        }),
                                );
                            });
                        } else {
                            ui.label(RichText::new("—").size(10.0).color(theme::FAINT));
                            ui.label(RichText::new("—").size(10.0).color(theme::FAINT));
                        }
                        ui.end_row();
                    }
                });

            if self.link.actual.is_none() {
                ui.add_space(5.0);
                theme::muted(
                    ui,
                    "Sin telemetría. Conecta con el ESP32 y espera las tramas STATE.",
                );
            }
        });
        ui.add_space(12.0);

        theme::card_frame().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::card_title(ui, "Registro del enlace");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if !self.link.log.is_empty()
                        && theme::add_outline_button(ui, "Limpiar").clicked()
                    {
                        clear_log = true;
                    }
                });
            });
            ui.add_space(7.0);
            if self.link.log.is_empty() {
                theme::muted(ui, "Aún no hay actividad.");
            } else {
                for entry in &self.link.log {
                    ui.horizontal(|ui| {
                        let (rect, _) =
                            ui.allocate_exact_size(egui::vec2(7.0, 7.0), Sense::hover());
                        ui.painter().circle_filled(
                            rect.center(),
                            3.2,
                            if entry.ok {
                                theme::SUCCESS
                            } else {
                                theme::DANGER
                            },
                        );
                        ui.label(RichText::new(&entry.text).size(10.5).color(if entry.ok {
                            theme::TEXT
                        } else {
                            theme::DANGER
                        }));
                    });
                    ui.add_space(4.0);
                }
            }
            ui.add_space(3.0);
            ui.label(
                RichText::new("Guía y protocolo: docs/MICROCONTROLADORES.md")
                    .size(9.5)
                    .color(theme::FAINT),
            );
        });

        if connect {
            if let Err(error) = self.link.connect() {
                self.toast(Err(error));
            }
        }
        if disconnect {
            self.link.disconnect();
            self.toast(Ok("Enlace cerrado".to_string()));
        }
        if send {
            let q_deg = self.q.map(f64::to_degrees);
            if self.link.send_pose_deg(q_deg) {
                self.toast(Ok("Pose enviada al ESP32".to_string()));
            } else {
                self.toast(Err("No se pudo enviar la pose".to_string()));
            }
        }
        if stop {
            if self.link.stop_motion() {
                self.toast(Ok("STOP enviado al ESP32".to_string()));
            } else {
                self.toast(Err("No se pudo enviar STOP".to_string()));
            }
        }
        if clear_log {
            self.link.log.clear();
        }
    }

    fn poll_link(&mut self) {
        let Some(q_deg) = self.link.poll() else {
            return;
        };
        if !self.link.follow_feedback {
            return;
        }

        for (index, value) in q_deg.iter().enumerate() {
            self.q[index] = value.to_radians();
        }
        self.mode = Mode::Fk;
        self.ik = None;
        self.sync_target_to_current();
    }

    fn auto_send_link(&mut self) {
        if !self.link.is_connected() || !self.link.auto_send || self.link.follow_feedback {
            return;
        }

        let q_deg = self.q.map(f64::to_degrees);
        if self.link.last_sent_q == Some(q_deg) {
            return;
        }
        if let Some(last) = self.link.last_send_at {
            if last.elapsed() < Duration::from_millis(100) {
                return;
            }
        }
        self.link.send_pose_deg(q_deg);
    }

    fn central(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(Margin::symmetric(18, 12)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Vista 3D")
                            .font(theme::semi(15.0))
                            .color(theme::TEXT),
                    );
                    ui.add_space(8.0);
                    ui.label(
                        RichText::new(if self.mode == Mode::Ik {
                            "objetivo activo"
                        } else {
                            "pose directa"
                        })
                        .size(10.5)
                        .color(theme::MUTED),
                    );

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui
                            .add(
                                egui::Button::new(RichText::new("Reiniciar vista").size(10.5))
                                    .fill(Color32::TRANSPARENT)
                                    .stroke(Stroke::NONE)
                                    .corner_radius(6),
                            )
                            .clicked()
                        {
                            self.camera.reset();
                        }
                        if ui
                            .add(
                                egui::Button::new(RichText::new("Encuadrar").size(10.5))
                                    .fill(theme::CARD)
                                    .stroke(Stroke::new(1.0_f32, theme::BORDER))
                                    .corner_radius(7)
                                    .min_size(egui::vec2(78.0, 25.0)),
                            )
                            .clicked()
                        {
                            self.camera.fit(&self.parts);
                        }
                    });
                });

                ui.add_space(7.0);
                let target = if self.mode == Mode::Ik {
                    Some(&self.target)
                } else {
                    None
                };
                viewport::draw(
                    ui,
                    &self.parts,
                    &mut self.camera,
                    &self.fk.end,
                    target,
                    self.scene_options,
                );
            });
    }

    fn status_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("rc_status")
            .exact_height(28.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::SIDEBAR)
                    .inner_margin(Margin::symmetric(18, 4)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Rust nativo · cálculo en tiempo real")
                            .size(10.0)
                            .color(theme::MUTED),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!("v{}", env!("CARGO_PKG_VERSION")))
                                .font(theme::mono(9.5))
                                .color(theme::FAINT),
                        );
                        ui.label(RichText::new("·").size(10.0).color(theme::FAINT));
                        ui.label(
                            RichText::new(
                                self.rss
                                    .map(format_bytes)
                                    .unwrap_or_else(|| "—".to_string()),
                            )
                            .font(theme::mono(9.5))
                            .color(theme::MUTED),
                        );
                        ui.label(
                            RichText::new("RSS")
                                .font(theme::semi(9.0))
                                .color(theme::FAINT),
                        );
                        ui.label(RichText::new("·").size(10.0).color(theme::FAINT));
                        ui.label(
                            RichText::new(format_duration(if self.mode == Mode::Ik {
                                self.solve_us
                            } else {
                                self.fk_us
                            }))
                            .font(theme::mono(9.5))
                            .color(theme::MUTED),
                        );
                        ui.label(
                            RichText::new(if self.mode == Mode::Ik { "IK" } else { "FK" })
                                .font(theme::semi(9.0))
                                .color(theme::FAINT),
                        );
                    });
                });
            });
    }

    fn dh_window(&mut self, ctx: &egui::Context) {
        if !self.show_dh {
            return;
        }

        let mut open = self.show_dh;
        let mut robot = self.robot;
        let mut changed = false;
        let mut close_clicked = false;

        egui::Window::new("Parámetros DH")
            .collapsible(false)
            .resizable(false)
            .default_width(760.0)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(
                        "Convención clásica: A = RotZ(θ) · TransZ(d) · TransX(a) · RotX(α). Longitudes en mm y ángulos en grados.",
                    )
                    .size(11.0)
                    .color(theme::MUTED),
                );
                ui.add_space(10.0);

                egui::Grid::new("dh_edit_grid")
                    .num_columns(7)
                    .spacing([14.0, 8.0])
                    .show(ui, |ui| {
                        for header in ["Joint", "θ offset", "d", "a", "α", "q min", "q max"] {
                            ui.label(
                                RichText::new(header)
                                    .font(theme::semi(10.0))
                                    .color(theme::MUTED),
                            );
                        }
                        ui.end_row();

                        for i in 0..N {
                            ui.label(
                                RichText::new(format!("J{}", i + 1))
                                    .font(theme::semi(10.5))
                                    .color(theme::TEXT),
                            );

                            let mut theta = robot.dh[i].theta_offset.to_degrees();
                            if ui
                                .add(
                                    egui::DragValue::new(&mut theta)
                                        .speed(0.5)
                                        .range(-360.0..=360.0)
                                        .suffix("°")
                                        .fixed_decimals(1),
                                )
                                .changed()
                            {
                                robot.dh[i].theta_offset = theta.to_radians();
                                changed = true;
                            }

                            if ui
                                .add(
                                    egui::DragValue::new(&mut robot.dh[i].d)
                                        .speed(1.0)
                                        .range(-2000.0..=2000.0)
                                        .suffix(" mm")
                                        .fixed_decimals(1),
                                )
                                .changed()
                            {
                                changed = true;
                            }

                            if ui
                                .add(
                                    egui::DragValue::new(&mut robot.dh[i].a)
                                        .speed(1.0)
                                        .range(-2000.0..=2000.0)
                                        .suffix(" mm")
                                        .fixed_decimals(1),
                                )
                                .changed()
                            {
                                changed = true;
                            }

                            let mut alpha = robot.dh[i].alpha.to_degrees();
                            if ui
                                .add(
                                    egui::DragValue::new(&mut alpha)
                                        .speed(0.5)
                                        .range(-180.0..=180.0)
                                        .suffix("°")
                                        .fixed_decimals(1),
                                )
                                .changed()
                            {
                                robot.dh[i].alpha = alpha.to_radians();
                                changed = true;
                            }

                            let mut qmin = robot.q_min[i].to_degrees();
                            if ui
                                .add(
                                    egui::DragValue::new(&mut qmin)
                                        .speed(0.5)
                                        .range(-360.0..=360.0)
                                        .suffix("°")
                                        .fixed_decimals(1),
                                )
                                .changed()
                            {
                                robot.q_min[i] = qmin.to_radians();
                                changed = true;
                            }

                            let mut qmax = robot.q_max[i].to_degrees();
                            if ui
                                .add(
                                    egui::DragValue::new(&mut qmax)
                                        .speed(0.5)
                                        .range(-360.0..=360.0)
                                        .suffix("°")
                                        .fixed_decimals(1),
                                )
                                .changed()
                            {
                                robot.q_max[i] = qmax.to_radians();
                                changed = true;
                            }

                            if robot.q_min[i] >= robot.q_max[i] {
                                robot.q_max[i] = robot.q_min[i] + 0.001;
                            }

                            ui.end_row();
                        }
                    });

                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    if theme::add_outline_button(ui, "Restablecer DH").clicked() {
                        robot = Robot::default_robot();
                        changed = true;
                    }
                    if theme::add_accent_button(ui, "Cerrar").clicked() {
                        close_clicked = true;
                    }
                });
            });

        self.show_dh = open && !close_clicked;
        if changed {
            self.robot = robot;
            self.robot.clamp_q(&mut self.q);
            self.dirty = true;
        }
    }

    fn draw_toast(&mut self, ctx: &egui::Context) {
        let Some(toast) = &self.toast else {
            return;
        };
        if toast.at.elapsed() > Duration::from_secs(4) {
            self.toast = None;
            return;
        }

        let text = toast.text.clone();
        let ok = toast.ok;

        egui::Area::new(egui::Id::new("rc_toast"))
            .anchor(Align2::RIGHT_TOP, egui::vec2(-22.0, 84.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(theme::CARD)
                    .stroke(Stroke::new(1.0_f32, theme::BORDER))
                    .corner_radius(11)
                    .inner_margin(Margin::symmetric(13, 10))
                    .shadow(egui::epaint::Shadow {
                        offset: [0, 4],
                        blur: 20,
                        spread: 0,
                        color: Color32::from_black_alpha(26),
                    })
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            let (rect, _) =
                                ui.allocate_exact_size(egui::vec2(8.0, 8.0), Sense::hover());
                            ui.painter().circle_filled(
                                rect.center(),
                                3.5,
                                if ok { theme::SUCCESS } else { theme::DANGER },
                            );
                            ui.label(RichText::new(text).size(11.0).color(if ok {
                                theme::TEXT
                            } else {
                                theme::DANGER
                            }));
                        });
                    });
            });

        ctx.request_repaint_after(Duration::from_millis(350));
    }
}

impl eframe::App for RobotCraftApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.frames += 1;
        if let Some(path) = self.capture_path.clone() {
            if self.frames == 8 {
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
            }
            let events = ctx.input(|input| input.raw.events.clone());
            for event in events {
                if let egui::Event::Screenshot { image, .. } = event {
                    match save_ppm(&path, &image) {
                        Ok(()) => eprintln!("captura guardada en {path}"),
                        Err(error) => eprintln!("no se pudo guardar la captura: {error}"),
                    }
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            }
            ctx.request_repaint_after(Duration::from_millis(16));
        }

        self.poll_link();

        if self.dirty {
            self.recompute();
        }
        self.auto_send_link();

        if self.stats_at.elapsed() > Duration::from_millis(900) {
            self.rss = memory_stats::memory_stats().map(|stats| stats.physical_mem as u64);
            self.stats_at = Instant::now();
        }

        self.top_bar(ctx);
        self.status_bar(ctx);
        self.sidebar(ctx);
        self.right_panel(ctx);
        self.central(ctx);
        self.dh_window(ctx);
        self.draw_toast(ctx);

        if self.link.is_active() {
            ctx.request_repaint_after(Duration::from_millis(50));
        } else {
            ctx.request_repaint_after(Duration::from_millis(500));
        }
    }
}

fn card(ui: &mut Ui, title: &str, add: impl FnOnce(&mut Ui)) {
    theme::card_frame().show(ui, |ui| {
        ui.set_width(ui.available_width());
        theme::card_title(ui, title);
        ui.add_space(8.0);
        add(ui);
    });
    ui.add_space(12.0);
}

fn slider_row(
    ui: &mut Ui,
    label: &str,
    color: Color32,
    value: &mut f64,
    min: f64,
    max: f64,
    suffix: &str,
) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.add_sized(
            [18.0, 18.0],
            egui::Label::new(RichText::new(label).font(theme::semi(10.0)).color(color)),
        );
        if ui
            .add(
                egui::Slider::new(value, min..=max)
                    .show_value(false)
                    .fixed_decimals(1)
                    .clamping(egui::SliderClamping::Edits),
            )
            .changed()
        {
            changed = true;
        }
        ui.label(
            RichText::new(format!("{value:>6.1}{suffix}"))
                .font(theme::mono(10.0))
                .color(theme::TEXT),
        );
    });
    changed
}

fn matrix_grid(ui: &mut Ui, id: &str, matrix: &Mat4) {
    egui::Grid::new(id)
        .num_columns(5)
        .spacing([7.0, 5.0])
        .show(ui, |ui| {
            ui.label("");
            for label in ["X", "Y", "Z", "W"] {
                ui.label(
                    RichText::new(label)
                        .font(theme::semi(9.5))
                        .color(theme::FAINT),
                );
            }
            ui.end_row();

            for (row, label) in ["X", "Y", "Z", "W"].iter().enumerate() {
                ui.label(
                    RichText::new(*label)
                        .font(theme::semi(9.5))
                        .color(theme::MUTED),
                );
                for column in 0..4 {
                    ui.label(
                        RichText::new(format!("{:>8.2}", matrix[(row, column)]))
                            .font(theme::mono(10.0))
                            .color(theme::TEXT),
                    );
                }
                ui.end_row();
            }
        });
}

fn jacobian_grid(ui: &mut Ui, jacobian: &Mat6) {
    egui::Grid::new("jacobian_values")
        .num_columns(7)
        .spacing([4.0, 5.0])
        .show(ui, |ui| {
            ui.label("");
            for column in 0..6 {
                ui.label(
                    RichText::new(format!("J{}", column + 1))
                        .font(theme::semi(9.0))
                        .color(theme::FAINT),
                );
            }
            ui.end_row();

            for (row, label) in ["vx", "vy", "vz", "wx", "wy", "wz"].iter().enumerate() {
                ui.label(
                    RichText::new(*label)
                        .font(theme::semi(9.0))
                        .color(theme::MUTED),
                );
                for column in 0..6 {
                    ui.label(
                        RichText::new(format!("{:>7.1}", jacobian[(row, column)]))
                            .font(theme::mono(9.0))
                            .color(theme::TEXT),
                    );
                }
                ui.end_row();
            }
        });
}

fn trace_chart(ui: &mut Ui, trace: &[f64; robotcraft_core::kinematics::TRACE_MAX], len: usize) {
    let height = 46.0;
    let (rect, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), height), Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(rect, 8.0, theme::CARD_ALT);

    if len == 0 {
        return;
    }

    painter.line_segment(
        [
            egui::pos2(rect.left() + 7.0, rect.bottom() - 7.0),
            egui::pos2(rect.right() - 7.0, rect.bottom() - 7.0),
        ],
        Stroke::new(1.0_f32, theme::BORDER),
    );

    let values: Vec<f32> = trace[..len.min(trace.len())]
        .iter()
        .map(|value| value.max(1e-12).log10() as f32)
        .collect();
    let min = values.iter().copied().fold(f32::INFINITY, f32::min);
    let max = values.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    let span = (max - min).max(0.15);

    let mut points = Vec::with_capacity(values.len());
    for (index, value) in values.iter().enumerate() {
        let x = if values.len() <= 1 {
            rect.center().x
        } else {
            rect.left() + 7.0 + (rect.width() - 14.0) * index as f32 / (values.len() - 1) as f32
        };
        let y = rect.bottom() - 7.0 - ((*value - min) / span) * (rect.height() - 14.0);
        points.push(egui::pos2(x, y));
    }

    if points.len() > 1 {
        painter.add(egui::Shape::line(
            points.clone(),
            Stroke::new(1.6_f32, theme::ACCENT),
        ));
    }
    if let Some(last) = points.last() {
        painter.circle_filled(*last, 2.7, theme::ACCENT);
    }
}

fn joint_cell(ui: &mut Ui, index: usize, angle: f64) {
    ui.vertical(|ui| {
        ui.label(
            RichText::new(format!("J{}", index + 1))
                .font(theme::semi(9.5))
                .color(theme::MUTED),
        );
        ui.label(
            RichText::new(format!("{:>6.1}°", angle.to_degrees()))
                .font(theme::mono(12.0))
                .color(theme::TEXT),
        );
    });
}

fn pose_to_ui(transform: &Mat4) -> ([f64; 3], [f64; 3]) {
    let position = [transform[(0, 3)], transform[(1, 3)], transform[(2, 3)]];
    let rotation = transform.fixed_view::<3, 3>(0, 0).into_owned();
    let rpy = matrix_to_rpy(&rotation);
    (position, rpy)
}

fn matrix_string(matrix: &Mat4) -> String {
    let mut text = String::new();
    for row in 0..4 {
        for column in 0..4 {
            if column > 0 {
                text.push(' ');
            }
            text.push_str(&format!("{:>10.4}", matrix[(row, column)]));
        }
        text.push('\n');
    }
    text
}

fn jacobian_string(jacobian: &Mat6) -> String {
    let mut text = String::new();
    for row in 0..6 {
        for column in 0..6 {
            if column > 0 {
                text.push(' ');
            }
            text.push_str(&format!("{:>10.4}", jacobian[(row, column)]));
        }
        text.push('\n');
    }
    text
}

fn export_summary(label: &str, report: &StepReport) -> String {
    format!(
        "{label}: {} sólidos · {} caras · {:.1} KB",
        report.solids,
        report.faces,
        report.bytes as f64 / 1024.0
    )
}

fn format_duration(microseconds: f64) -> String {
    if !microseconds.is_finite() {
        "—".to_string()
    } else if microseconds < 1000.0 {
        format!("{microseconds:.0} µs")
    } else {
        format!("{:.2} ms", microseconds / 1000.0)
    }
}

fn format_bytes(bytes: u64) -> String {
    let megabytes = bytes as f64 / (1024.0 * 1024.0);
    if megabytes < 10.0 {
        format!("{megabytes:.1} MB")
    } else {
        format!("{megabytes:.0} MB")
    }
}

fn default_export_dir() -> String {
    let home = std::env::var("HOME")
        .or_else(|_| std::env::var("USERPROFILE"))
        .unwrap_or_else(|_| ".".to_string());
    Path::new(&home)
        .join("RobotCraft")
        .join("exports")
        .to_string_lossy()
        .into_owned()
}

fn save_ppm(path: &str, image: &egui::ColorImage) -> std::io::Result<()> {
    let [width, height] = image.size;
    let mut bytes = Vec::with_capacity(width * height * 3 + 32);
    bytes.extend_from_slice(format!("P6\n{width} {height}\n255\n").as_bytes());
    for pixel in &image.pixels {
        let [r, g, b, _] = pixel.to_array();
        bytes.extend_from_slice(&[r, g, b]);
    }
    std::fs::write(path, bytes)
}

fn open_folder(path: &Path) {
    #[cfg(target_os = "linux")]
    let program = "xdg-open";
    #[cfg(target_os = "macos")]
    let program = "open";
    #[cfg(target_os = "windows")]
    let program = "explorer";

    let _ = std::process::Command::new(program).arg(path).spawn();
}
