//! Visor 3D por software: proyección en perspectiva y pintado de caras
//! convexas ordenadas por profundidad. Sin GPU ni motores 3D externos.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, FontId, Pos2, Rect, Sense, Shape, Stroke,
    StrokeKind, Ui,
};
use nalgebra::{Matrix4, Vector3};
use robotcraft_core::{Part, GROUND_Z};

use crate::theme;

const FOV: f32 = 0.72;
const NEAR: f32 = 1.0;

#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub center: Vector3<f32>,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: -0.72,
            pitch: 0.33,
            distance: 2200.0,
            center: Vector3::new(240.0, 0.0, 340.0),
        }
    }
}

impl Camera {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn fit(&mut self, parts: &[Part]) {
        let mut min = Vector3::repeat(f32::INFINITY);
        let mut max = Vector3::repeat(f32::NEG_INFINITY);
        for part in parts {
            for solid in &part.solids {
                for vertex in &solid.vertices {
                    min.x = min.x.min(vertex[0] as f32);
                    min.y = min.y.min(vertex[1] as f32);
                    min.z = min.z.min(vertex[2] as f32);
                    max.x = max.x.max(vertex[0] as f32);
                    max.y = max.y.max(vertex[1] as f32);
                    max.z = max.z.max(vertex[2] as f32);
                }
            }
        }
        if !min.iter().all(|v| v.is_finite()) || !max.iter().all(|v| v.is_finite()) {
            self.reset();
            return;
        }

        self.center = (min + max) * 0.5;
        let radius = ((max - min).norm() * 0.5).max(220.0);
        self.distance = (radius / (FOV * 0.5).sin() * 1.0).clamp(900.0, 7000.0);
        self.yaw = -0.72;
        self.pitch = 0.33;
    }

    fn eye(&self) -> Vector3<f32> {
        let cp = self.pitch.cos();
        self.center
            + Vector3::new(cp * self.yaw.cos(), cp * self.yaw.sin(), self.pitch.sin())
                * self.distance
    }

    fn forward(&self) -> Vector3<f32> {
        (self.center - self.eye()).normalize()
    }

    fn right(&self) -> Vector3<f32> {
        self.forward()
            .cross(&Vector3::new(0.0, 0.0, 1.0))
            .normalize()
    }

    fn up(&self) -> Vector3<f32> {
        self.right().cross(&self.forward()).normalize()
    }

    fn project(&self, rect: Rect, point: Vector3<f32>) -> Option<Pos2> {
        let offset = point - self.eye();
        let depth = offset.dot(&self.forward());
        if !depth.is_finite() || depth <= NEAR {
            return None;
        }
        let focal = rect.height() * 0.5 / (FOV * 0.5).tan();
        let x = offset.dot(&self.right());
        let y = offset.dot(&self.up());
        Some(egui::pos2(
            rect.center().x + x * focal / depth,
            rect.center().y - y * focal / depth,
        ))
    }

    fn handle_input(&mut self, ui: &Ui, response: &egui::Response, rect: Rect) {
        if response.dragged_by(egui::PointerButton::Primary) {
            let delta = ui.input(|i| i.pointer.delta());
            self.yaw -= delta.x * 0.007;
            self.pitch = (self.pitch + delta.y * 0.006).clamp(0.04, 1.42);
            ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        } else if response.dragged_by(egui::PointerButton::Secondary) {
            let delta = ui.input(|i| i.pointer.delta());
            let scale = self.distance * (FOV * 0.5).tan() * 2.0 / rect.height().max(1.0);
            self.center -= self.right() * (delta.x * scale);
            self.center += self.up() * (delta.y * scale);
            ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        } else if response.hovered() {
            ui.ctx().set_cursor_icon(CursorIcon::Grab);
        }

        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.01 {
                self.distance = (self.distance * (-scroll * 0.0012).exp()).clamp(450.0, 7500.0);
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SceneOptions {
    pub show_grid: bool,
    pub show_target: bool,
    pub show_axes: bool,
}

impl Default for SceneOptions {
    fn default() -> Self {
        Self {
            show_grid: true,
            show_target: true,
            show_axes: true,
        }
    }
}

struct FaceDraw {
    points: Vec<Pos2>,
    depth: f32,
    color: Color32,
}

pub fn draw(
    ui: &mut Ui,
    parts: &[Part],
    camera: &mut Camera,
    end: &Matrix4<f64>,
    target: Option<&Matrix4<f64>>,
    options: SceneOptions,
) {
    let size = ui.available_size();
    if size.x < 32.0 || size.y < 32.0 {
        return;
    }

    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    camera.handle_input(ui, &response, rect);

    let painter = ui.painter_at(rect.shrink(1.0));
    painter.rect(
        rect,
        CornerRadius::same(16),
        theme::CANVAS,
        Stroke::new(1.0_f32, theme::BORDER),
        StrokeKind::Inside,
    );

    if options.show_grid {
        draw_ground(&painter, camera, rect);
    }
    draw_shadow(&painter, camera, rect);

    if options.show_axes {
        draw_world_axes(&painter, camera, rect);
    }

    draw_robot(&painter, camera, rect, parts);
    draw_frame(&painter, camera, rect, end, 78.0, 185);

    if options.show_target {
        if let Some(target) = target {
            draw_target(&painter, camera, rect, target);
        }
    }

    draw_hud(
        &painter,
        rect,
        camera,
        end,
        target.is_some() && options.show_target,
    );
}

fn draw_robot(painter: &egui::Painter, camera: &Camera, rect: Rect, parts: &[Part]) {
    let eye = camera.eye();
    let light = Vector3::new(-0.35, -0.55, 0.76).normalize();

    let mut faces: Vec<FaceDraw> = Vec::new();

    for part in parts {
        for solid in &part.solids {
            for face in &solid.faces {
                if face.len() < 3 {
                    continue;
                }
                let a = to_vec(&solid.vertices[face[0] as usize]);
                let b = to_vec(&solid.vertices[face[1] as usize]);
                let c = to_vec(&solid.vertices[face[2] as usize]);
                let normal = (b - a).cross(&(c - a));
                if normal.norm_squared() < 1e-12 {
                    continue;
                }
                let normal = normal.normalize();
                let centroid = face_centroid(&solid.vertices, face);

                if normal.dot(&(eye - centroid)) <= 0.0 {
                    continue;
                }

                let mut points = Vec::with_capacity(face.len());
                let mut ok = true;
                for index in face {
                    match camera.project(rect, to_vec(&solid.vertices[*index as usize])) {
                        Some(point) => points.push(point),
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if !ok {
                    continue;
                }

                let diffuse = normal.dot(&light).max(0.0);
                let shade = 0.70 + 0.30 * diffuse;
                let color = shade_color(part.color, shade);
                let depth = (centroid - eye).norm_squared();
                faces.push(FaceDraw {
                    points,
                    depth,
                    color,
                });
            }
        }
    }

    faces.sort_by(|a, b| {
        b.depth
            .partial_cmp(&a.depth)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    // Un único mesh triangulado: evita las plumas de antialiasing de
    // `convex_polygon`, que en caras casi de canto producían líneas espurias.
    let mut mesh = egui::Mesh::default();
    for face in faces {
        if face.points.len() < 3 {
            continue;
        }
        let base = mesh.vertices.len() as u32;
        for point in &face.points {
            mesh.colored_vertex(*point, face.color);
        }
        for i in 1..face.points.len() - 1 {
            mesh.add_triangle(base, base + i as u32, base + i as u32 + 1);
        }
    }
    painter.add(Shape::mesh(mesh));
}

fn draw_ground(painter: &egui::Painter, camera: &Camera, rect: Rect) {
    let span = 1200.0;
    let z = GROUND_Z as f32;
    for i in -12..=12 {
        let coordinate = i as f32 * 100.0;
        let stroke = if i % 5 == 0 {
            Stroke::new(1.0_f32, theme::GRID_MAJOR)
        } else {
            Stroke::new(1.0_f32, theme::GRID)
        };
        if let (Some(a), Some(b)) = (
            camera.project(rect, Vector3::new(coordinate, -span, z)),
            camera.project(rect, Vector3::new(coordinate, span, z)),
        ) {
            painter.line_segment([a, b], stroke);
        }
        if let (Some(a), Some(b)) = (
            camera.project(rect, Vector3::new(-span, coordinate, z)),
            camera.project(rect, Vector3::new(span, coordinate, z)),
        ) {
            painter.line_segment([a, b], stroke);
        }
    }
}

fn draw_shadow(painter: &egui::Painter, camera: &Camera, rect: Rect) {
    let z = GROUND_Z as f32 + 0.4;
    for (radius, alpha) in [(320.0, 5), (260.0, 7), (200.0, 9)] {
        let mut points = Vec::with_capacity(48);
        let mut ok = true;
        for i in 0..48 {
            let angle = std::f32::consts::TAU * i as f32 / 48.0;
            let p = Vector3::new(radius * angle.cos(), radius * angle.sin(), z);
            match camera.project(rect, p) {
                Some(point) => points.push(point),
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            painter.add(Shape::convex_polygon(
                points,
                Color32::from_black_alpha(alpha),
                Stroke::NONE,
            ));
        }
    }
}

fn draw_world_axes(painter: &egui::Painter, camera: &Camera, rect: Rect) {
    let origin = Vector3::new(0.0, 0.0, GROUND_Z as f32 + 1.0);
    let axes = [
        (Vector3::new(180.0, 0.0, 0.0), theme::DANGER, "X"),
        (Vector3::new(0.0, 180.0, 0.0), theme::SUCCESS, "Y"),
        (Vector3::new(0.0, 0.0, 180.0), theme::ACCENT, "Z"),
    ];
    for (offset, color, label) in axes {
        if let (Some(a), Some(b)) = (
            camera.project(rect, origin),
            camera.project(rect, origin + offset),
        ) {
            painter.line_segment([a, b], Stroke::new(1.6_f32, color.gamma_multiply(0.78)));
            painter.text(
                b + egui::vec2(4.0, 0.0),
                Align2::LEFT_CENTER,
                label,
                theme::semi(9.5),
                color.gamma_multiply(0.9),
            );
        }
    }
}

fn draw_frame(
    painter: &egui::Painter,
    camera: &Camera,
    rect: Rect,
    transform: &Matrix4<f64>,
    length: f32,
    alpha: u8,
) {
    let origin = translation(transform);
    let rotation = transform.fixed_view::<3, 3>(0, 0);
    let axes = [
        (
            rotation.column(0).into_owned(),
            Color32::from_rgb(196, 107, 91),
        ),
        (
            rotation.column(1).into_owned(),
            Color32::from_rgb(107, 145, 110),
        ),
        (
            rotation.column(2).into_owned(),
            Color32::from_rgb(99, 115, 177),
        ),
    ];

    for (axis, color) in axes {
        let end = origin + axis * length as f64;
        if let (Some(a), Some(b)) = (
            camera.project(
                rect,
                Vector3::new(origin.x as f32, origin.y as f32, origin.z as f32),
            ),
            camera.project(rect, Vector3::new(end.x as f32, end.y as f32, end.z as f32)),
        ) {
            painter.line_segment(
                [a, b],
                Stroke::new(1.5_f32, color.gamma_multiply(alpha as f32 / 255.0)),
            );
        }
    }
}

fn draw_target(painter: &egui::Painter, camera: &Camera, rect: Rect, target: &Matrix4<f64>) {
    let origin = translation(target);
    let origin_f = Vector3::new(origin.x as f32, origin.y as f32, origin.z as f32);
    let Some(center) = camera.project(rect, origin_f) else {
        return;
    };

    draw_frame(painter, camera, rect, target, 105.0, 225);

    let color = Color32::from_rgba_unmultiplied(91, 91, 214, 120);
    let axis_color = Color32::from_rgba_unmultiplied(91, 91, 214, 70);
    let r = 28.0;
    let circles = [
        (Vector3::new(0.0, 0.0, 1.0), Vector3::new(1.0, 0.0, 0.0)),
        (Vector3::new(0.0, 1.0, 0.0), Vector3::new(1.0, 0.0, 0.0)),
        (Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0)),
    ];
    for (normal, basis) in circles {
        let mut points = Vec::with_capacity(40);
        let second = normal.cross(&basis).normalize();
        let mut ok = true;
        for i in 0..40 {
            let angle = std::f32::consts::TAU * i as f32 / 40.0;
            let p = origin_f + (basis * angle.cos() + second * angle.sin()) * r;
            match camera.project(rect, p) {
                Some(point) => points.push(point),
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            for pair in points.windows(2) {
                painter.line_segment([pair[0], pair[1]], Stroke::new(0.9_f32, axis_color));
            }
        }
    }

    painter.circle_filled(center, 3.0, color);
    painter.text(
        center + egui::vec2(8.0, -8.0),
        Align2::LEFT_BOTTOM,
        "objetivo",
        theme::semi(9.5),
        theme::ACCENT,
    );
}

fn draw_hud(
    painter: &egui::Painter,
    rect: Rect,
    camera: &Camera,
    end: &Matrix4<f64>,
    target_visible: bool,
) {
    theme::chip(
        painter,
        rect.left_top() + egui::vec2(16.0, 14.0),
        "BRAZO 6R · 6 EJES",
        theme::MUTED,
        Color32::from_rgba_unmultiplied(255, 255, 255, 222),
    );
    theme::chip(
        painter,
        rect.right_top() + egui::vec2(-90.0, 14.0),
        "PERSPECTIVA",
        theme::FAINT,
        Color32::from_rgba_unmultiplied(255, 255, 255, 170),
    );

    if rect.width() > 520.0 {
        painter.text(
            rect.left_bottom() + egui::vec2(16.0, -13.0),
            Align2::LEFT_BOTTOM,
            "Arrastra para orbitar · rueda para zoom · botón derecho para desplazar",
            FontId::new(10.5, egui::FontFamily::Proportional),
            theme::FAINT,
        );
    }

    let p = translation(end);
    painter.text(
        rect.right_bottom() + egui::vec2(-16.0, -13.0),
        Align2::RIGHT_BOTTOM,
        format!("TCP  {:.1}  {:.1}  {:.1} mm", p.x, p.y, p.z),
        theme::mono(10.0),
        theme::FAINT,
    );

    if target_visible {
        painter.text(
            rect.left_top() + egui::vec2(16.0, 48.0),
            Align2::LEFT_TOP,
            format!(
                "vista {:.0}° · {:.0}°",
                camera.yaw.to_degrees(),
                (camera.pitch.to_degrees()).clamp(0.0, 90.0)
            ),
            theme::mono(9.5),
            theme::FAINT,
        );
    }
}

fn shade_color(rgb: [u8; 3], shade: f32) -> Color32 {
    let convert = |value: u8| ((value as f32 * shade).clamp(0.0, 255.0)) as u8;
    Color32::from_rgb(convert(rgb[0]), convert(rgb[1]), convert(rgb[2]))
}

fn face_centroid(vertices: &[[f64; 3]], face: &[u32]) -> Vector3<f32> {
    let mut sum = Vector3::zeros();
    for index in face {
        if let Some(vertex) = vertices.get(*index as usize) {
            sum += to_vec(vertex);
        }
    }
    sum / face.len() as f32
}

fn to_vec(v: &[f64; 3]) -> Vector3<f32> {
    Vector3::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

fn translation(m: &Matrix4<f64>) -> Vector3<f64> {
    Vector3::new(m[(0, 3)], m[(1, 3)], m[(2, 3)])
}
