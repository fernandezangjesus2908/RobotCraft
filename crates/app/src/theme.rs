//! Paleta, tipografía y estilos visuales inspirados en interfaces tipo Craft.

use std::sync::Arc;

use eframe::egui::{
    self, Button, Color32, FontData, FontDefinitions, FontFamily, FontId, Frame, Margin, RichText,
    Shadow, Stroke, StrokeKind, TextStyle, Ui,
};

pub const BG: Color32 = Color32::from_rgb(247, 245, 241);
pub const SIDEBAR: Color32 = Color32::from_rgb(242, 239, 233);
pub const CARD: Color32 = Color32::from_rgb(255, 254, 251);
pub const CARD_ALT: Color32 = Color32::from_rgb(249, 247, 243);
pub const BORDER: Color32 = Color32::from_rgb(231, 226, 217);
pub const BORDER_STRONG: Color32 = Color32::from_rgb(214, 207, 197);
pub const TEXT: Color32 = Color32::from_rgb(36, 33, 29);
pub const MUTED: Color32 = Color32::from_rgb(122, 116, 107);
pub const FAINT: Color32 = Color32::from_rgb(166, 159, 149);
pub const ACCENT: Color32 = Color32::from_rgb(91, 91, 214);
pub const ACCENT_DARK: Color32 = Color32::from_rgb(66, 66, 178);
pub const ACCENT_SOFT: Color32 = Color32::from_rgb(237, 237, 251);
pub const SUCCESS: Color32 = Color32::from_rgb(47, 125, 90);
pub const SUCCESS_SOFT: Color32 = Color32::from_rgb(234, 244, 239);
pub const WARNING: Color32 = Color32::from_rgb(176, 116, 33);
pub const WARNING_SOFT: Color32 = Color32::from_rgb(251, 242, 228);
pub const DANGER: Color32 = Color32::from_rgb(180, 72, 62);
pub const GRID: Color32 = Color32::from_rgb(226, 221, 212);
pub const GRID_MAJOR: Color32 = Color32::from_rgb(210, 203, 192);
pub const CANVAS: Color32 = Color32::from_rgb(255, 253, 249);
pub const WHITE: Color32 = Color32::WHITE;

pub fn semibold_family() -> FontFamily {
    FontFamily::Name("RobotCraft Semibold".into())
}

pub fn semi(size: f32) -> FontId {
    FontId::new(size, semibold_family())
}

pub fn mono(size: f32) -> FontId {
    FontId::new(size, FontFamily::Monospace)
}

pub fn install_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();

    fonts.font_data.insert(
        "robotcraft_inter".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../../assets/fonts/Inter-Regular.ttf"
        ))),
    );
    fonts.font_data.insert(
        "robotcraft_inter_semibold".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../../assets/fonts/Inter-SemiBold.ttf"
        ))),
    );
    fonts.font_data.insert(
        "robotcraft_mono".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../../assets/fonts/JetBrainsMono-Regular.ttf"
        ))),
    );

    if let Some(family) = fonts.families.get_mut(&FontFamily::Proportional) {
        family.insert(0, "robotcraft_inter".to_owned());
    }
    if let Some(family) = fonts.families.get_mut(&FontFamily::Monospace) {
        family.insert(0, "robotcraft_mono".to_owned());
    }
    fonts.families.insert(
        semibold_family(),
        vec![
            "robotcraft_inter_semibold".to_owned(),
            "robotcraft_inter".to_owned(),
        ],
    );

    ctx.set_fonts(fonts);
}

pub fn apply_style(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();

    style.text_styles = std::collections::BTreeMap::from([
        (TextStyle::Heading, semi(22.0)),
        (TextStyle::Body, FontId::new(14.0, FontFamily::Proportional)),
        (
            TextStyle::Button,
            FontId::new(13.0, FontFamily::Proportional),
        ),
        (
            TextStyle::Small,
            FontId::new(11.0, FontFamily::Proportional),
        ),
        (TextStyle::Monospace, mono(12.0)),
        (
            TextStyle::Name("Section".into()),
            FontId::new(10.0, semibold_family()),
        ),
        (
            TextStyle::Name("CardTitle".into()),
            FontId::new(15.0, semibold_family()),
        ),
    ]);

    let mut visuals = egui::Visuals::light();
    visuals.override_text_color = Some(TEXT);
    visuals.panel_fill = BG;
    visuals.window_fill = CARD;
    visuals.extreme_bg_color = CARD_ALT;
    visuals.faint_bg_color = CARD_ALT;
    visuals.code_bg_color = CARD_ALT;
    visuals.text_edit_bg_color = Some(CARD_ALT);
    visuals.hyperlink_color = ACCENT;
    visuals.warn_fg_color = WARNING;
    visuals.error_fg_color = DANGER;
    visuals.selection.bg_fill = ACCENT_SOFT;
    visuals.selection.stroke = Stroke::new(1.0_f32, ACCENT);
    visuals.window_stroke = Stroke::new(1.0_f32, BORDER);
    visuals.window_corner_radius = egui::CornerRadius::same(14);
    visuals.menu_corner_radius = egui::CornerRadius::same(10);
    visuals.window_shadow = Shadow {
        offset: [0, 4],
        blur: 24,
        spread: 0,
        color: Color32::from_black_alpha(24),
    };
    visuals.popup_shadow = visuals.window_shadow;
    visuals.button_frame = true;
    visuals.striped = false;
    visuals.slider_trailing_fill = true;

    visuals.widgets.noninteractive.bg_fill = CARD;
    visuals.widgets.noninteractive.weak_bg_fill = CARD;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, BORDER);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, TEXT);
    visuals.widgets.noninteractive.corner_radius = egui::CornerRadius::same(10);

    visuals.widgets.inactive.bg_fill = CARD_ALT;
    visuals.widgets.inactive.weak_bg_fill = CARD_ALT;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, BORDER);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, TEXT);
    visuals.widgets.inactive.corner_radius = egui::CornerRadius::same(9);

    visuals.widgets.hovered.bg_fill = ACCENT_SOFT;
    visuals.widgets.hovered.weak_bg_fill = ACCENT_SOFT;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, ACCENT);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0_f32, ACCENT_DARK);
    visuals.widgets.hovered.corner_radius = egui::CornerRadius::same(9);

    visuals.widgets.active.bg_fill = ACCENT;
    visuals.widgets.active.weak_bg_fill = ACCENT;
    visuals.widgets.active.bg_stroke = Stroke::new(1.0_f32, ACCENT_DARK);
    visuals.widgets.active.fg_stroke = Stroke::new(1.0_f32, WHITE);
    visuals.widgets.active.corner_radius = egui::CornerRadius::same(9);

    visuals.widgets.open.bg_fill = CARD;
    visuals.widgets.open.weak_bg_fill = CARD;
    visuals.widgets.open.bg_stroke = Stroke::new(1.0_f32, BORDER_STRONG);
    visuals.widgets.open.fg_stroke = Stroke::new(1.0_f32, TEXT);
    visuals.widgets.open.corner_radius = egui::CornerRadius::same(9);

    style.visuals = visuals;
    style.spacing.item_spacing = egui::vec2(10.0, 8.0);
    style.spacing.button_padding = egui::vec2(12.0, 6.0);
    style.spacing.slider_width = 150.0;
    style.spacing.interact_size = egui::vec2(40.0, 26.0);
    style.animation_time = 0.12;

    ctx.set_style(style);
}

pub fn card_frame() -> Frame {
    Frame::new()
        .fill(CARD)
        .corner_radius(14)
        .stroke(Stroke::new(1.0_f32, BORDER))
        .inner_margin(Margin::same(16))
        .shadow(Shadow {
            offset: [0, 2],
            blur: 12,
            spread: 0,
            color: Color32::from_black_alpha(12),
        })
}

pub fn section_label(ui: &mut Ui, text: &str) {
    ui.label(
        RichText::new(text.to_uppercase())
            .font(semi(9.5))
            .color(MUTED),
    );
}

pub fn card_title(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).font(semi(15.0)).color(TEXT));
}

pub fn muted(ui: &mut Ui, text: impl Into<String>) {
    ui.label(RichText::new(text).size(11.5).color(MUTED));
}

pub fn add_accent_button(ui: &mut Ui, text: &str) -> egui::Response {
    ui.add(
        Button::new(RichText::new(text).font(semi(12.5)).color(WHITE))
            .fill(ACCENT)
            .stroke(Stroke::NONE)
            .corner_radius(9)
            .min_size(egui::vec2(0.0, 32.0)),
    )
}

pub fn add_outline_button(ui: &mut Ui, text: &str) -> egui::Response {
    ui.add(
        Button::new(RichText::new(text).size(12.5).color(TEXT))
            .fill(CARD)
            .stroke(Stroke::new(1.0_f32, BORDER_STRONG))
            .corner_radius(9)
            .min_size(egui::vec2(0.0, 30.0)),
    )
}

pub fn pill(ui: &mut Ui, text: &str, fg: Color32, bg: Color32) {
    Frame::new()
        .fill(bg)
        .corner_radius(255)
        .inner_margin(Margin::symmetric(9, 3))
        .show(ui, |ui| {
            ui.label(RichText::new(text).font(semi(10.0)).color(fg));
        });
}

pub fn stat_row(ui: &mut Ui, label: &str, value: &str, value_color: Color32, mono_value: bool) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(11.5).color(MUTED));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let text = if mono_value {
                RichText::new(value).font(mono(11.5)).color(value_color)
            } else {
                RichText::new(value).size(11.5).color(value_color)
            };
            ui.label(text);
        });
    });
}

pub fn hairline(ui: &mut Ui) {
    ui.add_space(5.0);
    let width = ui.available_width();
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, 1.0), egui::Sense::hover());
    ui.painter().rect_filled(rect, 0.0, BORDER);
    ui.add_space(5.0);
}

pub fn copy_button(ui: &mut Ui, label: &str, text: &str) {
    if ui
        .add(
            Button::new(RichText::new(label).size(10.5).color(MUTED))
                .fill(Color32::TRANSPARENT)
                .stroke(Stroke::NONE)
                .corner_radius(6),
        )
        .on_hover_text("Copiar al portapapeles")
        .clicked()
    {
        ui.ctx().copy_text(text.to_owned());
    }
}

pub fn chip(painter: &egui::Painter, pos: egui::Pos2, text: &str, fg: Color32, fill: Color32) {
    let font = semi(10.0);
    let galley = painter.layout_no_wrap(text.to_owned(), font, fg);
    let pad = egui::vec2(9.0, 5.0);
    let rect = egui::Rect::from_min_size(pos, galley.size() + pad * 2.0);
    painter.rect(
        rect,
        egui::CornerRadius::same(8),
        fill,
        Stroke::new(1.0_f32, BORDER),
        StrokeKind::Inside,
    );
    painter.galley(rect.min + pad, galley, fg);
}
