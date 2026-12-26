//! Refined dark CAD studio visual system and custom reusable UI controls.

use eframe::egui::{self, Color32, CornerRadius, FontId, Margin, RichText, Shadow, Stroke, TextStyle, Vec2};

// Core surface palette (deep slate-graphite, restrained high-contrast studio chrome)
pub const BG_TOPBAR: Color32 = Color32::from_rgb(15, 19, 27);
pub const BG_DRAWER: Color32 = Color32::from_rgb(19, 24, 34);
pub const BG_CARD: Color32 = Color32::from_rgb(26, 33, 46);
pub const BG_INPUT: Color32 = Color32::from_rgb(14, 18, 25);
pub const BG_FLOATING: Color32 = Color32::from_rgba_premultiplied(15, 19, 27, 232);
pub const BG_PILL: Color32 = Color32::from_rgb(31, 40, 56);
pub const BG_PILL_HOVER: Color32 = Color32::from_rgb(42, 54, 74);

pub const BORDER_SUBTLE: Color32 = Color32::from_rgb(38, 48, 66);
pub const BORDER_STRONG: Color32 = Color32::from_rgb(56, 70, 96);

pub const ACCENT: Color32 = Color32::from_rgb(59, 130, 246);
pub const ACCENT_HOVER: Color32 = Color32::from_rgb(96, 165, 250);
pub const ACCENT_SURFACE: Color32 = Color32::from_rgba_premultiplied(37, 99, 235, 52);

pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(236, 241, 248);
pub const TEXT_SECONDARY: Color32 = Color32::from_rgb(168, 180, 198);
pub const TEXT_MUTED: Color32 = Color32::from_rgb(120, 134, 156);

pub const GREEN: Color32 = Color32::from_rgb(52, 211, 153);
pub const GREEN_SURFACE: Color32 = Color32::from_rgba_premultiplied(16, 185, 129, 36);
pub const AMBER: Color32 = Color32::from_rgb(251, 191, 36);
pub const AMBER_SURFACE: Color32 = Color32::from_rgba_premultiplied(245, 158, 11, 36);
pub const RED: Color32 = Color32::from_rgb(248, 113, 113);
pub const RED_SURFACE: Color32 = Color32::from_rgba_premultiplied(239, 68, 68, 40);

/// Applies Anvil's custom dark CAD studio theme, typography hierarchy, and spacing to `egui`.
pub fn apply_studio_theme(ctx: &egui::Context) {
    ctx.set_theme(egui::ThemePreference::Dark);

    let mut style = (*ctx.global_style()).clone();
    style.spacing.item_spacing = Vec2::new(8.0, 6.0);
    style.spacing.button_padding = Vec2::new(10.0, 5.0);
    style.spacing.window_margin = Margin::same(14);
    style.spacing.menu_margin = Margin::same(8);
    style.spacing.indent = 14.0;
    style.spacing.interact_size.y = 26.0;
    style.spacing.slider_width = 128.0;
    style.spacing.combo_height = 240.0;
    style.spacing.scroll = egui::style::ScrollStyle {
        bar_width: 6.0,
        floating: true,
        ..egui::style::ScrollStyle::thin()
    };

    style.text_styles.insert(TextStyle::Heading, FontId::proportional(15.5));
    style.text_styles.insert(TextStyle::Body, FontId::proportional(13.0));
    style.text_styles.insert(TextStyle::Button, FontId::proportional(12.5));
    style.text_styles.insert(TextStyle::Small, FontId::proportional(11.0));
    style.text_styles.insert(TextStyle::Monospace, FontId::monospace(12.0));

    let mut v = egui::Visuals::dark();
    v.panel_fill = BG_DRAWER;
    v.window_fill = BG_DRAWER;
    v.faint_bg_color = BG_CARD;
    v.extreme_bg_color = BG_INPUT;
    v.override_text_color = Some(TEXT_PRIMARY);

    v.window_corner_radius = CornerRadius::same(10);
    v.menu_corner_radius = CornerRadius::same(8);
    v.window_stroke = Stroke::new(1.0, BORDER_STRONG);
    v.window_shadow = Shadow {
        offset: [0, 8],
        blur: 24,
        spread: 0,
        color: Color32::from_black_alpha(120),
    };
    v.popup_shadow = Shadow {
        offset: [0, 6],
        blur: 18,
        spread: 0,
        color: Color32::from_black_alpha(110),
    };

    v.selection.bg_fill = ACCENT;
    v.selection.stroke = Stroke::new(1.0, ACCENT_HOVER);

    let r = CornerRadius::same(6);
    v.widgets.noninteractive.bg_fill = BG_CARD;
    v.widgets.noninteractive.weak_bg_fill = BG_CARD;
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT_PRIMARY);
    v.widgets.noninteractive.corner_radius = r;

    v.widgets.inactive.bg_fill = BG_PILL;
    v.widgets.inactive.weak_bg_fill = BG_PILL;
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
    v.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT_PRIMARY);
    v.widgets.inactive.corner_radius = r;

    v.widgets.hovered.bg_fill = BG_PILL_HOVER;
    v.widgets.hovered.weak_bg_fill = BG_PILL_HOVER;
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, BORDER_STRONG);
    v.widgets.hovered.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    v.widgets.hovered.corner_radius = r;
    v.widgets.hovered.expansion = 0.0;

    v.widgets.active.bg_fill = ACCENT;
    v.widgets.active.weak_bg_fill = ACCENT;
    v.widgets.active.bg_stroke = Stroke::new(1.0, ACCENT_HOVER);
    v.widgets.active.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    v.widgets.active.corner_radius = r;
    v.widgets.active.expansion = 0.0;

    v.widgets.open.bg_fill = BG_PILL_HOVER;
    v.widgets.open.weak_bg_fill = BG_PILL_HOVER;
    v.widgets.open.bg_stroke = Stroke::new(1.0, ACCENT);
    v.widgets.open.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    v.widgets.open.corner_radius = r;

    style.visuals = v;
    ctx.set_global_style(style);
}

/// Frosted dark floating pill bar used for mode-specific viewport controls.
pub fn floating_dock_frame() -> egui::Frame {
    egui::Frame::NONE
        .fill(BG_FLOATING)
        .stroke(Stroke::new(1.0, BORDER_STRONG))
        .corner_radius(CornerRadius::same(12))
        .inner_margin(Margin::symmetric(10, 7))
        .shadow(Shadow {
            offset: [0, 6],
            blur: 20,
            spread: 0,
            color: Color32::from_black_alpha(125),
        })
}

/// Frosted dark floating card used for Assembly steps, Stress legend, and mode HUDs.
pub fn floating_card_frame() -> egui::Frame {
    egui::Frame::NONE
        .fill(BG_FLOATING)
        .stroke(Stroke::new(1.0, BORDER_STRONG))
        .corner_radius(CornerRadius::same(11))
        .inner_margin(Margin::same(12))
        .shadow(Shadow {
            offset: [0, 6],
            blur: 20,
            spread: 0,
            color: Color32::from_black_alpha(125),
        })
}

/// Elevated card inside the collapsible inspector drawer.
pub fn studio_card(ui: &mut egui::Ui, add_contents: impl FnOnce(&mut egui::Ui)) -> egui::Response {
    egui::Frame::NONE
        .fill(BG_CARD)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add_contents(ui);
        })
        .response
}

/// Top-bar workspace mode tab pill.
pub fn mode_tab(ui: &mut egui::Ui, active: bool, label: &str) -> egui::Response {
    let fill = if active { ACCENT } else { Color32::TRANSPARENT };
    let stroke = if active {
        Stroke::new(1.0, ACCENT_HOVER)
    } else {
        Stroke::NONE
    };
    let text_color = if active { Color32::WHITE } else { TEXT_SECONDARY };
    let btn = egui::Button::new(RichText::new(label).size(13.0).strong().color(text_color))
        .fill(fill)
        .stroke(stroke)
        .corner_radius(CornerRadius::same(7))
        .min_size(Vec2::new(62.0, 28.0));
    ui.add(btn)
}

/// Pill toggle button inside floating viewport docks.
pub fn dock_toggle(ui: &mut egui::Ui, active: bool, label: &str) -> egui::Response {
    let fill = if active { ACCENT_SURFACE } else { BG_PILL };
    let stroke = Stroke::new(1.0, if active { ACCENT } else { BORDER_SUBTLE });
    let fg = if active { ACCENT_HOVER } else { TEXT_PRIMARY };
    ui.add(
        egui::Button::new(RichText::new(label).size(12.5).color(fg))
            .fill(fill)
            .stroke(stroke)
            .corner_radius(CornerRadius::same(7))
            .min_size(Vec2::new(0.0, 28.0)),
    )
}

/// Primary blue accent button for key actions.
pub fn primary_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.add(
        egui::Button::new(RichText::new(label).size(12.5).strong().color(Color32::WHITE))
            .fill(ACCENT)
            .stroke(Stroke::new(1.0, ACCENT_HOVER))
            .corner_radius(CornerRadius::same(7))
            .min_size(Vec2::new(0.0, 28.0)),
    )
}

/// Subtle uppercase section title inside drawers.
pub fn section_label(ui: &mut egui::Ui, text: &str) {
    ui.label(
        RichText::new(text.to_uppercase())
            .size(10.5)
            .strong()
            .color(TEXT_MUTED),
    );
}

/// Compact rounded badge pill (e.g. `SF 4.1`, `FITS BED`, `PASS`).
pub fn status_pill(ui: &mut egui::Ui, text: &str, fg: Color32, bg: Color32) -> egui::Response {
    egui::Frame::NONE
        .fill(bg)
        .stroke(Stroke::new(1.0, fg.gamma_multiply(0.55)))
        .corner_radius(CornerRadius::same(99))
        .inner_margin(Margin::symmetric(8, 3))
        .show(ui, |ui| {
            ui.label(RichText::new(text).size(11.0).strong().color(fg));
        })
        .response
}

/// Slim vertical divider inside floating docks.
pub fn dock_divider(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(1.0, 20.0), egui::Sense::hover());
    ui.painter()
        .line_segment([rect.center_top(), rect.center_bottom()], Stroke::new(1.0, BORDER_SUBTLE));
}
