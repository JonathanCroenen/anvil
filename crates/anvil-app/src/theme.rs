//! Refined dark CAD studio visual system and custom reusable UI controls.

use eframe::egui::{
    self, Color32, CornerRadius, FontId, Margin, Pos2, Rect, RichText, Sense, Shadow, Stroke,
    TextStyle, Vec2,
};

// Core surface palette (deep slate-graphite, restrained high-contrast studio chrome)
pub const BG_TOPBAR: Color32 = Color32::from_rgb(15, 19, 27);
pub const BG_DRAWER: Color32 = Color32::from_rgb(19, 24, 34);
pub const BG_CARD: Color32 = Color32::from_rgb(26, 33, 46);
pub const BG_INPUT: Color32 = Color32::from_rgb(14, 18, 25);
pub const BG_FLOATING: Color32 = Color32::from_rgba_premultiplied(14, 18, 25, 236);
pub const BG_PILL: Color32 = Color32::from_rgb(31, 40, 56);
pub const BG_PILL_HOVER: Color32 = Color32::from_rgb(42, 54, 74);

pub const BORDER_SUBTLE: Color32 = Color32::from_rgb(38, 48, 66);
pub const BORDER_STRONG: Color32 = Color32::from_rgb(56, 70, 96);

pub const ACCENT: Color32 = Color32::from_rgb(37, 99, 235);
pub const ACCENT_HOVER: Color32 = Color32::from_rgb(125, 182, 255);
pub const ACCENT_SURFACE: Color32 = Color32::from_rgb(22, 41, 70);

pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(236, 241, 248);
pub const TEXT_SECONDARY: Color32 = Color32::from_rgb(168, 180, 198);
pub const TEXT_MUTED: Color32 = Color32::from_rgb(142, 156, 178);

pub const GREEN: Color32 = Color32::from_rgb(74, 222, 128);
pub const GREEN_SURFACE: Color32 = Color32::from_rgb(17, 46, 36);
pub const AMBER: Color32 = Color32::from_rgb(251, 191, 36);
pub const AMBER_SURFACE: Color32 = Color32::from_rgb(54, 39, 16);
pub const RED: Color32 = Color32::from_rgb(248, 113, 113);
pub const RED_SURFACE: Color32 = Color32::from_rgb(58, 22, 26);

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

/// Background, border and margins of the panels at the sides of the viewport.
pub fn side_panel_frame() -> egui::Frame {
    egui::Frame::NONE
        .fill(BG_DRAWER)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .inner_margin(Margin::same(12))
}

/// Elevated card inside a side panel.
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

/// Low pill toggle of a fixed width for rows of presets inside cards.
pub fn compact_pill(ui: &mut egui::Ui, active: bool, label: &str, width: f32) -> egui::Response {
    let fill = if active { ACCENT_SURFACE } else { BG_PILL };
    let stroke = Stroke::new(1.0, if active { ACCENT } else { BORDER_SUBTLE });
    let fg = if active { ACCENT_HOVER } else { TEXT_SECONDARY };
    ui.scope(|ui| {
        ui.spacing_mut().button_padding = Vec2::new(4.0, 2.0);
        ui.spacing_mut().interact_size.y = 20.0;
        ui.add_sized(
            Vec2::new(width, 20.0),
            egui::Button::new(RichText::new(label).size(11.0).color(fg))
                .fill(fill)
                .stroke(stroke)
                .corner_radius(CornerRadius::same(6)),
        )
    })
    .inner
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

/// Custom vector icons painted directly with [`egui::Painter`] primitives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IconKind {
    Eye,
    EyeOff,
    Isolate,
    Highlight,
    Fit,
    Reset,
    Anchor,
    Pin,
}

/// Paints a crisp vector icon centered inside `rect`.
pub fn paint_icon(painter: &egui::Painter, rect: Rect, icon: IconKind, color: Color32) {
    let c = rect.center();
    let r = (rect.width().min(rect.height()) * 0.5).max(3.0);
    let stroke = Stroke::new(1.4, color);

    match icon {
        IconKind::Eye | IconKind::EyeOff => {
            let rx = r * 0.92;
            let ry = r * 0.56;
            let steps = 10;
            let mut upper = Vec::with_capacity(steps + 1);
            let mut lower = Vec::with_capacity(steps + 1);
            for i in 0..=steps {
                let t = i as f32 / steps as f32;
                let x = c.x - rx + 2.0 * rx * t;
                let arch = (std::f32::consts::PI * t).sin() * ry;
                upper.push(Pos2::new(x, c.y - arch));
                lower.push(Pos2::new(x, c.y + arch));
            }
            painter.add(egui::Shape::line(upper, stroke));
            painter.add(egui::Shape::line(lower, stroke));
            painter.circle_filled(c, r * 0.28, color);

            if icon == IconKind::EyeOff {
                let d = r * 0.85;
                painter.line_segment(
                    [Pos2::new(c.x - d, c.y + d), Pos2::new(c.x + d, c.y - d)],
                    Stroke::new(1.6, color),
                );
            }
        }
        IconKind::Isolate => {
            let o = r * 0.85;
            let arm = r * 0.45;
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let corner = Pos2::new(c.x + sx * o, c.y + sy * o);
                painter.line_segment(
                    [corner, Pos2::new(corner.x - sx * arm, corner.y)],
                    stroke,
                );
                painter.line_segment(
                    [corner, Pos2::new(corner.x, corner.y - sy * arm)],
                    stroke,
                );
            }
            painter.circle_filled(c, r * 0.24, color);
        }
        IconKind::Highlight => {
            let outer = r * 0.92;
            let inner = r * 0.30;
            let pts = vec![
                Pos2::new(c.x, c.y - outer),
                Pos2::new(c.x + inner, c.y - inner),
                Pos2::new(c.x + outer, c.y),
                Pos2::new(c.x + inner, c.y + inner),
                Pos2::new(c.x, c.y + outer),
                Pos2::new(c.x - inner, c.y + inner),
                Pos2::new(c.x - outer, c.y),
                Pos2::new(c.x - inner, c.y - inner),
            ];
            painter.add(egui::Shape::closed_line(pts, stroke));
            painter.circle_filled(c, r * 0.18, color);
        }
        IconKind::Fit => {
            let o = r * 0.85;
            let arm = r * 0.48;
            let diag = r * 0.36;
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let corner = Pos2::new(c.x + sx * o, c.y + sy * o);
                painter.line_segment(
                    [corner, Pos2::new(corner.x - sx * arm, corner.y)],
                    stroke,
                );
                painter.line_segment(
                    [corner, Pos2::new(corner.x, corner.y - sy * arm)],
                    stroke,
                );
                painter.line_segment(
                    [
                        corner,
                        Pos2::new(c.x + sx * (o - diag), c.y + sy * (o - diag)),
                    ],
                    Stroke::new(1.2, color),
                );
            }
        }
        IconKind::Anchor => {
            let ring_r = r * 0.22;
            let ring = Pos2::new(c.x, c.y - r * 0.68);
            painter.circle_stroke(ring, ring_r, stroke);
            let bottom = c.y + r * 0.88;
            painter.line_segment([Pos2::new(c.x, ring.y + ring_r), Pos2::new(c.x, bottom)], stroke);
            let bar_y = c.y - r * 0.18;
            painter.line_segment(
                [Pos2::new(c.x - r * 0.4, bar_y), Pos2::new(c.x + r * 0.4, bar_y)],
                stroke,
            );
            // The flukes: the lower half of an ellipse that ends at the foot of the shank.
            let flukes = (0..=12)
                .map(|i| {
                    let a = std::f32::consts::PI * i as f32 / 12.0;
                    let y = c.y + r * 0.2;
                    Pos2::new(c.x + r * 0.82 * a.cos(), y + (bottom - y) * a.sin())
                })
                .collect();
            painter.add(egui::Shape::line(flukes, stroke));
        }
        IconKind::Pin => {
            let at = |x: f32, y: f32| Pos2::new(c.x + r * x, c.y + r * y);
            painter.line_segment([at(-0.52, -0.88), at(0.52, -0.88)], stroke);
            // The body widens into the collar that the needle comes out of.
            let body = vec![
                at(-0.32, -0.88),
                at(-0.32, -0.2),
                at(-0.72, 0.22),
                at(0.72, 0.22),
                at(0.32, -0.2),
                at(0.32, -0.88),
            ];
            painter.add(egui::Shape::line(body, stroke));
            painter.line_segment([at(0.0, 0.22), at(0.0, 0.95)], stroke);
        }
        IconKind::Reset => {
            let arc_r = r * 0.78;
            let segments = 14;
            let start_deg = -45.0_f32;
            let sweep_deg = 275.0_f32;
            let mut pts = Vec::with_capacity(segments + 1);
            for i in 0..=segments {
                let a = (start_deg + sweep_deg * (i as f32 / segments as f32)).to_radians();
                pts.push(Pos2::new(c.x + arc_r * a.cos(), c.y + arc_r * a.sin()));
            }
            painter.add(egui::Shape::line(pts, stroke));
            // Arrowhead at the start of the arc pointing counter-clockwise
            let tip_a = start_deg.to_radians();
            let tip = Pos2::new(c.x + arc_r * tip_a.cos(), c.y + arc_r * tip_a.sin());
            let head = r * 0.42;
            painter.line_segment([tip, Pos2::new(tip.x - head, tip.y - head * 0.25)], stroke);
            painter.line_segment([tip, Pos2::new(tip.x - head * 0.2, tip.y + head * 0.9)], stroke);
        }
    }
}

/// Outlined dark pill button with a crisp custom vector icon and optional text label.
pub fn icon_pill_button(
    ui: &mut egui::Ui,
    icon: IconKind,
    label: Option<&str>,
    active: bool,
    tooltip: &str,
) -> egui::Response {
    let icon_size = 13.5;
    let height = 24.0;
    let pad_x = if label.is_some() { 7.0 } else { 5.5 };
    let gap = 5.0;

    let galley = label.map(|text| {
        ui.painter()
            .layout_no_wrap(text.to_owned(), FontId::proportional(11.5), TEXT_PRIMARY)
    });
    let width = match &galley {
        Some(g) => pad_x * 2.0 + icon_size + gap + g.size().x,
        None => (pad_x * 2.0 + icon_size).max(height),
    };

    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, height), Sense::click());
    if ui.is_rect_visible(rect) {
        let hovered = resp.hovered();
        let fill = if active {
            ACCENT_SURFACE
        } else if hovered {
            BG_PILL_HOVER
        } else {
            BG_PILL
        };
        let border = if active {
            if hovered { ACCENT_HOVER } else { ACCENT }
        } else if hovered {
            BORDER_STRONG
        } else {
            BORDER_SUBTLE
        };
        let fg = if active {
            ACCENT_HOVER
        } else if hovered {
            Color32::WHITE
        } else {
            TEXT_PRIMARY
        };

        let painter = ui.painter();
        painter.rect_filled(rect, CornerRadius::same(6), fill);
        painter.rect_stroke(
            rect,
            CornerRadius::same(6),
            Stroke::new(1.0, border),
            egui::StrokeKind::Inside,
        );

        let icon_center = if label.is_some() {
            Pos2::new(rect.left() + pad_x + icon_size * 0.5, rect.center().y)
        } else {
            rect.center()
        };
        let icon_rect = Rect::from_center_size(icon_center, Vec2::splat(icon_size));
        paint_icon(painter, icon_rect, icon, fg);

        if let Some(text) = label {
            let fg_galley =
                painter.layout_no_wrap(text.to_owned(), FontId::proportional(11.5), fg);
            let text_pos = Pos2::new(
                icon_rect.right() + gap,
                rect.center().y - fg_galley.size().y * 0.5,
            );
            painter.galley(text_pos, fg_galley, fg);
        }
    }

    let resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
    if tooltip.is_empty() {
        resp
    } else {
        resp.on_hover_text(tooltip)
    }
}

/// Full-width outlined context menu row with a left-aligned custom vector icon and text label.
pub fn icon_menu_row(
    ui: &mut egui::Ui,
    icon: IconKind,
    label: &str,
    active: bool,
) -> egui::Response {
    let icon_size = 13.5;
    let height = 26.0;
    let pad_x = 8.0;
    let gap = 7.0;
    let width = ui.available_width().max(60.0);

    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, height), Sense::click());
    if ui.is_rect_visible(rect) {
        let hovered = resp.hovered();
        let fill = if active {
            ACCENT_SURFACE
        } else if hovered {
            BG_PILL_HOVER
        } else {
            BG_PILL
        };
        let border = if active {
            if hovered { ACCENT_HOVER } else { ACCENT }
        } else if hovered {
            BORDER_STRONG
        } else {
            BORDER_SUBTLE
        };
        let fg = if active {
            ACCENT_HOVER
        } else if hovered {
            Color32::WHITE
        } else {
            TEXT_PRIMARY
        };

        let painter = ui.painter();
        painter.rect_filled(rect, CornerRadius::same(6), fill);
        painter.rect_stroke(
            rect,
            CornerRadius::same(6),
            Stroke::new(1.0, border),
            egui::StrokeKind::Inside,
        );

        let icon_rect = Rect::from_center_size(
            Pos2::new(rect.left() + pad_x + icon_size * 0.5, rect.center().y),
            Vec2::splat(icon_size),
        );
        paint_icon(painter, icon_rect, icon, fg);

        let galley = painter.layout_no_wrap(label.to_owned(), FontId::proportional(12.0), fg);
        let text_pos = Pos2::new(
            icon_rect.right() + gap,
            rect.center().y - galley.size().y * 0.5,
        );
        painter.galley(text_pos, galley, fg);
    }

    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Consistent uppercase badge label and colors for a simulation outcome across panels and docks.
pub fn sim_status_badge(status: anvil_core::SimStatus) -> (&'static str, Color32, Color32) {
    match status {
        anvil_core::SimStatus::Passed => (status.label(), GREEN, GREEN_SURFACE),
        anvil_core::SimStatus::Failed => (status.label(), RED, RED_SURFACE),
        anvil_core::SimStatus::Completed => (status.label(), TEXT_SECONDARY, BG_PILL),
    }
}
