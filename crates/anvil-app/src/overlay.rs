//! 2D viewport overlays projected from 3D world coordinates (pins, measurements, force arrows,
//! assembly insertion guides, and minimal status/hover toast).

use crate::placement::Placement;
use crate::theme::{
    AMBER, BG_FLOATING, BORDER_STRONG, GREEN, RED, TEXT_MUTED, TEXT_PRIMARY,
};
use anvil_core::Annotation;
use anvil_render::{OrbitCamera, PickHit};
use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, Stroke, Vec2};
use glam::{Mat4, Vec3};

/// Longest annotation text shown in full next to its pin, in characters.
const MAX_PREVIEW_CHARS: usize = 28;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ViewportTool {
    #[default]
    Inspect,
    Measure,
    Annotate,
    Poke,
    Grab,
}

impl ViewportTool {
    pub fn label(self) -> &'static str {
        match self {
            Self::Inspect => "Inspect",
            Self::Measure => "Measure",
            Self::Annotate => "Annotate",
            Self::Poke => "Impulse",
            Self::Grab => "Grab",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Inspect => "Click a surface to inspect coordinates & normal",
            Self::Measure => "Click two points to measure 3D distance",
            Self::Annotate => "Click a surface to pin an annotation for MCP agents",
            Self::Poke => "Click any movable part to apply a live physics impulse",
            Self::Grab => "Drag any movable part to pull or turn it live (Shift+drag orbits)",
        }
    }
}

/// 3D force vector, support anchor, and peak stress location drawn in Stress mode.
#[derive(Debug, Clone, Copy)]
pub struct StressOverlay {
    pub load_point_mm: Vec3,
    pub force_n: Vec3,
    pub support_point_mm: Vec3,
    pub critical_point_mm: Vec3,
}

pub struct OverlayData<'a> {
    pub camera: &'a OrbitCamera,
    pub rect: Rect,
    pub tool: ViewportTool,
    /// Where the parts are drawn. Hits and annotations refer to their designed pose.
    pub placement: &'a Placement,
    pub inspect_hit: Option<&'a PickHit>,
    pub measure_a: Option<&'a PickHit>,
    pub measure_b: Option<&'a PickHit>,
    pub annotations: &'a [Annotation],
    pub pending_annotation: Option<&'a PickHit>,
    /// Point of a part that the user drags, and where it is pulled to, as drawn.
    pub grab_tether: Option<[Vec3; 2]>,
    /// Optional stress load arrow & support markers shown in Stress mode.
    pub stress_overlay: Option<StressOverlay>,
    /// Optional insertion guide lines `[start_world, end_world]` shown during assembly animations.
    pub assembly_guides: &'a [[Vec3; 2]],
    pub hover_part: Option<&'a str>,
    pub eval_error: Option<&'a str>,
    pub status_message: Option<(&'a str, bool)>,
}

/// The area of the dock at the bottom of the viewport.
pub(crate) fn bottom_dock_id() -> egui::Id {
    egui::Id::unique("anvil_viewport_bottom_dock")
}

/// Projects a 3D world-space point (mm) into `egui` viewport coordinates.
///
/// Returns `None` when the point lies outside the `0..1` clip depth range.
pub fn project_world_to_screen(world: Vec3, view_proj: Mat4, rect: Rect) -> Option<Pos2> {
    if rect.width() <= 0.0 || rect.height() <= 0.0 {
        return None;
    }
    let clip = view_proj * world.extend(1.0);
    if !clip.w.is_finite() || clip.w <= 1e-5 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if !(0.0..=1.0).contains(&ndc.z) || !ndc.x.is_finite() || !ndc.y.is_finite() {
        return None;
    }
    let x = rect.center().x + ndc.x * 0.5 * rect.width();
    let y = rect.center().y - ndc.y * 0.5 * rect.height();
    Some(Pos2::new(x, y))
}

/// Paints 3D-anchored annotations, measurement overlays, inspect markers, stress load arrows,
/// assembly guides, and a minimal bottom-left toast/hover badge.
pub fn draw_viewport_overlay(ui: &egui::Ui, data: &OverlayData<'_>) {
    let painter = ui.painter_at(data.rect);
    let vp = data.camera.view_proj(data.rect.aspect_ratio());
    let project_hit = |hit: &PickHit| {
        let p = data
            .placement
            .place_point(&hit.part_name, Vec3::from(hit.point_mm));
        project_world_to_screen(p, vp, data.rect)
    };

    // 1. Assembly insertion guide dashed vectors
    for &[start, end] in data.assembly_guides {
        if let (Some(sa), Some(sb)) = (
            project_world_to_screen(start, vp, data.rect),
            project_world_to_screen(end, vp, data.rect),
        ) {
            let cyan = Color32::from_rgb(56, 189, 248);
            draw_dashed_line(&painter, sa, sb, Stroke::new(2.0, cyan), 6.0, 5.0);
            painter.circle_filled(sb, 3.5, cyan);
        }
    }

    // 2. Stress 3D force arrow, support pin, and peak stress indicator
    if let Some(stress) = data.stress_overlay {
        draw_stress_markers(&painter, stress, data.camera, vp, data.rect);
    }

    // 3. Inspect marker + surface normal tick
    if let Some(hit) = data.inspect_hit {
        let part = &hit.part_name;
        let p = data.placement.place_point(part, Vec3::from(hit.point_mm));
        let n = data
            .placement
            .place_dir(part, Vec3::from(hit.normal))
            .normalize_or_zero();
        if let Some(screen_p) = project_world_to_screen(p, vp, data.rect) {
            let cyan = Color32::from_rgb(56, 189, 248);
            painter.circle_stroke(screen_p, 6.0, Stroke::new(2.0, cyan));
            painter.circle_filled(screen_p, 2.5, Color32::WHITE);
            let tick_len = (data.camera.distance * 0.04).clamp(2.0, 20.0);
            if let Some(screen_tip) = project_world_to_screen(p + n * tick_len, vp, data.rect) {
                painter.line_segment([screen_p, screen_tip], Stroke::new(2.0, cyan));
            }
            let [x, y, z] = hit.point_mm;
            draw_pill_label(
                &painter,
                screen_p + Vec2::new(0.0, -20.0),
                &format!("{part}  ({x:.1}, {y:.1}, {z:.1}) mm"),
                BG_FLOATING,
                cyan,
                TEXT_PRIMARY,
            );
        }
    }

    // 4. Measure A -- B line + distance pill
    let screen_a = data.measure_a.and_then(project_hit);
    let screen_b = data.measure_b.and_then(project_hit);

    if let (Some(sa), Some(sb), Some(ha), Some(hb)) =
        (screen_a, screen_b, data.measure_a, data.measure_b)
    {
        painter.line_segment([sa, sb], Stroke::new(2.5, AMBER));
        let dist = Vec3::from(ha.point_mm).distance(Vec3::from(hb.point_mm));
        let mid = Pos2::new(0.5 * (sa.x + sb.x), 0.5 * (sa.y + sb.y)) + Vec2::new(0.0, -14.0);
        draw_pill_label(&painter, mid, &format!("{dist:.2} mm"), BG_FLOATING, AMBER, Color32::WHITE);
    }
    if let Some(sa) = screen_a {
        draw_pin_badge(&painter, sa, "A", AMBER, Color32::from_rgb(15, 23, 42));
    }
    if let Some(sb) = screen_b {
        draw_pin_badge(&painter, sb, "B", AMBER, Color32::from_rgb(15, 23, 42));
    }

    // 5. Pending annotation candidate pin
    if let Some(hit) = data.pending_annotation
        && let Some(pos) = project_hit(hit)
    {
        painter.circle_stroke(pos, 10.0, Stroke::new(2.0, GREEN));
        draw_pin_badge(&painter, pos, "+", GREEN, Color32::from_rgb(15, 23, 42));
    }

    // 6. Saved annotation pins
    let pointer = ui.ctx().pointer_hover_pos();
    for (idx, ann) in data.annotations.iter().enumerate() {
        let designed = Vec3::from(ann.point_mm);
        let point = ann.part.as_deref().map_or(designed, |part| {
            data.placement.place_point(part, designed)
        });
        let Some(pos) = project_world_to_screen(point, vp, data.rect) else {
            continue;
        };
        let label = format!("{}", idx + 1);
        let fill = Color32::from_rgb(59, 130, 246);
        draw_pin_badge(&painter, pos, &label, fill, Color32::WHITE);

        let hovered = pointer.is_some_and(|p| p.distance(pos) <= 14.0);
        if hovered || data.annotations.len() <= 5 {
            let preview = if hovered {
                ann.text.clone()
            } else {
                preview_text(&ann.text)
            };
            draw_pill_label(
                &painter,
                pos + Vec2::new(14.0, -14.0),
                &preview,
                BG_FLOATING,
                fill,
                TEXT_PRIMARY,
            );
        }
    }

    // 7. Spring tether between a dragged part and the pointer
    if let Some([Some(held), Some(target)]) = data
        .grab_tether
        .map(|ends| ends.map(|p| project_world_to_screen(p, vp, data.rect)))
    {
        draw_tether(&painter, held, target);
    }

    // 8. Minimal bottom-left hover / error / status toast (stays out of the way when idle!)
    draw_minimal_toast(&painter, data);
}

fn draw_stress_markers(
    painter: &egui::Painter,
    stress: StressOverlay,
    camera: &OrbitCamera,
    vp: Mat4,
    rect: Rect,
) {
    let dir = stress.force_n.normalize_or_zero();
    let mag = stress.force_n.length();
    if dir.length_squared() > 0.5 && mag > 1e-4 {
        let arrow_len = (camera.distance * 0.14).clamp(12.0, 55.0);
        let tail_world = stress.load_point_mm - dir * arrow_len;
        if let (Some(tail), Some(tip)) = (
            project_world_to_screen(tail_world, vp, rect),
            project_world_to_screen(stress.load_point_mm, vp, rect),
        ) {
            let shade = Color32::from_rgba_premultiplied(10, 14, 22, 180);
            painter.line_segment([tail, tip], Stroke::new(5.5, shade));
            painter.line_segment([tail, tip], Stroke::new(3.0, RED));
            // Arrowhead at tip
            let v = tip - tail;
            let len = v.length();
            if len > 6.0 {
                let fwd = v / len;
                let perp = Vec2::new(-fwd.y, fwd.x);
                let head = 10.0;
                let p1 = tip - fwd * head + perp * (head * 0.45);
                let p2 = tip - fwd * head - perp * (head * 0.45);
                painter.add(egui::Shape::convex_polygon(
                    vec![tip, p1, p2],
                    RED,
                    Stroke::new(1.0, Color32::WHITE),
                ));
            }
            draw_pill_label(
                painter,
                tail + Vec2::new(0.0, -14.0),
                &format!("Load {mag:.1} N"),
                BG_FLOATING,
                RED,
                Color32::WHITE,
            );
        }
    }

    if let Some(sup) = project_world_to_screen(stress.support_point_mm, vp, rect) {
        painter.circle_filled(sup, 5.5, GREEN);
        painter.circle_stroke(sup, 5.5, Stroke::new(1.5, Color32::WHITE));
        draw_pill_label(
            painter,
            sup + Vec2::new(0.0, 16.0),
            "Support",
            BG_FLOATING,
            GREEN,
            TEXT_PRIMARY,
        );
    }

    if let Some(crit) = project_world_to_screen(stress.critical_point_mm, vp, rect) {
        painter.circle_stroke(crit, 8.5, Stroke::new(2.0, AMBER));
        painter.circle_filled(crit, 3.0, AMBER);
    }
}

fn draw_dashed_line(
    painter: &egui::Painter,
    a: Pos2,
    b: Pos2,
    stroke: Stroke,
    dash: f32,
    gap: f32,
) {
    let delta = b - a;
    let total = delta.length();
    if total < 1.0 {
        return;
    }
    let dir = delta / total;
    let step = dash + gap;
    let mut d = 0.0;
    while d < total {
        let end = (d + dash).min(total);
        painter.line_segment([a + dir * d, a + dir * end], stroke);
        d += step;
    }
}

/// Shortens a long annotation to its first characters.
fn preview_text(text: &str) -> String {
    if text.chars().count() <= MAX_PREVIEW_CHARS {
        return text.to_owned();
    }
    let start: String = text.chars().take(MAX_PREVIEW_CHARS - 3).collect();
    format!("{start}...")
}

fn draw_tether(painter: &egui::Painter, held: Pos2, target: Pos2) {
    let orange = Color32::from_rgb(251, 146, 60);
    let shade = Color32::from_rgba_unmultiplied(15, 23, 42, 170);
    painter.line_segment([held, target], Stroke::new(4.5, shade));
    painter.line_segment([held, target], Stroke::new(2.0, orange));
    painter.circle_stroke(target, 5.0, Stroke::new(2.0, orange));
    painter.circle_filled(held, 5.0, orange);
    painter.circle_stroke(held, 5.0, Stroke::new(1.5, Color32::WHITE));
}

fn draw_pin_badge(painter: &egui::Painter, pos: Pos2, text: &str, fill: Color32, fg: Color32) {
    let radius = 9.5;
    painter.circle_filled(
        pos + Vec2::new(1.0, 1.5),
        radius,
        Color32::from_rgba_unmultiplied(0, 0, 0, 110),
    );
    painter.circle_filled(pos, radius, fill);
    painter.circle_stroke(pos, radius, Stroke::new(1.5, Color32::WHITE));
    painter.text(
        pos,
        Align2::CENTER_CENTER,
        text,
        FontId::proportional(11.0),
        fg,
    );
}

fn draw_pill_label(
    painter: &egui::Painter,
    anchor: Pos2,
    text: &str,
    bg: Color32,
    border: Color32,
    fg: Color32,
) {
    let galley = painter.layout_no_wrap(text.to_owned(), FontId::proportional(11.5), fg);
    let pad = Vec2::new(7.0, 3.5);
    let rect = Rect::from_center_size(anchor, galley.size() + pad * 2.0);
    painter.rect_filled(rect, CornerRadius::same(6), bg);
    painter.rect_stroke(
        rect,
        CornerRadius::same(6),
        Stroke::new(1.0, border),
        egui::StrokeKind::Inside,
    );
    painter.galley(rect.min + pad, galley, fg);
}

fn draw_minimal_toast(painter: &egui::Painter, data: &OverlayData<'_>) {
    let margin = 12.0;
    let mut lines: Vec<(String, Color32)> = Vec::new();

    if let Some(err) = data.eval_error {
        let short = err.lines().next().unwrap_or(err);
        lines.push((format!("Script error: {short}"), RED));
    }
    if let Some((msg, is_err)) = data.status_message {
        lines.push((msg.to_owned(), if is_err { RED } else { GREEN }));
    }
    if let Some(part) = data.hover_part {
        lines.push((part.to_owned(), TEXT_PRIMARY));
    }
    if lines.is_empty() {
        // Subtle 1-line tool hint only when actively using Measure/Annotate/Impulse
        if matches!(
            data.tool,
            ViewportTool::Measure | ViewportTool::Annotate | ViewportTool::Poke
        ) {
            lines.push((data.tool.hint().to_owned(), TEXT_MUTED));
        } else {
            return;
        }
    }

    let font = FontId::proportional(11.5);
    let galleys: Vec<_> = lines
        .into_iter()
        .map(|(text, color)| (painter.layout_no_wrap(text, font.clone(), color), color))
        .collect();
    let max_w = galleys
        .iter()
        .map(|(g, _)| g.size().x)
        .fold(0.0_f32, f32::max);
    let line_gap = 2.0;
    let total_h: f32 = galleys.iter().map(|(g, _)| g.size().y).sum::<f32>()
        + line_gap * galleys.len().saturating_sub(1) as f32;

    let pad = Vec2::new(10.0, 6.0);
    let box_size = Vec2::new(max_w + pad.x * 2.0, total_h + pad.y * 2.0);
    let box_min = Pos2::new(
        data.rect.left() + margin,
        data.rect.bottom() - margin - box_size.y,
    );
    let mut box_rect = Rect::from_min_size(box_min, box_size);
    // The dock is painted on top, so a message that reaches it goes above it.
    let dock = painter
        .ctx()
        .memory(|memory| memory.area_rect(bottom_dock_id()));
    if let Some(dock) = dock.filter(|dock| dock.intersects(box_rect)) {
        box_rect = box_rect.translate(Vec2::new(0.0, dock.top() - margin - box_rect.bottom()));
    }
    painter.rect_filled(box_rect, CornerRadius::same(8), BG_FLOATING);
    painter.rect_stroke(
        box_rect,
        CornerRadius::same(8),
        Stroke::new(1.0, BORDER_STRONG),
        egui::StrokeKind::Inside,
    );

    let mut y = box_rect.min.y + pad.y;
    for (galley, color) in galleys {
        let h = galley.size().y;
        painter.galley(Pos2::new(box_rect.min.x + pad.x, y), galley, color);
        y += h + line_gap;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn previews_cut_long_text_between_characters() {
        let long = "é°–…".repeat(10);
        assert!(!long.is_char_boundary(25));
        assert_eq!(preview_text(&long), format!("{}é...", "é°–…".repeat(6)));

        let short = "é°–…".repeat(7);
        assert_eq!(short.chars().count(), MAX_PREVIEW_CHARS);
        assert!(short.len() > MAX_PREVIEW_CHARS);
        assert_eq!(preview_text(&short), short);
    }

    #[test]
    fn projects_camera_target_to_viewport_center() {
        let camera = OrbitCamera::default();
        let rect = Rect::from_min_size(Pos2::new(100.0, 50.0), Vec2::new(800.0, 600.0));
        let vp = camera.view_proj(rect.aspect_ratio());
        let projected = project_world_to_screen(camera.target, vp, rect).unwrap();
        assert!((projected.x - rect.center().x).abs() < 1e-3);
        assert!((projected.y - rect.center().y).abs() < 1e-3);

        let behind = camera.eye_position() + camera.basis().2 * 50.0;
        assert!(project_world_to_screen(behind, vp, rect).is_none());
    }

    #[test]
    fn orthographic_projection_is_to_scale_at_any_depth() {
        let rect = Rect::from_min_size(Pos2::new(100.0, 50.0), Vec2::new(800.0, 600.0));
        for distance in [0.5, 250.0, 5000.0] {
            let camera = OrbitCamera {
                target: Vec3::new(30.0, -20.0, 10.0),
                distance,
                orthographic: true,
                ..OrbitCamera::default()
            };
            let vp = camera.view_proj(rect.aspect_ratio());
            let (right, up, back) = camera.basis();
            let visible_mm = 2.0 * distance * (0.5 * camera.fov_y_deg).to_radians().tan();
            let points_per_mm = rect.height() / visible_mm;
            let (x, y) = (0.3 * visible_mm, -0.2 * visible_mm);
            let expected = rect.center() + Vec2::new(x, -y) * points_per_mm;

            for depth in [-1000.0, 0.0, 0.5 * distance, distance, distance + 1000.0] {
                let world = camera.target + right * x + up * y + back * depth;
                let shown = project_world_to_screen(world, vp, rect)
                    .unwrap_or_else(|| panic!("hidden at depth {depth} from {distance}"));
                assert!(
                    shown.distance(expected) < 0.5,
                    "{shown:?} instead of {expected:?} at depth {depth} from {distance}"
                );
            }

            for depth in [-1.0e6, 1.0e6] {
                let world = camera.target + back * depth;
                assert!(project_world_to_screen(world, vp, rect).is_none());
            }
        }
    }
}
