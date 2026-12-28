//! Interactive 3D in-viewport section plane gizmo for CAD mode.
//!
//! Renders the active section cut directly in 3D space with:
//! - A translucent, axis-colored section plane frame.
//! - A draggable 3D normal shaft and grip handle for smooth real-time slicing.
//! - A clickable opposite-side flip stub on the back of the plane.
//! - A compact 3D-anchored control bar right on the handle with clickable `X` / `Y` / `Z`
//!   axis selectors, a `Flip` icon button, and a live millimeter offset readout.

use crate::overlay::project_world_to_screen;
use crate::panels::SectionAxis;
use crate::theme::{
    ACCENT, ACCENT_HOVER, ACCENT_SURFACE, BG_FLOATING, BG_PILL, BG_PILL_HOVER, BORDER_STRONG,
    BORDER_SUBTLE, IconKind, TEXT_PRIMARY, TEXT_SECONDARY, paint_icon,
};
use anvil_core::Aabb3;
use anvil_render::OrbitCamera;
use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, Stroke, Vec2};
use glam::Vec3;

const HANDLE_HIT_RADIUS_PX: f32 = 16.0;
const NEG_FLIP_HIT_RADIUS_PX: f32 = 12.0;
/// Minimum projected screen travel per mm before allowing a 3D handle drag (avoids wild jumps
/// when viewing nearly head-on along the section axis).
const MIN_SCREEN_PX_PER_MM: f32 = 0.15;

const CHIP_W: f32 = 22.0;
const CHIP_H: f32 = 20.0;
const FLIP_W: f32 = 24.0;
const BAR_PAD_X: f32 = 6.0;
const BAR_PAD_Y: f32 = 4.0;
const BAR_GAP: f32 = 4.0;

/// Persistent drag state for the 3D section plane handle.
#[derive(Debug, Clone, Copy)]
pub struct SectionDrag {
    /// Section offset (mm) when the drag began.
    start_offset_mm: f32,
    /// Pointer position (screen pts) when the drag began.
    start_pointer: Pos2,
    /// Screen-space movement vector corresponding to `+1 mm` along the section axis.
    screen_per_mm: Vec2,
}

/// Which interactive element of the 3D section gizmo is currently under the pointer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SectionGizmoHover {
    #[default]
    None,
    Handle,
    NegFlip,
    Axis(SectionAxis),
    FlipButton,
    Bar,
}

/// Interactive state returned by [`interact_section_gizmo`].
#[derive(Debug, Clone, Copy, Default)]
pub struct SectionGizmoResult {
    /// Updated offset (mm) if the user dragged the 3D plane handle this frame.
    pub new_offset: Option<f32>,
    /// Updated section axis if the user clicked an `X`/`Y`/`Z` chip in the 3D viewport.
    pub new_axis: Option<SectionAxis>,
    /// True if the user clicked the 3D flip button or opposite-side flip stub.
    pub toggle_flip: bool,
    /// True while the user is actively dragging the 3D handle (so viewport orbit must pause).
    pub dragging: bool,
    /// True while the pointer hovers any part of the 3D section gizmo.
    pub hovered: bool,
    /// True when a pointer interaction was handled by the 3D gizmo (suppresses viewport click/orbit).
    pub consumed: bool,
    /// Specific element hovered this frame, for crisp hover highlights in [`paint_section_gizmo`].
    pub hover_target: SectionGizmoHover,
}

struct SectionGizmoGeometry {
    axis_dir: Vec3,
    corners_3d: [Vec3; 4],
    handle_base_3d: Vec3,
    handle_pos_3d: Vec3,
    handle_neg_3d: Vec3,
}

struct ControlBarLayout {
    bar_rect: Rect,
    axis_rects: [(SectionAxis, Rect); 3],
    flip_rect: Rect,
    divider_x: f32,
    readout_pos: Pos2,
    readout_text: String,
}

fn axis_color(axis: SectionAxis) -> Color32 {
    match axis {
        SectionAxis::X => Color32::from_rgb(248, 113, 113),
        SectionAxis::Y => Color32::from_rgb(74, 222, 128),
        SectionAxis::Z => Color32::from_rgb(56, 189, 248),
    }
}

fn axis_surface(axis: SectionAxis) -> Color32 {
    match axis {
        SectionAxis::X => Color32::from_rgb(66, 28, 32),
        SectionAxis::Y => Color32::from_rgb(20, 56, 38),
        SectionAxis::Z => ACCENT_SURFACE,
    }
}

fn compute_geometry(
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
) -> SectionGizmoGeometry {
    let axis_dir = Vec3::from(axis.unit_vec());
    let normal_dir = if flipped { -axis_dir } else { axis_dir };
    let (u_axis, v_axis) = tangent_axes(axis);

    let center_3d = Vec3::from(bounds.center());
    let size = Vec3::from(bounds.size());
    let plane_center = center_3d + axis_dir * (offset_mm - center_3d[axis.index()]);

    let half_u = (0.5 * size.dot(u_axis).abs() * 1.18).max(18.0);
    let half_v = (0.5 * size.dot(v_axis).abs() * 1.18).max(18.0);
    let arrow_len = (bounds.diagonal() * 0.14).clamp(10.0, 38.0);

    let corners_3d = [
        plane_center - u_axis * half_u - v_axis * half_v,
        plane_center + u_axis * half_u - v_axis * half_v,
        plane_center + u_axis * half_u + v_axis * half_v,
        plane_center - u_axis * half_u + v_axis * half_v,
    ];

    // Place the draggable normal handle on the upper/outer edge midpoint for clean access.
    let handle_base_3d = plane_center + v_axis * half_v;
    let handle_pos_3d = handle_base_3d + normal_dir * arrow_len;
    let handle_neg_3d = handle_base_3d - normal_dir * (arrow_len * 0.55);

    SectionGizmoGeometry {
        axis_dir,
        corners_3d,
        handle_base_3d,
        handle_pos_3d,
        handle_neg_3d,
    }
}

fn compute_bar_layout(
    ui: &egui::Ui,
    viewport_rect: Rect,
    handle_screen: Pos2,
    axis: SectionAxis,
    offset_mm: f32,
) -> ControlBarLayout {
    let readout_text = format!("{} = {offset_mm:.1} mm", axis.label());
    let readout_galley =
        ui.painter()
            .layout_no_wrap(readout_text.clone(), FontId::proportional(11.0), TEXT_PRIMARY);
    let readout_w = readout_galley.size().x.max(66.0);
    let readout_h = readout_galley.size().y;

    let total_w = BAR_PAD_X * 2.0
        + CHIP_W * 3.0
        + BAR_GAP * 2.0
        + BAR_GAP
        + FLIP_W
        + BAR_GAP * 2.0
        + 1.0
        + BAR_GAP * 2.0
        + readout_w;
    let total_h = BAR_PAD_Y * 2.0 + CHIP_H;

    let desired_center = handle_screen + Vec2::new(0.0, -(total_h * 0.5 + 18.0));
    let min_cx = viewport_rect.left() + total_w * 0.5 + 10.0;
    let max_cx = (viewport_rect.right() - total_w * 0.5 - 10.0).max(min_cx);
    let min_cy = viewport_rect.top() + total_h * 0.5 + 10.0;
    let max_cy = (viewport_rect.bottom() - total_h * 0.5 - 64.0).max(min_cy);

    let clamped_center = Pos2::new(
        desired_center.x.clamp(min_cx, max_cx),
        desired_center.y.clamp(min_cy, max_cy),
    );
    let bar_rect = Rect::from_center_size(clamped_center, Vec2::new(total_w, total_h));

    let mut x = bar_rect.left() + BAR_PAD_X;
    let y = bar_rect.top() + BAR_PAD_Y;

    let x_rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(CHIP_W, CHIP_H));
    x += CHIP_W + BAR_GAP;
    let y_rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(CHIP_W, CHIP_H));
    x += CHIP_W + BAR_GAP;
    let z_rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(CHIP_W, CHIP_H));
    x += CHIP_W + BAR_GAP;

    let flip_rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(FLIP_W, CHIP_H));
    x += FLIP_W + BAR_GAP * 2.0;

    let divider_x = x;
    x += 1.0 + BAR_GAP * 2.0;

    let readout_pos = Pos2::new(x, bar_rect.center().y - readout_h * 0.5);

    ControlBarLayout {
        bar_rect,
        axis_rects: [
            (SectionAxis::X, x_rect),
            (SectionAxis::Y, y_rect),
            (SectionAxis::Z, z_rect),
        ],
        flip_rect,
        divider_x,
        readout_pos,
        readout_text,
    }
}

/// Processes pointer hover, click (`X`/`Y`/`Z`, `Flip`, opposite stub), and drag interaction
/// for the 3D section plane gizmo.
#[allow(clippy::too_many_arguments)]
pub fn interact_section_gizmo(
    ui: &egui::Ui,
    viewport_rect: Rect,
    viewport_hovered: bool,
    camera: &OrbitCamera,
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
    range: std::ops::RangeInclusive<f32>,
    drag_state: &mut Option<SectionDrag>,
) -> SectionGizmoResult {
    if !bounds.is_valid() || viewport_rect.width() <= 0.0 || viewport_rect.height() <= 0.0 {
        *drag_state = None;
        return SectionGizmoResult::default();
    }

    let vp = camera.view_proj(viewport_rect.aspect_ratio());
    let geom = compute_geometry(bounds, axis, offset_mm, flipped);

    let pointer_pos = ui.ctx().pointer_latest_pos();
    let primary_down = ui.input(|i| i.pointer.primary_down());
    let primary_pressed = ui.input(|i| i.pointer.primary_pressed());

    let handle_screen = project_world_to_screen(geom.handle_pos_3d, vp, viewport_rect);
    let base_screen = project_world_to_screen(geom.handle_base_3d, vp, viewport_rect);
    let neg_screen = project_world_to_screen(geom.handle_neg_3d, vp, viewport_rect);
    let bar = handle_screen
        .map(|hs| compute_bar_layout(ui, viewport_rect, hs, axis, offset_mm));

    let pointer_in_viewport =
        viewport_hovered && pointer_pos.is_some_and(|p| viewport_rect.contains(p));

    let mut hover_target = SectionGizmoHover::None;
    if let Some(p) = pointer_pos
        && pointer_in_viewport
    {
        if let Some(bar) = &bar
            && bar.bar_rect.contains(p)
        {
            hover_target = SectionGizmoHover::Bar;
            if bar.flip_rect.contains(p) {
                hover_target = SectionGizmoHover::FlipButton;
            } else {
                for (a, rect) in bar.axis_rects {
                    if rect.contains(p) {
                        hover_target = SectionGizmoHover::Axis(a);
                        break;
                    }
                }
            }
        } else if handle_screen.is_some_and(|hs| p.distance(hs) <= HANDLE_HIT_RADIUS_PX)
            || base_screen.is_some_and(|bs| p.distance(bs) <= HANDLE_HIT_RADIUS_PX * 0.8)
        {
            hover_target = SectionGizmoHover::Handle;
        } else if neg_screen.is_some_and(|ns| p.distance(ns) <= NEG_FLIP_HIT_RADIUS_PX) {
            hover_target = SectionGizmoHover::NegFlip;
        }
    }

    let mut new_axis = None;
    let mut toggle_flip = false;
    let mut consumed = false;

    if primary_pressed && hover_target != SectionGizmoHover::None {
        match hover_target {
            SectionGizmoHover::Axis(chosen) => {
                *drag_state = None;
                if chosen != axis {
                    new_axis = Some(chosen);
                }
                consumed = true;
            }
            SectionGizmoHover::FlipButton | SectionGizmoHover::NegFlip => {
                *drag_state = None;
                toggle_flip = true;
                consumed = true;
            }
            SectionGizmoHover::Bar => {
                *drag_state = None;
                consumed = true;
            }
            SectionGizmoHover::Handle => {
                if let (Some(pointer), Some(p0), Some(p1)) = (
                    pointer_pos,
                    project_world_to_screen(geom.handle_base_3d, vp, viewport_rect),
                    project_world_to_screen(
                        geom.handle_base_3d + geom.axis_dir * 10.0,
                        vp,
                        viewport_rect,
                    ),
                ) {
                    let per_mm = (p1 - p0) / 10.0;
                    if per_mm.length() >= MIN_SCREEN_PX_PER_MM {
                        *drag_state = Some(SectionDrag {
                            start_offset_mm: offset_mm,
                            start_pointer: pointer,
                            screen_per_mm: per_mm,
                        });
                        consumed = true;
                    }
                }
            }
            SectionGizmoHover::None => {}
        }
    }

    let mut new_offset = None;
    if !primary_down {
        *drag_state = None;
    } else if let (Some(drag), Some(pointer)) = (*drag_state, pointer_pos) {
        let delta_px = pointer - drag.start_pointer;
        let denom = drag.screen_per_mm.length_sq();
        if denom > 1e-6 {
            let delta_mm = delta_px.dot(drag.screen_per_mm) / denom;
            let clamped = (drag.start_offset_mm + delta_mm).clamp(*range.start(), *range.end());
            new_offset = Some(clamped);
        }
        consumed = true;
    }

    let dragging = drag_state.is_some();
    let hovered = hover_target != SectionGizmoHover::None;

    if dragging {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    } else {
        match hover_target {
            SectionGizmoHover::Handle => ui.ctx().set_cursor_icon(egui::CursorIcon::Grab),
            SectionGizmoHover::Axis(_)
            | SectionGizmoHover::FlipButton
            | SectionGizmoHover::NegFlip => {
                ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
            }
            SectionGizmoHover::Bar | SectionGizmoHover::None => {}
        }
    }

    SectionGizmoResult {
        new_offset,
        new_axis,
        toggle_flip,
        dragging,
        hovered,
        consumed,
        hover_target,
    }
}

/// Paints the 3D section plane frame, normal arrow, opposite-side flip stub, draggable handle,
/// and 3D-anchored `X`/`Y`/`Z` + `Flip` + offset readout bar.
#[allow(clippy::too_many_arguments)]
pub fn paint_section_gizmo(
    ui: &egui::Ui,
    viewport_rect: Rect,
    camera: &OrbitCamera,
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
    dragging: bool,
    hover_target: SectionGizmoHover,
) {
    if !bounds.is_valid() || viewport_rect.width() <= 0.0 || viewport_rect.height() <= 0.0 {
        return;
    }

    let vp = camera.view_proj(viewport_rect.aspect_ratio());
    let geom = compute_geometry(bounds, axis, offset_mm, flipped);
    let handle_screen = project_world_to_screen(geom.handle_pos_3d, vp, viewport_rect);
    let base_screen = project_world_to_screen(geom.handle_base_3d, vp, viewport_rect);
    let neg_screen = project_world_to_screen(geom.handle_neg_3d, vp, viewport_rect);
    let painter = ui.painter_at(viewport_rect);

    let col = axis_color(axis);
    let handle_active = dragging || hover_target == SectionGizmoHover::Handle;

    // 1. Translucent 3D section plane frame tinted by active axis
    let corners_2d: Option<Vec<Pos2>> = geom
        .corners_3d
        .iter()
        .map(|&p| project_world_to_screen(p, vp, viewport_rect))
        .collect();
    if let Some(pts) = corners_2d {
        let fill = Color32::from_rgba_unmultiplied(
            col.r(),
            col.g(),
            col.b(),
            if handle_active { 30 } else { 16 },
        );
        let border = if handle_active {
            col
        } else {
            Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 170)
        };
        painter.add(egui::Shape::convex_polygon(
            pts,
            fill,
            Stroke::new(if handle_active { 1.8 } else { 1.2 }, border),
        ));
    }

    // 2. 3D normal shaft, opposite-side flip stub, draggable handle & anchored control bar
    if let (Some(s_base), Some(s_pos)) = (base_screen, handle_screen) {
        let shade = Color32::from_rgba_unmultiplied(10, 14, 22, 185);
        if let Some(s_neg) = neg_screen {
            let neg_hovered = hover_target == SectionGizmoHover::NegFlip;
            let neg_color = if neg_hovered {
                col
            } else {
                Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 135)
            };
            painter.line_segment([s_neg, s_base], Stroke::new(2.0, neg_color));
            let stub_r = if neg_hovered { 6.5 } else { 5.0 };
            painter.circle_filled(s_neg, stub_r, BG_FLOATING);
            painter.circle_stroke(
                s_neg,
                stub_r,
                Stroke::new(1.3, if neg_hovered { Color32::WHITE } else { neg_color }),
            );
        }

        painter.line_segment([s_base, s_pos], Stroke::new(5.0, shade));
        painter.line_segment([s_base, s_pos], Stroke::new(2.6, col));

        // Base anchor dot on the plane edge
        painter.circle_filled(s_base, 4.5, col);
        painter.circle_stroke(s_base, 4.5, Stroke::new(1.2, Color32::WHITE));

        // Draggable handle grip badge
        let grip_r = if handle_active { 10.0 } else { 8.5 };
        painter.circle_filled(s_pos, grip_r, col);
        painter.circle_stroke(
            s_pos,
            grip_r,
            Stroke::new(if handle_active { 1.8 } else { 1.4 }, Color32::WHITE),
        );
        painter.text(
            s_pos,
            Align2::CENTER_CENTER,
            axis.label(),
            FontId::proportional(10.0),
            Color32::from_rgb(10, 14, 22),
        );

        // 3. Anchored in-viewport 3D control bar: [X][Y][Z] [Flip] | Z = 12.4 mm
        let bar = compute_bar_layout(ui, viewport_rect, s_pos, axis, offset_mm);
        painter.rect_filled(bar.bar_rect, CornerRadius::same(8), BG_FLOATING);
        painter.rect_stroke(
            bar.bar_rect,
            CornerRadius::same(8),
            Stroke::new(1.0, BORDER_STRONG),
            egui::StrokeKind::Inside,
        );

        for (a, rect) in bar.axis_rects {
            let active = a == axis;
            let chip_hovered = hover_target == SectionGizmoHover::Axis(a);
            let a_col = axis_color(a);
            let fill = if active {
                axis_surface(a)
            } else if chip_hovered {
                BG_PILL_HOVER
            } else {
                BG_PILL
            };
            let stroke_col = if active {
                a_col
            } else if chip_hovered {
                BORDER_STRONG
            } else {
                BORDER_SUBTLE
            };
            let text_col = if active {
                a_col
            } else if chip_hovered {
                Color32::WHITE
            } else {
                TEXT_SECONDARY
            };
            painter.rect_filled(rect, CornerRadius::same(5), fill);
            painter.rect_stroke(
                rect,
                CornerRadius::same(5),
                Stroke::new(1.0, stroke_col),
                egui::StrokeKind::Inside,
            );
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                a.label(),
                FontId::proportional(11.0),
                text_col,
            );
        }

        // Flip icon button
        let flip_hovered = hover_target == SectionGizmoHover::FlipButton;
        let flip_fill = if flipped {
            ACCENT_SURFACE
        } else if flip_hovered {
            BG_PILL_HOVER
        } else {
            BG_PILL
        };
        let flip_border = if flipped {
            ACCENT
        } else if flip_hovered {
            BORDER_STRONG
        } else {
            BORDER_SUBTLE
        };
        let flip_fg = if flipped {
            ACCENT_HOVER
        } else if flip_hovered {
            Color32::WHITE
        } else {
            TEXT_PRIMARY
        };
        painter.rect_filled(bar.flip_rect, CornerRadius::same(5), flip_fill);
        painter.rect_stroke(
            bar.flip_rect,
            CornerRadius::same(5),
            Stroke::new(1.0, flip_border),
            egui::StrokeKind::Inside,
        );
        paint_icon(
            &painter,
            Rect::from_center_size(bar.flip_rect.center(), Vec2::splat(12.0)),
            IconKind::Flip,
            flip_fg,
        );

        // Divider + live offset readout
        painter.line_segment(
            [
                Pos2::new(bar.divider_x, bar.bar_rect.top() + 5.0),
                Pos2::new(bar.divider_x, bar.bar_rect.bottom() - 5.0),
            ],
            Stroke::new(1.0, BORDER_SUBTLE),
        );
        let galley = painter.layout_no_wrap(
            bar.readout_text,
            FontId::proportional(11.0),
            TEXT_PRIMARY,
        );
        painter.galley(bar.readout_pos, galley, TEXT_PRIMARY);
    }
}

/// Returns the current screen-space center of the 3D section handle (used by tests).
#[cfg(test)]
pub fn section_handle_screen_pos(
    viewport_rect: Rect,
    camera: &OrbitCamera,
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
) -> Option<Pos2> {
    if !bounds.is_valid() || viewport_rect.width() <= 0.0 || viewport_rect.height() <= 0.0 {
        return None;
    }
    let vp = camera.view_proj(viewport_rect.aspect_ratio());
    let geom = compute_geometry(bounds, axis, offset_mm, flipped);
    project_world_to_screen(geom.handle_pos_3d, vp, viewport_rect)
}

/// Returns the screen-space center of the in-viewport 3D axis chip (`X`/`Y`/`Z`) for tests.
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub fn section_axis_chip_screen_pos(
    ui: &egui::Ui,
    viewport_rect: Rect,
    camera: &OrbitCamera,
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
    target_axis: SectionAxis,
) -> Option<Pos2> {
    let hs = section_handle_screen_pos(viewport_rect, camera, bounds, axis, offset_mm, flipped)?;
    let bar = compute_bar_layout(ui, viewport_rect, hs, axis, offset_mm);
    bar.axis_rects
        .into_iter()
        .find(|(a, _)| *a == target_axis)
        .map(|(_, rect)| rect.center())
}

/// Returns the screen-space center of the in-viewport 3D Flip button for tests.
#[cfg(test)]
pub fn section_flip_button_screen_pos(
    ui: &egui::Ui,
    viewport_rect: Rect,
    camera: &OrbitCamera,
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
) -> Option<Pos2> {
    let hs = section_handle_screen_pos(viewport_rect, camera, bounds, axis, offset_mm, flipped)?;
    let bar = compute_bar_layout(ui, viewport_rect, hs, axis, offset_mm);
    Some(bar.flip_rect.center())
}

fn tangent_axes(axis: SectionAxis) -> (Vec3, Vec3) {
    match axis {
        SectionAxis::X => (Vec3::Y, Vec3::Z),
        SectionAxis::Y => (Vec3::X, Vec3::Z),
        SectionAxis::Z => (Vec3::X, Vec3::Y),
    }
}
