//! Interactive 3D in-viewport section plane gizmo for CAD mode.
//!
//! Draws a crisp 3D plane frame lying in the active section cut plus a draggable double-headed
//! normal handle. Dragging the handle slices smoothly along the cut axis in real time without
//! orbiting the camera.

use crate::overlay::project_world_to_screen;
use crate::panels::SectionAxis;
use crate::theme::{ACCENT, ACCENT_HOVER, BG_FLOATING, TEXT_PRIMARY};
use anvil_core::Aabb3;
use anvil_render::OrbitCamera;
use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, Stroke, Vec2};
use glam::Vec3;

const HANDLE_HIT_RADIUS_PX: f32 = 16.0;
/// Minimum projected screen travel per mm before allowing a 3D handle drag (avoids wild jumps
/// when viewing nearly head-on along the section axis).
const MIN_SCREEN_PX_PER_MM: f32 = 0.15;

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

/// Interactive state returned by [`interact_section_gizmo`].
#[derive(Debug, Clone, Copy, Default)]
pub struct SectionGizmoResult {
    /// Updated offset (mm) if the user dragged the 3D plane handle this frame.
    pub new_offset: Option<f32>,
    /// True while the user is actively dragging the 3D handle (so viewport orbit must pause).
    pub dragging: bool,
    /// True while the pointer hovers the 3D handle.
    pub hovered: bool,
}

struct SectionGizmoGeometry {
    axis_dir: Vec3,
    corners_3d: [Vec3; 4],
    handle_base_3d: Vec3,
    handle_pos_3d: Vec3,
    handle_neg_3d: Vec3,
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

/// Processes pointer hover and drag interaction for the 3D section plane handle.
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
    let pointer_in_viewport =
        viewport_hovered && pointer_pos.is_some_and(|p| viewport_rect.contains(p));
    let hovered = pointer_in_viewport
        && (handle_screen.is_some_and(|hs| {
            pointer_pos.is_some_and(|p| p.distance(hs) <= HANDLE_HIT_RADIUS_PX)
        }) || base_screen.is_some_and(|bs| {
            pointer_pos.is_some_and(|p| p.distance(bs) <= HANDLE_HIT_RADIUS_PX * 0.8)
        }));

    // Begin drag on primary press over the 3D handle (only when no floating UI covers it).
    if primary_pressed
        && hovered
        && let (Some(pointer), Some(p0), Some(p1)) = (
            pointer_pos,
            project_world_to_screen(geom.handle_base_3d, vp, viewport_rect),
            project_world_to_screen(geom.handle_base_3d + geom.axis_dir * 10.0, vp, viewport_rect),
        )
    {
        let per_mm = (p1 - p0) / 10.0;
        if per_mm.length() >= MIN_SCREEN_PX_PER_MM {
            *drag_state = Some(SectionDrag {
                start_offset_mm: offset_mm,
                start_pointer: pointer,
                screen_per_mm: per_mm,
            });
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
    }

    let dragging = drag_state.is_some();
    if dragging {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    } else if hovered {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }

    SectionGizmoResult {
        new_offset,
        dragging,
        hovered,
    }
}

/// Paints the 3D section plane frame, normal arrow, draggable handle, and live offset pill.
#[allow(clippy::too_many_arguments)]
pub fn paint_section_gizmo(
    ui: &egui::Ui,
    viewport_rect: Rect,
    camera: &OrbitCamera,
    bounds: &Aabb3,
    axis: SectionAxis,
    offset_mm: f32,
    flipped: bool,
    active: bool,
) {
    if !bounds.is_valid() || viewport_rect.width() <= 0.0 || viewport_rect.height() <= 0.0 {
        return;
    }

    let vp = camera.view_proj(viewport_rect.aspect_ratio());
    let geom = compute_geometry(bounds, axis, offset_mm, flipped);
    let handle_screen = project_world_to_screen(geom.handle_pos_3d, vp, viewport_rect);
    let base_screen = project_world_to_screen(geom.handle_base_3d, vp, viewport_rect);
    let painter = ui.painter_at(viewport_rect);

    // 1. Draw translucent 3D section plane frame
    let corners_2d: Option<Vec<Pos2>> = geom
        .corners_3d
        .iter()
        .map(|&p| project_world_to_screen(p, vp, viewport_rect))
        .collect();
    if let Some(pts) = corners_2d {
        let fill = if active {
            Color32::from_rgba_unmultiplied(56, 189, 248, 28)
        } else {
            Color32::from_rgba_unmultiplied(56, 189, 248, 14)
        };
        let border = if active {
            ACCENT_HOVER
        } else {
            Color32::from_rgba_unmultiplied(56, 189, 248, 165)
        };
        painter.add(egui::Shape::convex_polygon(
            pts,
            fill,
            Stroke::new(if active { 1.8 } else { 1.2 }, border),
        ));
    }

    // 2. Draw 3D normal shaft + draggable handle + offset readout pill
    if let (Some(s_base), Some(s_pos)) = (base_screen, handle_screen) {
        let shaft_color = if active { ACCENT_HOVER } else { ACCENT };
        let shade = Color32::from_rgba_unmultiplied(10, 14, 22, 180);
        if let Some(s_neg) = project_world_to_screen(geom.handle_neg_3d, vp, viewport_rect) {
            painter.line_segment(
                [s_neg, s_base],
                Stroke::new(2.0, Color32::from_rgba_unmultiplied(56, 189, 248, 130)),
            );
        }
        painter.line_segment([s_base, s_pos], Stroke::new(5.0, shade));
        painter.line_segment([s_base, s_pos], Stroke::new(2.6, shaft_color));

        // Base anchor dot in the plane
        painter.circle_filled(s_base, 4.5, shaft_color);
        painter.circle_stroke(s_base, 4.5, Stroke::new(1.2, Color32::WHITE));

        // Draggable handle grip badge + directional tip
        let grip_r = if active { 9.5 } else { 8.0 };
        painter.circle_filled(s_pos, grip_r, shaft_color);
        painter.circle_stroke(s_pos, grip_r, Stroke::new(1.5, Color32::WHITE));
        painter.text(
            s_pos,
            Align2::CENTER_CENTER,
            axis.label(),
            FontId::proportional(10.0),
            Color32::WHITE,
        );

        // Floating live offset readout pill next to the handle
        let label = if flipped {
            format!("{} = {offset_mm:.1} mm (flipped)", axis.label())
        } else {
            format!("{} = {offset_mm:.1} mm", axis.label())
        };
        let galley = painter.layout_no_wrap(label, FontId::proportional(11.0), TEXT_PRIMARY);
        let pad = Vec2::new(7.0, 3.0);
        let pill_rect =
            Rect::from_center_size(s_pos + Vec2::new(0.0, -22.0), galley.size() + pad * 2.0);
        painter.rect_filled(pill_rect, CornerRadius::same(6), BG_FLOATING);
        painter.rect_stroke(
            pill_rect,
            CornerRadius::same(6),
            Stroke::new(1.0, shaft_color),
            egui::StrokeKind::Inside,
        );
        painter.galley(pill_rect.min + pad, galley, TEXT_PRIMARY);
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

fn tangent_axes(axis: SectionAxis) -> (Vec3, Vec3) {
    match axis {
        SectionAxis::X => (Vec3::Y, Vec3::Z),
        SectionAxis::Y => (Vec3::X, Vec3::Z),
        SectionAxis::Z => (Vec3::X, Vec3::Y),
    }
}
