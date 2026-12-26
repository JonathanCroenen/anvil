//! Interactive 3D ViewCube orientation widget in the top-right corner of the viewport.
//!
//! Click any of the 6 faces, 12 edges, or 8 corners to smoothly snap the camera to front, back,
//! left, right, top, bottom, edge-diagonal, or isometric views. Drag directly on the cube to
//! orbit freely.

use crate::theme::{ACCENT, ACCENT_HOVER, BG_FLOATING, BORDER_STRONG, TEXT_PRIMARY, TEXT_SECONDARY};
use anvil_render::{OrbitCamera, ViewPreset};
use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::Vec3;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

const CUBE_WIDGET_SIZE: f32 = 104.0;
const CUBE_HALF_SCALE: f32 = 24.5;
const TRANSITION_DURATION_S: f32 = 0.18;

const AXIS_X_COLOR: Color32 = Color32::from_rgb(239, 68, 68);
const AXIS_Y_COLOR: Color32 = Color32::from_rgb(34, 197, 94);
const AXIS_Z_COLOR: Color32 = Color32::from_rgb(59, 130, 246);

/// Smooth interpolated camera transition triggered by clicking the ViewCube or an Assembly step.
#[derive(Debug, Clone, Copy)]
pub struct CameraTransition {
    start_yaw: f32,
    start_pitch: f32,
    target_yaw: f32,
    target_pitch: f32,
    start_target: Option<Vec3>,
    end_target: Option<Vec3>,
    start_distance: Option<f32>,
    end_distance: Option<f32>,
    elapsed_s: f32,
    duration_s: f32,
}

impl CameraTransition {
    pub fn to_angles(camera: &OrbitCamera, target_yaw: f32, target_pitch: f32) -> Self {
        Self {
            start_yaw: camera.yaw,
            start_pitch: camera.pitch,
            target_yaw,
            target_pitch: target_pitch.clamp(-FRAC_PI_2, FRAC_PI_2),
            start_target: None,
            end_target: None,
            start_distance: None,
            end_distance: None,
            elapsed_s: 0.0,
            duration_s: TRANSITION_DURATION_S,
        }
    }

    pub fn to_camera(from: &OrbitCamera, to: &OrbitCamera) -> Self {
        Self {
            start_yaw: from.yaw,
            start_pitch: from.pitch,
            target_yaw: to.yaw,
            target_pitch: to.pitch.clamp(-FRAC_PI_2, FRAC_PI_2),
            start_target: Some(from.target),
            end_target: Some(to.target),
            start_distance: Some(from.distance),
            end_distance: Some(to.distance),
            elapsed_s: 0.0,
            duration_s: TRANSITION_DURATION_S,
        }
    }

    /// Advances the transition by `dt` seconds and updates `camera`. Returns `true` when finished.
    pub fn step(&mut self, camera: &mut OrbitCamera, dt: f32) -> bool {
        self.elapsed_s += dt.max(0.0);
        let raw = (self.elapsed_s / self.duration_s).clamp(0.0, 1.0);
        // Smooth cubic ease-out.
        let t = 1.0 - (1.0 - raw).powi(3);
        let dyaw = shortest_angle_delta(self.start_yaw, self.target_yaw);
        camera.yaw = wrap_angle(self.start_yaw + dyaw * t);
        camera.pitch = (self.start_pitch + (self.target_pitch - self.start_pitch) * t)
            .clamp(-FRAC_PI_2, FRAC_PI_2);
        if let (Some(a), Some(b)) = (self.start_target, self.end_target) {
            camera.target = a.lerp(b, t);
        }
        if let (Some(a), Some(b)) = (self.start_distance, self.end_distance) {
            camera.distance = a + (b - a) * t;
        }
        raw >= 1.0
    }
}

/// Outcome of rendering & interacting with the ViewCube for one frame.
#[derive(Debug, Clone)]
pub enum ViewCubeAction {
    None,
    Snap {
        yaw: f32,
        pitch: f32,
        label: String,
    },
    Orbit {
        dx: f32,
        dy: f32,
    },
    Home,
    Fit,
    ToggleOrtho,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct HotZone {
    /// Sign on each world axis: -1, 0, or +1. Non-zero count: 1 = face, 2 = edge, 3 = corner.
    dir: [i8; 3],
}

impl HotZone {
    fn vector(self) -> Vec3 {
        Vec3::new(self.dir[0] as f32, self.dir[1] as f32, self.dir[2] as f32).normalize()
    }

    fn yaw_pitch(self) -> (f32, f32) {
        let v = self.vector();
        let pitch = v.z.clamp(-1.0, 1.0).asin();
        let yaw = if v.truncate().length() < 1e-4 {
            -FRAC_PI_2
        } else {
            v.y.atan2(v.x)
        };
        (yaw, pitch)
    }

    fn label(self) -> String {
        match self.dir {
            [0, -1, 0] => "Front".into(),
            [0, 1, 0] => "Back".into(),
            [-1, 0, 0] => "Left".into(),
            [1, 0, 0] => "Right".into(),
            [0, 0, 1] => "Top".into(),
            [0, 0, -1] => "Bottom".into(),
            [1, -1, 1] => "Iso".into(),
            _ => {
                let mut parts = Vec::with_capacity(3);
                if self.dir[1] < 0 {
                    parts.push("Front");
                } else if self.dir[1] > 0 {
                    parts.push("Back");
                }
                if self.dir[0] > 0 {
                    parts.push("Right");
                } else if self.dir[0] < 0 {
                    parts.push("Left");
                }
                if self.dir[2] > 0 {
                    parts.push("Top");
                } else if self.dir[2] < 0 {
                    parts.push("Bottom");
                }
                parts.join("-")
            }
        }
    }
}

struct CubeFace {
    normal: Vec3,
    u_axis: Vec3,
    v_axis: Vec3,
    label: &'static str,
    dir: [i8; 3],
    base_tint: Color32,
}

const FACES: [CubeFace; 6] = [
    CubeFace {
        normal: Vec3::new(0.0, -1.0, 0.0),
        u_axis: Vec3::new(1.0, 0.0, 0.0),
        v_axis: Vec3::new(0.0, 0.0, 1.0),
        label: "FRONT",
        dir: [0, -1, 0],
        base_tint: Color32::from_rgb(56, 68, 88),
    },
    CubeFace {
        normal: Vec3::new(0.0, 1.0, 0.0),
        u_axis: Vec3::new(-1.0, 0.0, 0.0),
        v_axis: Vec3::new(0.0, 0.0, 1.0),
        label: "BACK",
        dir: [0, 1, 0],
        base_tint: Color32::from_rgb(48, 59, 78),
    },
    CubeFace {
        normal: Vec3::new(1.0, 0.0, 0.0),
        u_axis: Vec3::new(0.0, 1.0, 0.0),
        v_axis: Vec3::new(0.0, 0.0, 1.0),
        label: "RIGHT",
        dir: [1, 0, 0],
        base_tint: Color32::from_rgb(52, 64, 84),
    },
    CubeFace {
        normal: Vec3::new(-1.0, 0.0, 0.0),
        u_axis: Vec3::new(0.0, -1.0, 0.0),
        v_axis: Vec3::new(0.0, 0.0, 1.0),
        label: "LEFT",
        dir: [-1, 0, 0],
        base_tint: Color32::from_rgb(46, 56, 74),
    },
    CubeFace {
        normal: Vec3::new(0.0, 0.0, 1.0),
        u_axis: Vec3::new(1.0, 0.0, 0.0),
        v_axis: Vec3::new(0.0, 1.0, 0.0),
        label: "TOP",
        dir: [0, 0, 1],
        base_tint: Color32::from_rgb(66, 80, 104),
    },
    CubeFace {
        normal: Vec3::new(0.0, 0.0, -1.0),
        u_axis: Vec3::new(1.0, 0.0, 0.0),
        v_axis: Vec3::new(0.0, -1.0, 0.0),
        label: "BOTTOM",
        dir: [0, 0, -1],
        base_tint: Color32::from_rgb(40, 49, 64),
    },
];

/// Draws the interactive 3D ViewCube + compact Home/Fit/Ortho micro-bar in the top-right corner
/// of `viewport_rect`.
pub fn draw_viewcube(
    ctx: &egui::Context,
    viewport_rect: Rect,
    camera: &OrbitCamera,
) -> ViewCubeAction {
    if viewport_rect.width() < 220.0 || viewport_rect.height() < 180.0 {
        return ViewCubeAction::None;
    }

    let margin = 16.0;
    let anchor = Pos2::new(viewport_rect.right() - margin, viewport_rect.top() + margin);

    let mut action = ViewCubeAction::None;

    egui::Area::new(egui::Id::unique("anvil_viewcube_overlay"))
        .order(egui::Order::Foreground)
        .fade_in(false)
        .pivot(Align2::RIGHT_TOP)
        .fixed_pos(anchor)
        .interactable(true)
        .show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.spacing_mut().item_spacing = Vec2::new(4.0, 6.0);

                // 3D Cube interactive canvas
                let (rect, response) =
                    ui.allocate_exact_size(Vec2::splat(CUBE_WIDGET_SIZE), Sense::click_and_drag());
                let center = rect.center();
                let (right, up, back) = camera.basis();
                let project = |p: Vec3| -> Pos2 {
                    Pos2::new(
                        center.x + p.dot(right) * CUBE_HALF_SCALE,
                        center.y - p.dot(up) * CUBE_HALF_SCALE,
                    )
                };

                let hover_pos = response.hover_pos();
                let hovered_zone = hover_pos.and_then(|pos| pick_hot_zone(pos, center, right, up, back));

                let painter = ui.painter_at(rect);

                // Soft circular backdrop ring behind the cube
                painter.circle_filled(
                    center,
                    CUBE_WIDGET_SIZE * 0.48,
                    Color32::from_rgba_unmultiplied(15, 19, 27, 195),
                );
                painter.circle_stroke(
                    center,
                    CUBE_WIDGET_SIZE * 0.48,
                    Stroke::new(1.0, Color32::from_rgba_unmultiplied(74, 90, 118, 160)),
                );

                // Draw X/Y/Z axis triad emanating from (-1, -1, -1) corner behind/around the cube
                draw_cube_axes(&painter, project, back);

                // Sort visible faces back-to-front by view depth
                let mut visible_faces: Vec<(&CubeFace, f32)> = FACES
                    .iter()
                    .filter_map(|face| {
                        let depth = face.normal.dot(back);
                        (depth > 0.02).then_some((face, depth))
                    })
                    .collect();
                visible_faces.sort_by(|a, b| a.1.total_cmp(&b.1));

                for (face, depth) in &visible_faces {
                    let corners = face_corners(face);
                    let pts: Vec<Pos2> = corners.iter().map(|&p| project(p)).collect();
                    let is_face_hovered = hovered_zone.is_some_and(|z| z.dir == face.dir);

                    let shade = 0.72 + 0.28 * depth.clamp(0.0, 1.0);
                    let fill = if is_face_hovered {
                        ACCENT
                    } else {
                        scale_rgb(face.base_tint, shade)
                    };
                    let stroke_color = if is_face_hovered {
                        Color32::WHITE
                    } else {
                        Color32::from_rgb(122, 140, 168)
                    };

                    painter.add(egui::Shape::convex_polygon(
                        pts,
                        fill,
                        Stroke::new(1.1, stroke_color),
                    ));

                    // Draw face label when sufficiently facing the viewer
                    if *depth > 0.22 {
                        let label_pos = project(face.normal);
                        let font_size = if face.label.len() > 5 { 8.0 } else { 9.0 };
                        let text_color = if is_face_hovered {
                            Color32::WHITE
                        } else {
                            TEXT_PRIMARY
                        };
                        painter.text(
                            label_pos,
                            Align2::CENTER_CENTER,
                            face.label,
                            FontId::proportional(font_size),
                            text_color,
                        );
                    }
                }

                // Highlight hovered corner or edge hot-zone cleanly
                if let Some(zone) = hovered_zone {
                    let nz = zone.dir.iter().filter(|&&d| d != 0).count();
                    if nz == 3 {
                        let p = project(Vec3::new(
                            zone.dir[0] as f32,
                            zone.dir[1] as f32,
                            zone.dir[2] as f32,
                        ));
                        painter.circle_filled(p, 5.5, ACCENT_HOVER);
                        painter.circle_stroke(p, 5.5, Stroke::new(1.2, Color32::WHITE));
                    } else if nz == 2 {
                        let (a, b) = edge_endpoints(zone.dir);
                        painter.line_segment(
                            [project(a), project(b)],
                            Stroke::new(4.5, ACCENT_HOVER),
                        );
                    }
                }

                // Handle orbit drag vs click snap
                if response.dragged_by(egui::PointerButton::Primary) {
                    let delta = response.drag_delta();
                    if delta != Vec2::ZERO {
                        action = ViewCubeAction::Orbit {
                            dx: delta.x,
                            dy: delta.y,
                        };
                    }
                } else if response.clicked()
                    && let Some(zone) = hovered_zone
                {
                    let (yaw, pitch) = zone.yaw_pitch();
                    action = ViewCubeAction::Snap {
                        yaw,
                        pitch,
                        label: zone.label(),
                    };
                }

                if let Some(zone) = hovered_zone {
                    response.on_hover_text(format!("View: {} (drag to orbit)", zone.label()));
                } else {
                    response.on_hover_text("Click a face, edge or corner to snap view; drag to orbit");
                }

                // Compact micro-bar directly below the cube: Home | Fit | Ortho
                egui::Frame::NONE
                    .fill(BG_FLOATING)
                    .stroke(Stroke::new(1.0, BORDER_STRONG))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(egui::Margin::symmetric(5, 3))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            if micro_btn(ui, "Iso", false)
                                .on_hover_text("Reset to isometric view")
                                .clicked()
                            {
                                action = ViewCubeAction::Home;
                            }
                            if micro_btn(ui, "Fit", false)
                                .on_hover_text("Frame model in viewport")
                                .clicked()
                            {
                                action = ViewCubeAction::Fit;
                            }
                            let proj = if camera.orthographic { "Ortho" } else { "Persp" };
                            if micro_btn(ui, proj, camera.orthographic)
                                .on_hover_text("Toggle orthographic / perspective projection")
                                .clicked()
                            {
                                action = ViewCubeAction::ToggleOrtho;
                            }
                        });
                    });
            });
        });

    action
}

fn micro_btn(ui: &mut egui::Ui, label: &str, active: bool) -> egui::Response {
    let fill = if active {
        ACCENT
    } else {
        Color32::TRANSPARENT
    };
    let fg = if active { Color32::WHITE } else { TEXT_SECONDARY };
    ui.add(
        egui::Button::new(egui::RichText::new(label).size(10.5).strong().color(fg))
            .fill(fill)
            .stroke(Stroke::NONE)
            .corner_radius(CornerRadius::same(5))
            .min_size(Vec2::new(26.0, 20.0)),
    )
}

fn draw_cube_axes(painter: &egui::Painter, project: impl Fn(Vec3) -> Pos2, back: Vec3) {
    let origin = Vec3::new(-1.12, -1.12, -1.12);
    let len = 1.55;
    let mut axes = [
        (Vec3::X, "X", AXIS_X_COLOR),
        (Vec3::Y, "Y", AXIS_Y_COLOR),
        (Vec3::Z, "Z", AXIS_Z_COLOR),
    ];
    axes.sort_by(|a, b| a.0.dot(back).total_cmp(&b.0.dot(back)));
    let p0 = project(origin);
    for (dir, name, color) in axes {
        let p1 = project(origin + dir * len);
        painter.line_segment([p0, p1], Stroke::new(1.8, color));
        let tip = project(origin + dir * (len + 0.34));
        painter.text(tip, Align2::CENTER_CENTER, name, FontId::proportional(9.5), color);
    }
}

fn face_corners(face: &CubeFace) -> [Vec3; 4] {
    [
        face.normal - face.u_axis - face.v_axis,
        face.normal + face.u_axis - face.v_axis,
        face.normal + face.u_axis + face.v_axis,
        face.normal - face.u_axis + face.v_axis,
    ]
}

fn edge_endpoints(dir: [i8; 3]) -> (Vec3, Vec3) {
    let mut a = [dir[0] as f32, dir[1] as f32, dir[2] as f32];
    let mut b = a;
    for i in 0..3 {
        if dir[i] == 0 {
            a[i] = -0.78;
            b[i] = 0.78;
        }
    }
    (Vec3::from(a), Vec3::from(b))
}

/// Picks the closest visible corner, edge, or face under `pointer` on the projected cube.
fn pick_hot_zone(pointer: Pos2, center: Pos2, right: Vec3, up: Vec3, back: Vec3) -> Option<HotZone> {
    let project = |p: Vec3| -> Pos2 {
        Pos2::new(
            center.x + p.dot(right) * CUBE_HALF_SCALE,
            center.y - p.dot(up) * CUBE_HALF_SCALE,
        )
    };

    // 1. Check the 8 corners (only front-facing ones)
    let mut best_corner: Option<(HotZone, f32, f32)> = None;
    for sx in [-1i8, 1] {
        for sy in [-1i8, 1] {
            for sz in [-1i8, 1] {
                let p = Vec3::new(sx as f32, sy as f32, sz as f32);
                let depth = p.dot(back);
                if depth <= 0.1 {
                    continue;
                }
                let dist = pointer.distance(project(p));
                if dist <= 8.5
                    && best_corner.is_none_or(|(_, best_d, best_depth)| {
                        dist < best_d - 1.0 || ((dist - best_d).abs() <= 1.0 && depth > best_depth)
                    })
                {
                    best_corner = Some((HotZone { dir: [sx, sy, sz] }, dist, depth));
                }
            }
        }
    }
    if let Some((zone, _, _)) = best_corner {
        return Some(zone);
    }

    // 2. Check the 12 edges (only front-facing ones)
    let mut best_edge: Option<(HotZone, f32, f32)> = None;
    for free_axis in 0..3 {
        for s1 in [-1i8, 1] {
            for s2 in [-1i8, 1] {
                let mut dir = [0i8; 3];
                let mut k = 0;
                for (i, d) in dir.iter_mut().enumerate() {
                    if i != free_axis {
                        *d = if k == 0 { s1 } else { s2 };
                        k += 1;
                    }
                }
                let mid = Vec3::new(dir[0] as f32, dir[1] as f32, dir[2] as f32);
                let depth = mid.dot(back);
                if depth <= 0.15 {
                    continue;
                }
                let (a, b) = edge_endpoints(dir);
                let dist = point_to_segment_dist(pointer, project(a), project(b));
                if dist <= 6.0
                    && best_edge.is_none_or(|(_, best_d, best_depth)| {
                        dist < best_d - 0.5 || ((dist - best_d).abs() <= 0.5 && depth > best_depth)
                    })
                {
                    best_edge = Some((HotZone { dir }, dist, depth));
                }
            }
        }
    }
    if let Some((zone, _, _)) = best_edge {
        return Some(zone);
    }

    // 3. Check the 6 faces (nearest visible face first)
    let mut best_face: Option<(HotZone, f32)> = None;
    for face in &FACES {
        let depth = face.normal.dot(back);
        if depth <= 0.05 {
            continue;
        }
        let corners = face_corners(face);
        let poly = [
            project(corners[0]),
            project(corners[1]),
            project(corners[2]),
            project(corners[3]),
        ];
        if point_in_quad(pointer, &poly)
            && best_face.is_none_or(|(_, best_depth)| depth > best_depth)
        {
            best_face = Some((HotZone { dir: face.dir }, depth));
        }
    }
    best_face.map(|(z, _)| z)
}

fn point_to_segment_dist(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let len_sq = ab.length_sq();
    if len_sq < 1e-6 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

fn point_in_quad(p: Pos2, poly: &[Pos2; 4]) -> bool {
    let mut pos = false;
    let mut neg = false;
    for i in 0..4 {
        let a = poly[i];
        let b = poly[(i + 1) % 4];
        let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        if cross > 0.0 {
            pos = true;
        } else if cross < 0.0 {
            neg = true;
        }
    }
    !(pos && neg)
}

fn scale_rgb(c: Color32, factor: f32) -> Color32 {
    Color32::from_rgb(
        (f32::from(c.r()) * factor).clamp(0.0, 255.0) as u8,
        (f32::from(c.g()) * factor).clamp(0.0, 255.0) as u8,
        (f32::from(c.b()) * factor).clamp(0.0, 255.0) as u8,
    )
}

fn wrap_angle(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

fn shortest_angle_delta(from: f32, to: f32) -> f32 {
    wrap_angle(to - from)
}

/// Returns the yaw and pitch of a standard [`ViewPreset`].
pub fn preset_yaw_pitch(preset: ViewPreset) -> (f32, f32) {
    let mut cam = OrbitCamera::default();
    cam.set_view(&preset);
    (cam.yaw, cam.pitch)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_edge_and_corner_hotzones_produce_expected_angles() {
        let front = HotZone { dir: [0, -1, 0] };
        let (yaw, pitch) = front.yaw_pitch();
        assert!((yaw - (-FRAC_PI_2)).abs() < 1e-4 && pitch.abs() < 1e-4);
        assert_eq!(front.label(), "Front");

        let iso = HotZone { dir: [1, -1, 1] };
        let (iyaw, ipitch) = iso.yaw_pitch();
        let (pyaw, ppitch) = preset_yaw_pitch(ViewPreset::Iso);
        assert!((iyaw - pyaw).abs() < 1e-4 && (ipitch - ppitch).abs() < 1e-4);
        assert_eq!(iso.label(), "Iso");

        let edge = HotZone { dir: [1, -1, 0] };
        assert_eq!(edge.label(), "Front-Right");
    }

    #[test]
    fn picking_center_of_visible_face_selects_that_face() {
        let mut cam = OrbitCamera::default();
        cam.set_view(&ViewPreset::Front);
        let (right, up, back) = cam.basis();
        let center = Pos2::new(50.0, 50.0);
        let picked = pick_hot_zone(center, center, right, up, back).unwrap();
        assert_eq!(picked.dir, [0, -1, 0]);
    }

    #[test]
    fn camera_transition_reaches_target_via_shortest_arc() {
        let mut cam = OrbitCamera {
            yaw: PI - 0.1,
            pitch: 0.0,
            ..OrbitCamera::default()
        };
        let mut tr = CameraTransition::to_angles(&cam, -PI + 0.1, 0.5);
        assert!(!tr.step(&mut cam, 0.05));
        assert!(tr.step(&mut cam, 0.25));
        assert!(shortest_angle_delta(cam.yaw, -PI + 0.1).abs() < 1e-4);
        assert!((cam.pitch - 0.5).abs() < 1e-4);
    }
}
