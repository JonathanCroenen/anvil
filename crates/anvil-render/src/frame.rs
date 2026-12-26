//! CPU-side description of one frame: part placement, uniforms, draw order and line art.

use crate::camera::{OrbitCamera, RenderOptions, SceneStage};
use crate::geometry::{EdgeInstance, section_contour, transformed_bounds};
use crate::overlay::{AXIS_COLORS, LineInstance, push_gizmo, push_label};
use anvil_core::{Aabb3, Assembly, OVERHANG_ANGLE_TOLERANCE_DEG, Part, Pose, StressField};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4};
use std::collections::BTreeMap;
use std::ops::Range;

const HIGHLIGHT_COLOR: [f32; 3] = [0.05, 0.55, 0.95];
const PAYLOAD_ALPHA: f32 = 0.45;
/// Feature lines on stress colors, which are never dark.
const STRESS_EDGE_COLOR: [f32; 3] = [0.012, 0.014, 0.02];
/// Smaller views have no room for the orientation gizmo next to the model.
const MIN_GIZMO_VIEW_PX: u32 = 160;

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub(crate) struct FrameUniform {
    view_proj: [[f32; 4]; 4],
    /// Position of the eye with w = 1, or a vector toward the viewer with w = 0 in an orthographic
    /// view.
    eye: [f32; 4],
    cam_right: [f32; 4],
    cam_up: [f32; 4],
    cam_back: [f32; 4],
    /// Width, height and feature line width in pixels.
    viewport: [f32; 4],
    /// Unit normal and offset of the section plane.
    section: [f32; 4],
    /// Hatch spacing and plane tolerance in mm.
    section_params: [f32; 4],
    /// Center on the section plane, and half extent of a square that contains all cuts.
    cut: [f32; 4],
    /// Enabled flag, threshold and tolerance in degrees.
    overhang: [f32; 4],
    /// Z, half extent, center x, center y.
    grid: [f32; 4],
    /// Stage mode (0 = studio grid, 1 = print bed, 2 = tabletop), half_x, half_y, reserved.
    stage: [f32; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub(crate) struct ObjectUniform {
    model: [[f32; 4]; 4],
    /// Linear RGB with straight alpha.
    color: [f32; 4],
    edge_color: [f32; 4],
    /// Highlight amount, hatch slant (+1 or -1), edge width scale, alpha of cut surfaces.
    params: [f32; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Draw {
    /// Index into the assembly's parts, and into [`FrameData::objects`].
    pub part: usize,
    pub translucent: bool,
    pub contour: Range<u32>,
}

/// Everything the GPU needs besides the part meshes. Two equal values over the same meshes give
/// the same image.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct FrameData {
    pub frame: FrameUniform,
    pub objects: Vec<ObjectUniform>,
    /// Opaque parts first, then translucent parts from far to near.
    pub draws: Vec<Draw>,
    pub contours: Vec<EdgeInstance>,
    pub scene_lines: Vec<LineInstance>,
    pub overlay_lines: Vec<LineInstance>,
    pub show_grid: bool,
    pub section: bool,
    /// Whether the section plane is seen from its removed side, from where cuts are visible.
    pub shows_cut: bool,
}

/// World bounds of each part in its initial pose.
pub(crate) fn initial_bounds(assembly: &Assembly) -> Vec<Aabb3> {
    assembly
        .parts
        .iter()
        .map(|p| transformed_bounds(&p.mesh, &p.initial_pose.to_mat4()))
        .collect()
}

/// Distance in mm within which a surface counts as lying in the section plane, for an assembly
/// with the given [`initial_bounds`].
pub(crate) fn section_tolerance(initial: &[Aabb3]) -> f32 {
    (union(initial).diagonal() * 1e-5).max(1e-3)
}

fn union<'a>(bounds: impl IntoIterator<Item = &'a Aabb3>) -> Aabb3 {
    bounds
        .into_iter()
        .fold(Aabb3::empty(), |acc, b| acc.union(b))
}

/// Whether `opts` includes `part`, however transparent it is.
fn is_shown(part: &Part, opts: &RenderOptions) -> bool {
    (opts.show_payloads || !part.is_payload) && !opts.hidden_parts.contains(&part.name)
}

/// Whether anything of `part` can be seen.
pub(crate) fn is_drawn(part: &Part, opts: &RenderOptions) -> bool {
    is_shown(part, opts) && opacity(part, opts) > 0.0
}

/// The finite opacity that `opts` sets for `part`.
fn opacity_override(part: &Part, opts: &RenderOptions) -> Option<f32> {
    let opacity = *opts.part_opacity_overrides.as_ref()?.get(&part.name)?;
    opacity.is_finite().then_some(opacity)
}

/// Alpha that `part` is drawn with. Exactly 1 for opaque parts, and less for all others.
fn opacity(part: &Part, opts: &RenderOptions) -> f32 {
    if let Some(opacity) = opacity_override(part, opts) {
        return if opacity < 0.999 {
            opacity.max(0.0)
        } else {
            1.0
        };
    }
    let own = if part.color[3] < 0.995 {
        part.color[3].max(0.05)
    } else {
        1.0
    };
    if part.is_payload {
        own * PAYLOAD_ALPHA
    } else {
        own
    }
}

/// Stress values to color `part` with, one per triangle of its mesh.
pub(crate) fn part_stress<'a>(part: &Part, opts: &'a RenderOptions) -> Option<&'a [f32]> {
    let severity = opts.stress_heatmap.as_ref()?.get(&part.name)?;
    (severity.len() == part.mesh.indices.len()).then_some(severity)
}

/// Subdivided smooth per-vertex stress display mesh for `part`, if valid.
pub(crate) fn part_stress_field<'a>(part: &Part, opts: &'a RenderOptions) -> Option<&'a StressField> {
    let field = opts.stress_fields.as_ref()?.get(&part.name)?;
    let n = field.positions.len();
    (n > 0 && n.is_multiple_of(3) && field.normals.len() == n && field.severity.len() == n)
        .then_some(field)
}

pub(crate) fn part_has_stress(part: &Part, opts: &RenderOptions) -> bool {
    part_stress_field(part, opts).is_some() || part_stress(part, opts).is_some()
}

fn explode_offsets(parts: &[Part], initial: &[Aabb3], factor: f32) -> Vec<Vec3> {
    if factor <= 0.0 || !factor.is_finite() {
        return vec![Vec3::ZERO; parts.len()];
    }
    let whole = union(initial);
    let center = Vec3::from(whole.center());
    let reach = 0.5 * whole.diagonal();
    parts
        .iter()
        .zip(initial)
        .map(|(part, bounds)| match part.explode_dir {
            Some(dir) => Vec3::from(dir) * reach * factor,
            None if bounds.is_valid() => (Vec3::from(bounds.center()) - center) * factor,
            None => Vec3::ZERO,
        })
        .collect()
}

fn part_transforms_with(
    parts: &[Part],
    initial: &[Aabb3],
    poses: Option<&BTreeMap<String, Pose>>,
    explode_factor: f32,
) -> Vec<Mat4> {
    parts
        .iter()
        .zip(explode_offsets(parts, initial, explode_factor))
        .map(|(part, offset)| {
            let pose = poses
                .and_then(|poses| poses.get(&part.name))
                .unwrap_or(&part.initial_pose);
            Mat4::from_translation(offset) * pose.to_mat4()
        })
        .collect()
}

/// Local-to-world transform of every part as drawn, in part order.
pub fn part_transforms(
    assembly: &Assembly,
    poses: Option<&BTreeMap<String, Pose>>,
    explode_factor: f32,
) -> Vec<Mat4> {
    let initial = if explode_factor > 0.0 {
        initial_bounds(assembly)
    } else {
        vec![Aabb3::empty(); assembly.parts.len()]
    };
    part_transforms_with(&assembly.parts, &initial, poses, explode_factor)
}

/// World bounds of the parts that `opts` shows, with poses and explosion applied. Invalid when
/// nothing is visible.
pub fn visible_bounds(assembly: &Assembly, opts: &RenderOptions) -> Aabb3 {
    let transforms = part_transforms(assembly, opts.pose_overrides.as_ref(), opts.explode_factor);
    let bounds: Vec<Aabb3> = assembly
        .parts
        .iter()
        .zip(&transforms)
        .filter(|(part, _)| is_shown(part, opts))
        .map(|(part, transform)| transformed_bounds(&part.mesh, transform))
        .collect();
    union(&bounds)
}

pub(crate) struct FrameInput<'a> {
    pub assembly: &'a Assembly,
    /// From [`initial_bounds`].
    pub initial: &'a [Aabb3],
    pub camera: &'a OrbitCamera,
    pub opts: &'a RenderOptions,
    pub size: [u32; 2],
    /// Scale of line widths, labels and gizmo.
    pub scale: f32,
    pub label: Option<&'a str>,
}

impl FrameData {
    pub fn build(input: &FrameInput<'_>) -> Self {
        let FrameInput {
            assembly,
            initial,
            camera,
            opts,
            size,
            scale,
            label,
        } = *input;
        let [width, height] = size.map(|v| v as f32);
        let (right, up, back) = camera.basis();
        let eye = camera.eye_position();
        let whole = union(initial);
        let diagonal = whole.diagonal().max(1.0);

        let transforms = part_transforms_with(
            &assembly.parts,
            initial,
            opts.pose_overrides.as_ref(),
            opts.explode_factor,
        );
        let section = opts.section_plane.and_then(|plane| plane.normalized());
        let tolerance = section_tolerance(initial);

        let mut contours = Vec::new();
        let mut draws = Vec::new();
        let mut objects = Vec::with_capacity(assembly.parts.len());
        for (index, (part, transform)) in assembly.parts.iter().zip(&transforms).enumerate() {
            objects.push(object_uniform(part, transform, index, opts));
            if !is_drawn(part, opts) {
                continue;
            }
            let start = contours.len() as u32;
            if let Some((axis, offset)) = section {
                // Just below the plane, so that a face lying exactly in it is still outlined.
                let offset = offset - 2.0 * tolerance;
                section_contour(&part.mesh, transform, axis, offset, &mut contours);
            }
            draws.push(Draw {
                part: index,
                translucent: opacity(part, opts) < 1.0,
                contour: start..contours.len() as u32,
            });
        }
        let centers: Vec<Vec3> = assembly
            .parts
            .iter()
            .zip(&transforms)
            .zip(initial)
            .map(|((part, transform), bounds)| {
                let to_local = part.initial_pose.to_mat4().inverse();
                let local_center = to_local.transform_point3(Vec3::from(bounds.center()));
                transform.transform_point3(local_center)
            })
            .collect();
        let eye_distance = |draw: &Draw| {
            let center = centers[draw.part];
            if camera.orthographic {
                (eye - center).dot(back)
            } else {
                center.distance(eye)
            }
        };
        draws.sort_by(|a, b| {
            a.translucent.cmp(&b.translucent).then_with(|| {
                if a.translucent {
                    eye_distance(b).total_cmp(&eye_distance(a))
                } else {
                    a.part.cmp(&b.part)
                }
            })
        });

        let cut = section.map_or([0.0; 4], |(axis, offset)| {
            cut_square(axis, offset, &centers, initial)
        });
        let (grid, stage, show_stage_plate) = stage_uniforms(assembly, initial, opts, &whole, diagonal);
        let mut scene_lines = Vec::new();
        if opts.show_grid && matches!(opts.stage, SceneStage::StudioGrid) {
            push_origin_axes(&mut scene_lines, diagonal, scale);
        }
        let mut overlay_lines = Vec::new();
        if opts.show_gizmo && size[0].min(size[1]) >= MIN_GIZMO_VIEW_PX {
            push_gizmo(&mut overlay_lines, camera, scale);
        }
        if let Some(label) = label {
            push_label(&mut overlay_lines, label, size, scale);
        }

        let plane = section.map_or([0.0; 4], |(axis, offset)| axis.extend(offset).to_array());
        Self {
            frame: FrameUniform {
                view_proj: camera.view_proj(width / height).to_cols_array_2d(),
                eye: homogeneous_eye(camera).to_array(),
                cam_right: right.extend(0.0).to_array(),
                cam_up: up.extend(0.0).to_array(),
                cam_back: back.extend(0.0).to_array(),
                viewport: [width, height, 1.5 * scale, 0.0],
                section: plane,
                section_params: [(diagonal / 40.0).max(0.4), tolerance, 0.0, 0.0],
                cut,
                overhang: [
                    if opts.overhang_heatmap { 1.0 } else { 0.0 },
                    opts.overhang_angle_deg.clamp(0.0, 89.0),
                    OVERHANG_ANGLE_TOLERANCE_DEG,
                    0.0,
                ],
                grid,
                stage,
            },
            objects,
            draws,
            contours,
            scene_lines,
            overlay_lines,
            show_grid: show_stage_plate,
            section: section.is_some(),
            shows_cut: section.is_some_and(|(axis, offset)| {
                if camera.orthographic {
                    // A plane seen exactly from the side is a line, give or take rounding.
                    back.dot(axis) > 1e-6
                } else {
                    eye.dot(axis) > offset
                }
            }),
        }
    }
}

/// See [`FrameUniform::eye`]. The length of the vector in an orthographic view sets how far lines
/// are lifted off the faces that they lie on.
fn homogeneous_eye(camera: &OrbitCamera) -> Vec4 {
    if !camera.orthographic {
        return camera.eye_position().extend(1.0);
    }
    // Lifts by at least four steps of the 24-bit depth buffer, however far the view is zoomed in.
    const MIN_LIFT: f32 = 4.0 / (1 << 24) as f32 / 0.0012;
    let (near, far) = camera.depth_range();
    (camera.basis().2 * camera.distance.max((far - near) * MIN_LIFT)).extend(0.0)
}

/// Center and half extent of a square in the section plane that contains the intersection of the
/// plane with all parts, given their current `centers`.
fn cut_square(axis: Vec3, offset: f32, centers: &[Vec3], initial: &[Aabb3]) -> [f32; 4] {
    // A sphere around each part holds it in any orientation.
    let mut reach = Aabb3::empty();
    for (&center, bounds) in centers.iter().zip(initial).filter(|(_, b)| b.is_valid()) {
        let radius = Vec3::splat(0.5 * bounds.diagonal());
        reach.expand_point((center - radius).to_array());
        reach.expand_point((center + radius).to_array());
    }
    let center = Vec3::from(reach.center());
    let on_plane = center - axis * (center.dot(axis) - offset);
    on_plane.extend(0.5 * reach.diagonal()).to_array()
}

/// Computes ground plane quad geometry and stage shader parameters.
fn stage_uniforms(
    assembly: &Assembly,
    initial: &[Aabb3],
    opts: &RenderOptions,
    whole: &Aabb3,
    diagonal: f32,
) -> ([f32; 4], [f32; 4], bool) {
    match opts.stage {
        SceneStage::StudioGrid => {
            let lowest = explode_offsets(&assembly.parts, initial, opts.explode_factor)
                .iter()
                .zip(initial)
                .zip(&assembly.parts)
                .filter(|((_, b), part)| b.is_valid() && is_shown(part, opts))
                .map(|((offset, b), _)| b.min[2] + offset.z)
                .fold(0.0, f32::min);
            let center = whole.center();
            let grid = [lowest, (diagonal * 1.6).max(120.0), center[0], center[1]];
            (grid, [0.0, 0.0, 0.0, 0.0], opts.show_grid)
        }
        SceneStage::PrintBed { size_mm } => {
            let hx = (0.5 * size_mm[0]).max(25.0);
            let hy = (0.5 * size_mm[1]).max(25.0);
            let extent = hx.max(hy) * 1.18;
            let grid = [0.0, extent, 0.0, 0.0];
            (grid, [1.0, hx, hy, 0.0], true)
        }
        SceneStage::Tabletop { z_mm } => {
            let center = whole.center();
            let half = (diagonal * 1.65).max(160.0);
            let grid = [z_mm, half * 1.12, center[0], center[1]];
            (grid, [2.0, half, half, 0.0], true)
        }
    }
}

fn push_origin_axes(out: &mut Vec<LineInstance>, diagonal: f32, scale: f32) {
    let length = (diagonal * 0.3).max(10.0);
    for (axis, color) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().zip(AXIS_COLORS) {
        out.push(LineInstance {
            p0: [0.0; 3],
            p1: (axis * length).to_array(),
            color,
            width_px: 2.6 * scale,
        });
    }
}

fn object_uniform(
    part: &Part,
    transform: &Mat4,
    index: usize,
    opts: &RenderOptions,
) -> ObjectUniform {
    let highlighted = opts.highlight_part.as_deref() == Some(part.name.as_str());
    let srgb = Vec3::new(part.color[0], part.color[1], part.color[2]).clamp(Vec3::ZERO, Vec3::ONE);
    let mut color = Vec3::from(srgb.to_array().map(srgb_to_linear));
    if part.is_payload {
        color = color.lerp(Vec3::splat(luminance(color)), 0.35) * 0.7;
    }
    let alpha = opacity(part, opts);
    let (edge_alpha, cut_alpha) = if opacity_override(part, opts).is_some() {
        // Fades more slowly than the surfaces, so that a ghost keeps a readable outline.
        (alpha.sqrt(), alpha.sqrt())
    } else {
        (if part.is_payload { 0.7 } else { 1.0 }, alpha.max(0.75))
    };

    let highlight = Vec3::from(HIGHLIGHT_COLOR.map(srgb_to_linear));
    let edge = if highlighted {
        highlight * 0.6
    } else if part_has_stress(part, opts) {
        Vec3::from(STRESS_EDGE_COLOR)
    } else if luminance(color) > 0.035 {
        color * 0.13
    } else {
        // Dark parts get lighter lines, since dark ones would disappear.
        color + Vec3::splat(0.09)
    };
    let slant = if index.is_multiple_of(2) { 1.0 } else { -1.0 };
    ObjectUniform {
        model: transform.to_cols_array_2d(),
        color: color.extend(alpha).to_array(),
        edge_color: edge.extend(edge_alpha).to_array(),
        params: [
            if highlighted { 1.0 } else { 0.0 },
            slant,
            if highlighted { 1.8 } else { 1.0 },
            cut_alpha,
        ],
    }
}

fn luminance(linear: Vec3) -> f32 {
    linear.dot(Vec3::new(0.2126, 0.7152, 0.0722))
}

fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.040_45 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::SectionPlane;
    use crate::geometry::test_support::*;

    fn stacked() -> Assembly {
        let color = [0.5, 0.5, 0.5, 1.0];
        assembly(vec![
            part("low", box_mesh([0.0; 3], [10.0; 3]), color),
            part(
                "high",
                box_mesh([0.0, 0.0, 10.0], [10.0, 10.0, 20.0]),
                color,
            ),
        ])
    }

    #[test]
    fn parts_without_a_direction_explode_from_the_center() {
        let transforms = part_transforms(&stacked(), None, 1.0);
        let z = |i: usize| transforms[i].transform_point3(Vec3::ZERO).z;
        assert!((z(0) + 5.0).abs() < 1e-4 && (z(1) - 5.0).abs() < 1e-4);
        assert!(
            part_transforms(&stacked(), None, 0.0)
                .iter()
                .all(|t| *t == Mat4::IDENTITY)
        );
    }

    #[test]
    fn explode_direction_and_pose_override_combine() {
        let mut asm = stacked();
        asm.parts[1].explode_dir = Some([1.0, 0.0, 0.0]);
        let poses = BTreeMap::from([(
            "high".to_owned(),
            Pose::from_pos_euler_deg([0.0, 7.0, 0.0], [0.0; 3]),
        )]);
        let moved = part_transforms(&asm, Some(&poses), 0.5)[1].transform_point3(Vec3::ZERO);
        let reach = 0.5 * (10.0_f32 * 10.0 + 10.0 * 10.0 + 20.0 * 20.0).sqrt();
        assert!(moved.distance(Vec3::new(0.5 * reach, 7.0, 0.0)) < 1e-3);
    }

    #[test]
    fn hidden_payloads_do_not_affect_bounds() {
        let mut asm = stacked();
        asm.parts[1].is_payload = true;
        let mut opts = RenderOptions::default();
        assert_eq!(visible_bounds(&asm, &opts).max[2], 20.0);
        opts.show_payloads = false;
        assert_eq!(visible_bounds(&asm, &opts).max[2], 10.0);
    }

    #[test]
    fn translucent_parts_draw_last_from_far_to_near() {
        let mut asm = stacked();
        let mesh = box_mesh([0.0; 3], [5.0; 3]);
        for (name, y) in [("near", -100.0), ("far", 100.0)] {
            let mut payload = part(name, mesh.clone(), [1.0; 4]);
            payload.is_payload = true;
            payload.initial_pose.position = [0.0, y, 0.0];
            asm.parts.insert(0, payload);
        }
        let camera = OrbitCamera::from_eye_target(Vec3::new(0.0, -500.0, 0.0), Vec3::ZERO);
        let data = build(&asm, &camera, &RenderOptions::default());
        let order: Vec<&str> = data
            .draws
            .iter()
            .map(|d| asm.parts[d.part].name.as_str())
            .collect();
        assert_eq!(order, ["low", "high", "far", "near"]);
    }

    fn build(assembly: &Assembly, camera: &OrbitCamera, opts: &RenderOptions) -> FrameData {
        FrameData::build(&FrameInput {
            assembly,
            initial: &initial_bounds(assembly),
            camera,
            opts,
            size: [100, 100],
            scale: 1.0,
            label: None,
        })
    }

    #[test]
    fn orthographic_draw_order_follows_depth_along_the_view() {
        let mesh = box_mesh([0.0; 3], [5.0; 3]);
        // Seen from the front, the nearer part is so far to the side that it is further from the
        // eye itself.
        let parts = [("near", [1000.0, -100.0, 0.0]), ("far", [0.0, 100.0, 0.0])];
        let asm = assembly(
            parts
                .map(|(name, position)| {
                    let mut part = part(name, mesh.clone(), [1.0, 1.0, 1.0, 0.5]);
                    part.initial_pose.position = position;
                    part
                })
                .to_vec(),
        );
        let mut camera = OrbitCamera::from_eye_target(Vec3::new(0.0, -500.0, 0.0), Vec3::ZERO);
        let first = |camera: &OrbitCamera| {
            let data = build(&asm, camera, &RenderOptions::default());
            asm.parts[data.draws[0].part].name.clone()
        };
        assert_eq!(first(&camera), "near");
        camera.orthographic = true;
        assert_eq!(first(&camera), "far");
    }

    #[test]
    fn orthographic_cuts_show_by_view_direction() {
        let shows_cut = |eye: Vec3, axis: [f32; 3], orthographic| {
            let camera = OrbitCamera {
                orthographic,
                ..OrbitCamera::from_eye_target(eye, Vec3::splat(5.0))
            };
            let opts = RenderOptions {
                section_plane: Some(SectionPlane::new(axis, 10.0)),
                ..RenderOptions::default()
            };
            build(&stacked(), &camera, &opts).shows_cut
        };
        let up = [0.0, 0.0, 1.0];
        for orthographic in [false, true] {
            assert!(shows_cut(Vec3::new(5.0, 5.0, 50.0), up, orthographic));
            assert!(!shows_cut(Vec3::new(5.0, 5.0, -50.0), up, orthographic));
        }
        // Looking down from just below the plane, which an orthographic view still shows.
        let below = Vec3::new(5.0, 5.0, 8.0);
        assert!(!shows_cut(below, up, false));
        assert!(shows_cut(below, up, true));
        // Seen from the side, whichever way the rounding of the angles goes.
        for eye in [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y].map(|v| Vec3::splat(5.0) + v * 50.0) {
            assert!(!shows_cut(eye, up, true) && !shows_cut(eye, [0.0, 0.0, -1.0], true));
        }
        let left = Vec3::new(-50.0, 5.0, 5.0);
        assert!(!shows_cut(left, [0.0, 1.0, 0.0], true));
        assert!(!shows_cut(left, [0.0, -1.0, 0.0], true));
    }

    #[test]
    fn hidden_parts_leave_the_frame_but_not_the_layout() {
        let mut asm = stacked();
        asm.parts[0].initial_pose.position = [0.0, 0.0, -5.0];
        let mut opts = RenderOptions {
            explode_factor: 1.0,
            ..RenderOptions::default()
        };
        let camera = OrbitCamera::default();
        let all = build(&asm, &camera, &opts);
        assert!(all.frame.grid[0] < -5.0);

        opts.hidden_parts.insert("low".to_owned());
        let rest = build(&asm, &camera, &opts);
        assert_eq!(rest.draws.len(), 1);
        assert_eq!(rest.draws[0].part, 1);
        assert_eq!(rest.objects, all.objects, "the other part does not move");
        assert_eq!(rest.frame.grid[0], 0.0);
        let transform = part_transforms(&asm, None, 1.0)[1];
        let expected = transformed_bounds(&asm.parts[1].mesh, &transform);
        let bounds = visible_bounds(&asm, &opts);
        assert_eq!((bounds.min, bounds.max), (expected.min, expected.max));

        opts.hidden_parts.insert("high".to_owned());
        assert!(build(&asm, &camera, &opts).draws.is_empty());
        assert!(!visible_bounds(&asm, &opts).is_valid());
    }

    #[test]
    fn opacity_overrides_choose_the_pass() {
        let mut asm = stacked();
        asm.parts[1].is_payload = true;
        // Whether each part is translucent, with its alpha, by part name.
        let drawn = |low: f32, high: f32| {
            let overrides = [("low".to_owned(), low), ("high".to_owned(), high)];
            let opts = RenderOptions {
                part_opacity_overrides: Some(overrides.into()),
                ..RenderOptions::default()
            };
            assert_eq!(visible_bounds(&asm, &opts).max[2], 20.0);
            let data = build(&asm, &OrbitCamera::default(), &opts);
            let describe = |draw: &Draw| {
                let name = asm.parts[draw.part].name.clone();
                (name, draw.translucent, data.objects[draw.part].color[3])
            };
            data.draws.iter().map(describe).collect::<Vec<_>>()
        };
        let low = |translucent, alpha| ("low".to_owned(), translucent, alpha);
        let high = |translucent, alpha| ("high".to_owned(), translucent, alpha);
        assert_eq!(drawn(0.25, 1.0), [high(false, 1.0), low(true, 0.25)]);
        assert_eq!(drawn(0.9995, 0.998), [low(false, 1.0), high(true, 0.998)]);
        assert_eq!(drawn(7.0, 0.0), [low(false, 1.0)]);
        assert_eq!(drawn(-1.0, 0.5), [high(true, 0.5)]);
        let ignored = drawn(f32::NAN, f32::INFINITY);
        assert_eq!(ignored, [low(false, 1.0), high(true, PAYLOAD_ALPHA)]);
    }
}
