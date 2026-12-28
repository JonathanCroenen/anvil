//! Turns tool arguments into rendered PNG images. Everything here blocks on the GPU.

use crate::requests::{
    AnalyzeStressRequest, CustomCamera, GetBuildGuideRequest, RenderViewsRequest,
    RunSimulationRequest,
};
use crate::sheet::{Frame, Grid, Image, STRESS_LEGEND_HEIGHT, append_stress_colorbar, stitch};
use anvil_core::ipc::BridgeViewSync;
use anvil_core::{
    Aabb3, Assembly, AssemblyStep, BuildStepFrame, DEFAULT_PRINT_SPACING_MM, PhysicsSceneDef, Pose,
    SimKeyframe, StepCameraView, StressAnalysis, StressReport,
};
use anvil_render::{OffscreenRenderer, OrbitCamera, RenderOptions, ViewPreset, visible_bounds};
use anyhow::{Context, Result, bail, ensure};
use glam::{Mat4, Vec3};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::RangeInclusive;
use std::path::{Path, PathBuf};

const DEFAULT_WIDTH: u32 = 1024;
const IMAGE_SIZE_RANGE: RangeInclusive<u32> = 64..=4096;
const DEFAULT_KEYFRAMES: usize = 4;
const KEYFRAME_RANGE: RangeInclusive<usize> = 1..=8;
/// Keyframes share one camera while the parts stay within this many times their initial extent.
const MAX_SHARED_CAMERA_GROWTH: f32 = 5.0;
/// Elevation of the heatmap camera, below the horizon because overhangs face down.
const HEATMAP_PITCH: f32 = -0.45;
/// Steepest pitch of a view given by angles. An eye exactly above or below its target would not
/// tell the yaw.
const MAX_VIEW_PITCH_DEG: f32 = 89.95;

const MARKER_OUTLINE: [u8; 3] = [15, 23, 42];
const LOAD_COLOR: [u8; 3] = [239, 68, 68];
const SUPPORT_COLOR: [u8; 3] = [34, 197, 94];
const SUPPORT_CORE: [u8; 3] = [255; 3];
const CRITICAL_COLOR: [u8; 3] = [245, 158, 11];
const GUIDE_COLOR: [u8; 3] = [56, 189, 248];
/// Parts count as seated from this step progress on, and get no guides.
const SEATED_PROGRESS: f32 = 0.99;

/// A finished PNG and the views it shows, in reading order.
pub struct RenderedImage {
    pub views: Vec<&'static str>,
    pub size: [u32; 2],
    pub png: Vec<u8>,
    pub saved_to: Option<PathBuf>,
}

/// Tracks which optional fields were explicitly specified on a [`RenderViewsRequest`] so Follow
/// mode only overwrites those fields in the live GUI window.
#[derive(Default)]
struct ViewSyncMask {
    orthographic: bool,
    section_plane: bool,
    explode_factor: bool,
    show_grid: bool,
    show_payloads: bool,
    overhang_heatmap: bool,
    overhang_angle_deg: bool,
    hidden_parts: bool,
    part_opacity: bool,
    highlight_part: bool,
}

/// Validated form of a [`RenderViewsRequest`].
pub struct ViewPlan {
    views: Vec<ViewPreset>,
    as_sheet: bool,
    options: RenderOptions,
    save_to: Option<PathBuf>,
    sync_mask: ViewSyncMask,
}

impl ViewPlan {
    pub fn new(request: RenderViewsRequest) -> Result<Self> {
        let mut views = Vec::new();
        for name in request.views.iter().flatten() {
            let view = name.parse()?;
            if !views.contains(&view) {
                views.push(view);
            }
        }
        if let Some(camera) = request.custom_camera {
            views.push(custom_view(camera)?);
        }
        if views.is_empty() {
            views.extend(ViewPreset::CONTACT_SHEET);
        }
        Self::with_views(request, views)
    }

    /// Plan for a preview of `scene`, as `assembly` declares it. The scene decides on the view and
    /// the grid where the request does not.
    pub fn for_scene(
        request: RenderViewsRequest,
        assembly: &Assembly,
        scene: &PhysicsSceneDef,
    ) -> Result<Self> {
        let request = RenderViewsRequest {
            show_grid: request.show_grid.or(Some(scene.ground_plane)),
            ..request
        };
        let view = match &scene.view {
            Some(view) if request.views.is_none() && request.custom_camera.is_none() => view,
            _ => return Self::new(request),
        };
        // What the view has to frame depends on the options.
        let mut plan = Self::with_views(request, vec![ViewPreset::default()])?;
        plan.validate_parts(assembly)?;
        let options = &plan.options;
        let view = resolve_step_camera_view(
            view,
            &visible_bounds(assembly, options),
            options.width as f32 / options.height as f32,
            options.orthographic,
        )
        .with_context(|| format!("cannot use the view of scene '{}'", scene.name))?;
        plan.views = vec![view];
        Ok(plan)
    }

    /// Ensures every part named in `hidden_parts`, `part_opacity`, or `highlight_part` exists in
    /// `assembly`.
    pub fn validate_parts(&self, assembly: &Assembly) -> Result<()> {
        let check = |field: &str, name: &str| -> Result<()> {
            if assembly.part_by_name(name).is_some() {
                return Ok(());
            }
            let known: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
            bail!("{field} names unknown part '{name}' (parts: {known:?})");
        };
        for name in &self.options.hidden_parts {
            check("hidden_parts", name)?;
        }
        if let Some(opacities) = &self.options.part_opacity_overrides {
            for name in opacities.keys() {
                check("part_opacity", name)?;
            }
        }
        if let Some(name) = &self.options.highlight_part {
            check("highlight_part", name)?;
        }
        Ok(())
    }

    /// Plan that shows `views` with the other settings of `request`.
    fn with_views(request: RenderViewsRequest, views: Vec<ViewPreset>) -> Result<Self> {
        let sync_mask = ViewSyncMask {
            orthographic: request.orthographic.is_some(),
            section_plane: request.section_plane.is_some(),
            explode_factor: request.explode_factor.is_some(),
            show_grid: request.show_grid.is_some(),
            show_payloads: request.show_payloads.is_some(),
            overhang_heatmap: request.overhang_heatmap.is_some(),
            overhang_angle_deg: request.overhang_angle_deg.is_some(),
            hidden_parts: request.hidden_parts.is_some(),
            part_opacity: request.part_opacity.is_some(),
            highlight_part: request.highlight_part.is_some(),
        };
        let as_sheet = views.len() > 1 && request.contact_sheet.unwrap_or(true);
        let grid = Grid::for_count(if as_sheet { views.len() } else { 1 });
        let [width, height] = image_size(request.width, request.height, grid)?;
        let defaults = RenderOptions::default();
        let hidden_parts: BTreeSet<String> = request
            .hidden_parts
            .unwrap_or_default()
            .into_iter()
            .collect();
        let part_opacity_overrides = match request.part_opacity {
            Some(map) if !map.is_empty() => {
                for (name, &alpha) in &map {
                    ensure!(
                        alpha.is_finite() && (0.0..=1.0).contains(&alpha),
                        "part_opacity for '{name}' must be a finite number from 0 to 1, got {alpha}"
                    );
                }
                Some(map)
            }
            _ => None,
        };
        let options = RenderOptions {
            width,
            height,
            orthographic: request.orthographic.unwrap_or(false),
            section_plane: request.section_plane,
            explode_factor: non_negative("explode_factor", request.explode_factor.unwrap_or(0.0))?,
            show_grid: request.show_grid.unwrap_or(defaults.show_grid),
            show_payloads: request.show_payloads.unwrap_or(defaults.show_payloads),
            overhang_heatmap: request.overhang_heatmap.unwrap_or(false),
            overhang_angle_deg: overhang_angle(request.overhang_angle_deg)?,
            highlight_part: request.highlight_part,
            hidden_parts,
            part_opacity_overrides,
            ..defaults
        };
        let save_to = request.save_to_path.as_deref().map(png_path).transpose()?;
        Ok(Self {
            views,
            as_sheet,
            options,
            save_to,
            sync_mask,
        })
    }

    /// Builds a compact [`BridgeViewSync`] so a GUI window with Follow enabled mirrors this view
    /// without clobbering user view toggles that were not explicitly requested.
    pub fn bridge_view_sync(&self, expected_design_hash: Option<String>) -> BridgeViewSync {
        let primary_view = self
            .views
            .iter()
            .find(|v| matches!(v, ViewPreset::Custom { .. }))
            .or_else(|| self.views.first())
            .map(|v| match *v {
                ViewPreset::Custom { eye, target } => StepCameraView::LookAt { eye, target },
                preset => StepCameraView::Preset {
                    name: preset.name().to_owned(),
                },
            });
        let (section_enabled, section_axis, section_offset, section_flip) =
            if self.sync_mask.section_plane {
                match self.options.section_plane {
                    Some(plane) => {
                        let [ax, ay, az] = plane.axis;
                        let (axis_name, sign) = if ax.abs() >= ay.abs() && ax.abs() >= az.abs() {
                            ("x", ax.signum())
                        } else if ay.abs() >= az.abs() {
                            ("y", ay.signum())
                        } else {
                            ("z", az.signum())
                        };
                        let flip = sign < 0.0;
                        let offset = if flip { -plane.offset_mm } else { plane.offset_mm };
                        (
                            Some(true),
                            Some(axis_name.to_owned()),
                            Some(offset),
                            Some(flip),
                        )
                    }
                    None => (Some(false), None, None, None),
                }
            } else {
                (None, None, None, None)
            };
        BridgeViewSync {
            mode: Some(
                if self.options.overhang_heatmap {
                    "print"
                } else {
                    "cad"
                }
                .to_owned(),
            ),
            view: primary_view,
            orthographic: self.sync_mask.orthographic.then_some(self.options.orthographic),
            section_enabled,
            section_axis,
            section_offset,
            section_flip,
            explode_factor: self
                .sync_mask
                .explode_factor
                .then_some(self.options.explode_factor),
            show_grid: self.sync_mask.show_grid.then_some(self.options.show_grid),
            show_payloads: self
                .sync_mask
                .show_payloads
                .then_some(self.options.show_payloads),
            overhang_heatmap: self
                .sync_mask
                .overhang_heatmap
                .then_some(self.options.overhang_heatmap),
            overhang_angle_deg: self
                .sync_mask
                .overhang_angle_deg
                .then_some(self.options.overhang_angle_deg),
            auto_orient: None,
            hidden_parts: self
                .sync_mask
                .hidden_parts
                .then(|| self.options.hidden_parts.iter().cloned().collect()),
            part_opacity: self.sync_mask.part_opacity.then(|| {
                self.options
                    .part_opacity_overrides
                    .clone()
                    .unwrap_or_default()
            }),
            highlight_part: self
                .sync_mask
                .highlight_part
                .then(|| self.options.highlight_part.clone()),
            build_step: None,
            expected_design_hash,
        }
    }

    pub fn render(
        &self,
        renderer: &OffscreenRenderer,
        assembly: &Assembly,
    ) -> Result<Vec<RenderedImage>> {
        let size = [self.options.width, self.options.height];
        if self.as_sheet {
            let png = renderer.render_contact_sheet(assembly, &self.views, &self.options)?;
            return Ok(vec![RenderedImage {
                views: self.views.iter().map(ViewPreset::name).collect(),
                size,
                saved_to: self.save(None, &png)?,
                png,
            }]);
        }
        let render = |view: &ViewPreset| {
            let options = RenderOptions {
                view: *view,
                ..self.options.clone()
            };
            let png = renderer.render_png(assembly, &options)?;
            let suffix = (self.views.len() > 1).then(|| view.name());
            Ok(RenderedImage {
                views: vec![view.name()],
                size,
                saved_to: self.save(suffix, &png)?,
                png,
            })
        };
        self.views.iter().map(render).collect()
    }

    /// Writes an image to the requested path, with `suffix` added to the file name.
    fn save(&self, suffix: Option<&str>, png: &[u8]) -> Result<Option<PathBuf>> {
        let Some(path) = &self.save_to else {
            return Ok(None);
        };
        let path = match suffix {
            Some(suffix) => {
                let stem = path.file_stem().unwrap_or_default().to_string_lossy();
                path.with_file_name(format!("{stem}_{suffix}.png"))
            }
            None => path.clone(),
        };
        ensure!(
            !path.is_dir(),
            "output path is an existing directory: {}",
            path.display()
        );
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .with_context(|| format!("could not create {}", parent.display()))?;
        }
        std::fs::write(&path, png)
            .with_context(|| format!("could not write {}", path.display()))?;
        Ok(Some(path))
    }
}

/// `assembly` with the parts named in `poses` designed there instead.
///
/// The renderer judges overhangs in the designed pose, so a print orientation has to be part of the
/// design for its heatmap to be right.
pub fn posed(assembly: &Assembly, poses: &BTreeMap<String, Pose>) -> Assembly {
    let mut posed = assembly.clone();
    for part in &mut posed.parts {
        if let Some(pose) = poses.get(&part.name) {
            part.initial_pose = *pose;
        }
    }
    posed
}

/// Overhangs of the printed parts from diagonally below and from straight below, with the parts at
/// `print_poses`.
///
/// In [`anvil_core::PrintMode::Separate`], a multi-part assembly without `print_poses` is laid out
/// flat on `Z = 0` spaced apart so lower parts do not hide upper parts' undersides. In
/// [`anvil_core::PrintMode::InPlace`], assembled poses are kept relative to a single shared build
/// plate at `Z = 0` so suspended captive parts show overhangs accurately.
pub fn overhang_heatmap(
    renderer: &OffscreenRenderer,
    assembly: &Assembly,
    overhang_angle_deg: f32,
    print_poses: Option<&BTreeMap<String, Pose>>,
    print_mode: anvil_core::PrintMode,
    bed_xy_mm: [f32; 2],
) -> Result<Vec<u8>> {
    let grid = Grid::for_count(2);
    let in_place = print_poses.is_none() && print_mode == anvil_core::PrintMode::InPlace;
    let assembly = &match print_poses {
        Some(poses) => posed(assembly, poses),
        None if in_place => {
            let bounds = assembly
                .printable_parts()
                .fold(anvil_core::Aabb3::empty(), |acc, part| {
                    acc.union(&part.mesh.transformed(part.initial_pose.to_mat4()).bounds())
                });
            let shift_z = if bounds.is_valid() { -bounds.min[2] } else { 0.0 };
            let shifted: BTreeMap<String, Pose> = assembly
                .printable_parts()
                .map(|part| {
                    let mut pose = part.initial_pose;
                    pose.position[2] += shift_z;
                    (part.name.clone(), pose)
                })
                .collect();
            posed(assembly, &shifted)
        }
        None if assembly.printable_parts().count() > 1 => posed(
            assembly,
            &anvil_core::compute_flat_pack_poses(assembly, false, DEFAULT_PRINT_SPACING_MM),
        ),
        None => assembly.clone(),
    };
    let options = RenderOptions {
        width: DEFAULT_WIDTH,
        height: grid.default_height(DEFAULT_WIDTH),
        overhang_heatmap: true,
        overhang_angle_deg,
        show_payloads: false,
        show_grid: false,
        stage: if in_place {
            anvil_render::SceneStage::PrintBed { size_mm: bed_xy_mm }
        } else {
            anvil_render::SceneStage::StudioGrid
        },
        ..RenderOptions::default()
    };
    let [width, height] = grid.cell_size([options.width, options.height]);
    let mut camera = OrbitCamera {
        pitch: HEATMAP_PITCH,
        ..OrbitCamera::default()
    };
    let bounds = visible_bounds(assembly, &options);
    camera.fit_bounds_to_aspect(&bounds, width as f32 / height as f32);
    let views = [
        (fixed_view(&camera), "UNDERSIDE"),
        (ViewPreset::Bottom, "BOTTOM"),
    ];
    renderer.render_labeled_contact_sheet(assembly, &views, &options)
}

/// Validated rendering plan for [`AnalyzeStressRequest`].
pub struct StressHeatmapPlan {
    primary: ViewPreset,
    secondary: ViewPreset,
    orthographic: bool,
    size: [u32; 2],
    save_to: Option<PathBuf>,
}

impl StressHeatmapPlan {
    pub fn new(request: &AnalyzeStressRequest) -> Result<Self> {
        let primary: ViewPreset = request.view.as_deref().unwrap_or("iso").parse()?;
        let secondary = if primary == ViewPreset::Right {
            ViewPreset::Front
        } else {
            ViewPreset::Right
        };
        let grid = Grid::for_count(2);
        let size = image_size(request.width, request.height, grid)?;
        let save_to = request.save_to_path.as_deref().map(png_path).transpose()?;
        Ok(Self {
            primary,
            secondary,
            orthographic: request.orthographic.unwrap_or(false),
            size,
            save_to,
        })
    }

    /// Renders the severity on the analyzed part with markers for the load, the support and the most
    /// stressed point.
    pub fn render(
        &self,
        renderer: &OffscreenRenderer,
        assembly: &Assembly,
        analysis: &StressAnalysis,
        ghost_parts: &[String],
        hide_parts: &[String],
    ) -> Result<RenderedImage> {
        let report = &analysis.report;
        let part_name = report.part.as_str();
        let is_payload = |name: &str| {
            assembly
                .part_by_name(name)
                .is_some_and(|part| part.is_payload)
        };
        let show_payloads =
            is_payload(part_name) || ghost_parts.iter().any(|name| is_payload(name));
        let auto_ghost = ghost_parts.is_empty();
        let mut hidden_parts = BTreeSet::new();
        let mut opacities = BTreeMap::new();
        for part in &assembly.parts {
            if part.name == part_name {
                opacities.insert(part.name.clone(), 1.0);
            } else if hide_parts.iter().any(|name| name == &part.name) {
                hidden_parts.insert(part.name.clone());
                opacities.insert(part.name.clone(), 0.0);
            } else if ghost_parts.iter().any(|name| name == &part.name) {
                opacities.insert(part.name.clone(), 0.16);
            } else if auto_ghost {
                opacities.insert(part.name.clone(), 0.18);
            } else {
                opacities.insert(part.name.clone(), 1.0);
            }
        }
        let legend_height = STRESS_LEGEND_HEIGHT.min(self.size[1].saturating_sub(32));
        let sheet_size = [self.size[0], self.size[1] - legend_height];
        let field = analysis.stress_field.clone();
        let options = RenderOptions {
            orthographic: self.orthographic,
            show_payloads,
            hidden_parts,
            part_opacity_overrides: Some(opacities),
            stress_heatmap: Some(BTreeMap::from([(
                part_name.to_string(),
                analysis.severity_per_triangle.clone(),
            )])),
            stress_fields: field.map(|field| BTreeMap::from([(part_name.to_string(), field)])),
            ..RenderOptions::default()
        };
        let bounds = visible_bounds(assembly, &options);

        let views = [self.primary, self.secondary];
        let grid = Grid::for_count(views.len());
        let mut frames = Vec::with_capacity(views.len());
        for (i, view) in views.iter().enumerate() {
            let (_, [width, height]) = grid.cell_rect(sheet_size, i as u32)?;
            let aspect = width as f32 / height as f32;
            let camera = stress_camera(view, &bounds, aspect, self.orthographic, report);
            let options = RenderOptions {
                width,
                height,
                ..options.clone()
            };
            let (mut image, view_proj) = render_cell(renderer, assembly, &camera, options)?;
            draw_stress_markers(&mut image, &view_proj, &camera, report);
            frames.push(Frame {
                label: view.name().to_ascii_uppercase(),
                image,
            });
        }
        let views_image = stitch(frames, grid, sheet_size)?;
        let png = append_stress_colorbar(&views_image, legend_height)?.to_png()?;
        let saved_to = write_png(self.save_to.as_deref(), &png)?;
        Ok(RenderedImage {
            views: views.iter().map(ViewPreset::name).collect(),
            size: self.size,
            png,
            saved_to,
        })
    }
}

/// Camera for `view` that frames `bounds` together with the markers of `report`.
fn stress_camera(
    view: &ViewPreset,
    bounds: &Aabb3,
    aspect: f32,
    orthographic: bool,
    report: &StressReport,
) -> OrbitCamera {
    let framed = |points: &[[f32; 3]]| {
        let bounds = points.iter().fold(*bounds, |all, &point| {
            all.union(&Aabb3 {
                min: point,
                max: point,
            })
        });
        OrbitCamera::from_preset_ortho(view, &bounds, aspect, orthographic)
    };
    let mut points = vec![
        report.load_point_mm,
        report.support_point_mm,
        report.critical_point_mm,
    ];
    points.push(force_arrow_tail(&framed(&points), report).to_array());
    framed(&points)
}

/// World point where the arrow that ends at the load point starts. Its length follows the zoom.
fn force_arrow_tail(camera: &OrbitCamera, report: &StressReport) -> Vec3 {
    let length = (camera.distance * 0.14).clamp(12.0, 55.0);
    let dir = Vec3::from(report.force_n).normalize_or_zero();
    Vec3::from(report.load_point_mm) - dir * length
}

/// Marks where the force acts (red arrow), where the part is held (green pin) and where the stress
/// peaks (amber ring).
fn draw_stress_markers(
    image: &mut Image,
    view_proj: &Mat4,
    camera: &OrbitCamera,
    report: &StressReport,
) {
    let scale = marker_scale(image);
    let project = |image: &Image, point: Vec3| image.project(view_proj, point);

    if let Some(point) = project(image, report.critical_point_mm.into()) {
        image.draw_ring(point, 10.0 * scale, 5.0 * scale, MARKER_OUTLINE);
        image.draw_ring(point, 10.0 * scale, 2.5 * scale, CRITICAL_COLOR);
    }
    if let Some(point) = project(image, report.support_point_mm.into()) {
        image.draw_disc(point, 7.0 * scale, MARKER_OUTLINE);
        image.draw_disc(point, 5.5 * scale, SUPPORT_COLOR);
        image.draw_disc(point, 2.0 * scale, SUPPORT_CORE);
    }
    let Some(tip) = project(image, report.load_point_mm.into()) else {
        return;
    };
    let shaft = project(image, force_arrow_tail(camera, report)).map(|tail| tip - tail);
    let head = 13.0 * scale;
    match shaft {
        Some(shaft) if shaft.length() > head => {
            let dir = shaft.normalize();
            // The shaft ends inside the head so that the tip stays sharp.
            let line = [tip - shaft, tip - dir * (0.8 * head)];
            image.draw_line(line, 6.0 * scale, MARKER_OUTLINE);
            image.draw_arrowhead(tip, dir, head, 1.5 * scale, MARKER_OUTLINE);
            image.draw_line(line, 3.0 * scale, LOAD_COLOR);
            image.draw_arrowhead(tip, dir, head, 0.0, LOAD_COLOR);
        }
        // Seen along the force, the arrow is only a dot.
        _ => {
            image.draw_disc(tip, 6.0 * scale, MARKER_OUTLINE);
            image.draw_disc(tip, 4.5 * scale, LOAD_COLOR);
        }
    }
}

/// Draws the paths that the parts of `frame` still have to travel, with a dot where each ends.
fn draw_step_guides(image: &mut Image, view_proj: &Mat4, frame: &BuildStepFrame) {
    let scale = marker_scale(image);
    for guide in &frame.guides {
        let ends = guide.map(Vec3::from);
        if let Some(line) = image.project_segment(view_proj, ends) {
            let dashes = [7.0 * scale, 4.0 * scale];
            image.draw_dashed_line(line, 2.5 * scale, dashes, GUIDE_COLOR);
        }
        if let Some(seat) = image.project(view_proj, ends[1]) {
            image.draw_disc(seat, 4.0 * scale, GUIDE_COLOR);
        }
    }
}

/// Size of drawn markers relative to that in a cell about 360 pixels high.
fn marker_scale(image: &Image) -> f32 {
    let [width, height] = image.size();
    (width.min(height) as f32 / 360.0).clamp(0.6, 4.0)
}

/// Renders the scene through `camera` at the size in `options`. Also returns the matrix that maps
/// world points to where they appear in the image.
fn render_cell(
    renderer: &OffscreenRenderer,
    assembly: &Assembly,
    camera: &OrbitCamera,
    options: RenderOptions,
) -> Result<(Image, Mat4)> {
    let options = RenderOptions {
        view: fixed_view(camera),
        orthographic: camera.orthographic,
        ..options
    };
    let png = renderer.render_png(assembly, &options)?;
    // Straight up or down, a fixed view has a yaw of its own, so the matrix comes from the camera
    // that the renderer derives from it. The bounds do not matter for such a view.
    let aspect = options.width as f32 / options.height as f32;
    let bounds = Aabb3::empty();
    let seen = OrbitCamera::from_preset_ortho(&options.view, &bounds, aspect, camera.orthographic);
    Ok((Image::from_png(&png)?, seen.view_proj(aspect)))
}

/// Validated rendering plan for [`GetBuildGuideRequest`].
pub struct BuildStepsPlan {
    view: ViewPreset,
    orthographic: bool,
    width: Option<u32>,
    height: Option<u32>,
    /// How far each step has progressed, from the start of its motion at 0 to its end at 1.
    pub step_progress: f32,
    /// Optional 0-based step indices chosen by the caller (in caller order).
    selected_steps: Option<Vec<usize>>,
    save_to: Option<PathBuf>,
}

/// Validates a caller's 1-based `steps` selection (1..=8 unique positive step numbers) and returns
/// the corresponding 0-based indices in caller order.
pub fn validate_step_selection(steps: &[usize]) -> Result<Vec<usize>> {
    ensure!(
        !steps.is_empty(),
        "steps must list at least 1 step number (or omit steps to spread up to {})",
        KEYFRAME_RANGE.end()
    );
    ensure!(
        steps.len() <= *KEYFRAME_RANGE.end(),
        "steps may list at most {} step numbers per sheet, got {}",
        KEYFRAME_RANGE.end(),
        steps.len()
    );
    let mut seen = std::collections::HashSet::with_capacity(steps.len());
    let mut indices = Vec::with_capacity(steps.len());
    for &step in steps {
        ensure!(
            step >= 1,
            "step numbers in `steps` are 1-based (must be >= 1), got {step}"
        );
        ensure!(
            seen.insert(step),
            "step number {step} is listed more than once in `steps`"
        );
        indices.push(step - 1);
    }
    Ok(indices)
}

pub struct BuildStepsSheet {
    pub png: Vec<u8>,
    pub size: [u32; 2],
    /// 1-based step numbers shown in reading order.
    pub steps_shown: Vec<usize>,
    pub saved_to: Option<PathBuf>,
}

impl BuildStepsPlan {
    pub fn new(
        request: &GetBuildGuideRequest,
        selected_steps: Option<Vec<usize>>,
    ) -> Result<Self> {
        let view: ViewPreset = request.view.as_deref().unwrap_or("iso").parse()?;
        // Validate explicit dimensions up front against a single-cell grid.
        image_size(request.width, request.height, Grid::for_count(1))?;
        let save_to = request.save_image_to.as_deref().map(png_path).transpose()?;
        Ok(Self {
            view,
            orthographic: request.orthographic.unwrap_or(false),
            width: request.width,
            height: request.height,
            step_progress: step_progress(request.step_progress)?,
            selected_steps,
            save_to,
        })
    }

    /// Renders up to 8 assembly steps into a labeled contact sheet with steady camera framing.
    pub fn render(
        &self,
        renderer: &OffscreenRenderer,
        assembly: &Assembly,
        steps: &[AssemblyStep],
    ) -> Result<BuildStepsSheet> {
        let chosen_indices = match &self.selected_steps {
            Some(indices) => indices.clone(),
            None => spread(steps.len(), steps.len().min(*KEYFRAME_RANGE.end())),
        };
        let grid = Grid::for_count(chosen_indices.len());
        let sheet_size = image_size(self.width, self.height, grid)?;

        let scenes: Vec<(BuildStepFrame, RenderOptions)> = chosen_indices
            .iter()
            .map(|&index| {
                let frame = assembly.build_step_frame(steps, index, self.step_progress);
                let options = step_options(&frame);
                (frame, options)
            })
            .collect();

        let show_guides = self.step_progress < SEATED_PROGRESS;

        // One camera over the assembled printed parts and everything the steps show, both on its way
        // and seated, keeps the assembly steady from cell to cell.
        let mut bounds = visible_bounds(
            assembly,
            &RenderOptions {
                show_payloads: false,
                ..RenderOptions::default()
            },
        );
        for (&index, (frame, options)) in chosen_indices.iter().zip(&scenes) {
            let seated = step_options(&assembly.build_step_frame(steps, index, 1.0));
            bounds = bounds
                .union(&visible_bounds(assembly, options))
                .union(&visible_bounds(assembly, &seated));
            if show_guides {
                for &point in frame.guides.iter().flatten() {
                    bounds = bounds.union(&Aabb3 {
                        min: point,
                        max: point,
                    });
                }
            }
        }
        if !bounds.is_valid() {
            bounds = assembly.bounds();
        }
        let [base_w, base_h] = grid.cell_size(sheet_size);
        let shared_camera = OrbitCamera::from_preset_ortho(
            &self.view,
            &bounds,
            base_w as f32 / base_h as f32,
            self.orthographic,
        );

        let mut frames = Vec::with_capacity(scenes.len());
        for (cell, (&index, (frame, options))) in chosen_indices.iter().zip(scenes).enumerate() {
            let (_, [width, height]) = grid.cell_rect(sheet_size, cell as u32)?;
            let camera = step_camera(
                steps[index].view.as_ref(),
                shared_camera,
                &bounds,
                width as f32 / height as f32,
            );
            let options = RenderOptions {
                width,
                height,
                ..options
            };
            let (mut image, view_proj) = render_cell(renderer, assembly, &camera, options)?;
            if show_guides {
                draw_step_guides(&mut image, &view_proj, &frame);
            }
            frames.push(Frame {
                label: format!("STEP {}", index + 1),
                image,
            });
        }
        let png = stitch(frames, grid, sheet_size)?.to_png()?;
        let saved_to = write_png(self.save_to.as_deref(), &png)?;
        Ok(BuildStepsSheet {
            png,
            size: sheet_size,
            steps_shown: chosen_indices.into_iter().map(|i| i + 1).collect(),
            saved_to,
        })
    }
}

/// How `frame` is drawn, apart from its camera and size. Parts that are not there yet are hidden, so
/// they do not count for the framing either.
fn step_options(frame: &BuildStepFrame) -> RenderOptions {
    let hidden = frame
        .opacities
        .iter()
        .filter(|(_, opacity)| **opacity <= 0.0);
    RenderOptions {
        show_payloads: frame.show_payloads,
        hidden_parts: hidden.map(|(name, _)| name.clone()).collect(),
        pose_overrides: Some(frame.poses.clone()),
        part_opacity_overrides: Some(frame.opacities.clone()),
        highlight_part: frame.highlight_part.clone(),
        ..RenderOptions::default()
    }
}

/// Camera of the view that a step asks for, or `shared` when it has none or an unusable one.
fn step_camera(
    view: Option<&StepCameraView>,
    shared: OrbitCamera,
    bounds: &Aabb3,
    aspect: f32,
) -> OrbitCamera {
    let orthographic = shared.orthographic;
    view.and_then(|view| resolve_step_camera_view(view, bounds, aspect, orthographic).ok())
        .map_or(shared, |view| {
            OrbitCamera::from_preset_ortho(&view, bounds, aspect, orthographic)
        })
}

/// The view that a build step or scene of a script asks for. Angles become a fixed camera that
/// frames `bounds`.
fn resolve_step_camera_view(
    view: &StepCameraView,
    bounds: &Aabb3,
    aspect: f32,
    orthographic: bool,
) -> Result<ViewPreset> {
    match view {
        StepCameraView::Preset { name } => Ok(name.parse()?),
        StepCameraView::Angles { yaw_deg, pitch_deg } => {
            ensure!(
                yaw_deg.is_finite() && pitch_deg.is_finite(),
                "yaw_deg and pitch_deg must be finite numbers"
            );
            let pitch_deg = pitch_deg.clamp(-MAX_VIEW_PITCH_DEG, MAX_VIEW_PITCH_DEG);
            let mut camera = OrbitCamera {
                yaw: yaw_deg.to_radians(),
                pitch: pitch_deg.to_radians(),
                orthographic,
                ..OrbitCamera::default()
            };
            camera.fit_bounds_to_aspect(bounds, aspect);
            Ok(fixed_view(&camera))
        }
        StepCameraView::LookAt { eye, target } => look_at("the view", *eye, *target),
    }
}

fn write_png(path: Option<&Path>, png: &[u8]) -> Result<Option<PathBuf>> {
    let Some(path) = path else {
        return Ok(None);
    };
    ensure!(
        !path.is_dir(),
        "output path is an existing directory: {}",
        path.display()
    );
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .with_context(|| format!("could not create {}", parent.display()))?;
    }
    std::fs::write(path, png).with_context(|| format!("could not write {}", path.display()))?;
    Ok(Some(path.to_path_buf()))
}

pub fn markdown_path(raw: &str) -> Result<PathBuf> {
    let path = output_file_path(raw)?;
    let path = match path.extension() {
        None if !is_dotfile_without_extension(&path) => path.with_extension("md"),
        Some(ext) if ext.eq_ignore_ascii_case("md") => path,
        _ => bail!(
            "build guides are written as Markdown (.md), but path is {}",
            path.display()
        ),
    };
    ensure!(
        !path.is_dir(),
        "output path is an existing directory: {}",
        path.display()
    );
    Ok(path)
}

/// Validated keyframe options of a [`RunSimulationRequest`].
pub struct KeyframePlan {
    count: usize,
    view: ViewPreset,
    width: Option<u32>,
    height: Option<u32>,
    orthographic: bool,
}

pub struct KeyframeSheet {
    pub png: Vec<u8>,
    /// Times shown, in reading order.
    pub times_s: Vec<f32>,
}

impl KeyframePlan {
    pub fn new(request: &RunSimulationRequest) -> Result<Self> {
        let count = validate_keyframe_count(request.keyframe_count.unwrap_or(DEFAULT_KEYFRAMES))?;
        image_size(request.width, request.height, Grid::for_count(count))?;
        Ok(Self {
            count,
            view: request.view.as_deref().unwrap_or("iso").parse()?,
            width: request.width,
            height: request.height,
            orthographic: request.orthographic.unwrap_or(false),
        })
    }

    /// Renders evenly spaced keyframes into one sheet with the time of each. The camera is the
    /// same in all of them, so that motion shows, unless parts travel too far for that.
    pub fn render(
        &self,
        renderer: &OffscreenRenderer,
        assembly: &Assembly,
        keyframes: &[SimKeyframe],
    ) -> Result<KeyframeSheet> {
        let chosen: Vec<&SimKeyframe> = spread(keyframes.len(), self.count)
            .into_iter()
            .map(|i| &keyframes[i])
            .collect();
        let grid = Grid::for_count(chosen.len());
        let sheet_size = image_size(self.width, self.height, grid)?;
        let [base_width, base_height] = grid.cell_size(sheet_size);
        let mut options = RenderOptions {
            view: self.view,
            width: base_width,
            height: base_height,
            orthographic: self.orthographic,
            ..RenderOptions::default()
        };

        let start = visible_bounds(assembly, &options);
        let mut swept = Aabb3::empty();
        for keyframe in &chosen {
            options.pose_overrides = Some(keyframe.poses.clone());
            swept = swept.union(&visible_bounds(assembly, &options));
        }
        if swept.diagonal() <= MAX_SHARED_CAMERA_GROWTH * start.diagonal() {
            let aspect = base_width as f32 / base_height as f32;
            options.view = fixed_view(&OrbitCamera::from_preset_ortho(
                &self.view,
                &swept,
                aspect,
                self.orthographic,
            ));
        }

        let mut frames = Vec::with_capacity(chosen.len());
        for (i, keyframe) in chosen.iter().enumerate() {
            let (_, [width, height]) = grid.cell_rect(sheet_size, i as u32)?;
            options.width = width;
            options.height = height;
            options.pose_overrides = Some(keyframe.poses.clone());
            frames.push(Frame {
                label: format!("t={:.2}s", keyframe.time_s),
                image: Image::from_png(&renderer.render_png(assembly, &options)?)?,
            });
        }
        Ok(KeyframeSheet {
            png: stitch(frames, grid, sheet_size)?.to_png()?,
            times_s: chosen.iter().map(|k| k.time_s).collect(),
        })
    }
}

pub fn validate_keyframe_count(count: usize) -> Result<usize> {
    ensure!(
        KEYFRAME_RANGE.contains(&count),
        "keyframe_count must be from {} to {}, got {count}",
        KEYFRAME_RANGE.start(),
        KEYFRAME_RANGE.end()
    );
    Ok(count)
}

/// The progress of build steps to show, at the end of their motion unless given.
pub fn step_progress(value: Option<f32>) -> Result<f32> {
    let value = value.unwrap_or(1.0);
    ensure!(
        (0.0..=1.0).contains(&value),
        "step_progress must be a number from 0 to 1, got {value}"
    );
    Ok(value)
}

/// `count` evenly spaced indices below `len` with both ends included. A single one is the last.
fn spread(len: usize, count: usize) -> Vec<usize> {
    let Some(last) = len.checked_sub(1) else {
        return Vec::new();
    };
    if count <= 1 {
        return vec![last];
    }
    let gaps = count - 1;
    let mut indices: Vec<usize> = (0..=gaps)
        .map(|i| (2 * i * last + gaps) / (2 * gaps))
        .collect();
    indices.dedup();
    indices
}

/// View that looks through `camera` whatever is in the scene.
fn fixed_view(camera: &OrbitCamera) -> ViewPreset {
    ViewPreset::Custom {
        eye: camera.eye_position().to_array(),
        target: camera.target.to_array(),
    }
}

fn custom_view(camera: CustomCamera) -> Result<ViewPreset> {
    look_at("custom_camera", camera.eye, camera.target)
}

/// View from `eye` toward `target`, which `name` stands for in an error.
fn look_at(name: &str, eye: [f32; 3], target: [f32; 3]) -> Result<ViewPreset> {
    ensure!(
        eye.iter().chain(&target).all(|v| v.is_finite()) && eye != target,
        "{name} needs an eye and a target at different points"
    );
    Ok(ViewPreset::Custom { eye, target })
}

/// Size of a sheet with `grid` cells, or of a single image.
fn image_size(width: Option<u32>, height: Option<u32>, grid: Grid) -> Result<[u32; 2]> {
    let width = width.unwrap_or(DEFAULT_WIDTH);
    ensure!(
        IMAGE_SIZE_RANGE.contains(&width),
        "width must be from {} to {} pixels, got {width}",
        IMAGE_SIZE_RANGE.start(),
        IMAGE_SIZE_RANGE.end()
    );
    let height = height.unwrap_or_else(|| {
        let height = grid.default_height(width);
        height.clamp(*IMAGE_SIZE_RANGE.start(), *IMAGE_SIZE_RANGE.end())
    });
    ensure!(
        IMAGE_SIZE_RANGE.contains(&height),
        "height must be from {} to {} pixels, got {height}",
        IMAGE_SIZE_RANGE.start(),
        IMAGE_SIZE_RANGE.end()
    );
    Ok([width, height])
}

/// The overhang limit to use, 45° from vertical unless given.
pub fn overhang_angle(degrees: Option<f32>) -> Result<f32> {
    let degrees = degrees.unwrap_or(45.0);
    ensure!(
        (0.0..90.0).contains(&degrees),
        "overhang_angle_deg must be at least 0 and below 90, got {degrees}"
    );
    Ok(degrees)
}

fn non_negative(name: &str, value: f32) -> Result<f32> {
    ensure!(
        value.is_finite() && value >= 0.0,
        "{name} must be a finite number at least 0, got {value}"
    );
    Ok(value)
}

/// True for hidden file names without an extension, such as `.bashrc` or `.env`.
pub fn is_dotfile_without_extension(path: &Path) -> bool {
    path.extension().is_none()
        && path
            .file_name()
            .is_some_and(|name| name.to_string_lossy().starts_with('.'))
}

/// Resolves an output file path and rejects trailing separators, missing file names (`.`, `..`,
/// `/`) and existing directories.
pub fn output_file_path(raw: &str) -> Result<PathBuf> {
    ensure!(!raw.trim().is_empty(), "the path is empty");
    ensure!(
        !raw.ends_with('/') && !raw.ends_with('\\'),
        "output path must name a file, not a directory: {raw}"
    );
    ensure!(
        raw != "."
            && raw != ".."
            && !raw.ends_with("/.")
            && !raw.ends_with("\\.")
            && !raw.ends_with("/..")
            && !raw.ends_with("\\..")
            && Path::new(raw).file_name().is_some(),
        "output path must end with a file name: {raw}"
    );
    let path = absolute_path(raw)?;
    ensure!(
        path.file_name().is_some(),
        "output path must end with a file name: {}",
        path.display()
    );
    ensure!(
        !path.is_dir(),
        "output path is an existing directory: {}",
        path.display()
    );
    Ok(path)
}

fn png_path(path: &str) -> Result<PathBuf> {
    let path = output_file_path(path)?;
    let path = match path.extension() {
        None if !is_dotfile_without_extension(&path) => path.with_extension("png"),
        Some(extension) if extension.eq_ignore_ascii_case("png") => path,
        _ => bail!(
            "images are written as PNG, but save_to_path is {}",
            path.display()
        ),
    };
    ensure!(
        !path.is_dir(),
        "output path is an existing directory: {}",
        path.display()
    );
    Ok(path)
}

/// Makes a path from tool arguments absolute, with `~/` as the home directory.
pub fn absolute_path(path: &str) -> Result<PathBuf> {
    ensure!(!path.trim().is_empty(), "the path is empty");
    let expanded = match path.strip_prefix("~/") {
        Some(rest) => std::env::home_dir()
            .context("the home directory is unknown")?
            .join(rest),
        None => PathBuf::from(path),
    };
    std::path::absolute(Path::new(&expanded)).with_context(|| format!("invalid path {path}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use anvil_core::LoadCase;

    #[test]
    fn keyframes_are_spread_from_first_to_last() {
        assert_eq!(spread(46, 4), [0, 15, 30, 45]);
        assert_eq!(spread(46, 2), [0, 45]);
        assert_eq!(spread(46, 1), [45]);
        assert_eq!(spread(3, 8), [0, 1, 2]);
        assert_eq!(spread(1, 4), [0]);
        assert!(spread(0, 4).is_empty());
    }

    #[test]
    fn default_plan_is_the_standard_contact_sheet() {
        let plan = ViewPlan::new(RenderViewsRequest::default()).unwrap();
        assert_eq!(plan.views, ViewPreset::CONTACT_SHEET);
        assert!(plan.as_sheet);
        assert_eq!((plan.options.width, plan.options.height), (1024, 768));
    }

    #[test]
    fn views_are_deduplicated_and_joined_by_the_custom_camera() {
        let plan = ViewPlan::new(RenderViewsRequest {
            views: Some(vec!["Side".into(), "right".into()]),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(plan.views, [ViewPreset::Right]);
        assert!(!plan.as_sheet);

        let (eye, target) = ([10.0, 0.0, 5.0], [0.0; 3]);
        let plan = ViewPlan::new(RenderViewsRequest {
            views: Some(vec!["top".into()]),
            custom_camera: Some(CustomCamera { eye, target }),
            ..Default::default()
        })
        .unwrap();
        let expected = [ViewPreset::Top, ViewPreset::Custom { eye, target }];
        assert_eq!(plan.views, expected);
        assert!(plan.as_sheet);
    }

    #[test]
    fn scene_views_resolve_to_presets_and_exact_cameras() {
        let script = r#"assembly("slab").part("slab", box(60, 20, 10));"#;
        let assembly = anvil_cad::evaluate_script(script, &Default::default()).unwrap();
        let plan = |view, orthographic| {
            let scene = PhysicsSceneDef {
                view: Some(view),
                ..Default::default()
            };
            let request = RenderViewsRequest {
                orthographic: Some(orthographic),
                ..Default::default()
            };
            ViewPlan::for_scene(request, &assembly, &scene)
        };
        let named = StepCameraView::Preset {
            name: "side".into(),
        };
        assert_eq!(plan(named, false).unwrap().views, [ViewPreset::Right]);
        let (eye, target) = ([90.0, -40.0, 30.0], [5.0, 0.0, 2.0]);
        let look_at = plan(StepCameraView::LookAt { eye, target }, false).unwrap();
        assert_eq!(look_at.views, [ViewPreset::Custom { eye, target }]);

        let bounds = assembly.bounds();
        let aspect = 4.0 / 3.0;
        for (yaw_deg, pitch_deg) in [(30.0, 20.0), (-120.0, -35.0), (30.0, 90.0)] {
            for orthographic in [false, true] {
                let mut expected = OrbitCamera {
                    yaw: f32::to_radians(yaw_deg),
                    pitch: f32::to_radians(pitch_deg),
                    orthographic,
                    ..OrbitCamera::default()
                };
                expected.fit_bounds_to_aspect(&bounds, aspect);
                let plan = plan(StepCameraView::Angles { yaw_deg, pitch_deg }, orthographic);
                let view = plan.unwrap().views[0];
                let seen = OrbitCamera::from_preset_ortho(&view, &bounds, aspect, orthographic);
                assert!((seen.yaw - expected.yaw).abs() < 2e-3, "{seen:?}");
                assert!((seen.pitch - expected.pitch).abs() < 2e-3, "{seen:?}");
                assert!((seen.distance - expected.distance).abs() < 0.2, "{seen:?}");
                assert!(seen.target.distance(expected.target) < 1e-3, "{seen:?}");
            }
        }

        let same_point = StepCameraView::LookAt { eye, target: eye };
        let error = plan(same_point, false).err().expect("an error");
        assert!(format!("{error:#}").contains("scene 'Free Physics'"));
    }

    #[test]
    fn bad_render_arguments_are_explained() {
        let error = |request| {
            let error = ViewPlan::new(request).err().expect("an error");
            error.to_string()
        };
        let unknown = error(RenderViewsRequest {
            views: Some(vec!["diagonal".into()]),
            ..Default::default()
        });
        assert!(unknown.contains("diagonal") && unknown.contains("bottom"));
        let camera = CustomCamera {
            eye: [1.0; 3],
            target: [1.0; 3],
        };
        let same_point = error(RenderViewsRequest {
            custom_camera: Some(camera),
            ..Default::default()
        });
        assert!(same_point.contains("custom_camera"));
        let huge = error(RenderViewsRequest {
            width: Some(100_000),
            ..Default::default()
        });
        assert!(huge.contains("width"));
        let jpeg = error(RenderViewsRequest {
            save_to_path: Some("view.jpg".into()),
            ..Default::default()
        });
        assert!(jpeg.contains("PNG"));
        let negative_explode = error(RenderViewsRequest {
            explode_factor: Some(-0.5),
            ..Default::default()
        });
        assert!(negative_explode.contains("explode_factor"));
    }

    #[test]
    fn keyframe_count_must_be_in_range() {
        for bad in [0, 9, 100] {
            let err = KeyframePlan::new(&RunSimulationRequest {
                keyframe_count: Some(bad),
                ..Default::default()
            })
            .err()
            .expect("out-of-range keyframe_count must fail");
            assert!(err.to_string().contains("keyframe_count"), "{err}");
        }
        for ok in [1, 4, 8] {
            assert!(
                KeyframePlan::new(&RunSimulationRequest {
                    keyframe_count: Some(ok),
                    ..Default::default()
                })
                .is_ok()
            );
        }
    }

    #[test]
    fn paths_become_absolute() {
        let path = absolute_path("out/model.stl").unwrap();
        assert!(path.is_absolute() && path.ends_with("out/model.stl"));
        if let Some(home) = std::env::home_dir() {
            assert_eq!(absolute_path("~/a.stl").unwrap(), home.join("a.stl"));
        }
        assert!(absolute_path(" ").is_err());
        assert!(png_path("shot").unwrap().ends_with("shot.png"));
    }

    #[test]
    fn png_path_rejects_directories_and_invalid_targets() {
        for bad in ["out/", "out\\", ".", "..", "/", "dir/.", "dir/..", ".bashrc"] {
            assert!(png_path(bad).is_err(), "{bad} should be rejected");
        }
        let base = std::env::temp_dir().join(format!("anvil_mcp_png_path_{}", std::process::id()));
        let dir = base.join("dir_check");
        std::fs::create_dir_all(&dir).unwrap();
        assert!(png_path(dir.to_str().unwrap()).is_err());
        let png_dir = base.join("dir_check.png");
        std::fs::create_dir_all(&png_dir).unwrap();
        assert!(png_path(png_dir.to_str().unwrap()).is_err());
        let _ = std::fs::remove_dir_all(&base);
    }

    fn near(actual: [u8; 3], expected: [u8; 3]) -> bool {
        actual.iter().zip(expected).all(|(a, b)| a.abs_diff(b) < 12)
    }

    #[test]
    fn stress_markers_sit_on_the_reported_points_in_both_cells() {
        // A post off to one side, loaded sideways, so no two markers share a place.
        let script = r#"assembly("post").part("post", box(10, 14, 60).translate(20, -8, 0));"#;
        let assembly = anvil_cad::evaluate_script(script, &Default::default()).unwrap();
        let load = LoadCase {
            part: "post".into(),
            force_n: [0.0, 12.0, 0.0],
            ..Default::default()
        };
        let mut analysis = anvil_sim::analyze_stress(&assembly, &load).unwrap();
        analysis.report.critical_point_mm = [25.0, 6.0, 30.0];
        let report = &analysis.report;
        for orthographic in [false, true] {
            let plan = StressHeatmapPlan::new(&AnalyzeStressRequest {
                orthographic: Some(orthographic),
                width: Some(900),
                height: Some(500),
                ..Default::default()
            })
            .unwrap();
            let image = plan
                .render(&OffscreenRenderer::new(), &assembly, &analysis, &[], &[])
                .unwrap();
            assert_eq!(
                (image.size, &image.views[..]),
                ([900, 500], &["iso", "right"][..])
            );
            let sheet = Image::from_png(&image.png).unwrap();
            assert_eq!(sheet.size(), [900, 500]);

            let views_size = [900, 500 - STRESS_LEGEND_HEIGHT];
            let bounds = assembly.bounds();
            for (i, view) in [ViewPreset::Iso, ViewPreset::Right].iter().enumerate() {
                let (origin, [w, h]) = Grid::for_count(2).cell_rect(views_size, i as u32).unwrap();
                let aspect = w as f32 / h as f32;
                let camera = stress_camera(view, &bounds, aspect, orthographic, report);
                let view_proj = camera.view_proj(aspect);
                // Color `offset` pixels to the right of a world point.
                let at = |point: Vec3, offset: f32| {
                    let ndc = view_proj.project_point3(point);
                    let x = (0.5 + 0.5 * ndc.x) * w as f32 + offset;
                    let y = (0.5 - 0.5 * ndc.y) * h as f32;
                    assert!((0.0..w as f32).contains(&x) && (0.0..h as f32).contains(&y));
                    sheet.at(origin[0] + x as u32, origin[1] + y as u32)
                };
                let scale = w.min(h) as f32 / 360.0;
                let support = report.support_point_mm.into();
                assert!(near(at(support, 0.0), SUPPORT_CORE), "{view:?}");
                assert!(near(at(support, 4.0 * scale), SUPPORT_COLOR), "{view:?}");
                let critical = report.critical_point_mm.into();
                assert!(near(at(critical, 10.0 * scale), CRITICAL_COLOR), "{view:?}");
                let tail = force_arrow_tail(&camera, report);
                let shaft = tail.lerp(report.load_point_mm.into(), 0.4);
                assert!(near(at(shaft, 0.0), LOAD_COLOR), "{view:?}");
            }
        }
    }

    #[test]
    fn a_force_along_the_view_is_marked_with_a_dot() {
        let script = r#"assembly("post").part("post", box(10, 14, 60));"#;
        let assembly = anvil_cad::evaluate_script(script, &Default::default()).unwrap();
        let load = LoadCase {
            part: "post".into(),
            force_n: [-12.0, 0.0, 0.0],
            ..Default::default()
        };
        let report = anvil_sim::analyze_stress(&assembly, &load).unwrap().report;
        let options = RenderOptions {
            width: 360,
            height: 360,
            ..RenderOptions::default()
        };
        let bounds = assembly.bounds();
        let camera = stress_camera(&ViewPreset::Right, &bounds, 1.0, true, &report);
        let renderer = OffscreenRenderer::new();
        let (mut image, view_proj) = render_cell(&renderer, &assembly, &camera, options).unwrap();
        let center = image
            .project(&view_proj, report.load_point_mm.into())
            .unwrap();
        let [x, y] = center.to_array().map(|v| v as u32);
        let above = image.at(x, y - 9);
        draw_stress_markers(&mut image, &view_proj, &camera, &report);
        assert!(near(image.at(x, y), LOAD_COLOR));
        assert_eq!(image.at(x, y - 9), above);
    }

    #[test]
    fn step_progress_must_be_a_share() {
        assert_eq!(step_progress(None).unwrap(), 1.0);
        for ok in [0.0, 0.5, 1.0] {
            assert_eq!(step_progress(Some(ok)).unwrap(), ok);
        }
        for bad in [-0.1, 1.5, f32::NAN, f32::INFINITY] {
            let error = step_progress(Some(bad)).unwrap_err().to_string();
            assert!(error.contains("step_progress"), "{error}");
        }
    }
}
