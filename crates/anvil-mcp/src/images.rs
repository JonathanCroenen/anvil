//! Turns tool arguments into rendered PNG images. Everything here blocks on the GPU.

use crate::requests::{
    AnalyzeStressRequest, CustomCamera, GetBuildGuideRequest, RenderViewsRequest,
    RunSimulationRequest,
};
use crate::sheet::{Frame, Grid, STRESS_LEGEND_HEIGHT, append_stress_colorbar, stitch};
use anvil_core::ipc::BridgeViewSync;
use anvil_core::{
    Aabb3, Assembly, AssemblyStep, DEFAULT_PRINT_SPACING_MM, Part, Pose, SimKeyframe,
    StepCameraView, StepPartMotion, StressField,
};
use anvil_render::{OffscreenRenderer, OrbitCamera, RenderOptions, ViewPreset, visible_bounds};
use anyhow::{Context, Result, bail, ensure};
use glam::{EulerRot, Quat, Vec3};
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

/// A finished PNG and the views it shows, in reading order.
pub struct RenderedImage {
    pub views: Vec<&'static str>,
    pub size: [u32; 2],
    pub png: Vec<u8>,
    pub saved_to: Option<PathBuf>,
}

/// Validated form of a [`RenderViewsRequest`].
pub struct ViewPlan {
    views: Vec<ViewPreset>,
    as_sheet: bool,
    options: RenderOptions,
    save_to: Option<PathBuf>,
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
        })
    }

    /// Builds a compact [`BridgeViewSync`] so a GUI window with Follow enabled mirrors this view.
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
                    (Some(true), Some(axis_name.to_owned()), Some(offset), Some(flip))
                }
                None => (Some(false), None, None, None),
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
            orthographic: Some(self.options.orthographic),
            section_enabled,
            section_axis,
            section_offset,
            section_flip,
            explode_factor: Some(self.options.explode_factor),
            show_grid: Some(self.options.show_grid),
            show_payloads: Some(self.options.show_payloads),
            overhang_heatmap: Some(self.options.overhang_heatmap),
            overhang_angle_deg: Some(self.options.overhang_angle_deg),
            hidden_parts: Some(self.options.hidden_parts.iter().cloned().collect()),
            part_opacity: Some(
                self.options
                    .part_opacity_overrides
                    .clone()
                    .unwrap_or_default(),
            ),
            highlight_part: Some(self.options.highlight_part.clone()),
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

/// Overhangs of the printed parts from diagonally below and from straight below.
///
/// Multi-part assemblies are laid out flat on `Z = 0` spaced apart so lower parts do not hide
/// upper parts' undersides.
pub fn overhang_heatmap(
    renderer: &OffscreenRenderer,
    assembly: &Assembly,
    overhang_angle_deg: f32,
) -> Result<Vec<u8>> {
    let grid = Grid::for_count(2);
    let pose_overrides = (assembly.printable_parts().count() > 1).then(|| {
        anvil_core::compute_print_layout_poses(assembly, false, DEFAULT_PRINT_SPACING_MM)
    });
    let options = RenderOptions {
        width: DEFAULT_WIDTH,
        height: grid.default_height(DEFAULT_WIDTH),
        overhang_heatmap: true,
        overhang_angle_deg,
        show_payloads: false,
        show_grid: false,
        pose_overrides,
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

    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &self,
        renderer: &OffscreenRenderer,
        assembly: &Assembly,
        part_name: &str,
        severity_per_triangle: Vec<f32>,
        stress_field: Option<StressField>,
        ghost_parts: &[String],
        hide_parts: &[String],
    ) -> Result<RenderedImage> {
        let is_payload = |name: &str| {
            assembly
                .part_by_name(name)
                .is_some_and(|part| part.is_payload)
        };
        let show_payloads =
            is_payload(part_name) || ghost_parts.iter().any(|name| is_payload(name));
        let auto_ghost = ghost_parts.is_empty() && hide_parts.is_empty();
        let mut opacities = BTreeMap::new();
        for part in &assembly.parts {
            let alpha = if part.name == part_name {
                1.0
            } else if hide_parts.iter().any(|name| name == &part.name) {
                0.0
            } else if ghost_parts.iter().any(|name| name == &part.name) {
                0.16
            } else if auto_ghost {
                0.18
            } else {
                1.0
            };
            opacities.insert(part.name.clone(), alpha);
        }
        let legend_height = STRESS_LEGEND_HEIGHT.min(self.size[1].saturating_sub(32));
        let views_height = self.size[1] - legend_height;
        let options = RenderOptions {
            width: self.size[0],
            height: views_height,
            orthographic: self.orthographic,
            show_payloads,
            part_opacity_overrides: Some(opacities),
            stress_heatmap: Some(BTreeMap::from([(
                part_name.to_string(),
                severity_per_triangle,
            )])),
            stress_fields: stress_field
                .map(|field| BTreeMap::from([(part_name.to_string(), field)])),
            ..RenderOptions::default()
        };
        let primary_label = self.primary.name().to_ascii_uppercase();
        let secondary_label = self.secondary.name().to_ascii_uppercase();
        let views = [
            (self.primary, primary_label.as_str()),
            (self.secondary, secondary_label.as_str()),
        ];
        let views_png = renderer.render_labeled_contact_sheet(assembly, &views, &options)?;
        let png = append_stress_colorbar(&views_png, legend_height)?;
        let saved_to = write_png(self.save_to.as_deref(), &png)?;
        Ok(RenderedImage {
            views: vec![self.primary.name(), self.secondary.name()],
            size: self.size,
            png,
            saved_to,
        })
    }
}

/// Validated rendering plan for [`GetBuildGuideRequest`].
pub struct BuildStepsPlan {
    view: ViewPreset,
    orthographic: bool,
    width: Option<u32>,
    height: Option<u32>,
    save_to: Option<PathBuf>,
}

pub struct BuildStepsSheet {
    pub png: Vec<u8>,
    pub size: [u32; 2],
    /// 1-based step numbers shown in reading order.
    pub steps_shown: Vec<usize>,
    pub saved_to: Option<PathBuf>,
}

impl BuildStepsPlan {
    pub fn new(request: &GetBuildGuideRequest) -> Result<Self> {
        let view: ViewPreset = request.view.as_deref().unwrap_or("iso").parse()?;
        // Validate explicit dimensions up front against a single-cell grid.
        image_size(request.width, request.height, Grid::for_count(1))?;
        let save_to = request.save_image_to.as_deref().map(png_path).transpose()?;
        Ok(Self {
            view,
            orthographic: request.orthographic.unwrap_or(false),
            width: request.width,
            height: request.height,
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
        let chosen_indices = spread(steps.len(), steps.len().min(*KEYFRAME_RANGE.end()));
        let grid = Grid::for_count(chosen_indices.len());
        let sheet_size = image_size(self.width, self.height, grid)?;

        // Compute one shared camera over all printable parts so the assembly stays locked in frame.
        let [base_w, base_h] = grid.cell_size(sheet_size);
        let base_opts = RenderOptions {
            view: self.view,
            orthographic: self.orthographic,
            show_payloads: false,
            ..RenderOptions::default()
        };
        let bounds = {
            let printable = visible_bounds(assembly, &base_opts);
            if printable.is_valid() {
                printable
            } else {
                assembly.bounds()
            }
        };
        let camera_view = if bounds.is_valid() {
            fixed_view(&OrbitCamera::from_preset_ortho(
                &self.view,
                &bounds,
                base_w as f32 / base_h as f32,
                self.orthographic,
            ))
        } else {
            self.view
        };

        let mut frames = Vec::with_capacity(chosen_indices.len());
        for (cell_idx, &step_idx) in chosen_indices.iter().enumerate() {
            let step = &steps[step_idx];
            let mut installed = BTreeSet::new();
            for prev in &steps[..step_idx] {
                installed.extend(prev.parts.iter().map(String::as_str));
            }
            let active: BTreeSet<&str> = step.parts.iter().map(String::as_str).collect();
            let mut opacities = BTreeMap::new();
            let mut poses = BTreeMap::new();
            let has_motion = !step.part_motion.is_empty();
            for part in &assembly.parts {
                let mut alpha = if active.contains(part.name.as_str()) {
                    1.0
                } else if installed.contains(part.name.as_str()) {
                    0.30
                } else {
                    0.0
                };
                if let Some(motion) = step.part_motion.get(&part.name) {
                    if let Some(op) = motion.opacity.filter(|v| v.is_finite()) {
                        alpha = op.clamp(0.0, 1.0);
                    }
                    poses.insert(part.name.clone(), step_motion_end_pose(part, motion));
                } else if has_motion {
                    poses.insert(part.name.clone(), part.initial_pose);
                }
                opacities.insert(part.name.clone(), alpha);
            }
            let highlight_part = (step.parts.len() == 1)
                .then(|| step.parts[0].clone())
                .filter(|name| assembly.part_by_name(name).is_some());
            let (_, [width, height]) = grid.cell_rect(sheet_size, cell_idx as u32)?;
            let step_view = resolve_step_camera_view(
                step.view.as_ref(),
                camera_view,
                &bounds,
                width as f32 / height as f32,
                self.orthographic,
            );
            let options = RenderOptions {
                view: step_view,
                width,
                height,
                orthographic: self.orthographic,
                show_payloads: true,
                pose_overrides: has_motion.then_some(poses),
                part_opacity_overrides: Some(opacities),
                highlight_part,
                ..RenderOptions::default()
            };
            frames.push(Frame {
                label: format!("STEP {}", step_idx + 1),
                png: renderer.render_png(assembly, &options)?,
            });
        }
        let png = stitch(&frames, grid, sheet_size)?;
        let saved_to = write_png(self.save_to.as_deref(), &png)?;
        Ok(BuildStepsSheet {
            png,
            size: sheet_size,
            steps_shown: chosen_indices.into_iter().map(|i| i + 1).collect(),
            saved_to,
        })
    }
}

fn resolve_step_camera_view(
    step_view: Option<&StepCameraView>,
    fallback: ViewPreset,
    bounds: &Aabb3,
    aspect: f32,
    orthographic: bool,
) -> ViewPreset {
    let Some(view) = step_view else {
        return fallback;
    };
    match view {
        StepCameraView::Preset { name } => match name.parse::<ViewPreset>() {
            Ok(preset) => {
                if bounds.is_valid() {
                    fixed_view(&OrbitCamera::from_preset_ortho(
                        &preset,
                        bounds,
                        aspect,
                        orthographic,
                    ))
                } else {
                    preset
                }
            }
            Err(_) => fallback,
        },
        StepCameraView::Angles { yaw_deg, pitch_deg } => {
            if !yaw_deg.is_finite() || !pitch_deg.is_finite() {
                return fallback;
            }
            let mut camera = OrbitCamera {
                yaw: yaw_deg.to_radians(),
                pitch: pitch_deg.to_radians(),
                orthographic,
                ..OrbitCamera::default()
            };
            if bounds.is_valid() {
                camera.fit_bounds_to_aspect(bounds, aspect);
            }
            fixed_view(&camera)
        }
        StepCameraView::LookAt { eye, target } => {
            let camera = OrbitCamera::from_eye_target(Vec3::from(*eye), Vec3::from(*target));
            fixed_view(&camera)
        }
    }
}

fn step_motion_end_pose(part: &Part, motion: &StepPartMotion) -> Pose {
    let to_off = Vec3::from(motion.to_offset_mm.unwrap_or([0.0; 3]));
    let rot_deg = motion.to_rot_deg.unwrap_or([0.0; 3]);
    let delta_q = Quat::from_euler(
        EulerRot::XYZEx,
        rot_deg[0].to_radians(),
        rot_deg[1].to_radians(),
        rot_deg[2].to_radians(),
    )
    .normalize();
    let base_pos = Vec3::from(part.initial_pose.position);
    let base_q = {
        let q = Quat::from_array(part.initial_pose.rotation);
        if q.is_finite() && q.length() > 1e-6 {
            q.normalize()
        } else {
            Quat::IDENTITY
        }
    };
    let pivot = Vec3::from(motion.pivot_mm.unwrap_or(part.stats.bounds_mm.center()));
    let rotated_pos = pivot + delta_q * (base_pos - pivot) + to_off;
    let final_q = (delta_q * base_q).normalize();
    Pose {
        position: rotated_pos.to_array(),
        rotation: final_q.to_array(),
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
                png: renderer.render_png(assembly, &options)?,
            });
        }
        Ok(KeyframeSheet {
            png: stitch(&frames, grid, sheet_size)?,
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
    let CustomCamera { eye, target } = camera;
    ensure!(
        eye.iter().chain(&target).all(|v| v.is_finite()) && eye != target,
        "custom_camera needs an eye and a target at different points"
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
}
