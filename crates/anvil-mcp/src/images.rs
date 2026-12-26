//! Turns tool arguments into rendered PNG images. Everything here blocks on the GPU.

use crate::requests::{CustomCamera, RenderViewsRequest, RunSimulationRequest};
use crate::sheet::{Frame, Grid, stitch};
use anvil_core::{Aabb3, Assembly, SimKeyframe};
use anvil_render::{OffscreenRenderer, OrbitCamera, RenderOptions, ViewPreset, visible_bounds};
use anyhow::{Context, Result, bail, ensure};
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
        let options = RenderOptions {
            width,
            height,
            section_plane: request.section_plane,
            explode_factor: finite("explode_factor", request.explode_factor.unwrap_or(0.0))?,
            show_grid: request.show_grid.unwrap_or(defaults.show_grid),
            show_payloads: request.show_payloads.unwrap_or(defaults.show_payloads),
            overhang_heatmap: request.overhang_heatmap.unwrap_or(false),
            overhang_angle_deg: overhang_angle(request.overhang_angle_deg)?,
            highlight_part: request.highlight_part,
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
pub fn overhang_heatmap(
    renderer: &OffscreenRenderer,
    assembly: &Assembly,
    overhang_angle_deg: f32,
) -> Result<Vec<u8>> {
    let grid = Grid::for_count(2);
    let options = RenderOptions {
        width: DEFAULT_WIDTH,
        height: grid.default_height(DEFAULT_WIDTH),
        overhang_heatmap: true,
        overhang_angle_deg,
        show_payloads: false,
        show_grid: false,
        ..RenderOptions::default()
    };
    let [width, height] = grid.cell_size([options.width, options.height]);
    let mut camera = OrbitCamera {
        pitch: HEATMAP_PITCH,
        ..OrbitCamera::default()
    };
    let bounds = visible_bounds(assembly, &options);
    camera.fit_bounds_to_aspect(&bounds, width as f32 / height as f32);
    let views = [fixed_view(&camera), ViewPreset::Bottom];
    renderer.render_contact_sheet(assembly, &views, &options)
}

/// Validated keyframe options of a [`RunSimulationRequest`].
pub struct KeyframePlan {
    count: usize,
    view: ViewPreset,
    width: Option<u32>,
    height: Option<u32>,
}

pub struct KeyframeSheet {
    pub png: Vec<u8>,
    /// Times shown, in reading order.
    pub times_s: Vec<f32>,
}

impl KeyframePlan {
    pub fn new(request: &RunSimulationRequest) -> Result<Self> {
        let count = request.keyframe_count.unwrap_or(DEFAULT_KEYFRAMES);
        let count = count.clamp(*KEYFRAME_RANGE.start(), *KEYFRAME_RANGE.end());
        image_size(request.width, request.height, Grid::for_count(count))?;
        Ok(Self {
            count,
            view: request.view.as_deref().unwrap_or("iso").parse()?,
            width: request.width,
            height: request.height,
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
        let [width, height] = grid.cell_size(image_size(self.width, self.height, grid)?);
        let mut options = RenderOptions {
            view: self.view,
            width,
            height,
            ..RenderOptions::default()
        };

        let start = visible_bounds(assembly, &options);
        let mut swept = Aabb3::empty();
        for keyframe in &chosen {
            options.pose_overrides = Some(keyframe.poses.clone());
            swept = swept.union(&visible_bounds(assembly, &options));
        }
        if swept.diagonal() <= MAX_SHARED_CAMERA_GROWTH * start.diagonal() {
            let aspect = width as f32 / height as f32;
            options.view = fixed_view(&OrbitCamera::from_preset(&self.view, &swept, aspect));
        }

        let mut frames = Vec::with_capacity(chosen.len());
        for keyframe in &chosen {
            options.pose_overrides = Some(keyframe.poses.clone());
            frames.push(Frame {
                label: format!("t={:.2}s", keyframe.time_s),
                png: renderer.render_png(assembly, &options)?,
            });
        }
        Ok(KeyframeSheet {
            png: stitch(&frames, grid)?,
            times_s: chosen.iter().map(|k| k.time_s).collect(),
        })
    }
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

fn finite(name: &str, value: f32) -> Result<f32> {
    ensure!(value.is_finite(), "{name} must be a finite number");
    Ok(value)
}

fn png_path(path: &str) -> Result<PathBuf> {
    let path = absolute_path(path)?;
    match path.extension() {
        None => Ok(path.with_extension("png")),
        Some(extension) if extension.eq_ignore_ascii_case("png") => Ok(path),
        Some(_) => bail!(
            "images are written as PNG, but save_to_path is {}",
            path.display()
        ),
    }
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
}
