//! Arguments of the MCP tools. The field docs become the descriptions in the tools' JSON schemas.

use anvil_core::{
    ExportFormat, ExportLayout, ParamOverrides, PrintMode, SimTestDef, StressResolution,
    SupportMode,
};
use anvil_render::SectionPlane;
use schemars::JsonSchema;
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EmptyRequest {}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetScriptRequest {
    /// Complete JavaScript source of the design, ending with an `assembly()` chain.
    pub script: String,
    /// Values for the script's `param()` calls by name. Parameters left out use their defaults.
    pub params: Option<ParamOverrides>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoadScriptFileRequest {
    /// Path of a `.js` CAD script on this machine.
    pub path: String,
    /// Values for the script's `param()` calls by name. Parameters left out use their defaults.
    pub params: Option<ParamOverrides>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UpdateParamsRequest {
    /// New parameter values by name, in the units declared by the script.
    pub params: ParamOverrides,
    /// Return all parameters that are not listed in `params` to their script defaults. By default
    /// they keep their current values.
    pub reset_others: Option<bool>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GetStateRequest {
    /// Adopt the script and parameters currently open in the GUI, replacing the ones loaded here.
    /// This also happens when nothing is loaded here yet.
    pub pull_from_gui: Option<bool>,
}

/// Camera position in world millimeters.
#[derive(Debug, Clone, Copy, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CustomCamera {
    /// Position of the camera `[x, y, z]` in mm.
    pub eye: [f32; 3],
    /// Point the camera looks at `[x, y, z]` in mm.
    pub target: [f32; 3],
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RenderViewsRequest {
    /// Optional parameter overrides evaluated on a throwaway copy (leaving the loaded design
    /// untouched). When combined with `scene_name`, these override the scene's own `params`.
    pub params: Option<ParamOverrides>,
    /// Name of a `.scene()` of the script to preview. Its `params` apply to a throwaway copy, so
    /// the loaded design stays as it is. Its `view` is used unless `views` or `custom_camera` is
    /// given, and its `ground_plane` sets the default of `show_grid`.
    pub scene_name: Option<String>,
    /// Any of `iso`, `front`, `back`, `left`, `right`, `top` and `bottom`. Defaults to iso, front,
    /// right and top, unless `custom_camera` is given or the scene has a `view`.
    pub views: Option<Vec<String>>,
    /// Extra view from an explicit camera position, for close-ups and unusual angles.
    pub custom_camera: Option<CustomCamera>,
    /// Combine several views into one labeled image (default true). False returns one full-size
    /// image per view.
    pub contact_sheet: Option<bool>,
    /// Width of each returned image in pixels (default 1024).
    pub width: Option<u32>,
    /// Height of each returned image in pixels. The default gives every view an aspect ratio of
    /// 4:3.
    pub height: Option<u32>,
    /// Use an orthographic (parallel) projection without perspective foreshortening (default
    /// false). Useful for checking alignment and true proportions.
    pub orthographic: Option<bool>,
    /// Cut the assembly open to show its inside. Everything beyond the plane, on the side `axis`
    /// points to, is removed, so look from that side.
    pub section_plane: Option<SectionPlane>,
    /// Move parts apart along their `explode_dir`: 0 is assembled (default), 1 is far apart.
    pub explode_factor: Option<f32>,
    /// Show the build plate grid of 10 mm squares (default true, or the `ground_plane` of the
    /// scene).
    pub show_grid: Option<bool>,
    /// Show payload parts, which are simulated but not printed (default true).
    pub show_payloads: Option<bool>,
    /// Color faces that need print support from yellow to red (default false). These faces point
    /// down, so include the `bottom` view or a low custom camera.
    pub overhang_heatmap: Option<bool>,
    /// Largest printable overhang for the heatmap, in degrees from vertical (default 45).
    pub overhang_angle_deg: Option<f32>,
    /// Name of a part to emphasize.
    pub highlight_part: Option<String>,
    /// Names of parts to hide completely (neither drawn nor framed).
    pub hidden_parts: Option<Vec<String>>,
    /// Per-part opacity overrides from 0.0 (invisible) to 1.0 (solid), e.g. `{"case_body": 0.25}`
    /// to inspect internal hinges, pockets or clearances through an outer shell.
    pub part_opacity: Option<BTreeMap<String, f32>>,
    /// Also write the PNG to this path. With several images, the view name is added to the file
    /// name.
    pub save_to_path: Option<String>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MeasureRequest {
    /// First part of a distance measurement. Leave out both parts to check every pair.
    pub part_a: Option<String>,
    /// Second part of a distance measurement.
    pub part_b: Option<String>,
    /// Gaps smaller than this many mm are reported as `tight` (default 0.2).
    pub min_clearance_mm: Option<f32>,
    /// Optional parameter overrides evaluated on a throwaway copy (leaving the loaded design
    /// untouched).
    pub params: Option<ParamOverrides>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AnalyzePrintabilityRequest {
    /// Nozzle diameter in mm (default 0.4).
    pub nozzle_mm: Option<f32>,
    /// Largest printable overhang in degrees from vertical (default 45).
    pub overhang_angle_deg: Option<f32>,
    /// Print volume `[x, y, z]` in mm (default 220 x 220 x 220).
    pub bed_size_mm: Option<[f32; 3]>,
    /// Smallest acceptable gap between printed parts in mm (default 0.2).
    pub min_clearance_mm: Option<f32>,
    /// Turn every part onto its best print face and pack the parts on the bed before checking them,
    /// like `export_model` does with `layout: "print"` (default false, which checks the parts as
    /// designed). The heatmap shows the same poses. Clearances between parts are then left out.
    pub auto_orient: Option<bool>,
    /// How parts rest on the build plate: `"separate"` (default, each part on its own lowest Z) or
    /// `"in_place"` (all printable parts share one global build plate at the assembly's lowest Z,
    /// incompatible with `auto_orient: true`).
    pub print_mode: Option<PrintMode>,
    /// Attach an image of the overhangs seen from below (default true).
    pub render_heatmap: Option<bool>,
    /// Optional parameter overrides evaluated on a throwaway copy (leaving the loaded design
    /// untouched).
    pub params: Option<ParamOverrides>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RunSimulationRequest {
    /// Name of a `.test()` of the script. Defaults to its first test, or to a plain gravity drop
    /// when it has none. A test with `params` runs on the design rebuilt with them.
    pub test_name: Option<String>,
    /// Test to run in place of the script's tests.
    pub override_test: Option<SimTestDef>,
    /// Wall-clock timeout in seconds (default 30). A simulation that takes longer fails with an
    /// error. This limits computing time, while `duration_s` of a test sets the simulated time.
    #[serde(default)]
    pub timeout_s: Option<f32>,
    /// Attach an image with evenly spaced moments of the simulation (default true).
    pub render_keyframes: Option<bool>,
    /// Number of moments to show, from 1 to 8 (default 4). The first and last are always included,
    /// and 1 shows only the last.
    pub keyframe_count: Option<usize>,
    /// View of the keyframes: `iso` (default), `front`, `back`, `left`, `right`, `top` or `bottom`.
    pub view: Option<String>,
    /// Width of the keyframe image in pixels (default 1024).
    pub width: Option<u32>,
    /// Height of the keyframe image in pixels. The default gives every keyframe an aspect ratio of
    /// 4:3.
    pub height: Option<u32>,
    /// Use an orthographic (parallel) projection for the keyframes (default false).
    pub orthographic: Option<bool>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ExportModelRequest {
    /// File to write. Missing directories are created.
    pub path: String,
    /// `stl` merges all parts into one mesh. `3mf` keeps parts, names and colors separate. Defaults
    /// to the extension of `path`.
    pub format: Option<ExportFormat>,
    /// Include payload parts, which are not meant to be printed (default false).
    pub include_payloads: Option<bool>,
    /// `assembled` (default) keeps parts in their designed poses. `print` drops every part flat
    /// onto Z = 0 and packs them side-by-side for direct slicing.
    pub layout: Option<ExportLayout>,
    /// Gap in mm between parts when `layout` is `print` (default 6). Must be finite and at least 0.
    pub part_spacing_mm: Option<f32>,
    /// Automatically rotate printable parts onto their flattest low-overhang face when `layout`
    /// is `print` (default true).
    pub auto_orient: Option<bool>,
    /// Printer build volume `[x, y, z]` in mm used for `layout: "print"` auto-orientation and bed
    /// packing (default `[220, 220, 220]`).
    pub bed_size_mm: Option<[f32; 3]>,
    /// Maximum self-supporting overhang angle from vertical in degrees used when `auto_orient` is
    /// true (default 45).
    pub overhang_angle_deg: Option<f32>,
    /// Optional parameter overrides evaluated on a throwaway copy (leaving the loaded design
    /// untouched).
    pub params: Option<ParamOverrides>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AnalyzeStressRequest {
    /// Name of a `.stress()` case of the script. The other load fields given here replace those of
    /// the case. Without `stress_name`, `part` and `force_n`, the script's first case is used.
    pub stress_name: Option<String>,
    /// Name of the part to analyze. Required together with `force_n` unless a `.stress()` case is
    /// used. Another part than that of the case drops the case's `point_mm` and `layer_normal`.
    pub part: Option<String>,
    /// Static force vector `[fx, fy, fz]` in Newtons (world coordinates, must be non-zero). Required
    /// together with `part` unless a `.stress()` case is used.
    pub force_n: Option<[f32; 3]>,
    /// Optional load application point `[x, y, z]` in world mm. Defaults to the end opposite the
    /// support.
    pub point_mm: Option<[f32; 3]>,
    /// Fixed support region: `auto` (default, joint anchor or bed contact), `bed_contact`,
    /// `min_x`, `max_x`, `min_y`, `max_y`, `min_z`, or `max_z`.
    pub support: Option<SupportMode>,
    /// Direction `[x, y, z]` in world coordinates in which the FDM layers of the part are stacked,
    /// for the layer-line check. Defaults to the part's `print_up`, which is +Z unless declared.
    pub layer_normal: Option<[f32; 3]>,
    /// Minimum target safety factor (must be > 0, default 1.5). Values below this trigger a
    /// warning and mark the verdict as marginal/failing.
    pub min_safety_factor: Option<f32>,
    /// Solver and display mesh resolution: `fast`, `standard` (default), or `fine`.
    pub resolution: Option<StressResolution>,
    /// Optional parts to render translucent in the stress heatmap PNG and live GUI Stress view so
    /// internal stress regions stay visible.
    pub ghost_parts: Option<Vec<String>>,
    /// Optional parts to hide in the stress heatmap PNG and live GUI Stress view.
    pub hide_parts: Option<Vec<String>>,
    /// Attach a 2-view FEA stress heatmap PNG (default true). A red arrow marks the load, a green pin
    /// the support and an amber ring the most stressed point.
    pub render_heatmap: Option<bool>,
    /// Primary view for the stress heatmap: `iso` (default), `front`, `back`, `left`, `right`,
    /// `top` or `bottom`.
    pub view: Option<String>,
    /// Use an orthographic (parallel) projection for the stress heatmap (default false).
    pub orthographic: Option<bool>,
    /// Width of the stress heatmap image in pixels (default 1024).
    pub width: Option<u32>,
    /// Height of the stress heatmap image in pixels (default 384 for 2 side-by-side views).
    pub height: Option<u32>,
    /// Also write the stress heatmap PNG to this path.
    pub save_to_path: Option<String>,
}

#[derive(Debug, Clone, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GetBuildGuideRequest {
    /// Attach a multi-step visual assembly sheet PNG showing parts installed step-by-step
    /// (default true).
    pub render_steps: Option<bool>,
    /// Moment of every step to show, from 0 (parts at the start of their approach) to 1 (parts
    /// seated, default). Below 1, dashed cyan lines lead to where the moving parts end up.
    pub step_progress: Option<f32>,
    /// Camera preset for the step-by-step assembly sheet: `iso` (default), `front`, `back`,
    /// `left`, `right`, `top` or `bottom`.
    pub view: Option<String>,
    /// Use an orthographic (parallel) projection for the assembly steps (default false).
    pub orthographic: Option<bool>,
    /// Width of the assembly step sheet in pixels (default 1024).
    pub width: Option<u32>,
    /// Height of the assembly step sheet in pixels. Defaults to a 4:3 cell aspect ratio.
    pub height: Option<u32>,
    /// Optional 1-based step numbers to include in the visual assembly sheet (1 to 8 unique valid
    /// step numbers, in caller order). Useful when an assembly has more than 8 steps.
    pub steps: Option<Vec<usize>>,
    /// Optional parameter overrides evaluated on a throwaway copy (leaving the loaded design
    /// untouched).
    pub params: Option<ParamOverrides>,
    /// Optional `.md` path to write the Markdown build guide to.
    pub save_markdown_to: Option<String>,
    /// Optional `.png` path to write the step-by-step assembly image to.
    pub save_image_to: Option<String>,
}
