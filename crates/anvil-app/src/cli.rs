//! CLI argument definitions (`clap`) and headless subcommand runners.

use crate::strength::{Safety, format_safety_factor};
use anvil_core::{
    Assembly, AssemblyStep, BomItem, ContactMode, DEFAULT_BRIDGE_PORT, DEFAULT_PRINT_SPACING_MM,
    ExportFormat, ExportLayout, LoadCase, ParamOverrides, PrintMode, PrintabilityReport, SimResult,
    StressReport, StressResolution, SupportMode,
};
use anvil_render::{OffscreenRenderer, RenderOptions, SectionPlane, ViewPreset};
use anyhow::{Context, Result, bail};
use clap::{ArgAction, Args, Parser, Subcommand, ValueEnum};
use glam::Vec3;
use serde::Serialize;
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

#[derive(Parser, Debug)]
#[command(
    name = "anvil",
    version,
    about = "Anvil parametric CAD, rigid-body physics, and FDM printability studio"
)]
pub struct Cli {
    #[command(subcommand)]
    pub command: Option<Commands>,
}

#[derive(Subcommand, Debug)]
pub enum Commands {
    /// Launch the interactive native desktop CAD GUI and localhost MCP bridge.
    Open(OpenArgs),
    /// Run the Anvil MCP server over stdio (logs strictly to stderr).
    Mcp(McpArgs),
    /// Render a CAD script headlessly to a PNG image or 2x2 contact sheet.
    Render(RenderArgs),
    /// Run a rigid-body physics simulation test on a CAD script.
    ///
    /// Exits with a failure only when the test status is `failed`; both `passed` and `completed`
    /// exit with success.
    Sim(SimArgs),
    /// Analyze FDM 3D-printability (overhangs, bed fit, thin walls, clearances).
    ///
    /// Exits with a failure when a part exceeds the bed, has an open mesh or loose floating
    /// geometry, or when the assembly as a whole has warnings.
    Check(CheckArgs),
    /// Export an assembly to binary STL or 3MF.
    Export(ExportArgs),
    /// Estimate the stress in one part under a static load, and its safety factors in the plane of
    /// the print layers and across them.
    ///
    /// Succeeds whenever the part could be analyzed, also when it is expected to fail.
    Stress(StressArgs),
    /// Generate the build guide: printed parts, hardware and assembly steps.
    Guide(GuideArgs),
}

#[derive(Args, Debug, Clone)]
pub struct OpenArgs {
    /// Optional `.js` parametric script to open on startup.
    pub file: Option<PathBuf>,
    /// Localhost port for the MCP HTTP bridge.
    #[arg(long, default_value_t = DEFAULT_BRIDGE_PORT)]
    pub port: u16,
    /// Disable the localhost MCP HTTP bridge.
    #[arg(long)]
    pub no_bridge: bool,
    /// Tell the user that an agent is about to send a design. Set by `anvil mcp` for the window
    /// that it opens.
    #[arg(long)]
    pub waiting: bool,
    /// Opaque token that the bridge reports in `GET /health`, so that the process that launched
    /// this window can recognize it.
    #[arg(long, hide = true)]
    pub token: Option<String>,
}

impl Default for OpenArgs {
    fn default() -> Self {
        Self {
            file: None,
            port: DEFAULT_BRIDGE_PORT,
            no_bridge: false,
            waiting: false,
            token: None,
        }
    }
}

#[derive(Args, Debug, Clone)]
pub struct McpArgs {
    /// Port of a running `anvil` GUI HTTP bridge.
    #[arg(long, default_value_t = DEFAULT_BRIDGE_PORT)]
    pub port: u16,
    /// Run MCP in headless mode without connecting to a GUI bridge.
    #[arg(long)]
    pub no_bridge: bool,
    /// Optional `.js` script to load when starting the MCP server.
    #[arg(long)]
    pub script: Option<PathBuf>,
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CliView {
    Iso,
    Front,
    Back,
    Left,
    #[value(alias = "side")]
    Right,
    Top,
    Bottom,
    Sheet,
}

impl From<CliView> for ViewPreset {
    /// Single view that stands for `view`, which is the first one of a sheet.
    fn from(view: CliView) -> Self {
        match view {
            CliView::Iso | CliView::Sheet => ViewPreset::Iso,
            CliView::Front => ViewPreset::Front,
            CliView::Back => ViewPreset::Back,
            CliView::Left => ViewPreset::Left,
            CliView::Right => ViewPreset::Right,
            CliView::Top => ViewPreset::Top,
            CliView::Bottom => ViewPreset::Bottom,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CliSectionAxis {
    X,
    Y,
    Z,
}

impl CliSectionAxis {
    fn index(self) -> usize {
        self as usize
    }

    pub fn unit_vec(self) -> [f32; 3] {
        match self {
            Self::X => [1.0, 0.0, 0.0],
            Self::Y => [0.0, 1.0, 0.0],
            Self::Z => [0.0, 0.0, 1.0],
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CliContactMode {
    Hybrid,
    Kinematic,
    Full,
}

impl From<CliContactMode> for ContactMode {
    fn from(mode: CliContactMode) -> Self {
        match mode {
            CliContactMode::Hybrid => ContactMode::Hybrid,
            CliContactMode::Kinematic => ContactMode::KinematicCoupled,
            CliContactMode::Full => ContactMode::FullContact,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CliExportFormat {
    Stl,
    #[value(name = "3mf")]
    ThreeMf,
}

impl From<CliExportFormat> for ExportFormat {
    fn from(fmt: CliExportFormat) -> Self {
        match fmt {
            CliExportFormat::Stl => ExportFormat::Stl,
            CliExportFormat::ThreeMf => ExportFormat::ThreeMf,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CliExportLayout {
    /// Parts where the design has them.
    Assembled,
    /// Parts side by side, each resting on the print bed.
    Print,
}

impl From<CliExportLayout> for ExportLayout {
    fn from(layout: CliExportLayout) -> Self {
        match layout {
            CliExportLayout::Assembled => ExportLayout::Assembled,
            CliExportLayout::Print => ExportLayout::Print,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
#[value(rename_all = "snake_case")]
pub enum CliSupport {
    /// The joint that holds the part, or else its lowest face.
    Auto,
    /// Lowest face, resting on the bed or desk.
    BedContact,
    MinX,
    MaxX,
    MinY,
    MaxY,
    MinZ,
    MaxZ,
}

impl From<CliSupport> for SupportMode {
    fn from(support: CliSupport) -> Self {
        match support {
            CliSupport::Auto => SupportMode::Auto,
            CliSupport::BedContact => SupportMode::BedContact,
            CliSupport::MinX => SupportMode::MinX,
            CliSupport::MaxX => SupportMode::MaxX,
            CliSupport::MinY => SupportMode::MinY,
            CliSupport::MaxY => SupportMode::MaxY,
            CliSupport::MinZ => SupportMode::MinZ,
            CliSupport::MaxZ => SupportMode::MaxZ,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
#[value(rename_all = "snake_case")]
pub enum CliStressResolution {
    Fast,
    Standard,
    Fine,
}

impl From<CliStressResolution> for StressResolution {
    fn from(res: CliStressResolution) -> Self {
        match res {
            CliStressResolution::Fast => StressResolution::Fast,
            CliStressResolution::Standard => StressResolution::Standard,
            CliStressResolution::Fine => StressResolution::Fine,
        }
    }
}

#[derive(Args, Debug, Clone)]
pub struct RenderArgs {
    /// Path to the `.js` CAD script.
    pub file: PathBuf,
    /// Output PNG path.
    #[arg(long)]
    pub out: PathBuf,
    /// Camera preset or `sheet` for a 2x2 contact sheet.
    #[arg(long, value_enum, default_value_t = CliView::Iso)]
    pub view: CliView,
    /// Use an orthographic (parallel) projection instead of perspective.
    #[arg(long = "ortho")]
    pub orthographic: bool,
    /// Image width in pixels.
    #[arg(long, default_value_t = 1024)]
    pub width: u32,
    /// Image height in pixels.
    #[arg(long, default_value_t = 768)]
    pub height: u32,
    /// Explode factor (`0.0` = assembled).
    #[arg(long, default_value_t = 0.0)]
    pub explode: f32,
    /// Enable overhang heatmap shading.
    #[arg(long)]
    pub heatmap: bool,
    /// Maximum unsupported overhang angle from vertical (degrees).
    #[arg(long, default_value_t = 45.0, value_parser = parse_overhang_angle)]
    pub overhang_angle: f32,
    /// Section cutting plane axis.
    #[arg(long, value_enum)]
    pub section_axis: Option<CliSectionAxis>,
    /// Section cutting plane offset along the chosen axis in mm (defaults to the center of the
    /// assembly).
    #[arg(long, requires = "section_axis", allow_hyphen_values = true, value_parser = parse_finite)]
    pub section_offset: Option<f32>,
    /// Hide the build-plate grid and origin axes.
    #[arg(long)]
    pub no_grid: bool,
    /// Hide non-printable payload parts.
    #[arg(long)]
    pub no_payloads: bool,
    /// Override a script parameter (`key=value`). Repeatable.
    #[arg(long = "param", value_parser = parse_param_override, action = ArgAction::Append)]
    pub params: Vec<(String, f64)>,
}

#[derive(Args, Debug, Clone)]
pub struct SimArgs {
    /// Path to the `.js` CAD script.
    pub file: PathBuf,
    /// Name of the simulation test defined in the script (defaults to first test).
    #[arg(long)]
    pub test: Option<String>,
    /// Override the test's contact mode.
    #[arg(long, value_enum)]
    pub mode: Option<CliContactMode>,
    /// Print the full [`SimResult`] as JSON.
    #[arg(long)]
    pub json: bool,
    /// Override a script parameter (`key=value`). Repeatable.
    #[arg(long = "param", value_parser = parse_param_override, action = ArgAction::Append)]
    pub params: Vec<(String, f64)>,
}

#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq, Default)]
#[value(rename_all = "kebab-case")]
pub enum CliPrintMode {
    /// Each printable part rests on its own lowest Z plane.
    #[default]
    Separate,
    /// All printable parts share one global build plate at the assembly's lowest Z.
    InPlace,
}

impl From<CliPrintMode> for PrintMode {
    fn from(mode: CliPrintMode) -> Self {
        match mode {
            CliPrintMode::Separate => PrintMode::Separate,
            CliPrintMode::InPlace => PrintMode::InPlace,
        }
    }
}

/// Optional assembly-level conditions that make `anvil check` exit non-zero when requested via
/// `--fail-on`.
#[derive(ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
#[value(rename_all = "kebab-case")]
pub enum CheckFailRule {
    /// Fail when any non-`fixed` clearance pair is tighter than `--clearance` or overlapping.
    Clearance,
    /// Fail when the evaluated multi-part layout exceeds `--bed` even if individual parts fit.
    Layout,
}

#[derive(Args, Debug, Clone)]
pub struct CheckArgs {
    /// Path to the `.js` CAD script.
    pub file: PathBuf,
    /// Extruder nozzle diameter in mm.
    #[arg(long, default_value_t = 0.4, allow_hyphen_values = true, value_parser = parse_positive)]
    pub nozzle: f32,
    /// Maximum unsupported overhang angle from vertical (degrees).
    #[arg(long, default_value_t = 45.0, allow_hyphen_values = true, value_parser = parse_overhang_angle)]
    pub overhang: f32,
    /// Print bed dimensions `X,Y,Z` in mm.
    #[arg(long, value_parser = parse_bed_size, default_value = "220,220,220")]
    pub bed: [f32; 3],
    /// Minimum desired clearance between separate parts (mm).
    #[arg(long, default_value_t = 0.2, allow_hyphen_values = true, value_parser = parse_non_negative)]
    pub clearance: f32,
    /// Turn each part onto its best print face and pack on the bed before checking.
    #[arg(long)]
    pub auto_orient: bool,
    /// How printable parts sit on the build plate (`separate` or `in-place`).
    #[arg(long, value_enum, default_value_t = CliPrintMode::Separate)]
    pub print_mode: CliPrintMode,
    /// Additional conditions that trigger a non-zero exit code (comma-separated: `clearance`, `layout`).
    #[arg(long, value_enum, value_delimiter = ',')]
    pub fail_on: Vec<CheckFailRule>,
    /// Print the full [`PrintabilityReport`] as JSON.
    #[arg(long)]
    pub json: bool,
    /// Override a script parameter (`key=value`). Repeatable.
    #[arg(long = "param", value_parser = parse_param_override, action = ArgAction::Append)]
    pub params: Vec<(String, f64)>,
}

#[derive(Args, Debug, Clone)]
pub struct ExportArgs {
    /// Path to the `.js` CAD script.
    pub file: PathBuf,
    /// Output STL or 3MF file path.
    #[arg(long)]
    pub out: PathBuf,
    /// Output format (inferred from `--out` extension when omitted).
    #[arg(long, value_enum)]
    pub format: Option<CliExportFormat>,
    /// Where the parts go in the exported file.
    #[arg(long, value_enum, default_value_t = CliExportLayout::Assembled)]
    pub layout: CliExportLayout,
    /// Gap between the parts of the `print` layout in mm.
    #[arg(long, value_name = "MM", default_value_t = DEFAULT_PRINT_SPACING_MM, allow_hyphen_values = true, value_parser = parse_non_negative)]
    pub spacing: f32,
    /// Include non-printable payload parts in the exported file.
    #[arg(long)]
    pub include_payloads: bool,
    /// Disable overhang-based auto-orientation in `print` layout (still honours declared `print_up`).
    #[arg(long)]
    pub no_auto_orient: bool,
    /// Printer build volume `X,Y,Z` in mm used for `print` layout auto-orientation and bed packing.
    #[arg(long, value_name = "X,Y,Z", default_value = "220,220,220", value_parser = parse_bed_size)]
    pub bed: [f32; 3],
    /// Maximum overhang angle from vertical (degrees) used for `print` auto-orientation.
    #[arg(long, value_name = "DEG", default_value_t = 45.0, value_parser = parse_overhang_angle)]
    pub overhang: f32,
    /// Override a script parameter (`key=value`). Repeatable.
    #[arg(long = "param", value_parser = parse_param_override, action = ArgAction::Append)]
    pub params: Vec<(String, f64)>,
}

#[derive(Args, Debug, Clone)]
pub struct StressArgs {
    /// Path to the `.js` CAD script.
    pub file: PathBuf,
    /// Name of a declared `.stress()` load case in the script.
    #[arg(long)]
    pub case: Option<String>,
    /// Name of the part to analyze (required unless `--case` is provided).
    #[arg(long, required_unless_present = "case")]
    pub part: Option<String>,
    /// Force on the part `X,Y,Z` in N, in world directions (required unless `--case` is provided).
    #[arg(
        long,
        value_name = "X,Y,Z",
        allow_hyphen_values = true,
        value_parser = parse_vec3,
        required_unless_present = "case"
    )]
    pub force: Option<[f32; 3]>,
    /// Where the force acts `X,Y,Z` in world mm (defaults to the end opposite the support).
    #[arg(long, value_name = "X,Y,Z", allow_hyphen_values = true, value_parser = parse_vec3)]
    pub point: Option<[f32; 3]>,
    /// Where the part is held (defaults to the case's support, or `auto`).
    #[arg(long, value_enum)]
    pub support: Option<CliSupport>,
    /// FDM print-bed up vector `X,Y,Z` in world coordinates (overrides the part's `print_up`).
    #[arg(
        long,
        value_name = "X,Y,Z",
        allow_hyphen_values = true,
        value_parser = parse_nonzero_vec3
    )]
    pub layer_normal: Option<[f32; 3]>,
    /// Solver & heatmap display mesh resolution (`fast`, `standard`, or `fine`).
    #[arg(long, value_enum)]
    pub resolution: Option<CliStressResolution>,
    /// Minimum target safety factor (must be > 0, default 1.5).
    #[arg(long, allow_hyphen_values = true, value_parser = parse_positive)]
    pub min_sf: Option<f32>,
    /// Render the assembly to this PNG file, with the part colored by stress.
    #[arg(long, value_name = "HEATMAP.png")]
    pub out: Option<PathBuf>,
    /// Camera preset of the heatmap, or `sheet` for a 2x2 contact sheet.
    #[arg(long, value_enum, default_value_t = CliView::Iso)]
    pub view: CliView,
    /// Use an orthographic (parallel) projection for the heatmap instead of perspective.
    #[arg(long = "ortho")]
    pub orthographic: bool,
    /// Print the full [`StressReport`] as JSON.
    #[arg(long)]
    pub json: bool,
    /// Override a script parameter (`key=value`). Repeatable.
    #[arg(long = "param", value_parser = parse_param_override, action = ArgAction::Append)]
    pub params: Vec<(String, f64)>,
}

#[derive(Args, Debug, Clone)]
pub struct GuideArgs {
    /// Path to the `.js` CAD script.
    pub file: PathBuf,
    /// Write the guide to this Markdown file instead of printing it.
    #[arg(long, value_name = "GUIDE.md")]
    pub out: Option<PathBuf>,
    /// Print the hardware, the steps and the Markdown text as JSON.
    #[arg(long)]
    pub json: bool,
    /// Override a script parameter (`key=value`). Repeatable.
    #[arg(long = "param", value_parser = parse_param_override, action = ArgAction::Append)]
    pub params: Vec<(String, f64)>,
}

pub fn parse_param_override(raw: &str) -> Result<(String, f64), String> {
    let (key, val) = raw
        .split_once('=')
        .ok_or_else(|| format!("expected `key=value`, got `{raw}`"))?;
    let key = key.trim();
    if key.is_empty() {
        return Err(format!("parameter name cannot be empty in `{raw}`"));
    }
    let value: f64 = val
        .trim()
        .parse()
        .map_err(|_| format!("invalid numeric value `{val}` for parameter `{key}`"))?;
    if !value.is_finite() {
        return Err(format!("parameter `{key}` must be finite, got `{val}`"));
    }
    Ok((key.to_owned(), value))
}

pub fn parse_bed_size(raw: &str) -> Result<[f32; 3], String> {
    let parts: Vec<&str> = raw.split(',').map(str::trim).collect();
    if parts.len() != 3 {
        return Err(format!(
            "expected bed dimensions `X,Y,Z` (e.g. `220,220,220`), got `{raw}`"
        ));
    }
    let mut dims = [0.0_f32; 3];
    for (i, part) in parts.iter().enumerate() {
        let v: f32 = part
            .parse()
            .map_err(|_| format!("invalid bed dimension `{part}` in `{raw}`"))?;
        if !(v.is_finite() && v > 0.0) {
            return Err(format!("bed dimensions must be positive, got `{part}`"));
        }
        dims[i] = v;
    }
    Ok(dims)
}

fn parse_vec3(raw: &str) -> Result<[f32; 3], String> {
    let invalid = || format!("expected three finite numbers `X,Y,Z` (e.g. `0,-10,0`), got `{raw}`");
    let numbers: Vec<f32> = raw
        .split(',')
        .map(parse_finite)
        .collect::<Result<_, _>>()
        .map_err(|_| invalid())?;
    numbers.try_into().map_err(|_| invalid())
}

fn parse_nonzero_vec3(raw: &str) -> Result<[f32; 3], String> {
    let v = parse_vec3(raw)?;
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if !(len.is_finite() && len > 1e-6) {
        return Err(format!("expected a non-zero vector `X,Y,Z`, got `{raw}`"));
    }
    Ok([v[0] / len, v[1] / len, v[2] / len])
}

fn parse_finite(raw: &str) -> Result<f32, String> {
    raw.trim()
        .parse()
        .ok()
        .filter(|v: &f32| v.is_finite())
        .ok_or_else(|| format!("expected a finite number, got `{raw}`"))
}

fn parse_positive(raw: &str) -> Result<f32, String> {
    Some(parse_finite(raw)?)
        .filter(|&v| v > 0.0)
        .ok_or_else(|| format!("must be greater than 0, got `{raw}`"))
}

fn parse_non_negative(raw: &str) -> Result<f32, String> {
    Some(parse_finite(raw)?)
        .filter(|&v| v >= 0.0)
        .ok_or_else(|| format!("must not be negative, got `{raw}`"))
}

fn parse_overhang_angle(raw: &str) -> Result<f32, String> {
    Some(parse_finite(raw)?)
        .filter(|v| (0.0..90.0).contains(v))
        .ok_or_else(|| format!("must be at least 0 and below 90 degrees, got `{raw}`"))
}

pub fn build_param_overrides(pairs: &[(String, f64)]) -> ParamOverrides {
    pairs.iter().cloned().collect()
}

pub fn load_and_evaluate(file: &Path, params: &[(String, f64)]) -> Result<Assembly> {
    let overrides = build_param_overrides(params);
    load_and_evaluate_overrides(file, &overrides)
}

fn load_and_evaluate_overrides(file: &Path, overrides: &ParamOverrides) -> Result<Assembly> {
    let script = std::fs::read_to_string(file)
        .with_context(|| format!("failed reading script {}", file.display()))?;
    let assembly = anvil_cad::evaluate_script(&script, overrides)
        .with_context(|| format!("failed evaluating script {}", file.display()))?;
    let known: Vec<&str> = assembly.params.iter().map(|p| p.name.as_str()).collect();
    if let Some(name) = overrides.keys().find(|name| !known.contains(&name.as_str())) {
        bail!(
            "{} has no parameter `{name}` (available: {})",
            file.display(),
            known.join(", ")
        );
    }
    Ok(assembly)
}

pub fn resolve_export_format(
    out: &Path,
    explicit: Option<CliExportFormat>,
) -> Result<ExportFormat> {
    if let Some(fmt) = explicit {
        return Ok(fmt.into());
    }
    let ext = out
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase);
    match ext.as_deref() {
        Some("stl") => Ok(ExportFormat::Stl),
        Some("3mf") => Ok(ExportFormat::ThreeMf),
        Some(other) => bail!(
            "cannot infer export format from extension `.{other}`; pass `--format stl` or `--format 3mf`"
        ),
        None => bail!(
            "output path {} has no extension; pass `--format stl` or `--format 3mf`",
            out.display()
        ),
    }
}

#[derive(Debug, Clone)]
pub struct RenderOutputSummary {
    pub bytes: usize,
    pub assembly_name: String,
    pub out_path: PathBuf,
}

pub fn run_render(args: &RenderArgs) -> Result<RenderOutputSummary> {
    let assembly = load_and_evaluate(&args.file, &args.params)?;
    let section_plane = args.section_axis.map(|axis| {
        let center = assembly.bounds().center()[axis.index()];
        SectionPlane::new(axis.unit_vec(), args.section_offset.unwrap_or(center))
    });
    let opts = RenderOptions {
        width: args.width,
        height: args.height,
        section_plane,
        explode_factor: args.explode,
        show_grid: !args.no_grid,
        show_payloads: !args.no_payloads,
        overhang_heatmap: args.heatmap,
        overhang_angle_deg: args.overhang_angle,
        orthographic: args.orthographic,
        ..RenderOptions::default()
    };

    let bytes = render_to_file(&assembly, args.view, opts, &args.out)?;
    Ok(RenderOutputSummary {
        bytes,
        assembly_name: assembly.name,
        out_path: args.out.clone(),
    })
}

/// Renders `view` of an assembly to a PNG file and returns its size in bytes.
fn render_to_file(
    assembly: &Assembly,
    view: CliView,
    opts: RenderOptions,
    out: &Path,
) -> Result<usize> {
    let opts = RenderOptions {
        view: view.into(),
        ..opts
    };
    let renderer = OffscreenRenderer::new();
    let png = if view == CliView::Sheet {
        renderer.render_contact_sheet(assembly, &ViewPreset::CONTACT_SHEET, &opts)?
    } else {
        renderer.render_png(assembly, &opts)?
    };
    write_file(out, &png)?;
    Ok(png.len())
}

/// Writes a file, creating the directories that lead to it.
pub fn write_file(path: &Path, contents: impl AsRef<[u8]>) -> Result<()> {
    let create_parent = || match path.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => std::fs::create_dir_all(parent),
        _ => Ok(()),
    };
    create_parent()
        .and_then(|()| std::fs::write(path, contents))
        .with_context(|| format!("failed writing {}", path.display()))
}

pub fn run_sim(args: &SimArgs) -> Result<SimResult> {
    let mut assembly = load_and_evaluate(&args.file, &args.params)?;
    let selected_test = match args.test.as_deref() {
        Some(name) => Some(assembly.test_by_name(name).cloned().with_context(|| {
            let known: Vec<&str> = assembly.tests.iter().map(|t| t.name.as_str()).collect();
            format!("no test named '{name}' (available: {known:?})")
        })?),
        None => assembly.tests.first().cloned(),
    };
    if let Some(test) = &selected_test
        && !test.params.is_empty()
    {
        let mut merged = test.params.clone();
        merged.extend(args.params.iter().cloned());
        if !assembly.params_match(&merged) {
            assembly = load_and_evaluate_overrides(&args.file, &merged)?;
        }
    }
    let override_test = if let Some(mode) = args.mode {
        let mut test = match args.test.as_deref() {
            Some(name) => assembly.test_by_name(name).cloned().with_context(|| {
                let known: Vec<&str> = assembly.tests.iter().map(|t| t.name.as_str()).collect();
                format!("no test named '{name}' (available: {known:?})")
            })?,
            None => assembly.tests.first().cloned().unwrap_or_default(),
        };
        test.contact_mode = mode.into();
        Some(test)
    } else {
        None
    };

    anvil_sim::run_simulation_with_options(
        &assembly,
        args.test.as_deref(),
        override_test,
        anvil_sim::SimRunOptions {
            timeout: None,
            check_hook: Some(&anvil_cad::evaluate_sim_check),
        },
    )
}

pub fn run_check(args: &CheckArgs) -> Result<PrintabilityReport> {
    let print_mode: PrintMode = args.print_mode.into();
    if print_mode == PrintMode::InPlace && args.auto_orient {
        bail!("--print-mode in-place cannot be combined with --auto-orient");
    }
    let assembly = load_and_evaluate(&args.file, &args.params)?;
    let poses = args.auto_orient.then(|| {
        anvil_sim::compute_optimal_print_layout_for_bed(
            &assembly,
            args.overhang,
            DEFAULT_PRINT_SPACING_MM,
            Some([args.bed[0], args.bed[1]]),
        )
    });
    Ok(anvil_sim::analyze_printability_with_mode(
        &assembly,
        poses.as_ref(),
        print_mode,
        args.nozzle,
        args.overhang,
        args.bed,
        args.clearance,
    ))
}

/// Lists every failing condition for `anvil check`.
///
/// Intrinsic part defects (no printable parts, non-watertight mesh, floating shells, or an
/// individual part exceeding the bed) always fail. Assembly clearances and multi-part layout fit
/// fail only when explicitly requested in `fail_on`.
pub fn check_failures(report: &PrintabilityReport, fail_on: &[CheckFailRule]) -> Vec<String> {
    let mut failures = Vec::new();
    if report.parts.is_empty() {
        failures.push("no printable parts".to_string());
    }
    for part in &report.parts {
        if !part.watertight {
            failures.push(format!("'{}' is not watertight", part.name));
        }
        if part.floating_parts {
            failures.push(format!("'{}' has floating shell(s)", part.name));
        }
        if !anvil_sim::part_fits_bed(part.size_mm, report.bed_size_mm) {
            failures.push(format!("'{}' exceeds the print bed", part.name));
        }
    }
    if fail_on.contains(&CheckFailRule::Clearance) {
        let bad_pairs: Vec<&str> = report
            .clearances
            .iter()
            .filter(|c| c.status != "ok" && c.relation.as_deref() != Some("fixed"))
            .map(|c| c.status.as_str())
            .collect();
        if !bad_pairs.is_empty() {
            failures.push(format!(
                "{} clearance issue(s) (--fail-on clearance)",
                bad_pairs.len()
            ));
        }
    }
    if fail_on.contains(&CheckFailRule::Layout) && !report.layout_fits_bed {
        failures.push("multi-part layout exceeds the print bed (--fail-on layout)".to_string());
    }
    failures
}

/// Whether `anvil check` succeeds under the requested `fail_on` rules.
pub fn check_passes(report: &PrintabilityReport, fail_on: &[CheckFailRule]) -> bool {
    check_failures(report, fail_on).is_empty()
}

#[derive(Debug, Clone)]
pub struct ExportOutputSummary {
    pub bytes: usize,
    pub format: ExportFormat,
    pub layout: ExportLayout,
    pub assembly_name: String,
    pub out_path: PathBuf,
}

pub fn run_export(args: &ExportArgs) -> Result<ExportOutputSummary> {
    let format = resolve_export_format(&args.out, args.format)?;
    let assembly = load_and_evaluate(&args.file, &args.params)?;
    let layout: ExportLayout = args.layout.into();
    let bytes = if layout == ExportLayout::Print {
        let poses = anvil_sim::compute_print_export_poses(
            &assembly,
            !args.no_auto_orient,
            args.include_payloads,
            args.overhang,
            args.spacing,
            Some([args.bed[0], args.bed[1]]),
        );
        anvil_core::export_assembly_with_poses(
            &assembly,
            &poses,
            &args.out,
            format,
            args.include_payloads,
        )?
    } else {
        anvil_core::export_assembly_with_layout(
            &assembly,
            &args.out,
            format,
            args.include_payloads,
            layout,
            args.spacing,
        )?
    };
    Ok(ExportOutputSummary {
        bytes,
        format,
        layout,
        assembly_name: assembly.name,
        out_path: args.out.clone(),
    })
}

#[derive(Debug, Clone)]
pub struct StressOutput {
    pub report: StressReport,
    /// Size in bytes of the heatmap written to `--out`.
    pub heatmap_bytes: Option<usize>,
}

pub fn run_stress(args: &StressArgs) -> Result<StressOutput> {
    let mut assembly = load_and_evaluate(&args.file, &args.params)?;
    let (load, ghost_parts, hide_parts) = if let Some(case_name) = args.case.as_deref() {
        let initial_case = assembly
            .stress_case_by_name(case_name)
            .cloned()
            .with_context(|| {
                let known: Vec<&str> = assembly
                    .stress_cases
                    .iter()
                    .map(|c| c.name.as_str())
                    .collect();
                format!("no stress case named '{case_name}' (available: {known:?})")
            })?;
        let case = if !initial_case.params.is_empty() {
            let mut merged = initial_case.params.clone();
            merged.extend(args.params.iter().cloned());
            if !assembly.params_match(&merged) {
                assembly = load_and_evaluate_overrides(&args.file, &merged)?;
                assembly
                    .stress_case_by_name(case_name)
                    .cloned()
                    .with_context(|| {
                        format!(
                            "stress case '{case_name}' was not present after applying case params"
                        )
                    })?
            } else {
                initial_case
            }
        } else {
            initial_case
        };
        let mut load = case.load;
        if let Some(part) = &args.part
            && *part != load.part
        {
            // The load point and layer direction of the case only make sense on its own part.
            load.part = part.clone();
            load.point_mm = None;
            load.layer_normal = None;
        }
        if let Some(force) = args.force {
            load.force_n = force;
        }
        if let Some(point) = args.point {
            load.point_mm = Some(point);
        }
        if let Some(support) = args.support {
            load.support = support.into();
        }
        if let Some(layer_normal) = args.layer_normal {
            load.layer_normal = Some(layer_normal);
        }
        if let Some(resolution) = args.resolution {
            load.resolution = resolution.into();
        }
        if let Some(min_sf) = args.min_sf {
            load.min_safety_factor = Some(min_sf);
        }
        (load, case.ghost_parts, case.hide_parts)
    } else {
        let part = args
            .part
            .clone()
            .context("missing required `--part` (or pass `--case <NAME>`)")?;
        let force_n = args
            .force
            .context("missing required `--force` (or pass `--case <NAME>`)")?;
        let load = LoadCase {
            part,
            force_n,
            point_mm: args.point,
            support: args.support.map_or(SupportMode::Auto, Into::into),
            layer_normal: args.layer_normal,
            resolution: args
                .resolution
                .map_or(StressResolution::Standard, Into::into),
            min_safety_factor: args.min_sf,
        };
        (load, Vec::new(), Vec::new())
    };
    let analysis = anvil_sim::analyze_stress(&assembly, &load)?;
    let heatmap_bytes = match &args.out {
        Some(out) => {
            let (show_payloads, hidden_parts, opacities) =
                stress_visibility(&assembly, &load.part, &ghost_parts, &hide_parts);
            let severity = BTreeMap::from([(load.part.clone(), analysis.severity_per_triangle)]);
            let fields = analysis
                .stress_field
                .map(|field| BTreeMap::from([(load.part, field)]));
            let opts = RenderOptions {
                width: 1024,
                height: 768,
                orthographic: args.orthographic,
                show_payloads,
                hidden_parts,
                part_opacity_overrides: Some(opacities),
                stress_heatmap: Some(severity),
                stress_fields: fields,
                ..RenderOptions::default()
            };
            Some(render_to_file(&assembly, args.view, opts, out)?)
        }
        None => None,
    };
    Ok(StressOutput {
        report: analysis.report,
        heatmap_bytes,
    })
}

/// Whether the heatmap of `part` shows payloads, which parts are excluded from bounds/rendering,
/// and how opaque it draws every part so surroundings do not cover the stress.
fn stress_visibility(
    assembly: &Assembly,
    part: &str,
    ghost_parts: &[String],
    hide_parts: &[String],
) -> (bool, std::collections::BTreeSet<String>, BTreeMap<String, f32>) {
    let lists = |names: &[String], name: &str| names.iter().any(|listed| listed == name);
    let auto_ghost = ghost_parts.is_empty();
    let mut hidden_parts = std::collections::BTreeSet::new();
    let opacities = assembly
        .parts
        .iter()
        .map(|p| {
            let opacity = if p.name == part {
                1.0
            } else if lists(hide_parts, &p.name) {
                hidden_parts.insert(p.name.clone());
                0.0
            } else if lists(ghost_parts, &p.name) {
                0.16
            } else if auto_ghost {
                0.18
            } else {
                1.0
            };
            (p.name.clone(), opacity)
        })
        .collect();
    let show_payloads = assembly
        .parts
        .iter()
        .any(|p| p.is_payload && (p.name == part || lists(ghost_parts, &p.name)));
    (show_payloads, hidden_parts, opacities)
}

/// Everything needed to build an assembly, as printed by `anvil guide --json`.
#[derive(Debug, Clone, Serialize)]
pub struct BuildGuide {
    pub assembly: String,
    pub bom: Vec<BomItem>,
    pub steps: Vec<AssemblyStep>,
    pub markdown: String,
}

pub fn run_guide(args: &GuideArgs) -> Result<BuildGuide> {
    let assembly = load_and_evaluate(&args.file, &args.params)?;
    let guide = BuildGuide {
        steps: assembly.effective_build_steps(),
        markdown: assembly.build_guide_markdown(),
        assembly: assembly.name,
        bom: assembly.bom,
    };
    if let Some(out) = &args.out {
        write_file(out, &guide.markdown)?;
    }
    Ok(guide)
}

pub fn format_stress_report(report: &StressReport) -> String {
    let point = |[x, y, z]: [f32; 3]| format!("({x:.1}, {y:.1}, {z:.1})");
    let mut out = String::new();
    let badge = Safety::of_report(report).badge();
    let _ = writeln!(
        out,
        "[{badge}] `{}` ({}, {:.0}% infill) under {} N",
        report.part,
        report.material,
        report.infill * 100.0,
        point(report.force_n)
    );
    let _ = writeln!(
        out,
        "  Load at {} mm, held at {} mm",
        point(report.load_point_mm),
        point(report.support_point_mm)
    );
    if !report.support_source.is_empty() || !report.load_source.is_empty() {
        let _ = writeln!(
            out,
            "  Support: {} | Load source: {}",
            report.support_source, report.load_source
        );
    }
    for (name, stress, strength, factor) in [
        (
            "Peak von Mises stress",
            report.max_stress_mpa,
            report.effective_yield_mpa,
            report.safety_factor,
        ),
        (
            "Peak layer peel",
            report.max_layer_peel_mpa,
            report.effective_layer_yield_mpa,
            report.layer_safety_factor,
        ),
    ] {
        let _ = writeln!(
            out,
            "  {name}: {stress:.2} of {strength:.1} MPa, safety factor {}",
            format_safety_factor(factor)
        );
    }
    if report.max_layer_shear_mpa > 0.01 {
        let _ = writeln!(
            out,
            "  Peak layer shear: {:.2} MPa",
            report.max_layer_shear_mpa
        );
    }
    if let Some(deflection) = report.max_deflection_mm {
        let _ = writeln!(out, "  Estimated deflection: {deflection:.2} mm");
    }
    if let (Some(load_n), Some(sf)) = (report.buckling_load_n, report.buckling_safety_factor) {
        let _ = writeln!(
            out,
            "  Euler buckling: {load_n:.1} N, safety factor {}",
            format_safety_factor(sf)
        );
    }
    let _ = writeln!(
        out,
        "  Critical point: {} mm",
        point(report.critical_point_mm)
    );
    if !Vec3::from(report.layer_normal).abs_diff_eq(Vec3::Z, 1e-4) {
        let [x, y, z] = report.layer_normal;
        let _ = writeln!(out, "  Layers stacked along ({x:.2}, {y:.2}, {z:.2})");
    }
    if report.confidence == anvil_core::StressConfidence::Low {
        let _ = writeln!(out, "  Confidence: low ({})", report.method);
    }
    if !report.warnings.is_empty() {
        let _ = writeln!(out, "Warnings ({}):", report.warnings.len());
        for warning in &report.warnings {
            let _ = writeln!(out, "  ! {warning}");
        }
    }
    out
}

pub fn format_sim_summary(result: &SimResult) -> String {
    let mut out = String::new();
    let badge = result.status.label();
    let _ = writeln!(
        out,
        "[{badge}] Test `{}` ({:.2}s, mode: {:?})",
        result.test_name, result.duration_s, result.contact_mode
    );
    let _ = writeln!(out, "Summary: {}", result.summary);
    for (title, messages) in [
        ("Failures", &result.failures),
        ("Warnings", &result.warnings),
    ] {
        if !messages.is_empty() {
            let _ = writeln!(out, "{title} ({}):", messages.len());
            for message in messages {
                let _ = writeln!(out, "  ! {message}");
            }
        }
    }
    if let Some(min_c) = result.min_observed_clearance_mm {
        let _ = writeln!(out, "Min observed clearance: {min_c:.3} mm");
    }
    if !result.part_summaries.is_empty() {
        let _ = writeln!(out, "Parts:");
        for part in &result.part_summaries {
            let lin_speed = glam::Vec3::from(part.final_linvel_mm_s).length();
            let ang_speed = glam::Vec3::from(part.final_angvel_deg_s).length();
            let speed = if lin_speed > 0.5 || ang_speed > 1.0 {
                format!(", speed {lin_speed:.1} mm/s / {ang_speed:.1} deg/s")
            } else {
                String::new()
            };
            let _ = writeln!(
                out,
                "  - {}: tilt {:.1} deg, disp {:.2} mm, rot {:.1} net / {:.1} total deg{speed}",
                part.name,
                part.max_tilt_deg,
                part.max_displacement_mm,
                part.net_rotation_deg,
                part.total_rotation_deg
            );
        }
    }
    if !result.force_sweep.is_empty() {
        let _ = writeln!(out, "Force sweep:");
        for entry in &result.force_sweep {
            let reason = match entry.failures.as_slice() {
                [] => String::new(),
                [only] => format!(" — {only}"),
                [first, rest @ ..] => format!(" — {first} (+{} more)", rest.len()),
            };
            let _ = writeln!(
                out,
                "  - {:>5.2} N -> {:<4} (max tilt {:.1} deg, disp {:.2} mm){reason}",
                entry.force_n,
                entry.status.label(),
                entry.max_tilt_deg,
                entry.max_displacement_mm
            );
        }
    }
    if !result.interference_events.is_empty() {
        let _ = writeln!(
            out,
            "Interference events ({}):",
            result.interference_events.len()
        );
        for ev in result.interference_events.iter().take(10) {
            let _ = writeln!(
                out,
                "  - t={:.2}s: `{}` vs `{}` ({:.3} mm)",
                ev.time_s, ev.part_a, ev.part_b, ev.signed_distance_mm
            );
        }
        if result.interference_events.len() > 10 {
            let _ = writeln!(
                out,
                "  ... and {} more",
                result.interference_events.len() - 10
            );
        }
    }
    out
}

pub fn format_printability_report(
    report: &PrintabilityReport,
    fail_on: &[CheckFailRule],
) -> String {
    let mut out = String::new();
    let all_parts_fit = report
        .parts
        .iter()
        .all(|p| anvil_sim::part_fits_bed(p.size_mm, report.bed_size_mm));
    let bed_badge = if !all_parts_fit {
        "EXCEEDS BED"
    } else if !report.layout_fits_bed {
        "LAYOUT EXCEEDS BED"
    } else {
        "FITS BED"
    };
    let mode_tag = match report.print_mode {
        PrintMode::Separate => "separate",
        PrintMode::InPlace => "in-place",
    };
    let _ = writeln!(
        out,
        "[{bed_badge}] Mode {mode_tag} | Nozzle {:.2} mm | Overhang > {:.0} deg | Bed {:.0}x{:.0}x{:.0} mm | Total filament: {:.1} g",
        report.nozzle_mm,
        report.overhang_angle_deg,
        report.bed_size_mm[0],
        report.bed_size_mm[1],
        report.bed_size_mm[2],
        report.total_filament_g
    );
    for part in &report.parts {
        let wall = part
            .min_wall_estimate_mm
            .map_or_else(|| "n/a".to_owned(), |w| format!("{w:.2} mm"));
        let floor = part
            .min_floor_estimate_mm
            .map_or_else(String::new, |f| format!(", min floor {f:.2} mm"));
        let wt = if part.watertight { "watertight" } else { "OPEN" };
        let float_flag = if part.floating_parts { " FLOATING" } else { "" };
        let _ = writeln!(
            out,
            "  - {} ({wt}{float_flag}): {:.1}x{:.1}x{:.1} mm, {:.1} g, overhang {:.1}% (severe {:.1}%), min wall {wall}{floor}, bed contact {:.0} mm^2",
            part.name,
            part.size_mm[0],
            part.size_mm[1],
            part.size_mm[2],
            part.mass_g,
            part.overhang_percent,
            part.severe_overhang_percent,
            part.bed_contact_area_mm2
        );
        for w in &part.warnings {
            let _ = writeln!(out, "      ! {w}");
        }
    }
    if !report.clearances.is_empty() {
        let _ = writeln!(out, "Clearances:");
        for c in &report.clearances {
            let rel = c
                .relation
                .as_deref()
                .map_or_else(String::new, |r| format!(", {r}"));
            let _ = writeln!(
                out,
                "  - `{}` <-> `{}`: {:.3} mm ({}{rel})",
                c.part_a, c.part_b, c.signed_distance_mm, c.status
            );
        }
    }
    if !report.warnings.is_empty() {
        let _ = writeln!(out, "Assembly warnings:");
        for w in &report.warnings {
            let _ = writeln!(out, "  ! {w}");
        }
    }
    let failures = check_failures(report, fail_on);
    if !failures.is_empty() {
        let _ = writeln!(out, "Check failed: {}", failures.join("; "));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn example_path(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(name)
    }

    fn temp_dir(label: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "anvil_app_test_{label}_{}_{nanos}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn cli_parses_all_subcommands_and_flags() {
        // Default (no subcommand)
        let cli = Cli::try_parse_from(["anvil"]).unwrap();
        assert!(cli.command.is_none());

        // open
        let cli =
            Cli::try_parse_from(["anvil", "open", "part.js", "--port", "30000", "--no-bridge"])
                .unwrap();
        match cli.command {
            Some(Commands::Open(args)) => {
                assert_eq!(args.file.as_deref(), Some(Path::new("part.js")));
                assert_eq!(args.port, 30000);
                assert!(args.no_bridge);
                assert!(!args.waiting);
                assert_eq!(args.token, None);
            }
            other => panic!("unexpected {other:?}"),
        }
        let cli = Cli::try_parse_from(["anvil", "open", "--waiting", "--token", "abc"]).unwrap();
        match cli.command {
            Some(Commands::Open(args)) => {
                assert!(args.waiting);
                assert_eq!(args.token.as_deref(), Some("abc"));
                assert!(args.file.is_none());
            }
            other => panic!("unexpected {other:?}"),
        }

        // mcp
        let cli = Cli::try_parse_from([
            "anvil",
            "mcp",
            "--port",
            "28000",
            "--no-bridge",
            "--script",
            "a.js",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Mcp(args)) => {
                assert_eq!(args.port, 28000);
                assert!(args.no_bridge);
                assert_eq!(args.script.as_deref(), Some(Path::new("a.js")));
            }
            other => panic!("unexpected {other:?}"),
        }

        // render with negative section offset and multiple --param flags
        let cli = Cli::try_parse_from([
            "anvil",
            "render",
            "model.js",
            "--out",
            "out.png",
            "--view",
            "sheet",
            "--ortho",
            "--width",
            "640",
            "--height",
            "480",
            "--explode",
            "0.5",
            "--heatmap",
            "--overhang-angle",
            "50.0",
            "--section-axis",
            "y",
            "--section-offset",
            "-12.5",
            "--no-grid",
            "--no-payloads",
            "--param",
            "width=80",
            "--param",
            "tilt_angle=60",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Render(args)) => {
                assert_eq!(args.view, CliView::Sheet);
                assert!(args.orthographic);
                assert_eq!((args.width, args.height), (640, 480));
                assert_eq!(args.explode, 0.5);
                assert!(args.heatmap);
                assert_eq!(args.overhang_angle, 50.0);
                assert_eq!(args.section_axis, Some(CliSectionAxis::Y));
                assert_eq!(args.section_offset, Some(-12.5));
                assert!(args.no_grid && args.no_payloads);
                assert_eq!(args.params.len(), 2);
            }
            other => panic!("unexpected {other:?}"),
        }

        // sim
        let cli = Cli::try_parse_from([
            "anvil",
            "sim",
            "gears.js",
            "--test",
            "gear_drive_test",
            "--mode",
            "kinematic",
            "--json",
            "--param",
            "module=2.5",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Sim(args)) => {
                assert_eq!(args.test.as_deref(), Some("gear_drive_test"));
                assert_eq!(args.mode, Some(CliContactMode::Kinematic));
                assert!(args.json);
                assert_eq!(args.params, vec![("module".into(), 2.5)]);
            }
            other => panic!("unexpected {other:?}"),
        }

        // check
        let cli = Cli::try_parse_from([
            "anvil",
            "check",
            "stand.js",
            "--nozzle",
            "0.6",
            "--overhang",
            "50",
            "--bed",
            "250,210,210",
            "--clearance",
            "0.25",
            "--json",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Check(args)) => {
                assert_eq!(args.nozzle, 0.6);
                assert_eq!(args.overhang, 50.0);
                assert_eq!(args.bed, [250.0, 210.0, 210.0]);
                assert_eq!(args.clearance, 0.25);
                assert!(args.json);
            }
            other => panic!("unexpected {other:?}"),
        }

        // export
        let cli = Cli::try_parse_from([
            "anvil",
            "export",
            "stand.js",
            "--out",
            "stand.3mf",
            "--include-payloads",
            "--layout",
            "print",
            "--spacing",
            "8",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Export(args)) => {
                assert!(args.format.is_none());
                assert!(args.include_payloads);
                assert_eq!(args.layout, CliExportLayout::Print);
                assert_eq!(args.spacing, 8.0);
                assert_eq!(
                    resolve_export_format(&args.out, args.format).unwrap(),
                    ExportFormat::ThreeMf
                );
            }
            other => panic!("unexpected {other:?}"),
        }

        // stress with negative components
        let cli = Cli::try_parse_from([
            "anvil",
            "stress",
            "stand.js",
            "--part",
            "stand",
            "--force",
            "-1.5,-10,0",
            "--point",
            "-4, 0, 30",
            "--support",
            "min_x",
            "--layer-normal",
            "0,3,4",
            "--out",
            "heat.png",
            "--view",
            "right",
            "--ortho",
            "--json",
            "--param",
            "width=80",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Stress(args)) => {
                assert!(args.case.is_none());
                assert_eq!(args.part.as_deref(), Some("stand"));
                assert_eq!(args.force, Some([-1.5, -10.0, 0.0]));
                assert_eq!(args.point, Some([-4.0, 0.0, 30.0]));
                assert_eq!(args.support, Some(CliSupport::MinX));
                let ln = args.layer_normal.expect("layer_normal");
                assert!((ln[0]).abs() < 1e-5 && (ln[1] - 0.6).abs() < 1e-5 && (ln[2] - 0.8).abs() < 1e-5);
                assert_eq!(args.out.as_deref(), Some(Path::new("heat.png")));
                assert_eq!(args.view, CliView::Right);
                assert!(args.orthographic && args.json);
                assert_eq!(args.params, vec![("width".into(), 80.0)]);
            }
            other => panic!("unexpected {other:?}"),
        }

        // stress with --case omits --part and --force
        let cli = Cli::try_parse_from([
            "anvil",
            "stress",
            "stand.js",
            "--case",
            "loaded",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Stress(args)) => {
                assert_eq!(args.case.as_deref(), Some("loaded"));
                assert!(args.part.is_none());
                assert!(args.force.is_none());
                assert!(args.support.is_none());
                assert!(args.resolution.is_none());
                assert!(args.layer_normal.is_none());
            }
            other => panic!("unexpected {other:?}"),
        }

        // guide
        let cli = Cli::try_parse_from([
            "anvil", "guide", "stand.js", "--out", "GUIDE.md", "--json", "--param", "width=80",
        ])
        .unwrap();
        match cli.command {
            Some(Commands::Guide(args)) => {
                assert_eq!(args.out.as_deref(), Some(Path::new("GUIDE.md")));
                assert!(args.json);
                assert_eq!(args.params, vec![("width".into(), 80.0)]);
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn headless_render_sim_check_export_phone_stand() {
        let dir = temp_dir("phone_stand");
        let file = example_path("phone_stand.js");

        // Render PNG
        let png_path = dir.join("stand_iso.png");
        let render_summary = run_render(&RenderArgs {
            file: file.clone(),
            out: png_path.clone(),
            view: CliView::Iso,
            orthographic: false,
            width: 320,
            height: 240,
            explode: 0.0,
            heatmap: false,
            overhang_angle: 45.0,
            section_axis: None,
            section_offset: None,
            no_grid: false,
            no_payloads: false,
            params: vec![("width".into(), 76.0)],
        })
        .expect("render phone_stand");
        assert_eq!(render_summary.assembly_name, "phone_stand");
        let png = std::fs::read(&png_path).unwrap();
        assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
        let w = u32::from_be_bytes(png[16..20].try_into().unwrap());
        let h = u32::from_be_bytes(png[20..24].try_into().unwrap());
        assert_eq!((w, h), (320, 240));

        // Render contact sheet
        let sheet_path = dir.join("stand_sheet.png");
        run_render(&RenderArgs {
            file: file.clone(),
            out: sheet_path.clone(),
            view: CliView::Sheet,
            orthographic: false,
            width: 320,
            height: 240,
            explode: 0.0,
            heatmap: true,
            overhang_angle: 45.0,
            section_axis: None,
            section_offset: None,
            no_grid: true,
            no_payloads: true,
            params: vec![],
        })
        .expect("render phone_stand sheet");
        let sheet = std::fs::read(&sheet_path).unwrap();
        assert!(sheet.starts_with(b"\x89PNG\r\n\x1a\n"));

        // Sim
        let sim = run_sim(&SimArgs {
            file: file.clone(),
            test: None,
            mode: Some(CliContactMode::Hybrid),
            json: false,
            params: vec![],
        })
        .expect("sim phone_stand");
        assert_eq!(sim.test_name, "tip_stability");
        assert!(sim.is_passed(), "phone_stand sim failed: {}", sim.summary);
        assert!(!sim.force_sweep.is_empty());
        assert!(!format_sim_summary(&sim).is_empty());

        // Check
        let report = run_check(&CheckArgs {
            file: file.clone(),
            nozzle: 0.4,
            overhang: 45.0,
            bed: [220.0, 220.0, 220.0],
            clearance: 0.2,
            auto_orient: false,
            print_mode: CliPrintMode::Separate,
            fail_on: vec![],
            json: false,
            params: vec![],
        })
        .expect("check phone_stand");
        assert!(report.fits_bed);
        assert_eq!(report.parts.len(), 1);
        assert!(check_passes(&report, &[]));
        assert!(!format_printability_report(&report, &[]).is_empty());

        // Export STL (inferred format)
        let stl_path = dir.join("stand.stl");
        let stl_summary = run_export(&ExportArgs {
            file: file.clone(),
            out: stl_path.clone(),
            format: None,
            layout: CliExportLayout::Assembled,
            spacing: DEFAULT_PRINT_SPACING_MM,
            include_payloads: false,
            no_auto_orient: false,
            bed: [220.0; 3],
            overhang: 45.0,
            params: vec![],
        })
        .expect("export STL");
        assert_eq!(stl_summary.format, ExportFormat::Stl);
        let stl = std::fs::read(&stl_path).unwrap();
        assert!(stl.len() >= 84);
        let tris = u32::from_le_bytes(stl[80..84].try_into().unwrap()) as usize;
        assert!(tris > 0);
        assert_eq!(stl.len(), 84 + tris * 50);

        // Export 3MF (inferred format)
        let mf_path = dir.join("stand.3mf");
        let mf_summary = run_export(&ExportArgs {
            file,
            out: mf_path.clone(),
            format: None,
            layout: CliExportLayout::Assembled,
            spacing: DEFAULT_PRINT_SPACING_MM,
            include_payloads: true,
            no_auto_orient: false,
            bed: [220.0; 3],
            overhang: 45.0,
            params: vec![],
        })
        .expect("export 3MF");
        assert_eq!(mf_summary.format, ExportFormat::ThreeMf);
        let mf = std::fs::read(&mf_path).unwrap();
        assert!(mf.starts_with(b"PK\x03\x04"));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn headless_sim_check_export_meshing_gears() {
        let dir = temp_dir("meshing_gears");
        let file = example_path("meshing_gears.js");

        let sim = run_sim(&SimArgs {
            file: file.clone(),
            test: Some("gear_drive_test".into()),
            mode: None,
            json: false,
            params: vec![],
        })
        .expect("sim meshing_gears");
        assert!(sim.is_passed(), "meshing_gears sim failed: {}", sim.summary);
        assert!(!sim.keyframes.is_empty());

        let report = run_check(&CheckArgs {
            file: file.clone(),
            nozzle: 0.4,
            overhang: 45.0,
            bed: [220.0, 220.0, 220.0],
            clearance: 0.2,
            auto_orient: false,
            print_mode: CliPrintMode::Separate,
            fail_on: vec![],
            json: false,
            params: vec![],
        })
        .expect("check meshing_gears");
        assert!(report.fits_bed);
        assert_eq!(report.parts.len(), 3);
        assert!(check_passes(&report, &[]));

        let stl_path = dir.join("gears.stl");
        run_export(&ExportArgs {
            file: file.clone(),
            out: stl_path.clone(),
            format: Some(CliExportFormat::Stl),
            layout: CliExportLayout::Assembled,
            spacing: DEFAULT_PRINT_SPACING_MM,
            include_payloads: false,
            no_auto_orient: false,
            bed: [220.0; 3],
            overhang: 45.0,
            params: vec![],
        })
        .expect("export gears STL");
        assert!(std::fs::metadata(&stl_path).unwrap().len() > 84);

        // Print-layout CLI export honours `print_up` and parses `--no-auto-orient`, `--bed`, `--overhang`.
        let bar_js = dir.join("bar.js");
        std::fs::write(
            &bar_js,
            r#"assembly("bar").part("post", box(10, 10, 50), { print_up: [1, 0, 0] });"#,
        )
        .unwrap();
        let print_stl = dir.join("bar_print.stl");
        let parsed = Cli::try_parse_from([
            "anvil",
            "export",
            bar_js.to_str().unwrap(),
            "--layout",
            "print",
            "--no-auto-orient",
            "--bed",
            "180,180,180",
            "--overhang",
            "50",
            "--out",
            print_stl.to_str().unwrap(),
        ])
        .unwrap();
        let Some(Commands::Export(export_args)) = parsed.command else {
            panic!("expected Export command");
        };
        assert!(export_args.no_auto_orient);
        assert_eq!(export_args.bed, [180.0; 3]);
        assert_eq!(export_args.overhang, 50.0);
        run_export(&export_args).expect("print layout export");
        let bytes = std::fs::read(&print_stl).unwrap();
        let tris = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        let mut max_z = f32::NEG_INFINITY;
        let mut min_z = f32::INFINITY;
        for t in 0..tris {
            for v in 0..3 {
                let off = 84 + t * 50 + 12 + v * 12 + 8;
                let z = f32::from_le_bytes(bytes[off..off + 4].try_into().unwrap());
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }
        }
        assert!(min_z.abs() < 1e-2, "expected min_z=0, got {min_z}");
        assert!(
            (max_z - 10.0).abs() < 0.2,
            "expected print_up bar laid flat to 10 mm height, got {max_z}"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cli_parsers_reject_malformed_inputs() {
        assert!(parse_param_override("no_equals").is_err());
        assert!(parse_param_override("=10").is_err());
        assert!(parse_param_override("w=abc").is_err());
        assert!(parse_param_override("w=NaN").is_err());
        assert_eq!(parse_param_override(" width = 72.5 ").unwrap(), ("width".into(), 72.5));

        assert!(parse_bed_size("220,220").is_err());
        assert!(parse_bed_size("220,0,220").is_err());
        assert!(parse_bed_size("220,abc,220").is_err());
        assert_eq!(parse_bed_size("250, 210, 220").unwrap(), [250.0, 210.0, 220.0]);

        assert!(resolve_export_format(Path::new("model.obj"), None).is_err());
        assert!(resolve_export_format(Path::new("model"), None).is_err());
        assert_eq!(
            resolve_export_format(Path::new("model.STL"), None).unwrap(),
            ExportFormat::Stl
        );
    }

    #[test]
    fn check_settings_must_be_in_range() {
        let parse = |flag: &str, value: &str| {
            Cli::try_parse_from(["anvil", "check", "a.js", flag, value]).is_ok()
        };
        for (flag, good, bad) in [
            ("--nozzle", ["0.4", "1"], ["0", "-0.4", "NaN", "inf", "x"]),
            ("--overhang", ["0", "89.9"], ["-1", "90", "NaN", "inf", "x"]),
            ("--clearance", ["0", "0.3"], ["-0.1", "-1", "NaN", "inf", "x"]),
        ] {
            for value in good {
                assert!(parse(flag, value), "{flag} {value}");
            }
            for value in bad {
                assert!(!parse(flag, value), "{flag} {value}");
            }
        }
    }

    /// Runs the subcommand `args` that writes to `--out`, and returns the file.
    fn output_of(args: &[&str]) -> Vec<u8> {
        let cli = Cli::try_parse_from(["anvil"].iter().chain(args)).unwrap();
        let path = match cli.command {
            Some(Commands::Render(args)) => run_render(&args).unwrap().out_path,
            Some(Commands::Export(args)) => run_export(&args).unwrap().out_path,
            other => panic!("unexpected {other:?}"),
        };
        std::fs::read(path).unwrap()
    }

    /// Smallest and largest coordinates in a binary STL file.
    fn stl_bounds(stl: &[u8]) -> ([f32; 3], [f32; 3]) {
        let mut bounds = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
        for triangle in stl[84..].as_chunks::<50>().0 {
            // The normal comes first and an attribute follows the three corners.
            for (i, bytes) in triangle[12..48].as_chunks::<4>().0.iter().enumerate() {
                let v = f32::from_le_bytes(*bytes);
                bounds.0[i % 3] = bounds.0[i % 3].min(v);
                bounds.1[i % 3] = bounds.1[i % 3].max(v);
            }
        }
        bounds
    }

    #[test]
    fn ortho_renders_without_perspective() {
        let dir = temp_dir("ortho");
        let file = dir.join("tower.js");
        std::fs::write(&file, r#"assembly("a").part("tower", box(20, 20, 60));"#).unwrap();
        let out = dir.join("a.png");
        let render = |extra: &[&str]| {
            let (file, out) = (file.to_str().unwrap(), out.to_str().unwrap());
            let args = [
                "render", file, "--out", out, "--width", "200", "--height", "150",
            ];
            output_of(&[&args, extra].concat())
        };
        for view in ["iso", "top", "sheet"] {
            let perspective = render(&["--view", view]);
            let orthographic = render(&["--view", view, "--ortho"]);
            assert!(orthographic.starts_with(b"\x89PNG\r\n\x1a\n"));
            assert_ne!(perspective, orthographic, "{view}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn print_layout_spreads_the_parts_over_the_bed() {
        let dir = temp_dir("print_layout");
        let file = dir.join("stack.js");
        let script = r#"assembly("stack")
            .part("low", box(10, 10, 10))
            .part("high", box(10, 10, 10).translate(0, 0, 10));"#;
        std::fs::write(&file, script).unwrap();
        let export = |name: &str, extra: &[&str]| {
            let out = dir.join(name);
            let args = [
                "export",
                file.to_str().unwrap(),
                "--out",
                out.to_str().unwrap(),
            ];
            output_of(&[&args, extra].concat())
        };
        let size = |extra: &[&str]| {
            let (min, max) = stl_bounds(&export("a.stl", extra));
            assert!(min[2].abs() < 1e-4, "{extra:?} rests on the bed");
            let [x, y, z] = std::array::from_fn(|i| max[i] - min[i]);
            [x.min(y), x.max(y), z].map(|mm| (mm * 100.0).round() / 100.0)
        };
        assert_eq!(size(&[]), [10.0, 10.0, 20.0]);
        assert_eq!(size(&["--layout", "assembled"]), [10.0, 10.0, 20.0]);
        assert_eq!(size(&["--layout", "print"]), [10.0, 26.0, 10.0]);
        assert_eq!(
            size(&["--layout", "print", "--spacing", "8"]),
            [10.0, 28.0, 10.0]
        );
        assert_eq!(
            size(&["--layout", "print", "--spacing", "0"]),
            [10.0, 20.0, 10.0]
        );

        let print_plate = export("a.3mf", &["--layout", "print"]);
        assert!(print_plate.starts_with(b"PK\x03\x04"));
        assert_ne!(print_plate, export("a.3mf", &[]));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn export_spacing_must_be_finite_and_not_negative() {
        let parse = |flag: &str, value: &str| {
            let args = ["anvil", "export", "a.js", "--out", "a.stl", flag, value];
            Cli::try_parse_from(args).map_err(|err| err.to_string())
        };
        for value in ["0", "8", "0.5"] {
            assert!(parse("--spacing", value).is_ok(), "{value}");
        }
        for value in ["-1", "-0.1"] {
            let error = parse("--spacing", value).unwrap_err();
            assert!(error.contains("must not be negative"), "{error}");
        }
        for value in ["NaN", "inf", "-inf", "x"] {
            let error = parse("--spacing", value).unwrap_err();
            assert!(error.contains("finite number"), "{error}");
        }
        assert!(parse("--layout", "print").is_ok());
        assert!(parse("--layout", "pile").is_err());
    }

    #[test]
    fn sim_lists_missed_expectations_and_stalled_motors() {
        let dir = temp_dir("sim_messages");
        let file = dir.join("stalled.js");
        let summary = |test: &str| {
            let script = format!(
                r#"assembly("stalled")
                    .part("base", box(40, 40, 5), {{ fixed: true }})
                    .part("arm", box(30, 5, 5).translate(20, 20, 10))
                    .joint({{
                      name: "hinge", kind: "revolute", parent: "base", child: "arm",
                      anchor: [20, 20, 10], axis: [0, 0, 1], limits: [0, 0], motor_velocity: 3,
                    }})
                    .test("turn", {{ duration_s: 0.5, gravity: false, {test} }});"#
            );
            std::fs::write(&file, script).unwrap();
            let cli = Cli::try_parse_from(["anvil", "sim", file.to_str().unwrap()]).unwrap();
            let Some(Commands::Sim(args)) = cli.command else {
                panic!("unexpected {cli:?}");
            };
            let result = run_sim(&args).unwrap();
            (result.status, format_sim_summary(&result))
        };

        let (status, text) = summary(r#"expect: [{ part: "arm", min_rotation_deg: 45 }]"#);
        assert_eq!(status, anvil_core::SimStatus::Failed, "{text}");
        assert!(text.starts_with("[FAIL]"), "{text}");
        let lines: Vec<&str> = text.lines().collect();
        let after = |title: &str| {
            let at = lines.iter().position(|line| *line == title);
            lines[at.unwrap_or_else(|| panic!("no `{title}` in {text}")) + 1]
        };
        let failure = after("Failures (1):");
        assert!(failure.starts_with("  ! 'arm' turned"), "{text}");
        assert!(failure.contains("expected at least 45.00"), "{text}");
        let warning = after("Warnings (1):");
        assert!(warning.starts_with("  ! motor on joint 'hinge'"), "{text}");
        assert!(warning.contains("stalled or blocked"), "{text}");

        // A stalled motor without explicit assertions completes with a warning and no failure.
        let (status, text) = summary("");
        assert_eq!(status, anvil_core::SimStatus::Completed, "{text}");
        assert!(text.starts_with("[DONE]"), "{text}");
        assert!(text.contains("Warnings (1):"), "{text}");
        assert!(!text.contains("Failures ("), "{text}");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn section_offset_needs_an_axis() {
        let parse = |extra: &[&str]| {
            let args = ["anvil", "render", "a.js", "--out", "a.png"];
            Cli::try_parse_from(args.iter().chain(extra))
        };
        assert!(parse(&["--section-offset", "3"]).is_err());
        assert!(parse(&["--section-axis", "x", "--section-offset", "NaN"]).is_err());
        assert!(parse(&["--section-axis", "x", "--section-offset", "-3"]).is_ok());
        assert!(parse(&["--section-axis", "x"]).is_ok());
        assert!(parse(&[]).is_ok());
    }

    #[test]
    fn section_cuts_through_the_center_by_default() {
        let dir = temp_dir("section_default");
        let file = dir.join("offset_box.js");
        let script = r#"assembly("b").part("box", box(20, 20, 20).translate(100, 0, 0));"#;
        std::fs::write(&file, script).unwrap();
        let render = |section_offset: Option<f32>| {
            let out = dir.join("cut.png");
            run_render(&RenderArgs {
                file: file.clone(),
                out: out.clone(),
                view: CliView::Iso,
                orthographic: false,
                width: 200,
                height: 150,
                explode: 0.0,
                heatmap: false,
                overhang_angle: 45.0,
                section_axis: Some(CliSectionAxis::X),
                section_offset,
                no_grid: true,
                no_payloads: false,
                params: vec![],
            })
            .unwrap();
            std::fs::read(out).unwrap()
        };
        let default = render(None);
        assert_eq!(default, render(Some(110.0)));
        assert_ne!(default, render(Some(0.0)));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn unknown_params_are_rejected_by_name() {
        let file = example_path("phone_stand.js");
        let err = load_and_evaluate(&file, &[("widht".into(), 80.0)]).unwrap_err();
        let message = format!("{err:#}");
        assert!(message.contains("`widht`"), "{message}");
        assert!(message.contains("width"), "{message}");
        assert!(load_and_evaluate(&file, &[("width".into(), 80.0)]).is_ok());
    }

    #[test]
    fn check_fails_on_intrinsic_defects_and_opt_in_rules() {
        let good = PrintabilityReport {
            nozzle_mm: 0.4,
            overhang_angle_deg: 45.0,
            bed_size_mm: [220.0; 3],
            print_mode: PrintMode::Separate,
            fits_bed: true,
            layout_fits_bed: true,
            total_filament_g: 1.0,
            parts: vec![anvil_core::PartPrintReport {
                name: "body".into(),
                watertight: true,
                size_mm: [10.0; 3],
                mass_g: 1.0,
                overhang_area_mm2: 0.0,
                overhang_percent: 0.0,
                severe_overhang_percent: 0.0,
                bridge_area_mm2: 0.0,
                min_wall_estimate_mm: None,
                min_wall_point_mm: None,
                min_floor_estimate_mm: None,
                bed_contact_area_mm2: 100.0,
                floating_parts: false,
                warnings: vec!["thin walls".into()],
            }],
            clearances: Vec::new(),
            warnings: Vec::new(),
        };
        assert!(check_passes(&good, &[]), "advice on a part is not a failure");

        let edited = |edit: fn(&mut PrintabilityReport), rules: &[CheckFailRule]| {
            let mut report = good.clone();
            edit(&mut report);
            check_passes(&report, rules)
        };
        // Intrinsic part defects always fail.
        assert!(!edited(|r| r.parts.clear(), &[]));
        assert!(!edited(|r| r.parts[0].watertight = false, &[]));
        assert!(!edited(|r| r.parts[0].floating_parts = true, &[]));
        assert!(!edited(|r| r.parts[0].size_mm = [300.0, 10.0, 10.0], &[]));

        // Multi-part layout overflow passes by default and fails with --fail-on layout.
        assert!(edited(|r| r.layout_fits_bed = false, &[]));
        assert!(!edited(|r| r.layout_fits_bed = false, &[CheckFailRule::Layout]));

        // Non-fixed clearance issues pass by default and fail with --fail-on clearance.
        let add_overlap = |r: &mut PrintabilityReport| {
            r.clearances.push(anvil_core::ClearancePair {
                part_a: "a".into(),
                part_b: "b".into(),
                signed_distance_mm: -0.5,
                status: "intersecting".into(),
                relation: Some("unrelated".into()),
                closest_point_a_mm: None,
                closest_point_b_mm: None,
            });
        };
        assert!(edited(add_overlap, &[]));
        assert!(!edited(add_overlap, &[CheckFailRule::Clearance]));

        // Fixed-welded pairs never fail even with --fail-on clearance.
        let add_fixed_overlap = |r: &mut PrintabilityReport| {
            r.clearances.push(anvil_core::ClearancePair {
                part_a: "a".into(),
                part_b: "b".into(),
                signed_distance_mm: -0.5,
                status: "intersecting".into(),
                relation: Some("fixed".into()),
                closest_point_a_mm: None,
                closest_point_b_mm: None,
            });
        };
        assert!(edited(add_fixed_overlap, &[CheckFailRule::Clearance]));
    }

    #[test]
    fn headless_render_with_section_and_explode() {
        let dir = temp_dir("section_render");
        let file = example_path("meshing_gears.js");
        let out_path = dir.join("gears_cut.png");

        run_render(&RenderArgs {
            file,
            out: out_path.clone(),
            view: CliView::Top,
            orthographic: false,
            width: 256,
            height: 256,
            explode: 0.4,
            heatmap: false,
            overhang_angle: 45.0,
            section_axis: Some(CliSectionAxis::Z),
            section_offset: Some(8.0),
            no_grid: false,
            no_payloads: false,
            params: vec![],
        })
        .expect("render gears with section and explode");

        let png = std::fs::read(&out_path).unwrap();
        assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
        let w = u32::from_be_bytes(png[16..20].try_into().unwrap());
        let h = u32::from_be_bytes(png[20..24].try_into().unwrap());
        assert_eq!((w, h), (256, 256));

        let _ = std::fs::remove_dir_all(&dir);
    }

    fn stress_args(args: &[&str]) -> Result<StressArgs, String> {
        let cli = Cli::try_parse_from(["anvil", "stress"].iter().chain(args));
        match cli.map_err(|err| err.to_string())?.command {
            Some(Commands::Stress(args)) => Ok(args),
            other => panic!("unexpected {other:?}"),
        }
    }

    /// Writes a cantilever that sticks out of a wall along X, and returns its path.
    fn write_beam(dir: &Path) -> String {
        let file = dir.join("beam.js");
        let script = r#"
            const len = param("len", 60, { min: 20, max: 200 });
            assembly("bracket")
              .part("beam", box(len, 10, 10), { material: "PLA", infill: 1.0 })
              .part("foot", box(10, 10, 10).translate(0, 30, 0))
              .bom("M4x16 bolt", 2, { spec: "ISO 4762" })
              .step("Bolt the beam", { parts: ["beam"], instruction: "Tighten both bolts." })
              .step("Place the foot", { parts: ["foot"], instruction: "Slide it under." });"#;
        std::fs::write(&file, script).unwrap();
        file.to_str().unwrap().to_owned()
    }

    #[test]
    fn stress_reads_every_support_and_needs_a_part_and_a_force() {
        for (name, mode) in [
            ("auto", SupportMode::Auto),
            ("bed_contact", SupportMode::BedContact),
            ("min_x", SupportMode::MinX),
            ("max_x", SupportMode::MaxX),
            ("min_y", SupportMode::MinY),
            ("max_y", SupportMode::MaxY),
            ("min_z", SupportMode::MinZ),
            ("max_z", SupportMode::MaxZ),
        ] {
            let args = ["a.js", "--part", "p", "--force", "0,0,-1", "--support", name];
            let support = stress_args(&args).unwrap().support.unwrap();
            assert_eq!(SupportMode::from(support), mode, "{name}");
        }
        let defaults = stress_args(&["a.js", "--part", "p", "--force", "0,0,-1"]).unwrap();
        assert_eq!(defaults.support, None);
        assert_eq!(defaults.resolution, None);
        assert_eq!(defaults.layer_normal, None);
        assert_eq!(defaults.view, CliView::Iso);
        assert!(defaults.point.is_none() && defaults.out.is_none());

        for (name, res) in [
            ("fast", StressResolution::Fast),
            ("standard", StressResolution::Standard),
            ("fine", StressResolution::Fine),
        ] {
            let args = [
                "a.js",
                "--part",
                "p",
                "--force",
                "0,0,-1",
                "--resolution",
                name,
            ];
            let parsed = stress_args(&args).unwrap().resolution.unwrap();
            assert_eq!(StressResolution::from(parsed), res, "{name}");
        }
        assert!(
            stress_args(&["a.js", "--part", "p", "--force", "0,0,-1", "--resolution", "ultra"])
                .is_err()
        );

        assert!(stress_args(&["a.js", "--part", "p"]).is_err());
        assert!(stress_args(&["a.js", "--force", "0,0,-1"]).is_err());
        assert!(stress_args(&["a.js", "--case", "c"]).is_ok());
        assert!(
            stress_args(&["a.js", "--part", "p", "--force", "0,0,-1", "--layer-normal", "0,0,0"])
                .is_err()
        );
        for vector in ["", "1", "1,2", "1,2,3,4", "1,x,3", "1,,3", "NaN,0,0", "0,inf,0"] {
            let error = stress_args(&["a.js", "--part", "p", "--force", vector]).unwrap_err();
            assert!(error.contains("--force"), "{vector}: {error}");
            assert!(error.contains("three finite numbers"), "{vector}: {error}");
            let args = ["a.js", "--part", "p", "--force", "0,0,-1", "--point", vector];
            let error = stress_args(&args).unwrap_err();
            assert!(error.contains("--point"), "{vector}: {error}");
        }
    }

    #[test]
    fn stress_case_stages_params_and_supports_overrides() {
        let dir = temp_dir("stress_case");
        let file = dir.join("staged_beam.js");
        let script = r#"
            const len = param("len", 40, { min: 20, max: 200 });
            assembly("staged")
              .part("beam", box(len, 10, 10), { material: "PLA", infill: 1.0 })
              .stress("short_load", {
                part: "beam",
                force_n: [0, 0, -5],
                support: "min_x",
                point_mm: [len, 5, 5],
                layer_normal: [0, 1, 0],
              })
              .stress("extended_load", {
                part: "beam",
                force_n: [0, 0, -5],
                support: "min_x",
                point_mm: [len, 5, 5],
                layer_normal: [0, 1, 0],
                params: { len: 120 },
              });
        "#;
        std::fs::write(&file, script).unwrap();
        let path = file.to_str().unwrap();

        let short = run_stress(&stress_args(&[path, "--case", "short_load"]).unwrap()).unwrap();
        assert_eq!(short.report.part, "beam");
        assert!((short.report.load_point_mm[0] - 40.0).abs() < 1e-2);

        // Running `--case extended_load` re-evaluates with `len=120`, tripling the cantilever
        // lever arm and bending stress relative to the 40 mm default.
        let extended =
            run_stress(&stress_args(&[path, "--case", "extended_load"]).unwrap()).unwrap();
        assert!((extended.report.load_point_mm[0] - 120.0).abs() < 1e-2);
        let ratio = extended.report.max_stress_mpa / short.report.max_stress_mpa;
        assert!((ratio - 3.0).abs() < 0.2, "ratio={ratio}");

        // Explicit CLI flags override the case's force/layer_normal/param cleanly.
        let doubled_force = run_stress(
            &stress_args(&[
                path,
                "--case",
                "short_load",
                "--force",
                "0,0,-10",
                "--layer-normal",
                "1,0,0",
            ])
            .unwrap(),
        )
        .unwrap();
        assert_eq!(doubled_force.report.force_n, [0.0, 0.0, -10.0]);
        assert!(
            (doubled_force.report.max_stress_mpa / short.report.max_stress_mpa - 2.0).abs() < 0.1
        );

        // Unknown case name reports available cases.
        let err = format!(
            "{:#}",
            run_stress(&stress_args(&[path, "--case", "missing"]).unwrap()).unwrap_err()
        );
        assert!(err.contains("missing") && err.contains("extended_load"), "{err}");

        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Writes a beam under a cover, with load cases that differ in how they show the cover.
    fn write_covered_beam(dir: &Path) -> String {
        let file = dir.join("covered.js");
        let script = r#"
            const load = { part: "beam", force_n: [0, 0, -5], support: "min_x" };
            assembly("covered")
              .part("beam", box(40, 10, 10), { material: "PLA", infill: 1.0 })
              .part("cover", box(40, 20, 4).translate(0, -5, 14), { infill: 1.0 })
              .payload("weight", box(10, 10, 10).translate(15, 0, 20), { mass_g: 100 })
              .stress("auto", load)
              .stress("ghosted", { ...load, ghost_parts: ["weight"] })
              .stress("hidden", { ...load, hide_parts: ["cover"] })
              .stress("placed", { ...load, point_mm: [20, 5, 10], layer_normal: [0, 1, 0] });"#;
        std::fs::write(&file, script).unwrap();
        file.to_str().unwrap().to_owned()
    }

    #[test]
    fn stress_case_heatmap_ghosts_and_hides_its_parts() {
        let dir = temp_dir("stress_visibility");
        let file = write_covered_beam(&dir);
        let assembly = load_and_evaluate(Path::new(&file), &[]).unwrap();
        for (case_name, payloads, expected_hidden, [beam, cover, weight]) in [
            ("auto", false, vec![], [1.0, 0.18, 0.18]),
            ("ghosted", true, vec![], [1.0, 1.0, 0.16]),
            ("hidden", false, vec!["cover"], [1.0, 0.0, 0.18]),
        ] {
            let case = assembly.stress_case_by_name(case_name).unwrap();
            let (show_payloads, hidden_parts, opacities) =
                stress_visibility(&assembly, "beam", &case.ghost_parts, &case.hide_parts);
            assert_eq!(show_payloads, payloads, "{case_name}");
            let expected_hidden: std::collections::BTreeSet<String> =
                expected_hidden.into_iter().map(str::to_owned).collect();
            assert_eq!(hidden_parts, expected_hidden, "{case_name}");
            let expected = [("beam", beam), ("cover", cover), ("weight", weight)];
            let expected = expected.map(|(name, opacity)| (name.to_owned(), opacity));
            assert_eq!(opacities, BTreeMap::from(expected), "{case_name}");
        }
        assert!(stress_visibility(&assembly, "weight", &[], &[]).0);

        let heatmap = |case: &str| {
            let out = dir.join(format!("{case}.png"));
            let args = [file.as_str(), "--case", case, "--out", out.to_str().unwrap()];
            run_stress(&stress_args(&args).unwrap()).unwrap();
            std::fs::read(&out).unwrap()
        };
        let [auto, ghosted, hidden] = ["auto", "ghosted", "hidden"].map(heatmap);
        assert_ne!(auto, ghosted);
        assert_ne!(auto, hidden);
        assert_ne!(ghosted, hidden);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stress_case_on_another_part_drops_the_point_and_layers_of_the_case() {
        let dir = temp_dir("stress_part_override");
        let file = write_covered_beam(&dir);
        let report = |extra: &[&str]| {
            let args = [&[file.as_str(), "--case", "placed"], extra].concat();
            run_stress(&stress_args(&args).unwrap()).unwrap().report
        };
        for same_part in [report(&[]), report(&["--part", "beam"])] {
            assert_eq!(same_part.load_point_mm, [20.0, 5.0, 10.0]);
            assert_eq!(same_part.layer_normal, [0.0, 1.0, 0.0]);
            let text = format_stress_report(&same_part);
            assert!(text.contains("  Peak layer peel: "), "{text}");
            assert!(text.contains("Layers stacked along (0.00, 1.00, 0.00)"), "{text}");
        }

        let cover = report(&["--part", "cover"]);
        assert_eq!(cover.part, "cover");
        let args = ["--part", "cover", "--force", "0,0,-5", "--support", "min_x"];
        let args = stress_args(&[&[file.as_str()], &args[..]].concat()).unwrap();
        assert_eq!(cover.load_point_mm, run_stress(&args).unwrap().report.load_point_mm);
        assert_eq!(cover.layer_normal, [0.0, 0.0, 1.0]);
        assert!(!format_stress_report(&cover).contains("Layers stacked along"));

        let placed = ["--part", "cover", "--point", "30,5,18", "--layer-normal", "1,0,0"];
        let placed = report(&placed);
        assert_eq!(placed.load_point_mm, [30.0, 5.0, 18.0]);
        assert_eq!(placed.layer_normal, [1.0, 0.0, 0.0]);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stress_reports_the_load_and_colors_the_heatmap() {
        let dir = temp_dir("stress");
        let beam = write_beam(&dir);
        let run = |extra: &[&str]| {
            let args = [&beam, "--part", "beam", "--support", "min_x"];
            run_stress(&stress_args(&[&args, extra].concat()).unwrap())
        };

        let light = run(&["--force", "0,0,-5"]).unwrap();
        assert_eq!(light.heatmap_bytes, None);
        let report = &light.report;
        assert_eq!(report.part, "beam");
        assert_eq!(report.force_n, [0.0, 0.0, -5.0]);
        // Bending stress at the wall, 6 F L / (b h^2), for the 60 mm lever.
        assert!((report.max_stress_mpa - 1.8).abs() < 0.2, "{report:?}");
        assert!(report.critical_point_mm[0] < 5.0, "{report:?}");
        assert!(format_stress_report(report).starts_with("[SAFE] `beam` (PLA, 100% infill)"));

        let ratio = |other: &StressOutput| other.report.max_stress_mpa / report.max_stress_mpa;
        let longer = run(&["--force", "0,0,-5", "--param", "len=120"]).unwrap();
        assert!((ratio(&longer) - 2.0).abs() < 0.1, "{longer:?}");
        let halfway = run(&["--force", "0,0,-5", "--point", "30,5,5"]).unwrap();
        assert!((ratio(&halfway) - 0.5).abs() < 0.05, "{halfway:?}");

        let out = dir.join("new/folder/heat.png");
        let heatmap = |force: &str, extra: &[&str]| {
            let args = ["--force", force, "--out", out.to_str().unwrap()];
            let output = run(&[&args, extra].concat()).unwrap();
            let png = std::fs::read(&out).unwrap();
            assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
            assert_eq!(output.heatmap_bytes, Some(png.len()));
            png
        };
        let iso = heatmap("0,0,-5", &[]);
        assert_ne!(iso, heatmap("0,0,-100", &[]), "a heavier load shows");
        assert_ne!(iso, heatmap("0,0,-5", &["--ortho"]));
        assert_ne!(iso, heatmap("0,0,-5", &["--view", "front"]));
        assert_ne!(iso, heatmap("0,0,-5", &["--view", "sheet"]));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stress_explains_loads_it_cannot_analyze() {
        let dir = temp_dir("stress_errors");
        let beam = write_beam(&dir);
        let out = dir.join("heat.png");
        let error = |part: &str, force: &str, extra: &[&str]| {
            let out = out.to_str().unwrap();
            let args = [&beam, "--part", part, "--force", force, "--out", out];
            let args = stress_args(&[&args, extra].concat()).unwrap();
            format!("{:#}", run_stress(&args).unwrap_err())
        };
        let unknown = error("lid", "0,0,-5", &[]);
        for name in ["lid", "beam", "foot"] {
            assert!(unknown.contains(name), "{unknown}");
        }
        let zero = error("beam", "0,0,0", &[]);
        assert!(zero.contains("other than zero"), "{zero}");
        let param = error("beam", "0,0,-5", &["--param", "lenght=80"]);
        assert!(param.contains("lenght"), "{param}");
        assert!(!out.exists(), "nothing is written for a failed analysis");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stress_badge_follows_the_weakest_safety_factor() {
        let dir = temp_dir("stress_badge");
        let args = [&write_beam(&dir), "--part", "beam", "--force", "0,0,-5"];
        let report = run_stress(&stress_args(&args).unwrap()).unwrap().report;
        let text = |in_plane: f32, layers: f32, warnings: &[&str]| {
            format_stress_report(&StressReport {
                safety_factor: in_plane,
                layer_safety_factor: layers,
                warnings: warnings.iter().map(|&w| w.to_owned()).collect(),
                ..report.clone()
            })
        };
        assert!(text(1.5, 2.0, &[]).starts_with("[SAFE]"));
        assert!(text(1.4, 2.0, &[]).starts_with("[MARGINAL]"));
        assert!(text(2.0, 1.0, &[]).starts_with("[MARGINAL]"));
        assert!(text(2.0, 0.9, &[]).starts_with("[FAILS]"));
        assert!(!text(2.0, 2.0, &[]).contains("Warnings"));
        let warned = text(2.0, 0.9, &["may split", "too thin"]);
        assert!(warned.ends_with("Warnings (2):\n  ! may split\n  ! too thin\n"), "{warned}");

        let unreliable = format_stress_report(&StressReport {
            confidence: anvil_core::StressConfidence::Low,
            safety_factor: 5.0,
            layer_safety_factor: 5.0,
            ..report.clone()
        });
        assert!(unreliable.starts_with("[UNRELIABLE]"), "{unreliable}");
        assert!(unreliable.contains("Confidence: low"), "{unreliable}");

        let custom_sf = run_stress(
            &stress_args(&[
                &write_beam(&dir),
                "--part",
                "beam",
                "--force",
                "0,0,-5",
                "--support",
                "min_x",
                "--min-sf",
                "50",
            ])
            .unwrap(),
        )
        .unwrap()
        .report;
        assert_eq!(custom_sf.min_safety_factor, Some(50.0));
        assert!(
            format_stress_report(&custom_sf).starts_with("[MARGINAL]"),
            "{}",
            format_stress_report(&custom_sf)
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn guide_lists_hardware_and_steps() {
        let dir = temp_dir("guide");
        let guide_of = |args: &[&str]| {
            let cli = Cli::try_parse_from(["anvil", "guide"].iter().chain(args)).unwrap();
            match cli.command {
                Some(Commands::Guide(args)) => run_guide(&args),
                other => panic!("unexpected {other:?}"),
            }
        };
        let titles = |guide: &BuildGuide| -> Vec<String> {
            guide.steps.iter().map(|step| step.title.clone()).collect()
        };

        let beam = write_beam(&dir);
        let out = dir.join("new/folder/GUIDE.md");
        let guide = guide_of(&[&beam, "--out", out.to_str().unwrap()]).unwrap();
        assert_eq!(guide.assembly, "bracket");
        assert_eq!((guide.bom[0].name.as_str(), guide.bom[0].qty), ("M4x16 bolt", 2));
        assert_eq!(titles(&guide), ["Bolt the beam", "Place the foot"]);
        assert_eq!(std::fs::read_to_string(&out).unwrap(), guide.markdown);
        for text in ["bracket", "60.0 × 10.0 × 10.0", "M4x16 bolt", "Tighten both bolts."] {
            assert!(guide.markdown.contains(text), "{text}: {}", guide.markdown);
        }

        let longer = guide_of(&[&beam, "--param", "len=80"]).unwrap();
        assert!(longer.markdown.contains("80.0 × 10.0 × 10.0"));
        assert!(guide_of(&[&beam, "--param", "lenght=80"]).is_err());
        assert!(guide_of(&[&beam, "--out", dir.to_str().unwrap()]).is_err());

        // Steps are derived for a script that declares none.
        let gears = example_path("meshing_gears.js");
        let derived = guide_of(&[gears.to_str().unwrap()]).unwrap();
        assert_eq!(derived.steps.len(), 3);
        assert!(derived.bom.is_empty());

        let _ = std::fs::remove_dir_all(&dir);
    }
}
