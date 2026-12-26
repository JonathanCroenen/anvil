//! CLI argument definitions (`clap`) and headless subcommand runners.

use anvil_core::{
    Assembly, ContactMode, DEFAULT_BRIDGE_PORT, DEFAULT_PRINT_SPACING_MM, ExportFormat,
    ExportLayout, ParamOverrides, PrintabilityReport, SimResult,
};
use anvil_render::{OffscreenRenderer, RenderOptions, SectionPlane, ViewPreset};
use anyhow::{Context, Result, bail};
use clap::{ArgAction, Args, Parser, Subcommand, ValueEnum};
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
    Sim(SimArgs),
    /// Analyze FDM 3D-printability (overhangs, bed fit, thin walls, clearances).
    ///
    /// Exits with a failure when a part exceeds the bed, has an open mesh or loose floating
    /// geometry, or when the assembly as a whole has warnings.
    Check(CheckArgs),
    /// Export an assembly to binary STL or 3MF.
    Export(ExportArgs),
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
}

impl Default for OpenArgs {
    fn default() -> Self {
        Self {
            file: None,
            port: DEFAULT_BRIDGE_PORT,
            no_bridge: false,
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
    let script = std::fs::read_to_string(file)
        .with_context(|| format!("failed reading script {}", file.display()))?;
    let overrides = build_param_overrides(params);
    let assembly = anvil_cad::evaluate_script(&script, &overrides)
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
    let view_preset = match args.view {
        CliView::Iso | CliView::Sheet => ViewPreset::Iso,
        CliView::Front => ViewPreset::Front,
        CliView::Back => ViewPreset::Back,
        CliView::Left => ViewPreset::Left,
        CliView::Right => ViewPreset::Right,
        CliView::Top => ViewPreset::Top,
        CliView::Bottom => ViewPreset::Bottom,
    };
    let opts = RenderOptions {
        view: view_preset,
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

    let renderer = OffscreenRenderer::new();
    let png_bytes = if args.view == CliView::Sheet {
        renderer.render_contact_sheet(&assembly, &ViewPreset::CONTACT_SHEET, &opts)?
    } else {
        renderer.render_png(&assembly, &opts)?
    };

    if let Some(parent) = args.out.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(&args.out, &png_bytes)
        .with_context(|| format!("failed writing PNG to {}", args.out.display()))?;

    Ok(RenderOutputSummary {
        bytes: png_bytes.len(),
        assembly_name: assembly.name,
        out_path: args.out.clone(),
    })
}

pub fn run_sim(args: &SimArgs) -> Result<SimResult> {
    let assembly = load_and_evaluate(&args.file, &args.params)?;
    let override_test = if let Some(mode) = args.mode {
        let mut test = match args.test.as_deref() {
            Some(name) => assembly
                .tests
                .iter()
                .find(|t| t.name == name)
                .cloned()
                .with_context(|| {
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

    anvil_sim::run_simulation(&assembly, args.test.as_deref(), override_test)
}

pub fn run_check(args: &CheckArgs) -> Result<PrintabilityReport> {
    let assembly = load_and_evaluate(&args.file, &args.params)?;
    Ok(anvil_sim::analyze_printability(
        &assembly,
        args.nozzle,
        args.overhang,
        args.bed,
        args.clearance,
    ))
}

/// Whether `anvil check` succeeds: every part can be printed as it is, on the given bed.
pub fn check_passes(report: &PrintabilityReport) -> bool {
    report.fits_bed
        && report.warnings.is_empty()
        && report
            .parts
            .iter()
            .all(|part| part.watertight && !part.floating_parts)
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
    let layout = args.layout.into();
    let bytes = anvil_core::export_assembly_with_layout(
        &assembly,
        &args.out,
        format,
        args.include_payloads,
        layout,
        args.spacing,
    )?;
    Ok(ExportOutputSummary {
        bytes,
        format,
        layout,
        assembly_name: assembly.name,
        out_path: args.out.clone(),
    })
}

pub fn format_sim_summary(result: &SimResult) -> String {
    let mut out = String::new();
    let badge = if result.passed { "PASS" } else { "FAIL" };
    let _ = writeln!(
        out,
        "[{badge}] Test `{}` ({:.2}s, mode: {:?})",
        result.test_name, result.duration_s, result.contact_mode
    );
    let _ = writeln!(out, "Summary: {}", result.summary);
    for (title, messages) in [
        ("Expectation failures", &result.expectation_failures),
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
            let status = if part.tipped { " [TIPPED]" } else { "" };
            let _ = writeln!(
                out,
                "  - {}: tilt {:.1} deg, disp {:.2} mm, rot {:.1} deg{status}",
                part.name, part.max_tilt_deg, part.max_displacement_mm, part.total_rotation_deg
            );
        }
    }
    if !result.tip_sweep.is_empty() {
        let _ = writeln!(out, "Tip sweep:");
        for entry in &result.tip_sweep {
            let state = if entry.tipped { "TIPPED" } else { "stable" };
            let _ = writeln!(
                out,
                "  - {:>5.2} N -> {:<6} (max tilt {:.1} deg, disp {:.2} mm)",
                entry.force_n, state, entry.max_tilt_deg, entry.max_displacement_mm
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

pub fn format_printability_report(report: &PrintabilityReport) -> String {
    let mut out = String::new();
    let bed_badge = if report.fits_bed { "FITS BED" } else { "EXCEEDS BED" };
    let _ = writeln!(
        out,
        "[{bed_badge}] Nozzle {:.2} mm | Overhang > {:.0} deg | Bed {:.0}x{:.0}x{:.0} mm | Total filament: {:.1} g",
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
        let wt = if part.watertight { "watertight" } else { "OPEN" };
        let float_flag = if part.floating_parts { " FLOATING" } else { "" };
        let _ = writeln!(
            out,
            "  - {} ({wt}{float_flag}): {:.1}x{:.1}x{:.1} mm, {:.1} g, overhang {:.1}% (severe {:.1}%), min wall {wall}, bed contact {:.0} mm^2",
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
            let _ = writeln!(
                out,
                "  - `{}` <-> `{}`: {:.3} mm ({})",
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
        assert!(sim.passed, "phone_stand sim failed: {}", sim.summary);
        assert!(!sim.tip_sweep.is_empty());
        assert!(!format_sim_summary(&sim).is_empty());

        // Check
        let report = run_check(&CheckArgs {
            file: file.clone(),
            nozzle: 0.4,
            overhang: 45.0,
            bed: [220.0, 220.0, 220.0],
            clearance: 0.2,
            json: false,
            params: vec![],
        })
        .expect("check phone_stand");
        assert!(report.fits_bed);
        assert_eq!(report.parts.len(), 1);
        assert!(check_passes(&report));
        assert!(!format_printability_report(&report).is_empty());

        // Export STL (inferred format)
        let stl_path = dir.join("stand.stl");
        let stl_summary = run_export(&ExportArgs {
            file: file.clone(),
            out: stl_path.clone(),
            format: None,
            layout: CliExportLayout::Assembled,
            spacing: DEFAULT_PRINT_SPACING_MM,
            include_payloads: false,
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
        assert!(sim.passed, "meshing_gears sim failed: {}", sim.summary);
        assert!(!sim.keyframes.is_empty());

        let report = run_check(&CheckArgs {
            file: file.clone(),
            nozzle: 0.4,
            overhang: 45.0,
            bed: [220.0, 220.0, 220.0],
            clearance: 0.2,
            json: false,
            params: vec![],
        })
        .expect("check meshing_gears");
        assert!(report.fits_bed);
        assert_eq!(report.parts.len(), 3);
        assert!(check_passes(&report));

        let stl_path = dir.join("gears.stl");
        run_export(&ExportArgs {
            file,
            out: stl_path.clone(),
            format: Some(CliExportFormat::Stl),
            layout: CliExportLayout::Assembled,
            spacing: DEFAULT_PRINT_SPACING_MM,
            include_payloads: false,
            params: vec![],
        })
        .expect("export gears STL");
        assert!(std::fs::metadata(&stl_path).unwrap().len() > 84);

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
            (result.passed, format_sim_summary(&result))
        };

        let (passed, text) = summary(r#"expect: [{ part: "arm", min_rotation_deg: 45 }]"#);
        assert!(!passed && text.starts_with("[FAIL]"), "{text}");
        let lines: Vec<&str> = text.lines().collect();
        let after = |title: &str| {
            let at = lines.iter().position(|line| *line == title);
            lines[at.unwrap_or_else(|| panic!("no `{title}` in {text}")) + 1]
        };
        let failure = after("Expectation failures (1):");
        assert!(failure.starts_with("  ! 'arm' turned"), "{text}");
        assert!(failure.contains("expected at least 45.00"), "{text}");
        let warning = after("Warnings (1):");
        assert!(warning.starts_with("  ! motor on joint 'hinge'"), "{text}");
        assert!(warning.contains("stalled or blocked"), "{text}");

        // A stalled motor alone is worth a warning, but no failure.
        let (passed, text) = summary("");
        assert!(passed && text.contains("Warnings (1):"), "{text}");
        assert!(!text.contains("Expectation failures"), "{text}");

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
    fn check_fails_on_anything_that_cannot_be_printed_as_is() {
        let good = PrintabilityReport {
            nozzle_mm: 0.4,
            overhang_angle_deg: 45.0,
            bed_size_mm: [220.0; 3],
            fits_bed: true,
            total_filament_g: 1.0,
            parts: vec![anvil_core::PartPrintReport {
                name: "body".into(),
                watertight: true,
                size_mm: [10.0; 3],
                mass_g: 1.0,
                overhang_area_mm2: 0.0,
                overhang_percent: 0.0,
                severe_overhang_percent: 0.0,
                min_wall_estimate_mm: None,
                bed_contact_area_mm2: 100.0,
                floating_parts: false,
                warnings: vec!["thin walls".into()],
            }],
            clearances: Vec::new(),
            warnings: Vec::new(),
        };
        assert!(check_passes(&good), "advice on a part is not a failure");

        let edited = |edit: fn(&mut PrintabilityReport)| {
            let mut report = good.clone();
            edit(&mut report);
            check_passes(&report)
        };
        assert!(!edited(|r| r.fits_bed = false));
        assert!(!edited(|r| r.warnings.push("overlap".into())));
        assert!(!edited(|r| r.parts[0].watertight = false));
        assert!(!edited(|r| r.parts[0].floating_parts = true));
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
}
