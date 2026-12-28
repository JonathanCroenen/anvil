//! Native `eframe` + `wgpu` CAD studio application with dedicated workspace modes
//! (`CAD`, `Print`, `Physics`, `Stress`, `Assembly`) and an interactive 3D ViewCube.

use crate::bridge::{
    AgentStressEntry, BridgeServer, BridgeSharedState, is_different_design, lock_state,
};
use crate::cli::{OpenArgs, write_file};
use crate::file_picker::{
    FilePickPurpose, FilePickRequest, PendingFilePick, default_start_dir, spawn_native_picker,
};
use crate::overlay::{OverlayData, ViewportTool, draw_viewport_overlay};
use crate::panels::{CadDrawerTab, FileDialogState, SectionAxis};
use crate::placement::Placement;
use crate::section_gizmo::{
    SectionDrag, SectionGizmoResult, interact_section_gizmo, paint_section_gizmo,
};
use crate::theme::{IconKind, apply_studio_theme};
use crate::viewcube::{CameraTransition, ViewCubeAction, draw_viewcube, preset_yaw_pitch};
use anvil_core::ipc::BridgeViewSync;
use anvil_core::{
    Annotation, Assembly, ContactMode, DEFAULT_PRINT_SPACING_MM, ExportFormat, ExportLayout,
    ParamOverrides, Pose, PrintabilityReport, SimResult, SimTestDef, StressResolution, SupportMode,
};
use anvil_render::{
    OrbitCamera, PickHit, RenderOptions, SceneStage, SectionPlane, ViewPreset, ViewportCallback,
    ViewportRenderer, show_viewport, visible_bounds,
};
use anvil_sim::LiveSim;
use anyhow::{Context, Result};
use eframe::egui;
use glam::Vec3;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

mod build_preview;
mod grab;
mod history;
mod scenes;
mod stress;
#[cfg(test)]
mod tests;

use grab::ActiveGrab;
use history::History;
pub(crate) use stress::StressContextStyle;
use stress::StressRun;

const STATUS_DURATION: Duration = Duration::from_secs(5);
const POKE_DURATION_S: f32 = 0.04;
const EDIT_ATTEMPTS: usize = 3;
/// Opacity from which a part counts as fully opaque.
const OPAQUE: f32 = 0.995;
const SUPERSEDED: &str = "An MCP client changed the design at the same moment. Review it and try again.";

/// Dedicated top-bar workspace modes, each with tailored 3D staging and minimal viewport controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WorkspaceMode {
    /// Default parametric CAD geometry inspection, parameters, section & explode.
    #[default]
    Cad,
    /// Dedicated 3D printer build plate with optimal print orientation & accurate overhang heatmap.
    Print,
    /// Interactive live physics tabletop with Grab, Impulse, Motors toggle & Reset.
    Physics,
    /// Curated FEA structural & FDM layer-line stress showcase with 3D load/support markers.
    Stress,
    /// Step-by-step animated assembly guide directly in the 3D viewport.
    Assembly,
}

impl WorkspaceMode {
    pub const ALL: [Self; 5] = [
        Self::Cad,
        Self::Print,
        Self::Physics,
        Self::Stress,
        Self::Assembly,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Cad => "CAD",
            Self::Print => "Print",
            Self::Physics => "Physics",
            Self::Stress => "Stress",
            Self::Assembly => "Assembly",
        }
    }

    pub fn icon(self) -> IconKind {
        match self {
            Self::Cad => IconKind::Cube,
            Self::Print => IconKind::Printer,
            Self::Physics => IconKind::Physics,
            Self::Stress => IconKind::Flame,
            Self::Assembly => IconKind::Steps,
        }
    }

    pub fn drawer_title(self) -> &'static str {
        match self {
            Self::Cad => "Inspector",
            Self::Print => "Print Details",
            Self::Physics => "Physics Details",
            Self::Stress => "Custom Load",
            Self::Assembly => "Parts & BOM",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BridgeStatus {
    Disabled,
    Listening(u16),
    Unavailable(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PoseSource {
    Design,
    PrintBed,
    LiveSim,
    Keyframe,
    AssemblyAnim,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LiveSession {
    Test,
    Poke,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ActivePoke {
    pub part: String,
    pub local_point: Vec3,
    pub force_n: Vec3,
    pub remaining_s: f32,
}

pub struct SimRun {
    design_gen: u64,
    staged_params: ParamOverrides,
    rx: mpsc::Receiver<Result<SimResult, String>>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrintInputs {
    nozzle_mm: f32,
    overhang_deg: f32,
    bed_mm: [f32; 3],
    clearance_mm: f32,
    auto_orient: bool,
    design_gen: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Intent {
    Edit,
    Open,
}

enum Commit {
    Applied,
    Invalid(String),
    Superseded,
}

#[cfg(test)]
pub(crate) type FilePickerHook = Box<dyn FnMut(&FilePickRequest) -> Option<PathBuf>>;

/// Open right-click context menu anchored inside the 3D viewport.
#[derive(Debug, Clone)]
pub(crate) struct ViewportContextMenu {
    pub pos: egui::Pos2,
    pub part: Option<String>,
}

pub struct AnvilApp {
    pub(crate) mode: WorkspaceMode,
    /// Whether the collapsible contextual inspector drawer is open.
    pub(crate) drawer_open: bool,
    pub(crate) cad_drawer_tab: CadDrawerTab,
    /// Whether the parts sidebar on the left is open, in whichever mode.
    pub(crate) parts_sidebar_open: bool,
    /// Remembered CAD settings restored when returning from other modes.
    pub(crate) cad_show_payloads: bool,
    pub(crate) cad_show_grid: bool,
    pub(crate) cad_explode_factor: f32,
    pub(crate) cad_tool: ViewportTool,

    pub(crate) script_editor: String,
    pub(crate) active_script: String,
    pub(crate) current_file: Option<PathBuf>,
    pub(crate) params: ParamOverrides,
    pub(crate) assembly: Arc<Assembly>,
    /// The design in the pose of the stress case or physics test on screen, with the overrides it
    /// was evaluated with. Only the current mode shows it: the design, its undo history and the
    /// bridge all stay at `params`.
    pub(crate) staged_assembly: Option<(ParamOverrides, Arc<Assembly>)>,
    pub(crate) eval_error: Option<String>,

    // Undo state
    pub(crate) history: History,
    document_id: u64,
    last_document_id: u64,
    param_gesture: Option<String>,

    // Camera & rendering
    pub(crate) camera: OrbitCamera,
    pub(crate) camera_transition: Option<CameraTransition>,
    pub(crate) active_view_label: String,
    pub(crate) render_options: RenderOptions,
    pub(crate) section_enabled: bool,
    pub(crate) section_axis: SectionAxis,
    pub(crate) section_offset: f32,
    pub(crate) section_flip: bool,
    pub(crate) section_drag: Option<SectionDrag>,

    // MCP bridge state
    pub(crate) shared: Arc<Mutex<BridgeSharedState>>,
    _bridge_server: Option<BridgeServer>,
    pub(crate) bridge_status: BridgeStatus,
    /// Whether `anvil mcp` opened this window, so that an agent is about to send a design.
    pub(crate) launched_by_mcp: bool,
    /// When true (default), the GUI viewport automatically follows MCP mode/camera/view updates.
    pub(crate) follow_mcp: bool,
    pub(crate) seen_assembly_rev: u64,
    pub(crate) seen_annotations_rev: u64,
    pub(crate) seen_sim_rev: u64,
    pub(crate) seen_stress_rev: u64,
    pub(crate) seen_view_rev: u64,
    pub(crate) last_mcp_event: Option<String>,
    pub(crate) last_mcp_update: Option<Instant>,

    // Physics mode state
    /// The curated scene that live physics plays, if the script declares any.
    pub(crate) selected_scene_idx: usize,
    /// The test to verify. Live physics plays it too if the script declares no scenes.
    pub(crate) selected_test_idx: usize,
    pub(crate) user_selected_test: bool,
    pub(crate) contact_mode_override: Option<ContactMode>,
    pub(crate) sim_dt_override: Option<f32>,
    pub(crate) sim_gravity_override: Option<bool>,
    pub(crate) sim_ground_override: Option<bool>,
    pub(crate) pose_source: PoseSource,
    pub(crate) live_sim: Option<LiveSim>,
    pub(crate) live_session: LiveSession,
    pub(crate) live_playing: bool,
    /// When `false`, joint motors are disengaged so the user can grab or flick gear trains and
    /// mechanisms freely by hand. A curated scene declares its own default, which is `false` without
    /// scenes.
    pub(crate) live_motors_enabled: bool,
    pub(crate) live_error: Option<String>,
    pub(crate) design_gen: u64,
    pub(crate) sim_run: Option<SimRun>,
    pub(crate) sim_result: Option<SimResult>,
    /// Overrides of the staged geometry that `sim_result` moves; empty for the design itself.
    sim_result_params: ParamOverrides,
    pub(crate) keyframe_idx: usize,
    pub(crate) playback_playing: bool,
    pub(crate) playback_time_s: f32,

    // Print mode state
    pub(crate) print_nozzle_mm: f32,
    pub(crate) print_overhang_deg: f32,
    pub(crate) print_bed_mm: [f32; 3],
    pub(crate) print_clearance_mm: f32,
    pub(crate) print_auto_orient: bool,
    pub(crate) print_show_heatmap: bool,
    pub(crate) print_layout_poses: Option<BTreeMap<String, Pose>>,
    pub(crate) print_report: Option<(PrintabilityReport, PrintInputs)>,

    // Stress mode state
    pub(crate) agent_stress_results: Vec<AgentStressEntry>,
    pub(crate) selected_stress_idx: usize,
    pub(crate) stress_part_choice: Option<String>,
    pub(crate) stress_force_n: [f32; 3],
    pub(crate) stress_point_mm: Option<[f32; 3]>,
    pub(crate) stress_layer_normal: Option<[f32; 3]>,
    pub(crate) stress_min_safety_factor: Option<f32>,
    pub(crate) stress_support: SupportMode,
    pub(crate) stress_resolution: StressResolution,
    pub(crate) stress_is_custom: bool,
    pub(crate) show_stress_heatmap: bool,
    pub(crate) stress_context_style: StressContextStyle,
    pub(crate) stress_part_opacity: BTreeMap<String, f32>,
    pub(crate) stress_run: Option<StressRun>,
    pub(crate) stress_error: Option<String>,

    // Assembly mode state
    pub(crate) build_step: usize,
    pub(crate) assembly_anim_t: f32,
    pub(crate) assembly_autoplay: bool,
    pub(crate) assembly_dwell_s: f32,
    pub(crate) assembly_guides: Vec<[Vec3; 2]>,
    preview_highlight: Option<String>,

    // Viewport interaction tools & per-part visibility/opacity
    pub(crate) active_tool: ViewportTool,
    pub(crate) user_hidden_parts: BTreeSet<String>,
    pub(crate) user_part_opacity: BTreeMap<String, f32>,
    pub(crate) context_menu: Option<ViewportContextMenu>,
    pub(crate) inspect_hit: Option<PickHit>,
    pub(crate) measure_a: Option<PickHit>,
    pub(crate) measure_b: Option<PickHit>,
    pub(crate) annotations: Vec<Annotation>,
    pub(crate) next_annotation_id: u64,
    pub(crate) pending_annotation: Option<PickHit>,
    pub(crate) annotation_draft: String,
    pub(crate) poke_force_n: f32,
    pub(crate) active_poke: Option<ActivePoke>,
    pub(crate) last_poke_feedback: Option<String>,
    pub(crate) active_grab: Option<ActiveGrab>,
    pub(crate) hover_part: Option<String>,
    pub(crate) last_hover_pos: Option<egui::Pos2>,
    /// Transient part hovered in the left Parts sidebar; highlights in the 3D viewport without
    /// overwriting the user's pinned `render_options.highlight_part`.
    pub(crate) sidebar_hover_part: Option<String>,

    // Modal dialogs, native file picker & transient status notifications
    pub(crate) dialog: Option<FileDialogState>,
    pub(crate) dialog_error: Option<String>,
    pub(crate) pending_file_pick: Option<PendingFilePick>,
    #[cfg(test)]
    pub(crate) file_picker_hook: Option<FilePickerHook>,
    pub(crate) status_banner: Option<(String, bool, Instant)>,
}

/// The design that the window opens with.
#[derive(Default)]
struct InitialDesign {
    script: String,
    file: Option<PathBuf>,
    assembly: Arc<Assembly>,
    eval_error: Option<String>,
}

impl InitialDesign {
    /// Reads and evaluates the script in `file`, or starts empty without one.
    fn load(file: Option<PathBuf>) -> Result<Self> {
        let Some(path) = file else {
            return Ok(Self::default());
        };
        let script = std::fs::read_to_string(&path)
            .with_context(|| format!("failed reading script {}", path.display()))?;
        let (assembly, eval_error) =
            match anvil_cad::evaluate_script(&script, &ParamOverrides::new()) {
                Ok(assembly) => (Arc::new(assembly), None),
                Err(err) => (Arc::default(), Some(format!("{err:#}"))),
            };
        Ok(Self {
            script,
            file: Some(path),
            assembly,
            eval_error,
        })
    }

    fn shared_state(&self) -> Arc<Mutex<BridgeSharedState>> {
        Arc::new(Mutex::new(BridgeSharedState::new(
            self.script.clone(),
            ParamOverrides::new(),
            Arc::clone(&self.assembly),
        )))
    }
}

/// Launches the native `eframe` + `wgpu` desktop GUI.
pub fn launch_gui(args: OpenArgs) -> Result<()> {
    let design = InitialDesign::load(args.file)?;
    let shared = design.shared_state();
    lock_state(&shared).launch_token = args.token;

    let (bridge_server, bridge_status) = if args.no_bridge {
        (None, BridgeStatus::Disabled)
    } else {
        match BridgeServer::start(args.port, Arc::clone(&shared)) {
            Ok(server) => {
                let port = server.port();
                (Some(server), BridgeStatus::Listening(port))
            }
            Err(err) => {
                tracing::warn!("{err:#}; continuing without MCP bridge");
                (None, BridgeStatus::Unavailable(format!("{err:#}")))
            }
        }
    };

    let mut viewport = egui::ViewportBuilder::default()
        .with_app_id("anvil")
        .with_title("Anvil CAD Studio")
        .with_inner_size([1440.0, 900.0])
        .with_min_inner_size([900.0, 600.0]);
    if let Some(icon) = load_window_icon() {
        viewport = viewport.with_icon(Arc::new(icon));
    }

    let native_options = eframe::NativeOptions {
        viewport,
        ..eframe::NativeOptions::default()
    };

    let startup = StartupBundle {
        design,
        shared,
        bridge_server,
        bridge_status,
        launched_by_mcp: args.waiting,
    };
    let mut startup_slot = Some(startup);

    eframe::run_native(
        "Anvil CAD Studio",
        native_options,
        Box::new(move |cc| {
            let render_state = cc
                .wgpu_render_state
                .as_ref()
                .expect("eframe runs on wgpu");
            ViewportRenderer::install(render_state);
            apply_studio_theme(&cc.egui_ctx);

            let bundle = startup_slot
                .take()
                .expect("eframe creator closure runs once");
            Ok(Box::new(AnvilApp::new(&cc.egui_ctx, bundle)))
        }),
    )
    .map_err(|err| anyhow::anyhow!("eframe exited with error: {err}"))
}

fn load_window_icon() -> Option<egui::IconData> {
    const ICON_PNG: &[u8] = include_bytes!("../../../assets/anvil.png");
    let mut decoder = png::Decoder::new(std::io::Cursor::new(ICON_PNG));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).ok()?;
    let rgba = match info.color_type {
        png::ColorType::Rgba => buf[..info.buffer_size()].to_vec(),
        png::ColorType::Rgb => buf[..info.buffer_size()]
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|&[r, g, b]| [r, g, b, 255])
            .collect(),
        _ => return None,
    };
    Some(egui::IconData {
        rgba,
        width: info.width,
        height: info.height,
    })
}

#[cfg(test)]
#[test]
fn window_icon_decodes_to_128x128_rgba() {
    let icon = load_window_icon().expect("embedded icon PNG must decode");
    assert_eq!((icon.width, icon.height), (128, 128));
    assert_eq!(icon.rgba.len(), 128 * 128 * 4);
}

struct StartupBundle {
    design: InitialDesign,
    shared: Arc<Mutex<BridgeSharedState>>,
    bridge_server: Option<BridgeServer>,
    bridge_status: BridgeStatus,
    launched_by_mcp: bool,
}

impl AnvilApp {
    fn new(ctx: &egui::Context, bundle: StartupBundle) -> Self {
        lock_state(&bundle.shared).set_egui_ctx(ctx.clone());

        let mut camera = OrbitCamera::default();
        camera.set_view(&ViewPreset::Iso);
        let design = bundle.design;
        camera.fit_bounds(&design.assembly.bounds());

        let initial_offset = Self::default_section_offset(&design.assembly, SectionAxis::Z);
        let initial_test_idx = preferred_interactive_test_idx(&design.assembly);
        let render_options = RenderOptions {
            show_gizmo: false,
            ..RenderOptions::default()
        };

        Self {
            mode: WorkspaceMode::Cad,
            drawer_open: true,
            cad_drawer_tab: CadDrawerTab::Parameters,
            parts_sidebar_open: false,
            cad_show_payloads: true,
            cad_show_grid: true,
            cad_explode_factor: 0.0,
            cad_tool: ViewportTool::Inspect,

            script_editor: design.script.clone(),
            active_script: design.script,
            current_file: design.file,
            params: ParamOverrides::new(),
            assembly: design.assembly,
            staged_assembly: None,
            eval_error: design.eval_error,

            history: History::default(),
            document_id: 0,
            last_document_id: 0,
            param_gesture: None,

            camera,
            camera_transition: None,
            active_view_label: "Iso".into(),
            render_options,
            section_enabled: false,
            section_axis: SectionAxis::Z,
            section_offset: initial_offset,
            section_flip: false,
            section_drag: None,

            shared: bundle.shared,
            _bridge_server: bundle.bridge_server,
            bridge_status: bundle.bridge_status,
            launched_by_mcp: bundle.launched_by_mcp,
            follow_mcp: true,
            seen_assembly_rev: 0,
            seen_annotations_rev: 0,
            seen_sim_rev: 0,
            seen_stress_rev: 0,
            seen_view_rev: 0,
            last_mcp_event: None,
            last_mcp_update: None,

            selected_scene_idx: 0,
            selected_test_idx: initial_test_idx,
            user_selected_test: false,
            contact_mode_override: None,
            sim_dt_override: None,
            sim_gravity_override: None,
            sim_ground_override: None,
            pose_source: PoseSource::Design,
            live_sim: None,
            live_session: LiveSession::Poke,
            live_playing: false,
            live_motors_enabled: false,
            live_error: None,
            design_gen: 0,
            sim_run: None,
            sim_result: None,
            sim_result_params: ParamOverrides::new(),
            keyframe_idx: 0,
            playback_playing: false,
            playback_time_s: 0.0,

            print_nozzle_mm: 0.4,
            print_overhang_deg: 45.0,
            print_bed_mm: [220.0, 220.0, 220.0],
            print_clearance_mm: 0.2,
            print_auto_orient: true,
            print_show_heatmap: true,
            print_layout_poses: None,
            print_report: None,

            agent_stress_results: Vec::new(),
            selected_stress_idx: 0,
            stress_part_choice: None,
            stress_force_n: [0.0, -10.0, 0.0],
            stress_point_mm: None,
            stress_layer_normal: None,
            stress_min_safety_factor: None,
            stress_support: SupportMode::Auto,
            stress_resolution: StressResolution::Standard,
            stress_is_custom: false,
            show_stress_heatmap: true,
            stress_context_style: StressContextStyle::Ghost,
            stress_part_opacity: BTreeMap::new(),
            stress_run: None,
            stress_error: None,

            build_step: 0,
            assembly_anim_t: 1.0,
            assembly_autoplay: false,
            assembly_dwell_s: 0.0,
            assembly_guides: Vec::new(),
            preview_highlight: None,

            active_tool: ViewportTool::Inspect,
            user_hidden_parts: BTreeSet::new(),
            user_part_opacity: BTreeMap::new(),
            context_menu: None,
            inspect_hit: None,
            measure_a: None,
            measure_b: None,
            annotations: Vec::new(),
            next_annotation_id: 1,
            pending_annotation: None,
            annotation_draft: String::new(),
            poke_force_n: 2.0,
            active_poke: None,
            last_poke_feedback: None,
            active_grab: None,
            hover_part: None,
            last_hover_pos: None,
            sidebar_hover_part: None,

            dialog: None,
            dialog_error: None,
            pending_file_pick: None,
            #[cfg(test)]
            file_picker_hook: None,
            status_banner: None,
        }
    }

    /// Whether the window has no design yet and invites the user or an agent to provide one.
    pub(crate) fn is_waiting_for_design(&self) -> bool {
        self.active_script.trim().is_empty()
            && self.assembly.parts.is_empty()
            && self.eval_error.is_none()
    }

    /// Switches to `next_mode`, configuring the dedicated 3D stage, overlays, tools, and drawer.
    pub(crate) fn set_mode(&mut self, next_mode: WorkspaceMode) {
        if self.mode == next_mode {
            return;
        }
        // Save CAD preferences before leaving CAD mode.
        if self.mode == WorkspaceMode::Cad {
            self.cad_show_payloads = self.render_options.show_payloads;
            self.cad_show_grid = self.render_options.show_grid;
            self.cad_explode_factor = self.render_options.explode_factor;
            if matches!(
                self.active_tool,
                ViewportTool::Inspect | ViewportTool::Measure | ViewportTool::Annotate
            ) {
                self.cad_tool = self.active_tool;
            }
        }
        if self.mode == WorkspaceMode::Physics {
            self.live_playing = false;
            self.playback_playing = false;
            self.release_parts();
        }
        if self.mode == WorkspaceMode::Assembly {
            self.assembly_autoplay = false;
        }
        self.set_staged_assembly(None);

        if next_mode == WorkspaceMode::Physics && !self.user_selected_test {
            let preferred = preferred_interactive_test_idx(&self.assembly);
            if self.selected_test_idx != preferred {
                self.selected_test_idx = preferred;
                self.clear_solver_overrides();
                self.live_sim = None;
            }
        }

        self.mode = next_mode;
        self.apply_mode_stage(true, true);
    }

    /// Applies the visual stage, poses, overlays, and tools for the current [`WorkspaceMode`].
    pub(crate) fn apply_mode_stage(&mut self, refit_camera: bool, entering_mode: bool) {
        // Reset mode-exclusive overrides cleanly.
        self.render_options.show_gizmo = false;
        self.render_options.stress_heatmap = None;
        self.render_options.stress_fields = None;
        self.render_options.part_opacity_overrides = None;
        self.assembly_guides.clear();
        self.context_menu = None;

        let mut preserve_camera = false;
        match self.mode {
            WorkspaceMode::Cad => {
                self.render_options.stage = SceneStage::StudioGrid;
                if entering_mode {
                    self.render_options.show_grid = self.cad_show_grid;
                    self.render_options.show_payloads = self.cad_show_payloads;
                    self.render_options.explode_factor = self.cad_explode_factor;
                    self.active_tool = self.cad_tool;
                }
                self.render_options.overhang_heatmap = false;
                self.render_options.pose_overrides = None;
                self.pose_source = PoseSource::Design;
                self.sync_section_plane();
                self.sync_build_preview();
                self.sync_part_visibility();
            }
            WorkspaceMode::Print => {
                if entering_mode {
                    self.drawer_open = false;
                }
                self.render_options.stage = SceneStage::PrintBed {
                    size_mm: [self.print_bed_mm[0], self.print_bed_mm[1]],
                };
                self.render_options.show_grid = true;
                self.render_options.show_payloads = false;
                self.render_options.explode_factor = 0.0;
                self.render_options.section_plane = None;
                self.render_options.overhang_heatmap = self.print_show_heatmap;
                self.render_options.overhang_angle_deg = self.print_overhang_deg;
                self.active_tool = ViewportTool::Inspect;
                self.refresh_print_plate();
                self.sync_part_visibility();
                if refit_camera {
                    self.fit_print_bed_camera();
                }
                return;
            }
            WorkspaceMode::Physics => {
                if entering_mode {
                    self.drawer_open = false;
                    self.adopt_physics_scene();
                }
                self.sync_physics_stage();
                self.render_options.show_grid = true;
                self.render_options.show_payloads = true;
                self.render_options.explode_factor = 0.0;
                self.render_options.section_plane = None;
                self.render_options.overhang_heatmap = false;
                if !matches!(self.active_tool, ViewportTool::Grab | ViewportTool::Poke) {
                    self.active_tool = ViewportTool::Grab;
                }
                // Start the live interactive sandbox ready on the table immediately.
                if self.live_sim.is_none() {
                    if self.start_live_sim(self.live_session_for_motors()) {
                        self.live_playing = true;
                    }
                } else {
                    self.show_live_sim();
                    self.live_playing = true;
                }
                self.sync_part_visibility();
                if refit_camera
                    && let Some(view) = self.physics_scene().and_then(|scene| scene.view.clone())
                {
                    self.apply_step_camera_view(&view);
                    preserve_camera = matches!(view, anvil_core::StepCameraView::LookAt { .. });
                }
            }
            WorkspaceMode::Stress => {
                self.render_options.stage = SceneStage::StudioGrid;
                self.render_options.show_grid = true;
                self.render_options.show_payloads = false;
                self.render_options.explode_factor = 0.0;
                self.render_options.section_plane = None;
                self.render_options.overhang_heatmap = false;
                self.render_options.pose_overrides = None;
                self.pose_source = PoseSource::Design;
                self.active_tool = ViewportTool::Inspect;
                self.ensure_curated_stress_ready();
                if entering_mode {
                    self.drawer_open = self.stress_run.is_none();
                }
            }
            WorkspaceMode::Assembly => {
                if entering_mode {
                    self.drawer_open = false;
                }
                self.render_options.stage = SceneStage::StudioGrid;
                self.render_options.show_grid = true;
                self.render_options.show_payloads = false;
                self.render_options.explode_factor = 0.0;
                self.render_options.section_plane = None;
                self.render_options.overhang_heatmap = false;
                self.pose_source = PoseSource::AssemblyAnim;
                self.active_tool = ViewportTool::Inspect;
                self.select_build_step(self.build_step);
                let steps = self.assembly.effective_build_steps();
                preserve_camera = steps
                    .get(self.build_step)
                    .is_some_and(|s| matches!(s.view, Some(anvil_core::StepCameraView::LookAt { .. })));
            }
        }

        if refit_camera && !preserve_camera {
            self.fit_camera();
        }
    }

    /// The geometry on screen, which stress analyses, simulations and picks refer to.
    pub(crate) fn display_assembly(&self) -> &Arc<Assembly> {
        self.staged_assembly
            .as_ref()
            .map_or(&self.assembly, |(_, staged)| staged)
    }

    /// The overrides of the geometry on screen, or none if that is the design itself. Passing them
    /// to [`Self::stage_for_case_params`] brings the same geometry back.
    fn staged_params(&self) -> ParamOverrides {
        self.staged_assembly
            .as_ref()
            .map(|(params, _)| params.clone())
            .unwrap_or_default()
    }

    /// Shows the design with the `params` of a stress case or physics test applied on top of the
    /// user's own, and returns that geometry. The script only runs if it is not on screen already.
    fn stage_for_case_params(&mut self, case_params: &ParamOverrides) -> Result<Arc<Assembly>> {
        if case_params.is_empty() || self.assembly.params_match(case_params) {
            self.set_staged_assembly(None);
            return Ok(Arc::clone(&self.assembly));
        }
        let mut merged = self.params.clone();
        merged.extend(case_params.iter().map(|(name, &value)| (name.clone(), value)));
        if let Some((params, staged)) = &self.staged_assembly
            && *params == merged
        {
            return Ok(Arc::clone(staged));
        }
        match anvil_cad::evaluate_script(&self.active_script, &merged) {
            Ok(staged) => {
                let staged = Arc::new(staged);
                self.set_staged_assembly(Some((merged, Arc::clone(&staged))));
                Ok(staged)
            }
            Err(err) => {
                self.set_staged_assembly(None);
                Err(err.context("the design fails with the params of this case"))
            }
        }
    }

    /// Switches between staged geometry and the design. Live physics, poses and picks belong to the
    /// geometry they were made on, so they end with it.
    fn set_staged_assembly(&mut self, staged: Option<(ParamOverrides, Arc<Assembly>)>) {
        if self.staged_assembly.is_none() && staged.is_none() {
            return;
        }
        self.staged_assembly = staged;
        self.live_sim = None;
        self.live_playing = false;
        self.release_parts();
        self.pose_source = PoseSource::Design;
        self.render_options.pose_overrides = None;
        self.clear_picks();
        self.sync_physics_stage();
    }

    fn clear_picks(&mut self) {
        self.inspect_hit = None;
        self.measure_a = None;
        self.measure_b = None;
        self.pending_annotation = None;
        self.hover_part = None;
        self.last_hover_pos = None;
    }

    pub(crate) fn sync_part_visibility(&mut self) {
        self.render_options.hidden_parts = self.user_hidden_parts.clone();
        match self.mode {
            WorkspaceMode::Cad | WorkspaceMode::Print | WorkspaceMode::Physics => {
                self.render_options.part_opacity_overrides = if self.user_part_opacity.is_empty() {
                    None
                } else {
                    Some(self.user_part_opacity.clone())
                };
            }
            WorkspaceMode::Stress => self.sync_stress_heatmap(),
            WorkspaceMode::Assembly => self.sync_build_preview(),
        }
    }

    pub(crate) fn toggle_part_hidden(&mut self, name: &str) {
        if !self.user_hidden_parts.remove(name) {
            self.user_hidden_parts.insert(name.to_owned());
        }
        self.sync_part_visibility();
    }

    pub(crate) fn set_part_hidden(&mut self, name: &str, hidden: bool) {
        if hidden {
            self.user_hidden_parts.insert(name.to_owned());
        } else {
            self.user_hidden_parts.remove(name);
        }
        self.sync_part_visibility();
    }

    pub(crate) fn is_part_isolated(&self, name: &str) -> bool {
        let parts = &self.display_assembly().parts;
        parts.len() > 1
            && !self.user_hidden_parts.contains(name)
            && parts
                .iter()
                .filter(|p| p.name != name)
                .all(|p| self.user_hidden_parts.contains(&p.name))
    }

    pub(crate) fn isolate_part(&mut self, name: &str) {
        if self.is_part_isolated(name) {
            self.user_hidden_parts.clear();
        } else {
            self.user_hidden_parts = self
                .display_assembly()
                .parts
                .iter()
                .filter(|p| p.name != name)
                .map(|p| p.name.clone())
                .collect();
            self.user_hidden_parts.remove(name);
        }
        self.sync_part_visibility();
    }

    /// The opacity that the part is drawn with, which Stress and Assembly mode combine from their
    /// own choice and that of the user.
    pub(crate) fn effective_part_opacity(&self, name: &str) -> f32 {
        self.render_options
            .part_opacity_overrides
            .as_ref()
            .and_then(|opacities| opacities.get(name).copied())
            .unwrap_or(1.0)
    }

    pub(crate) fn set_part_opacity(&mut self, name: &str, opacity: f32) {
        let clamped = opacity.clamp(0.05, 1.0);
        if self.mode == WorkspaceMode::Stress {
            self.stress_part_opacity.insert(name.to_owned(), clamped);
            self.sync_stress_heatmap();
            return;
        }
        // Assembly mode fades the parts of earlier steps, so there an opaque part is a choice too.
        if clamped >= OPAQUE && self.mode != WorkspaceMode::Assembly {
            self.user_part_opacity.remove(name);
        } else {
            self.user_part_opacity.insert(name.to_owned(), clamped);
        }
        self.sync_part_visibility();
    }

    /// Whether the user changed the opacity of any part in the current mode.
    pub(crate) fn has_opacity_overrides(&self) -> bool {
        match self.mode {
            WorkspaceMode::Stress => !self.stress_part_opacity.is_empty(),
            WorkspaceMode::Assembly => !self.user_part_opacity.is_empty(),
            WorkspaceMode::Cad | WorkspaceMode::Print | WorkspaceMode::Physics => {
                self.user_part_opacity.values().any(|&op| op < OPAQUE)
            }
        }
    }

    pub(crate) fn show_all_parts(&mut self) {
        self.user_hidden_parts.clear();
        self.sync_part_visibility();
    }

    pub(crate) fn reset_part_opacity(&mut self) {
        self.user_part_opacity.clear();
        self.stress_part_opacity.clear();
        self.sync_part_visibility();
    }

    fn sync_physics_stage(&mut self) {
        if self.mode != WorkspaceMode::Physics {
            return;
        }
        let test = self.shown_sim_test();
        self.render_options.stage = if test.ground_plane {
            SceneStage::Tabletop {
                z_mm: self.physics_table_z(&test),
            }
        } else {
            SceneStage::StudioGrid
        };
    }

    /// What moves the parts on screen: the test behind the keyframes, or else live physics.
    fn shown_sim_test(&self) -> SimTestDef {
        if self.pose_source == PoseSource::Keyframe
            && self.physics_scene().is_some()
            && let Some(result) = &self.sim_result
            && let Some(test) = self.display_assembly().test_by_name(&result.test_name)
        {
            return test.clone();
        }
        self.current_sim_test()
    }

    fn physics_table_z(&self, test: &SimTestDef) -> f32 {
        if let Some(z) = test.ground_z_mm {
            return z;
        }
        let assembly = self.display_assembly();
        let printable = assembly.printable_bounds();
        if printable.is_valid() {
            printable.min[2]
        } else {
            let all = assembly.bounds();
            if all.is_valid() { all.min[2] } else { 0.0 }
        }
    }

    pub(crate) fn has_motorized_joints(&self) -> bool {
        self.display_assembly()
            .joints
            .iter()
            .any(|j| j.motor_velocity.is_some_and(|v| v != 0.0))
    }

    pub(crate) fn set_live_motors_enabled(&mut self, enabled: bool) {
        if self.live_motors_enabled == enabled {
            return;
        }
        self.live_motors_enabled = enabled;
        if self.mode == WorkspaceMode::Physics || self.live_sim.is_some() {
            let was_playing = self.live_playing;
            if self.start_live_sim(self.live_session_for_motors()) {
                self.live_playing = was_playing || self.mode == WorkspaceMode::Physics;
            }
        }
    }

    /// Computes print-bed poses (auto-oriented or honouring `print_up`) and refreshes the
    /// printability report.
    pub(crate) fn refresh_print_plate(&mut self) {
        let poses = anvil_sim::compute_print_export_poses(
            &self.assembly,
            self.print_auto_orient,
            false,
            self.print_overhang_deg,
            DEFAULT_PRINT_SPACING_MM,
            Some([self.print_bed_mm[0], self.print_bed_mm[1]]),
        );
        let report = anvil_sim::analyze_printability_with_poses(
            &self.assembly,
            Some(&poses),
            self.print_nozzle_mm,
            self.print_overhang_deg,
            self.print_bed_mm,
            self.print_clearance_mm,
        );
        self.print_layout_poses = Some(poses.clone());
        self.print_report = Some((report, self.print_inputs()));
        if self.mode == WorkspaceMode::Print {
            self.pose_source = PoseSource::PrintBed;
            self.render_options.pose_overrides = Some(poses);
            self.render_options.stage = SceneStage::PrintBed {
                size_mm: [self.print_bed_mm[0], self.print_bed_mm[1]],
            };
            self.render_options.overhang_angle_deg = self.print_overhang_deg;
            self.render_options.overhang_heatmap = self.print_show_heatmap;
        }
    }

    fn fit_print_bed_camera(&mut self) {
        let mut bounds = visible_bounds(self.display_assembly(), &self.render_options);
        let hx = 0.5 * self.print_bed_mm[0];
        let hy = 0.5 * self.print_bed_mm[1];
        bounds.expand_point([-hx, -hy, 0.0]);
        bounds.expand_point([hx, hy, 10.0]);
        self.camera.fit_bounds(&bounds);
    }

    pub(crate) fn set_status(&mut self, msg: impl Into<String>, is_error: bool) {
        self.status_banner = Some((msg.into(), is_error, Instant::now()));
    }

    pub(crate) fn active_status(&self) -> Option<(&str, bool)> {
        let (msg, is_err, ts) = self.status_banner.as_ref()?;
        if ts.elapsed() < STATUS_DURATION {
            Some((msg.as_str(), *is_err))
        } else {
            None
        }
    }

    pub(crate) fn default_section_offset(assembly: &Assembly, axis: SectionAxis) -> f32 {
        let bounds = assembly.bounds();
        if !bounds.is_valid() {
            return 0.0;
        }
        bounds.center()[axis.index()]
    }

    pub(crate) fn section_offset_range(&self) -> std::ops::RangeInclusive<f32> {
        let bounds = self.assembly.bounds();
        if !bounds.is_valid() {
            return -100.0..=100.0;
        }
        let i = self.section_axis.index();
        let pad = (bounds.size()[i] * 0.1).max(2.0);
        (bounds.min[i] - pad)..=(bounds.max[i] + pad)
    }

    pub(crate) fn sync_section_plane(&mut self) {
        self.render_options.section_plane = if self.section_enabled && self.mode == WorkspaceMode::Cad
        {
            let axis = self.section_axis.unit_vec();
            let (normal, offset) = if self.section_flip {
                ([-axis[0], -axis[1], -axis[2]], -self.section_offset)
            } else {
                (axis, self.section_offset)
            };
            Some(SectionPlane::new(normal, offset))
        } else {
            None
        };
    }

    pub(crate) fn snap_camera_to(&mut self, yaw: f32, pitch: f32, label: &str) {
        self.camera_transition = Some(CameraTransition::to_angles(&self.camera, yaw, pitch));
        self.active_view_label = label.to_owned();
    }

    pub(crate) fn set_camera_preset(&mut self, preset: ViewPreset, label: &str) {
        let (yaw, pitch) = preset_yaw_pitch(preset);
        self.snap_camera_to(yaw, pitch, label);
        self.fit_camera();
    }

    pub(crate) fn fit_camera(&mut self) {
        if self.mode == WorkspaceMode::Print {
            self.fit_print_bed_camera();
            return;
        }
        let bounds = visible_bounds(self.display_assembly(), &self.render_options);
        if bounds.is_valid() {
            self.camera.fit_bounds(&bounds);
        } else {
            let bounds = self.display_assembly().bounds();
            self.camera.fit_bounds(&bounds);
        }
    }

    pub(crate) fn show_dialog(&mut self, dialog: FileDialogState) {
        self.dialog = Some(dialog);
        self.dialog_error = None;
    }

    pub(crate) fn open_native_script_picker(&mut self, ctx: &egui::Context) {
        let start_dir = default_start_dir(self.current_file.as_ref(), true);
        self.start_file_pick(ctx, FilePickRequest::OpenScript { start_dir });
    }

    pub(crate) fn open_native_save_picker(&mut self, ctx: &egui::Context) {
        let start_dir = default_start_dir(self.current_file.as_ref(), false);
        let default_name = self
            .current_file
            .as_ref()
            .and_then(|p| p.file_name())
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_else(|| format!("{}.js", crate::panels::safe_stem(&self.assembly.name)));
        self.start_file_pick(
            ctx,
            FilePickRequest::SaveScript {
                start_dir,
                default_name,
            },
        );
    }

    pub(crate) fn open_native_export_picker(
        &mut self,
        ctx: &egui::Context,
        format: ExportFormat,
        include_payloads: bool,
        layout: ExportLayout,
        default_name: String,
    ) {
        let start_dir = default_start_dir(self.current_file.as_ref(), false);
        self.start_file_pick(
            ctx,
            FilePickRequest::ExportModel {
                format,
                include_payloads,
                layout,
                start_dir,
                default_name,
            },
        );
    }

    pub(crate) fn open_native_guide_picker(&mut self, ctx: &egui::Context, default_name: String) {
        let start_dir = default_start_dir(self.current_file.as_ref(), false);
        self.start_file_pick(
            ctx,
            FilePickRequest::ExportGuide {
                start_dir,
                default_name,
            },
        );
    }

    fn start_file_pick(&mut self, ctx: &egui::Context, request: FilePickRequest) {
        if self.pending_file_pick.is_some() {
            return;
        }
        #[cfg(test)]
        if let Some(hook) = &mut self.file_picker_hook {
            let purpose = request.purpose();
            let picked = hook(&request);
            self.pending_file_pick = Some(PendingFilePick::resolved(purpose, picked));
            return;
        }
        self.pending_file_pick = Some(spawn_native_picker(ctx, request));
    }

    fn poll_native_file_pick(&mut self) {
        let Some(pending) = &self.pending_file_pick else {
            return;
        };
        let picked = match pending.try_recv() {
            Ok(path) => path,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => None,
        };
        let purpose = pending.purpose;
        self.pending_file_pick = None;

        let Some(path) = picked else {
            return;
        };
        let outcome = match purpose {
            FilePickPurpose::OpenScript => self.open_script_file(&path),
            FilePickPurpose::SaveScript => self.save_script_file(&path),
            FilePickPurpose::ExportModel {
                format,
                include_payloads,
                layout,
            } => self.export_to_path(&path, format, include_payloads, layout),
            FilePickPurpose::ExportGuide => self.export_build_guide(&path),
        };
        match outcome {
            Ok(msg) => self.set_status(msg, false),
            Err(err) => self.set_status(err, true),
        }
    }

    pub(crate) fn open_script_file(&mut self, path: &Path) -> Result<String, String> {
        let script =
            std::fs::read_to_string(path).map_err(|err| format!("Open failed: {err}"))?;
        self.open_design(script, Some(path.to_owned()))?;
        Ok(format!("Loaded {}", path.display()))
    }

    pub(crate) fn save_script_file(&mut self, path: &Path) -> Result<String, String> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent).map_err(|err| format!("Save failed: {err}"))?;
        }
        std::fs::write(path, &self.script_editor).map_err(|err| format!("Save failed: {err}"))?;
        self.current_file = Some(path.to_owned());
        Ok(format!("Saved {}", path.display()))
    }

    pub(crate) fn export_to_path(
        &self,
        path: &Path,
        format: ExportFormat,
        include_payloads: bool,
        layout: ExportLayout,
    ) -> Result<String, String> {
        let bytes = if layout == ExportLayout::Print {
            let poses = if self.print_auto_orient && !include_payloads
                && let Some(cached) = &self.print_layout_poses
            {
                cached.clone()
            } else {
                anvil_sim::compute_print_export_poses(
                    &self.assembly,
                    self.print_auto_orient,
                    include_payloads,
                    self.print_overhang_deg,
                    DEFAULT_PRINT_SPACING_MM,
                    Some([self.print_bed_mm[0], self.print_bed_mm[1]]),
                )
            };
            anvil_core::export_assembly_with_poses(
                &self.assembly,
                &poses,
                path,
                format,
                include_payloads,
            )
            .map_err(|err| format!("Export failed: {err:#}"))?
        } else {
            anvil_core::export_assembly_with_layout(
                &self.assembly,
                path,
                format,
                include_payloads,
                layout,
                DEFAULT_PRINT_SPACING_MM,
            )
            .map_err(|err| format!("Export failed: {err:#}"))?
        };
        let kb = bytes as f64 / 1024.0;
        Ok(format!("Exported {} ({kb:.1} KB)", path.display()))
    }

    pub(crate) fn export_build_guide(&self, path: &Path) -> Result<String, String> {
        write_file(path, self.assembly.build_guide_markdown())
            .map_err(|err| format!("Export failed: {err:#}"))?;
        Ok(format!("Exported {}", path.display()))
    }

    fn open_design(&mut self, script: String, file: Option<PathBuf>) -> Result<(), String> {
        let before = self.snapshot();
        match self.commit_design(script.clone(), ParamOverrides::new(), Intent::Open) {
            Commit::Applied => {
                self.record_change(before);
                self.script_editor = script;
                self.start_document(file);
                Ok(())
            }
            Commit::Invalid(err) => Err(format!("Script failed: {err}")),
            Commit::Superseded => Err(SUPERSEDED.into()),
        }
    }

    pub(crate) fn evaluate_script_text(&mut self) {
        let text = self.script_editor.clone();
        for _ in 0..EDIT_ATTEMPTS {
            let base_script = self.active_script.clone();
            let before = self.snapshot();
            match self.commit_design(text.clone(), self.params.clone(), Intent::Edit) {
                Commit::Applied => {
                    self.record_change(before);
                    return;
                }
                Commit::Invalid(err) => {
                    self.eval_error = Some(err);
                    return;
                }
                Commit::Superseded => {
                    self.script_editor = text.clone();
                    if self.active_script != base_script {
                        break;
                    }
                }
            }
        }
        self.set_status(SUPERSEDED, true);
    }

    pub(crate) fn edit_params(&mut self, edit: impl Fn(&mut ParamOverrides)) {
        self.edit_params_during(None, edit);
    }

    pub(crate) fn edit_params_during(
        &mut self,
        gesture: Option<&str>,
        edit: impl Fn(&mut ParamOverrides),
    ) {
        let script = self.active_script.clone();
        for _ in 0..EDIT_ATTEMPTS {
            let mut params = self.params.clone();
            edit(&mut params);
            let before = self.snapshot();
            match self.commit_design(script.clone(), params, Intent::Edit) {
                Commit::Applied => {
                    self.record_param_change(before, gesture);
                    return;
                }
                Commit::Invalid(err) => {
                    self.eval_error = Some(err);
                    return;
                }
                Commit::Superseded if self.active_script != script => break,
                Commit::Superseded => {}
            }
        }
        self.set_status(SUPERSEDED, true);
    }

    fn commit_design(&mut self, script: String, params: ParamOverrides, intent: Intent) -> Commit {
        let assembly = match anvil_cad::evaluate_script(&script, &params) {
            Ok(assembly) => Arc::new(assembly),
            Err(err) => return Commit::Invalid(format!("{err:#}")),
        };
        let switched = is_different_design(&self.assembly, &assembly)
            || (intent == Intent::Open && script != self.active_script);
        if !self.sync_to_bridge(&script, &params, &assembly, switched) {
            self.poll_bridge_updates();
            return Commit::Superseded;
        }
        self.active_script = script;
        self.params = params;
        self.eval_error = None;
        self.apply_new_assembly(assembly, switched, intent == Intent::Open);
        Commit::Applied
    }

    #[must_use]
    fn sync_to_bridge(
        &mut self,
        script: &str,
        params: &ParamOverrides,
        assembly: &Arc<Assembly>,
        switched: bool,
    ) -> bool {
        let mut st = lock_state(&self.shared);
        if st.assembly_rev != self.seen_assembly_rev {
            return false;
        }
        st.replace_design(script.to_owned(), params.clone(), Arc::clone(assembly));
        self.seen_assembly_rev = st.assembly_rev;
        self.seen_sim_rev = st.sim_rev;
        self.seen_stress_rev = st.stress_rev;
        if switched {
            st.edit_annotations(Vec::clear);
            self.seen_annotations_rev = st.annotations_rev;
            self.annotations.clear();
        }
        true
    }

    pub(crate) fn sync_annotations_to_bridge(
        &mut self,
        edit: impl FnOnce(&mut Vec<Annotation>),
    ) -> bool {
        {
            let mut st = lock_state(&self.shared);
            if st.assembly_rev == self.seen_assembly_rev {
                st.edit_annotations(edit);
                self.annotations = st.annotations.clone();
                self.seen_annotations_rev = st.annotations_rev;
                return true;
            }
        }
        self.poll_bridge_updates();
        self.set_status(SUPERSEDED, true);
        false
    }

    fn apply_new_assembly(&mut self, assembly: Arc<Assembly>, switched: bool, refit_camera: bool) {
        let scene_start = |assembly: &Assembly, idx: usize| {
            let scene = assembly.physics_scenes.get(idx);
            scene.map(|scene| (scene.name.clone(), scene.motors))
        };
        let old_scene_start = scene_start(&self.assembly, self.selected_scene_idx);
        self.assembly = assembly;
        self.staged_assembly = None;
        self.design_gen += 1;

        if let Some(hl) = &self.render_options.highlight_part
            && self.assembly.part_by_name(hl).is_none()
        {
            self.render_options.highlight_part = None;
        }

        if switched || self.selected_test_idx >= self.assembly.tests.len() {
            self.selected_test_idx = preferred_interactive_test_idx(&self.assembly);
            self.user_selected_test = false;
            self.clear_solver_overrides();
        }

        if switched || self.selected_scene_idx >= self.assembly.physics_scenes.len() {
            self.selected_scene_idx = 0;
        }
        let scene_changed = switched
            || scene_start(&self.assembly, self.selected_scene_idx) != old_scene_start;

        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.release_parts();
        self.last_poke_feedback = None;
        self.discard_sim_result();
        self.pose_source = PoseSource::Design;
        self.render_options.pose_overrides = None;
        self.print_layout_poses = None;

        if switched {
            self.print_report = None;
            self.build_step = 0;
            self.assembly_autoplay = false;
            self.user_hidden_parts.clear();
            self.user_part_opacity.clear();
            self.context_menu = None;
        } else {
            let asm = &self.assembly;
            self.user_hidden_parts
                .retain(|name| asm.part_by_name(name).is_some());
            self.user_part_opacity
                .retain(|name, _| asm.part_by_name(name).is_some());
            if self
                .context_menu
                .as_ref()
                .and_then(|m| m.part.as_deref())
                .is_some_and(|name| asm.part_by_name(name).is_none())
            {
                self.context_menu = None;
            }
        }
        self.reset_stress(switched);

        self.clear_picks();

        if scene_changed {
            self.live_motors_enabled = false;
            if self.mode == WorkspaceMode::Physics {
                self.adopt_physics_scene();
            }
        }

        self.section_offset = Self::default_section_offset(&self.assembly, self.section_axis);
        self.apply_mode_stage(refit_camera || switched, false);
    }

    /// Closes the window if an MCP client asked for it.
    fn poll_close_request(&self, ctx: &egui::Context) {
        if std::mem::take(&mut lock_state(&self.shared).close_requested) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    fn poll_bridge_updates(&mut self) {
        let mut new_design: Option<(String, ParamOverrides, Arc<Assembly>)> = None;
        let mut new_annotations: Option<Vec<Annotation>> = None;
        let mut new_sim: Option<Option<SimResult>> = None;
        let mut new_stress: Option<(Vec<AgentStressEntry>, Option<String>)> = None;
        let mut new_view: Option<BridgeViewSync> = None;

        {
            let st = lock_state(&self.shared);
            self.last_mcp_event = st.last_mcp_event.clone();
            self.last_mcp_update = st.last_mcp_update;

            if st.assembly_rev != self.seen_assembly_rev {
                self.seen_assembly_rev = st.assembly_rev;
                new_design = Some((
                    st.script.clone(),
                    st.params.clone(),
                    Arc::clone(&st.assembly),
                ));
            }
            if st.annotations_rev != self.seen_annotations_rev {
                self.seen_annotations_rev = st.annotations_rev;
                new_annotations = Some(st.annotations.clone());
            }
            if st.sim_rev != self.seen_sim_rev {
                self.seen_sim_rev = st.sim_rev;
                new_sim = Some(st.sim_result.clone());
            }
            if st.stress_rev != self.seen_stress_rev {
                self.seen_stress_rev = st.stress_rev;
                new_stress = Some((st.stress_results.clone(), st.latest_stress_label.clone()));
            }
            if st.view_rev != self.seen_view_rev {
                self.seen_view_rev = st.view_rev;
                new_view = st.pending_view.clone();
            }
        }

        if let Some((script, params, assembly)) = new_design {
            let before = self.snapshot();
            if script != self.active_script {
                self.script_editor = script.clone();
                self.active_script = script;
                self.start_document(None);
            }
            self.params = params;
            self.record_change(before);
            self.eval_error = None;
            let switched = is_different_design(&self.assembly, &assembly);
            self.apply_new_assembly(assembly, switched, false);
        }
        if let Some(annotations) = new_annotations {
            let last_id = annotations.iter().map(|a| a.id).max().unwrap_or(0);
            self.next_annotation_id = self.next_annotation_id.max(last_id + 1);
            self.annotations = annotations;
        }
        if let Some(sim_result) = new_sim {
            let has_result = sim_result.is_some();
            if has_result && self.follow_mcp {
                self.set_mode(WorkspaceMode::Physics);
            }
            self.load_sim_result(sim_result);
        }
        if let Some((stress_results, latest_label)) = new_stress {
            let had_new = !stress_results.is_empty();
            self.replace_agent_stress_results(stress_results);
            if had_new && self.follow_mcp {
                self.stress_is_custom = false;
                let target_idx = latest_label
                    .as_deref()
                    .and_then(|lbl| self.agent_stress_results.iter().position(|e| e.label == lbl))
                    .unwrap_or(self.agent_stress_results.len() - 1);
                if self.mode == WorkspaceMode::Stress {
                    self.select_curated_stress(target_idx);
                } else {
                    // Entering the mode analyzes the selected case when there is no current run.
                    self.selected_stress_idx = target_idx;
                    self.stress_run = None;
                    self.set_mode(WorkspaceMode::Stress);
                }
            }
        }
        if let Some(view) = new_view
            && self.follow_mcp
        {
            self.apply_bridge_view(view);
        }
    }

    fn apply_bridge_view(&mut self, view: BridgeViewSync) {
        // Entering Print mode lays out the plate, so only a plate already on screen needs it here.
        let mut plate_outdated = false;
        if let Some(auto_orient) = view.auto_orient
            && self.print_auto_orient != auto_orient
        {
            self.print_auto_orient = auto_orient;
            self.print_layout_poses = None;
            plate_outdated = self.mode == WorkspaceMode::Print;
        }
        if let Some(mode_name) = view.mode.as_deref() {
            let target = match mode_name {
                "cad" => Some(WorkspaceMode::Cad),
                "print" => Some(WorkspaceMode::Print),
                "physics" => Some(WorkspaceMode::Physics),
                "stress" => Some(WorkspaceMode::Stress),
                "assembly" => Some(WorkspaceMode::Assembly),
                _ => None,
            };
            if let Some(mode) = target {
                self.set_mode(mode);
            }
        }
        if let Some(ortho) = view.orthographic {
            self.camera.orthographic = ortho;
        }
        if let Some(explode) = view.explode_factor {
            self.render_options.explode_factor = explode;
            if self.mode == WorkspaceMode::Cad {
                self.cad_explode_factor = explode;
            }
        }
        if let Some(grid) = view.show_grid {
            self.render_options.show_grid = grid;
            if self.mode == WorkspaceMode::Cad {
                self.cad_show_grid = grid;
            }
        }
        if let Some(payloads) = view.show_payloads {
            self.render_options.show_payloads = payloads;
            if self.mode == WorkspaceMode::Cad {
                self.cad_show_payloads = payloads;
            }
        }
        if let Some(oh) = view.overhang_heatmap {
            self.render_options.overhang_heatmap = oh;
            if self.mode == WorkspaceMode::Print {
                self.print_show_heatmap = oh;
            }
        }
        if let Some(angle) = view.overhang_angle_deg {
            self.render_options.overhang_angle_deg = angle;
            if self.mode == WorkspaceMode::Print
                && (self.print_overhang_deg - angle).abs() > 1e-3
            {
                self.print_overhang_deg = angle;
                plate_outdated = true;
            }
        }
        if plate_outdated && self.mode == WorkspaceMode::Print {
            self.refresh_print_plate();
        }
        if let Some(enabled) = view.section_enabled {
            self.section_enabled = enabled;
            if let Some(axis_name) = view.section_axis.as_deref() {
                self.section_axis = match axis_name {
                    "x" | "X" => SectionAxis::X,
                    "y" | "Y" => SectionAxis::Y,
                    _ => SectionAxis::Z,
                };
            }
            if let Some(offset) = view.section_offset {
                self.section_offset = offset;
            }
            if let Some(flip) = view.section_flip {
                self.section_flip = flip;
            }
            self.sync_section_plane();
        }
        if let Some(hidden) = view.hidden_parts {
            self.user_hidden_parts = hidden
                .into_iter()
                .filter(|n| self.assembly.part_by_name(n).is_some())
                .collect();
        }
        if let Some(opacities) = view.part_opacity {
            self.user_part_opacity = opacities
                .into_iter()
                .filter(|(n, v)| {
                    self.assembly.part_by_name(n).is_some() && v.is_finite() && *v < OPAQUE
                })
                .map(|(n, v)| (n, v.clamp(0.05, 1.0)))
                .collect();
        }
        if let Some(highlight) = view.highlight_part {
            self.render_options.highlight_part =
                highlight.filter(|n| self.assembly.part_by_name(n).is_some());
        }
        self.sync_part_visibility();
        if let Some(step) = view.build_step
            && self.mode == WorkspaceMode::Assembly
        {
            self.select_build_step(step);
        }
        if let Some(cam_view) = &view.view {
            self.apply_step_camera_view(cam_view);
        }
    }

    /// The selected test as the geometry on screen declares it, since its pushes, anchors and
    /// expectations may follow the staged pose.
    fn declared_sim_test(&self) -> Option<&SimTestDef> {
        let test = self.assembly.tests.get(self.selected_test_idx)?;
        let staged = self
            .staged_assembly
            .as_ref()
            .and_then(|(_, staged)| staged.test_by_name(&test.name));
        Some(staged.unwrap_or(test))
    }

    /// Stages the design with the `params` of the selected test and returns the geometry to
    /// simulate.
    fn stage_for_selected_test(&mut self) -> Result<Arc<Assembly>> {
        let Some(test) = self.assembly.tests.get(self.selected_test_idx) else {
            return self.stage_for_case_params(&ParamOverrides::new());
        };
        let (name, params) = (test.name.clone(), test.params.clone());
        let assembly = self.stage_for_case_params(&params)?;
        if assembly.test_by_name(&name).is_none() {
            self.set_staged_assembly(None);
            anyhow::bail!("the script does not declare test `{name}` with the params of that test");
        }
        Ok(assembly)
    }

    fn script_contact_mode(&self) -> ContactMode {
        self.declared_live_scenario()
            .map_or(ContactMode::Hybrid, |t| t.contact_mode)
    }

    pub(crate) fn contact_mode(&self) -> ContactMode {
        self.contact_mode_override
            .unwrap_or_else(|| self.script_contact_mode())
    }

    pub(crate) fn set_contact_mode(&mut self, mode: ContactMode) {
        if mode != self.contact_mode() {
            self.contact_mode_override = (mode != self.script_contact_mode()).then_some(mode);
            self.rebuild_live_sim();
        }
    }

    pub(super) fn clear_solver_overrides(&mut self) {
        self.contact_mode_override = None;
        self.sim_dt_override = None;
        self.sim_gravity_override = None;
        self.sim_ground_override = None;
    }

    /// Selects the test to verify, which live physics plays as well if there are no scenes.
    pub(crate) fn select_test(&mut self, idx: usize) {
        self.selected_test_idx = idx;
        self.user_selected_test = true;
        if self.physics_scene().is_none() {
            self.clear_solver_overrides();
            self.rebuild_live_sim();
        }
    }

    pub(crate) fn set_sim_dt(&mut self, dt_s: f32) {
        let base_dt = self
            .declared_live_scenario()
            .map_or_else(|| SimTestDef::default().dt_s, |t| t.dt_s);
        let next = ((dt_s - base_dt).abs() > 1e-6).then_some(dt_s);
        if self.sim_dt_override != next {
            self.sim_dt_override = next;
            self.rebuild_live_sim();
        }
    }

    pub(crate) fn set_sim_gravity(&mut self, enabled: bool) {
        let base_gravity = self
            .declared_live_scenario()
            .map_or_else(|| SimTestDef::default().has_gravity(), |t| t.has_gravity());
        let next = (enabled != base_gravity).then_some(enabled);
        if self.sim_gravity_override != next {
            self.sim_gravity_override = next;
            self.rebuild_live_sim();
        }
    }

    pub(crate) fn set_sim_ground(&mut self, enabled: bool) {
        let base_ground = self
            .declared_live_scenario()
            .map_or_else(|| SimTestDef::default().ground_plane, |t| t.ground_plane);
        let next = (enabled != base_ground).then_some(enabled);
        if self.sim_ground_override != next {
            self.sim_ground_override = next;
            self.rebuild_live_sim();
        }
    }

    /// The scenario of live physics with the solver settings that the user changed.
    pub(crate) fn current_sim_test(&self) -> SimTestDef {
        let mut test = self
            .declared_live_scenario()
            .unwrap_or_default();
        test.contact_mode = self.contact_mode();
        if let Some(dt_s) = self.sim_dt_override {
            test.dt_s = dt_s;
        }
        if let Some(gravity) = self.sim_gravity_override {
            test.gravity = gravity;
            if gravity && test.gravity_mps2 == Some([0.0; 3]) {
                test.gravity_mps2 = None;
            }
        }
        if let Some(ground_plane) = self.sim_ground_override {
            test.ground_plane = ground_plane;
        }
        test
    }

    fn ensure_live_sim(&mut self) -> bool {
        let unused_poke_session = self.live_session == LiveSession::Poke
            && self.active_poke.is_none()
            && self.active_grab.is_none();
        match &self.live_sim {
            Some(sim) if !(unused_poke_session && sim.time_s() == 0.0 && self.live_motors_enabled) => {
                self.show_live_sim();
                true
            }
            _ => {
                self.start_live_sim(self.live_session_for_motors())
            }
        }
    }

    fn ensure_poke_session(&mut self) -> bool {
        let pushes_end_s = self
            .current_sim_test()
            .pushes
            .iter()
            .map(|p| p.start_s + p.duration_s)
            .fold(0.0, f32::max);
        match &self.live_sim {
            Some(sim) if self.live_session == LiveSession::Poke || sim.time_s() >= pushes_end_s => {
                self.show_live_sim();
                true
            }
            _ => self.start_live_sim(LiveSession::Poke),
        }
    }

    fn start_live_sim(&mut self, session: LiveSession) -> bool {
        self.release_parts();
        if self.is_waiting_for_design() {
            return false;
        }
        let started = self.stage_for_live_scenario().and_then(|assembly| {
            let mut test = self.current_sim_test();
            // The user may have switched the motors since.
            test.motors = Some(self.live_motors_enabled);
            if session == LiveSession::Poke {
                test.pushes.clear();
            }
            let motors = self.live_motors_enabled;
            anvil_sim::run_live_stepper_with_motors(&assembly, None, Some(test), motors)
        });
        match started {
            Ok(sim) => {
                self.live_sim = Some(sim);
                self.live_session = session;
                self.live_error = None;
                self.show_live_sim();
                true
            }
            Err(err) => {
                self.live_sim = None;
                self.live_error = Some(format!("{err:#}"));
                self.live_playing = false;
                false
            }
        }
    }

    fn release_parts(&mut self) {
        self.active_poke = None;
        self.active_grab = None;
    }

    fn show_live_sim(&mut self) {
        if let Some(sim) = &self.live_sim {
            self.playback_playing = false;
            self.render_options.pose_overrides = Some(sim.current_poses());
            if self.pose_source != PoseSource::LiveSim {
                self.pose_source = PoseSource::LiveSim;
                self.sync_physics_stage();
            }
        }
    }

    pub(crate) fn play_live_sim(&mut self) {
        self.live_playing = self.ensure_live_sim();
    }

    pub(crate) fn step_live_sim(&mut self) {
        if self.ensure_live_sim() {
            self.live_playing = false;
            self.advance_live_sim(1.0 / 60.0);
        }
    }

    fn advance_live_sim(&mut self, dt: f32) {
        let Some(sim) = &mut self.live_sim else {
            self.live_playing = false;
            self.release_parts();
            return;
        };
        let mut left = dt;
        if let Some(poke) = &mut self.active_poke {
            let push_s = poke.remaining_s.min(dt);
            if let Some(pose) = sim.current_poses().get(&poke.part) {
                let point = pose.to_mat4().transform_point3(poke.local_point);
                sim.apply_poke(&poke.part, point.to_array(), poke.force_n.to_array());
            }
            sim.step(push_s);
            left -= push_s;
            poke.remaining_s -= push_s;
            if poke.remaining_s <= 0.0 {
                self.active_poke = None;
            }
        }
        if let Some(grab) = &self.active_grab {
            grab.pull(sim);
        }
        sim.step(left);
        self.show_live_sim();
    }

    /// Drops the result of a verification test, also of one that is still running.
    fn discard_sim_result(&mut self) {
        self.sim_run = None;
        self.sim_result = None;
        self.sim_result_params.clear();
        self.keyframe_idx = 0;
        self.playback_playing = false;
        self.playback_time_s = 0.0;
    }

    pub(crate) fn reset_live_sim(&mut self) {
        self.live_error = None;
        self.release_parts();
        self.discard_sim_result();
        if let Some(sim) = &mut self.live_sim {
            sim.reset();
            self.show_live_sim();
            self.live_playing = self.mode == WorkspaceMode::Physics;
        } else if self.mode == WorkspaceMode::Physics {
            if self.start_live_sim(self.live_session_for_motors()) {
                self.live_playing = true;
            }
        } else {
            self.live_playing = false;
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    pub(crate) fn rebuild_live_sim(&mut self) {
        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.release_parts();
        self.sync_physics_stage();
        if self.mode == WorkspaceMode::Physics {
            if self.start_live_sim(self.live_session_for_motors()) {
                self.live_playing = true;
            }
        } else if self.pose_source == PoseSource::LiveSim {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    /// Verifies the selected test. The solver settings of the user belong to live physics, so they
    /// apply only if that plays the same test.
    pub(crate) fn start_background_sim_test(&mut self, ctx: &egui::Context) {
        if self.sim_run.is_some() {
            return;
        }
        let has_scenes = self.physics_scene().is_some();
        let assembly = match self.stage_for_selected_test() {
            Ok(assembly) => assembly,
            Err(err) => {
                self.set_status(format!("Simulation failed: {err:#}"), true);
                if has_scenes && self.live_sim.is_none() {
                    self.rebuild_live_sim();
                }
                return;
            }
        };
        let test = if has_scenes {
            self.declared_sim_test().cloned().unwrap_or_default()
        } else {
            self.current_sim_test()
        };
        self.spawn_sim_run(ctx, move || {
            anvil_sim::run_simulation_with_options(
                &assembly,
                None,
                Some(test),
                anvil_sim::SimRunOptions {
                    timeout: None,
                    check_hook: Some(&anvil_cad::evaluate_sim_check),
                },
            )
            .map_err(|e| format!("{e:#}"))
        });
    }

    fn spawn_sim_run(
        &mut self,
        ctx: &egui::Context,
        run: impl FnOnce() -> Result<SimResult, String> + Send + 'static,
    ) {
        struct RepaintOnDrop(egui::Context);
        impl Drop for RepaintOnDrop {
            fn drop(&mut self) {
                self.0.request_repaint();
            }
        }

        let (tx, rx) = mpsc::channel();
        let repaint = RepaintOnDrop(ctx.clone());
        let spawned = std::thread::Builder::new()
            .name("anvil-sim-runner".into())
            .spawn(move || {
                let _repaint = repaint;
                let tx = tx;
                let _ = tx.send(run());
            });
        match spawned {
            Ok(_) => {
                self.sim_run = Some(SimRun {
                    design_gen: self.design_gen,
                    staged_params: self.staged_params(),
                    rx,
                });
            }
            Err(err) => self.set_status(format!("Simulation failed to start: {err}"), true),
        }
    }

    fn poll_background_sim_test(&mut self) {
        let Some(run) = &mut self.sim_run else {
            return;
        };
        if run.design_gen != self.design_gen {
            self.sim_run = None;
            return;
        }
        let outcome = match run.rx.try_recv() {
            Ok(outcome) => outcome,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("the simulation thread stopped unexpectedly".into())
            }
        };
        let staged_params = std::mem::take(&mut run.staged_params);
        self.sim_run = None;
        match outcome {
            Ok(result) => self.load_staged_sim_result(Some(result), staged_params),
            Err(err) => self.set_status(format!("Simulation failed: {err}"), true),
        }
    }

    /// Loads a result that was simulated on the design itself.
    pub(crate) fn load_sim_result(&mut self, result: Option<SimResult>) {
        self.load_staged_sim_result(result, ParamOverrides::new());
    }

    fn load_staged_sim_result(&mut self, result: Option<SimResult>, params: ParamOverrides) {
        self.sim_result = result;
        self.sim_result_params = params;
        self.keyframe_idx = 0;
        self.playback_playing = false;
        self.playback_time_s = 0.0;
        if self.mode != WorkspaceMode::Physics {
            return;
        }
        if self
            .sim_result
            .as_ref()
            .is_some_and(|res| !res.keyframes.is_empty())
        {
            self.live_playing = false;
            self.active_grab = None;
            self.show_keyframe(0);
        } else if self.pose_source == PoseSource::Keyframe {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
            self.sync_physics_stage();
        }
    }

    pub(crate) fn select_keyframe(&mut self, idx: usize) {
        if let Some(res) = &self.sim_result
            && !res.keyframes.is_empty()
        {
            let clamped = idx.min(res.keyframes.len() - 1);
            self.playback_time_s = res.keyframes[clamped].time_s;
            self.live_playing = false;
            self.show_keyframe(clamped);
        }
    }

    /// Poses the geometry that was simulated as in keyframe `idx` of the result.
    fn show_keyframe(&mut self, idx: usize) {
        let params = self.sim_result_params.clone();
        if let Err(err) = self.stage_for_case_params(&params) {
            self.playback_playing = false;
            self.set_status(format!("Cannot show the simulation: {err:#}"), true);
            return;
        }
        let Some(keyframe) = self.sim_result.as_ref().and_then(|r| r.keyframes.get(idx)) else {
            return;
        };
        self.keyframe_idx = idx;
        self.render_options.pose_overrides = Some(keyframe.poses.clone());
        if self.pose_source != PoseSource::Keyframe {
            self.pose_source = PoseSource::Keyframe;
            self.sync_physics_stage();
        }
    }

    fn print_inputs(&self) -> PrintInputs {
        PrintInputs {
            nozzle_mm: self.print_nozzle_mm,
            overhang_deg: self.print_overhang_deg,
            bed_mm: self.print_bed_mm,
            clearance_mm: self.print_clearance_mm,
            auto_orient: self.print_auto_orient,
            design_gen: self.design_gen,
        }
    }

    pub(crate) fn print_report_outdated(&self) -> bool {
        self.print_report
            .as_ref()
            .is_some_and(|(_, inputs)| *inputs != self.print_inputs())
    }

    pub(crate) fn add_annotation_from_draft(&mut self) {
        let text = self.annotation_draft.trim().to_owned();
        if text.is_empty() {
            return;
        }
        let Some(hit) = self.pending_annotation.take() else {
            return;
        };
        let id = self.next_annotation_id;
        let added = self.sync_annotations_to_bridge(|annotations| {
            annotations.push(Annotation {
                id,
                part: Some(hit.part_name),
                point_mm: hit.point_mm,
                normal: hit.normal,
                text,
            });
        });
        if added {
            self.next_annotation_id += 1;
            self.annotation_draft.clear();
        }
    }

    fn step_simulations(&mut self, ctx: &egui::Context) {
        let dt = ctx.input(|i| i.stable_dt).clamp(1.0 / 240.0, 0.05);

        if let Some(transition) = &mut self.camera_transition {
            let done = transition.step(&mut self.camera, dt);
            if done {
                self.camera_transition = None;
            } else {
                ctx.request_repaint();
            }
        }

        self.step_assembly_animation(ctx, dt);

        if self.live_playing {
            self.advance_live_sim(dt);
            ctx.request_repaint();
        } else if self.playback_playing {
            if let Some(res) = &self.sim_result
                && res.keyframes.len() >= 2
            {
                let max_t = res.keyframes.last().map_or(0.0, |k| k.time_s).max(1e-3);
                self.playback_time_s += dt;
                if self.playback_time_s > max_t {
                    self.playback_time_s = 0.0;
                }
                let idx = res
                    .keyframes
                    .iter()
                    .rposition(|kf| kf.time_s <= self.playback_time_s)
                    .unwrap_or(0);
                self.show_keyframe(idx);
                ctx.request_repaint();
            } else {
                self.playback_playing = false;
            }
        }
    }

    fn handle_viewport_click(
        &mut self,
        ctx: &egui::Context,
        hit: Option<PickHit>,
        ray_dir: Option<Vec3>,
    ) {
        let drawn = Placement::drawn(self.display_assembly(), &self.render_options);
        match self.active_tool {
            ViewportTool::Inspect => {
                self.render_options.highlight_part = hit.as_ref().map(|h| h.part_name.clone());
                self.inspect_hit = hit.map(|h| drawn.designed_hit(h));
            }
            ViewportTool::Measure => {
                if let Some(h) = hit {
                    let h = drawn.designed_hit(h);
                    if self.measure_a.is_none() || self.measure_b.is_some() {
                        self.measure_a = Some(h);
                        self.measure_b = None;
                    } else {
                        self.measure_b = Some(h);
                    }
                }
            }
            ViewportTool::Annotate => {
                if let Some(h) = hit {
                    self.pending_annotation = Some(drawn.designed_hit(h));
                }
            }
            ViewportTool::Poke => {
                if let Some(h) = hit {
                    self.poke(&drawn, &h, ray_dir);
                    ctx.request_repaint();
                }
            }
            ViewportTool::Grab => {}
        }
    }

    fn poke(&mut self, drawn: &Placement, hit: &PickHit, ray_dir: Option<Vec3>) {
        let name = &hit.part_name;
        let assembly = Arc::clone(self.display_assembly());
        let Some(part) = assembly.part_by_name(name) else {
            return;
        };
        if self.is_fixed_by_script(name) {
            self.set_status(format!("`{name}` is fixed and cannot be pushed"), false);
            return;
        }
        if self.explain_anchor(name) {
            return;
        }
        let mass_kg = part.stats.mass_g / 1000.0;
        let to_local = part.initial_pose.to_mat4().inverse();

        let mut push_dir = -Vec3::from(hit.normal).normalize_or_zero();
        if let Some(rd) = ray_dir
            && push_dir.dot(rd) < 0.0
        {
            push_dir = rd.normalize_or_zero();
        }
        if push_dir.length_squared() < 1e-6 {
            push_dir = ray_dir.unwrap_or(Vec3::Y).normalize_or(Vec3::Y);
        }
        let designed_point = drawn.designed_point(name, Vec3::from(hit.point_mm));
        let designed_dir = drawn.designed_dir(name, push_dir);

        if !self.ensure_poke_session() {
            return;
        }
        let Some(sim) = &self.live_sim else {
            return;
        };
        let live = Placement::new(self.display_assembly(), Some(&sim.current_poses()), 0.0);
        // Scale the peak nudge speed monotonically with force so every slider/input change gives a
        // proportionally stronger push without launching tiny printed parts off-screen.
        let speed_cap = (0.25 * self.poke_force_n.sqrt()).clamp(0.15, 25.0);
        self.active_poke = Some(ActivePoke {
            part: name.clone(),
            local_point: to_local.transform_point3(designed_point),
            force_n: live.place_dir(name, designed_dir) * self.poke_force_n,
            remaining_s: (speed_cap * mass_kg / self.poke_force_n.max(1e-3)).min(POKE_DURATION_S),
        });
        self.live_playing = true;
        let msg = format!("Applied {:.1} N impulse to `{name}`", self.poke_force_n);
        self.last_poke_feedback = Some(msg.clone());
        self.set_status(msg, false);
    }

    /// Effective render options sent to the 3D viewport, overlaying transient sidebar card hover
    /// highlight on top of any persistent `highlight_part` without mutating it.
    pub(crate) fn effective_render_options(&self) -> RenderOptions {
        let mut opts = self.render_options.clone();
        if let Some(hovered) = &self.sidebar_hover_part {
            opts.highlight_part = Some(hovered.clone());
        }
        opts
    }

    fn schedule_timed_repaints(&self, ctx: &egui::Context) {
        if let Some((_, _, shown_at)) = &self.status_banner
            && let Some(left) = STATUS_DURATION.checked_sub(shown_at.elapsed())
        {
            ctx.request_repaint_after(left);
        }
        if let (Some(_), Some(updated_at)) = (&self.last_mcp_event, self.last_mcp_update) {
            let age = updated_at.elapsed();
            let shown_unit_s = if age.as_secs() < 60 { 1 } else { 60 };
            let next_change = Duration::from_secs((age.as_secs() / shown_unit_s + 1) * shown_unit_s);
            ctx.request_repaint_after(next_change.saturating_sub(age));
        }
    }

    fn handle_viewcube_action(&mut self, action: ViewCubeAction, ctx: &egui::Context) {
        match action {
            ViewCubeAction::None => {}
            ViewCubeAction::Snap { yaw, pitch, label } => {
                self.snap_camera_to(yaw, pitch, &label);
                ctx.request_repaint();
            }
            ViewCubeAction::Orbit { dx, dy } => {
                self.camera_transition = None;
                self.camera.orbit(dx, dy);
                self.active_view_label = "Orbit".into();
                ctx.request_repaint();
            }
            ViewCubeAction::Home => {
                self.set_camera_preset(ViewPreset::Iso, "Iso");
                ctx.request_repaint();
            }
            ViewCubeAction::Fit => {
                self.fit_camera();
                ctx.request_repaint();
            }
            ViewCubeAction::ToggleOrtho => {
                self.camera.orthographic = !self.camera.orthographic;
                ctx.request_repaint();
            }
        }
    }

    /// Draws one frame of the application.
    fn draw(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();

        self.poll_bridge_updates();
        self.poll_background_sim_test();
        self.poll_native_file_pick();
        self.handle_history_keys(&ctx);
        self.step_simulations(&ctx);
        self.sidebar_hover_part = None;

        // Minimal studio top header bar with the 5 dedicated mode tabs
        egui::Panel::top("anvil_top_toolbar")
            .resizable(false)
            .frame(
                egui::Frame::NONE
                    .fill(crate::theme::BG_TOPBAR)
                    .stroke(egui::Stroke::new(1.0, crate::theme::BORDER_SUBTLE))
                    .inner_margin(egui::Margin::symmetric(14, 7)),
            )
            .show(ui, |ui| {
                self.draw_top_toolbar(ui);
            });

        // Parts sidebar on the left, the same in every mode
        let mut parts_open = self.parts_sidebar_open;
        let closed = egui::Panel::left("anvil_parts_sidebar")
            .resizable(true)
            .default_size(248.0)
            .size_range(200.0..=340.0)
            .frame(crate::theme::side_panel_frame())
            .show_collapsible(ui, &mut parts_open, |ui| self.draw_parts_sidebar(ui))
            .is_some_and(|panel| panel.inner);
        self.parts_sidebar_open = parts_open && !closed;

        // Single collapsible contextual inspector drawer on the right (keeps the 3D viewport dominant)
        let mut drawer_open = self.drawer_open;
        egui::Panel::right("anvil_inspector_drawer")
            .resizable(true)
            .default_size(310.0)
            .min_size(250.0)
            .max_size(520.0)
            .frame(crate::theme::side_panel_frame())
            .show_collapsible(ui, &mut drawer_open, |ui| {
                self.draw_inspector_drawer(ui);
            });
        self.drawer_open = drawer_open;

        // Central 3D viewport (full bleed, always added last)
        let mut viewport_rect = egui::Rect::NOTHING;
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let prev_camera = self.camera;
            let assembly = Arc::clone(self.display_assembly());
            let effective_opts = self.effective_render_options();
            let mut view = show_viewport(ui, &assembly, &mut self.camera, &effective_opts);
            viewport_rect = view.response.rect;

            // Interactive 3D section plane gizmo in CAD mode intercepts drag & axis/flip clicks before orbit
            let mut section_gizmo = SectionGizmoResult::default();
            if self.mode == WorkspaceMode::Cad && self.section_enabled {
                let range = self.section_offset_range();
                section_gizmo = interact_section_gizmo(
                    ui,
                    viewport_rect,
                    view.response.hovered(),
                    &prev_camera,
                    &assembly.bounds(),
                    self.section_axis,
                    self.section_offset,
                    self.section_flip,
                    range,
                    &mut self.section_drag,
                );
                let mut plane_changed = false;
                if let Some(axis) = section_gizmo.new_axis {
                    self.section_axis = axis;
                    self.section_offset = Self::default_section_offset(&self.assembly, axis);
                    self.sync_section_plane();
                    plane_changed = true;
                }
                if section_gizmo.toggle_flip {
                    self.section_flip = !self.section_flip;
                    self.sync_section_plane();
                    plane_changed = true;
                }
                if let Some(new_offset) = section_gizmo.new_offset {
                    self.section_offset = new_offset;
                    self.sync_section_plane();
                    plane_changed = true;
                }
                if section_gizmo.dragging || section_gizmo.consumed {
                    let camera_moved = self.camera != prev_camera;
                    if camera_moved {
                        self.camera = prev_camera;
                    }
                    if camera_moved || plane_changed {
                        let scene = ViewportCallback::new(
                            view.response.id,
                            Arc::clone(&assembly),
                            self.camera,
                            self.effective_render_options(),
                        );
                        ui.painter().add(scene.into_shape(viewport_rect));
                    }
                    ctx.request_repaint();
                }
            } else {
                self.section_drag = None;
            }
            let section_gizmo_busy = section_gizmo.dragging || section_gizmo.consumed;

            if !section_gizmo_busy {
                self.update_grab(ui, &mut view, prev_camera);
                if self.camera != prev_camera && view.response.dragged() {
                    self.camera_transition = None;
                    self.active_view_label = "Orbit".into();
                }
            }

            if self.mode == WorkspaceMode::Cad && self.section_enabled {
                paint_section_gizmo(
                    ui,
                    viewport_rect,
                    &self.camera,
                    &assembly.bounds(),
                    self.section_axis,
                    self.section_offset,
                    self.section_flip,
                    section_gizmo.dragging,
                    section_gizmo.hover_target,
                );
            }

            if view.response.secondary_clicked()
                && let Some(pos) = view.response.interact_pointer_pos()
            {
                let hit = view.pick(self.display_assembly(), &self.render_options);
                self.context_menu = Some(ViewportContextMenu {
                    pos,
                    part: hit.map(|h| h.part_name),
                });
            } else if view.response.clicked() && !section_gizmo_busy && !section_gizmo.hovered {
                self.context_menu = None;
                let hit = view.pick(self.display_assembly(), &self.render_options);
                let ray_dir = view.pointer_ray.map(|(_, d)| d);
                self.handle_viewport_click(&ctx, hit, ray_dir);
            } else if view.response.dragged() {
                self.context_menu = None;
            } else if view.response.hovered() && !view.response.dragged() {
                let hover_pos = view.response.hover_pos();
                if hover_pos != self.last_hover_pos || self.camera != prev_camera {
                    self.last_hover_pos = hover_pos;
                    self.hover_part = view
                        .pick(self.display_assembly(), &self.render_options)
                        .map(|h| h.part_name);
                }
            } else if !view.response.hovered() {
                self.hover_part = None;
                self.last_hover_pos = None;
            }

            let has_pins = !self.annotations.is_empty()
                || [&self.inspect_hit, &self.measure_a, &self.measure_b, &self.pending_annotation]
                    .iter()
                    .any(|hit| hit.is_some());
            let placement = if has_pins {
                Placement::drawn(self.display_assembly(), &self.render_options)
            } else {
                Placement::designed()
            };
            let status = self.active_status().map(|(m, e)| (m.to_owned(), e));
            let stress_overlay = self.stress_overlay();
            let overlay = OverlayData {
                camera: &self.camera,
                rect: view.response.rect,
                tool: self.active_tool,
                placement: &placement,
                inspect_hit: self.inspect_hit.as_ref(),
                measure_a: self.measure_a.as_ref(),
                measure_b: self.measure_b.as_ref(),
                annotations: &self.annotations,
                pending_annotation: self.pending_annotation.as_ref(),
                grab_tether: self.grab_tether(),
                stress_overlay,
                assembly_guides: &self.assembly_guides,
                hover_part: self.hover_part.as_deref(),
                eval_error: self.eval_error.as_deref(),
                status_message: status.as_ref().map(|(m, e)| (m.as_str(), *e)),
            };
            draw_viewport_overlay(ui, &overlay);
        });

        // Interactive 3D ViewCube in the viewport's top-right corner
        let cube_action = draw_viewcube(&ctx, viewport_rect, &self.camera);
        self.handle_viewcube_action(cube_action, &ctx);

        // Mode-specific floating viewport controls & info cards
        self.draw_viewport_docks(&ctx, viewport_rect);

        // Right-click part visibility & opacity context menu inside the 3D viewport
        self.draw_viewport_context_menu(&ctx, viewport_rect);

        self.draw_waiting_card(&ctx, viewport_rect);

        // File / Export modal windows
        self.draw_dialogs(&ctx);
        self.schedule_timed_repaints(&ctx);
    }
}

/// Picks the best default test for interactive tabletop physics:
/// 1. First grounded gravity test without fixed-part overrides or staging parameter overrides.
/// 2. First grounded gravity test.
/// 3. First gravity-enabled test.
/// 4. Index `0`.
pub(crate) fn preferred_interactive_test_idx(assembly: &Assembly) -> usize {
    assembly
        .tests
        .iter()
        .position(|t| {
            t.has_gravity() && t.ground_plane && t.fixed_parts.is_empty() && t.params.is_empty()
        })
        .or_else(|| {
            assembly
                .tests
                .iter()
                .position(|t| t.has_gravity() && t.ground_plane)
        })
        .or_else(|| assembly.tests.iter().position(|t| t.has_gravity()))
        .unwrap_or(0)
}

impl eframe::App for AnvilApp {
    /// Runs before every frame, and also while the window is hidden or minimized.
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll_close_request(ctx);
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw(ui);
    }
}
