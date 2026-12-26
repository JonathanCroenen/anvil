//! Native `eframe` + `wgpu` CAD studio application.

use crate::bridge::{BridgeServer, BridgeSharedState, is_different_design, lock_state};
use crate::cli::{OpenArgs, write_file};
use crate::examples::{BUILT_IN_EXAMPLES, BuiltInExample, default_example};
use crate::overlay::{OverlayData, ViewportTool, draw_viewport_overlay};
use crate::panels::{FileDialogState, LeftTab, RightTab, SectionAxis};
use crate::placement::Placement;
use anvil_core::{
    Annotation, Assembly, ContactMode, DEFAULT_PRINT_SPACING_MM, ExportFormat, ExportLayout,
    ParamOverrides, PrintabilityReport, SimResult, SimTestDef, SupportMode,
};
use anvil_render::{
    OrbitCamera, PickHit, RenderOptions, SectionPlane, ViewPreset, ViewportRenderer, show_viewport,
};
use anvil_sim::LiveSim;
use anyhow::{Context, Result};
use eframe::egui;
use glam::Vec3;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

mod build_preview;
mod grab;
mod history;
mod stress;
#[cfg(test)]
mod tests;

use grab::ActiveGrab;
use history::History;
use stress::StressRun;

const STATUS_DURATION: Duration = Duration::from_secs(6);
/// Longest time a poke pushes.
const POKE_DURATION_S: f32 = 0.04;
/// Speed of the poking finger. A part that reaches it moves away from the finger, which ends the
/// push, so light parts are nudged instead of thrown.
const POKE_SPEED_M_S: f32 = 1.0;
/// Evaluations of a local edit before it gives up on a design that MCP keeps changing.
const EDIT_ATTEMPTS: usize = 3;
const SUPERSEDED: &str = "An MCP client changed the design at the same moment. Review it and try again.";

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BridgeStatus {
    Disabled,
    Listening(u16),
    Unavailable(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PoseSource {
    Design,
    LiveSim,
    Keyframe,
}

/// What acts on the parts of the live simulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LiveSession {
    /// The selected test, with its scripted pushes.
    Test,
    /// Pokes and drags only.
    Poke,
}

/// A push that a click applies to a part of the live simulation.
#[derive(Debug, Clone, PartialEq)]
pub struct ActivePoke {
    pub part: String,
    /// Where the part is pushed, in its own frame (mm).
    pub local_point: Vec3,
    pub force_n: Vec3,
    pub remaining_s: f32,
}

/// A physics test running on its own thread.
pub struct SimRun {
    /// [`AnvilApp::design_gen`] when the run started.
    design_gen: u64,
    rx: mpsc::Receiver<Result<SimResult, String>>,
}

/// Everything a printability report depends on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrintInputs {
    nozzle_mm: f32,
    overhang_deg: f32,
    bed_mm: [f32; 3],
    clearance_mm: f32,
    design_gen: u64,
}

/// Why a design is evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Intent {
    /// The current design was edited.
    Edit,
    /// Another file or example was opened.
    Open,
}

/// What became of a locally evaluated design.
enum Commit {
    Applied,
    /// The script failed; nothing changed.
    Invalid(String),
    /// MCP changed the design first. Its version is shown and the local one is dropped.
    Superseded,
}

pub struct AnvilApp {
    pub(crate) script_editor: String,
    pub(crate) active_script: String,
    pub(crate) current_file: Option<PathBuf>,
    pub(crate) active_example_id: Option<&'static str>,
    pub(crate) params: ParamOverrides,
    pub(crate) assembly: Arc<Assembly>,
    pub(crate) eval_error: Option<String>,

    // Undo state
    pub(crate) history: History,
    /// Tells the scripts apart that were opened from different places. An edited script stays the
    /// same document.
    document_id: u64,
    last_document_id: u64,
    /// The parameter that the user is dragging or typing, once that has changed the design.
    param_gesture: Option<String>,

    pub(crate) camera: OrbitCamera,
    pub(crate) active_view_label: String,
    pub(crate) render_options: RenderOptions,
    pub(crate) section_enabled: bool,
    pub(crate) section_axis: SectionAxis,
    pub(crate) section_offset: f32,

    pub(crate) left_panel_open: bool,
    pub(crate) right_panel_open: bool,
    pub(crate) left_tab: LeftTab,
    pub(crate) right_tab: RightTab,

    pub(crate) shared: Arc<Mutex<BridgeSharedState>>,
    _bridge_server: Option<BridgeServer>,
    pub(crate) bridge_status: BridgeStatus,
    pub(crate) seen_assembly_rev: u64,
    pub(crate) seen_annotations_rev: u64,
    pub(crate) seen_sim_rev: u64,
    pub(crate) last_mcp_event: Option<String>,
    pub(crate) last_mcp_update: Option<Instant>,

    // Physics state
    pub(crate) selected_test_idx: usize,
    /// Contact mode chosen by the user, which wins over that of the selected test.
    pub(crate) contact_mode_override: Option<ContactMode>,
    pub(crate) pose_source: PoseSource,
    pub(crate) live_sim: Option<LiveSim>,
    pub(crate) live_session: LiveSession,
    pub(crate) live_playing: bool,
    pub(crate) live_error: Option<String>,
    /// Incremented whenever the design changes, to tell results of older designs apart.
    pub(crate) design_gen: u64,
    /// The physics test running in the background.
    pub(crate) sim_run: Option<SimRun>,
    pub(crate) sim_result: Option<SimResult>,
    pub(crate) keyframe_idx: usize,
    pub(crate) playback_playing: bool,
    pub(crate) playback_time_s: f32,

    // Printability state
    pub(crate) print_nozzle_mm: f32,
    pub(crate) print_overhang_deg: f32,
    pub(crate) print_bed_mm: [f32; 3],
    pub(crate) print_clearance_mm: f32,
    /// The latest report and what it was computed from.
    pub(crate) print_report: Option<(PrintabilityReport, PrintInputs)>,

    // Stress analysis state
    /// Part chosen by the user; see [`AnvilApp::stress_part`].
    pub(crate) stress_part_choice: Option<String>,
    pub(crate) stress_force_n: [f32; 3],
    pub(crate) stress_support: SupportMode,
    pub(crate) show_stress_heatmap: bool,
    pub(crate) stress_run: Option<StressRun>,
    pub(crate) stress_error: Option<String>,

    // Build instructions state
    /// Whether the viewport shows the selected build step.
    pub(crate) build_preview: bool,
    /// Index of the selected build step.
    pub(crate) build_step: usize,
    /// The part that the preview highlighted.
    preview_highlight: Option<String>,

    // Viewport interaction tools. Stored picks are on the parts in their designed pose.
    pub(crate) active_tool: ViewportTool,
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

    // Modal dialogs & status notifications
    pub(crate) dialog: Option<FileDialogState>,
    /// Why the action of the open dialog failed.
    pub(crate) dialog_error: Option<String>,
    pub(crate) status_banner: Option<(String, bool, Instant)>,
}

/// Launches the native `eframe` + `wgpu` desktop GUI.
pub fn launch_gui(args: OpenArgs) -> Result<()> {
    let (initial_script, current_file, active_example_id) = match args.file {
        Some(path) => {
            let text = std::fs::read_to_string(&path)
                .with_context(|| format!("failed reading script {}", path.display()))?;
            (text, Some(path), None)
        }
        None => {
            let ex = default_example();
            (ex.script.to_owned(), None, Some(ex.id))
        }
    };

    let (assembly, eval_error) = match anvil_cad::evaluate_script(&initial_script, &ParamOverrides::new())
    {
        Ok(asm) => (Arc::new(asm), None),
        Err(err) => (Arc::new(Assembly::default()), Some(format!("{err:#}"))),
    };

    let shared = Arc::new(Mutex::new(BridgeSharedState::new(
        initial_script.clone(),
        ParamOverrides::new(),
        Arc::clone(&assembly),
    )));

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

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Anvil CAD")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([900.0, 600.0]),
        ..eframe::NativeOptions::default()
    };

    let startup = StartupBundle {
        initial_script,
        current_file,
        active_example_id,
        assembly,
        eval_error,
        shared,
        bridge_server,
        bridge_status,
    };
    let mut startup_slot = Some(startup);

    eframe::run_native(
        "Anvil CAD",
        native_options,
        Box::new(move |cc| {
            let render_state = cc
                .wgpu_render_state
                .as_ref()
                .expect("eframe runs on wgpu");
            ViewportRenderer::install(render_state);
            configure_cad_visuals(&cc.egui_ctx);

            let bundle = startup_slot
                .take()
                .expect("eframe creator closure runs once");
            Ok(Box::new(AnvilApp::new(&cc.egui_ctx, bundle)))
        }),
    )
    .map_err(|err| anyhow::anyhow!("eframe exited with error: {err}"))
}

struct StartupBundle {
    initial_script: String,
    current_file: Option<PathBuf>,
    active_example_id: Option<&'static str>,
    assembly: Arc<Assembly>,
    eval_error: Option<String>,
    shared: Arc<Mutex<BridgeSharedState>>,
    bridge_server: Option<BridgeServer>,
    bridge_status: BridgeStatus,
}

fn configure_cad_visuals(ctx: &egui::Context) {
    ctx.set_theme(egui::ThemePreference::Dark);
    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = egui::Color32::from_rgb(18, 22, 30);
    visuals.window_fill = egui::Color32::from_rgb(22, 27, 37);
    visuals.faint_bg_color = egui::Color32::from_rgb(26, 32, 44);
    visuals.extreme_bg_color = egui::Color32::from_rgb(13, 17, 23);
    visuals.selection.bg_fill = egui::Color32::from_rgb(37, 99, 235);
    visuals.selection.stroke = egui::Stroke::new(1.0, egui::Color32::from_rgb(147, 197, 253));
    visuals.widgets.noninteractive.bg_fill = egui::Color32::from_rgb(24, 30, 41);
    visuals.widgets.inactive.bg_fill = egui::Color32::from_rgb(31, 39, 53);
    visuals.widgets.hovered.bg_fill = egui::Color32::from_rgb(44, 55, 74);
    visuals.widgets.active.bg_fill = egui::Color32::from_rgb(51, 65, 85);
    ctx.set_visuals_of(egui::Theme::Dark, visuals);
}

impl AnvilApp {
    fn new(ctx: &egui::Context, bundle: StartupBundle) -> Self {
        lock_state(&bundle.shared).set_egui_ctx(ctx.clone());

        let mut camera = OrbitCamera::default();
        camera.set_view(&ViewPreset::Iso);
        camera.fit_bounds(&bundle.assembly.bounds());

        let initial_offset = Self::default_section_offset(&bundle.assembly, SectionAxis::Z);

        Self {
            script_editor: bundle.initial_script.clone(),
            active_script: bundle.initial_script,
            current_file: bundle.current_file,
            active_example_id: bundle.active_example_id,
            params: ParamOverrides::new(),
            assembly: bundle.assembly,
            eval_error: bundle.eval_error,

            history: History::default(),
            document_id: 0,
            last_document_id: 0,
            param_gesture: None,

            camera,
            active_view_label: "Iso".into(),
            render_options: RenderOptions::default(),
            section_enabled: false,
            section_axis: SectionAxis::Z,
            section_offset: initial_offset,

            left_panel_open: true,
            right_panel_open: true,
            left_tab: LeftTab::Parameters,
            right_tab: RightTab::Physics,

            shared: bundle.shared,
            _bridge_server: bundle.bridge_server,
            bridge_status: bundle.bridge_status,
            seen_assembly_rev: 0,
            seen_annotations_rev: 0,
            seen_sim_rev: 0,
            last_mcp_event: None,
            last_mcp_update: None,

            selected_test_idx: 0,
            contact_mode_override: None,
            pose_source: PoseSource::Design,
            live_sim: None,
            live_session: LiveSession::Test,
            live_playing: false,
            live_error: None,
            design_gen: 0,
            sim_run: None,
            sim_result: None,
            keyframe_idx: 0,
            playback_playing: false,
            playback_time_s: 0.0,

            print_nozzle_mm: 0.4,
            print_overhang_deg: 45.0,
            print_bed_mm: [220.0, 220.0, 220.0],
            print_clearance_mm: 0.2,
            print_report: None,

            stress_part_choice: None,
            stress_force_n: [0.0, -10.0, 0.0],
            stress_support: SupportMode::Auto,
            show_stress_heatmap: true,
            stress_run: None,
            stress_error: None,

            build_preview: false,
            build_step: 0,
            preview_highlight: None,

            active_tool: ViewportTool::Inspect,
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

            dialog: None,
            dialog_error: None,
            status_banner: None,
        }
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
        self.render_options.section_plane = if self.section_enabled {
            Some(SectionPlane::new(
                self.section_axis.unit_vec(),
                self.section_offset,
            ))
        } else {
            None
        };
    }

    pub(crate) fn set_camera_preset(&mut self, preset: ViewPreset, label: &str) {
        self.camera.set_view(&preset);
        self.camera.fit_bounds(&self.assembly.bounds());
        self.active_view_label = label.to_owned();
    }

    pub(crate) fn fit_camera(&mut self) {
        self.camera.fit_bounds(&self.assembly.bounds());
    }

    pub(crate) fn show_dialog(&mut self, dialog: FileDialogState) {
        self.dialog = Some(dialog);
        self.dialog_error = None;
    }

    pub(crate) fn load_example(&mut self, example: &'static BuiltInExample) {
        if let Err(err) = self.open_design(example.script.to_owned(), None, Some(example.id)) {
            self.set_status(err, true);
        }
    }

    pub(crate) fn open_script_file(&mut self, path: &Path) -> Result<String, String> {
        let script =
            std::fs::read_to_string(path).map_err(|err| format!("Open failed: {err}"))?;
        self.open_design(script, Some(path.to_owned()), None)?;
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
        let bytes = anvil_core::export_assembly_with_layout(
            &self.assembly,
            path,
            format,
            include_payloads,
            layout,
            DEFAULT_PRINT_SPACING_MM,
        )
        .map_err(|err| format!("Export failed: {err:#}"))?;
        let kb = bytes as f64 / 1024.0;
        Ok(format!("Exported {} ({kb:.1} KB)", path.display()))
    }

    pub(crate) fn export_build_guide(&self, path: &Path) -> Result<String, String> {
        write_file(path, self.assembly.build_guide_markdown())
            .map_err(|err| format!("Export failed: {err:#}"))?;
        Ok(format!("Exported {}", path.display()))
    }

    /// Replaces the design by a script with default parameters. A script that fails to evaluate
    /// leaves everything as it was.
    fn open_design(
        &mut self,
        script: String,
        file: Option<PathBuf>,
        example_id: Option<&'static str>,
    ) -> Result<(), String> {
        let before = self.snapshot();
        match self.commit_design(script.clone(), ParamOverrides::new(), Intent::Open) {
            Commit::Applied => {
                self.record_change(before);
                self.script_editor = script;
                self.start_document(file, example_id);
                Ok(())
            }
            Commit::Invalid(err) => Err(format!("Script failed: {err}")),
            Commit::Superseded => Err(SUPERSEDED.into()),
        }
    }

    /// Evaluates the text in the script editor with the current parameters. An error keeps the last
    /// valid design.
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
                    // The user's text stays available for another evaluation.
                    self.script_editor = text.clone();
                    if self.active_script != base_script {
                        break;
                    }
                }
            }
        }
        self.set_status(SUPERSEDED, true);
    }

    /// Applies a parameter edit to the active design. Parameters that MCP changed since the last
    /// frame are kept. An error keeps the last valid design and its parameters.
    pub(crate) fn edit_params(&mut self, edit: impl Fn(&mut ParamOverrides)) {
        self.edit_params_during(None, edit);
    }

    /// Like [`Self::edit_params`], while the user drags or types the value of the parameter
    /// `gesture`. Undo reverts everything that happened during the gesture at once.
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

    /// Evaluates a design and, if that succeeds, shows it here and on the bridge.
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

    /// Publishes a design on the bridge, unless MCP changed the design there since the last poll.
    /// Annotations belong to a design, so they are cleared when it is `switched` for another one.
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
        if switched {
            st.edit_annotations(Vec::clear);
            self.seen_annotations_rev = st.annotations_rev;
            self.annotations.clear();
        }
        true
    }

    /// Edits the annotations on the bridge and here. The edit applies to the latest list, including
    /// changes by MCP. Returns whether it was applied: annotations refer to the design on screen, so
    /// nothing happens when MCP has already replaced it.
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

    /// Shows an evaluated assembly and drops everything that was derived from the previous one.
    fn apply_new_assembly(&mut self, assembly: Arc<Assembly>, switched: bool, refit_camera: bool) {
        self.assembly = assembly;
        self.design_gen += 1;

        if let Some(hl) = &self.render_options.highlight_part
            && self.assembly.part_by_name(hl).is_none()
        {
            self.render_options.highlight_part = None;
        }

        if switched || self.selected_test_idx >= self.assembly.tests.len() {
            self.selected_test_idx = 0;
            self.contact_mode_override = None;
        }

        self.sim_run = None;
        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.release_parts();
        self.last_poke_feedback = None;
        self.sim_result = None;
        self.keyframe_idx = 0;
        self.playback_playing = false;
        self.playback_time_s = 0.0;
        self.pose_source = PoseSource::Design;
        self.render_options.pose_overrides = None;
        if switched {
            self.print_report = None;
            self.build_preview = false;
            self.build_step = 0;
        }
        self.reset_stress(switched);
        self.select_build_step(self.build_step);

        // Picked points may not be on the surface of the new geometry.
        self.inspect_hit = None;
        self.measure_a = None;
        self.measure_b = None;
        self.pending_annotation = None;
        self.last_hover_pos = None;

        if refit_camera || switched {
            self.camera.fit_bounds(&self.assembly.bounds());
            self.section_offset = Self::default_section_offset(&self.assembly, self.section_axis);
            self.sync_section_plane();
        }
    }

    /// Pulls updates pushed by MCP commands via the localhost bridge.
    fn poll_bridge_updates(&mut self) {
        let mut new_design: Option<(String, ParamOverrides, Arc<Assembly>)> = None;
        let mut new_annotations: Option<Vec<Annotation>> = None;
        let mut new_sim: Option<Option<SimResult>> = None;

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
        }

        if let Some((script, params, assembly)) = new_design {
            let before = self.snapshot();
            // The editor may hold unevaluated text, which only another script replaces. That script
            // has nothing to do with the open file, so saving must not overwrite it.
            if script != self.active_script {
                self.script_editor = script.clone();
                self.active_script = script;
                self.start_document(None, None);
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
            self.load_sim_result(sim_result);
            if has_result {
                self.right_panel_open = true;
                self.right_tab = RightTab::Physics;
            }
        }
    }

    fn script_contact_mode(&self) -> ContactMode {
        self.assembly
            .tests
            .get(self.selected_test_idx)
            .map_or(ContactMode::Hybrid, |t| t.contact_mode)
    }

    /// The contact mode in effect: the user's choice, or else that of the selected test.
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

    pub(crate) fn select_test(&mut self, idx: usize) {
        self.selected_test_idx = idx;
        self.contact_mode_override = None;
        self.rebuild_live_sim();
    }

    pub(crate) fn current_sim_test(&self) -> SimTestDef {
        let mut test = self
            .assembly
            .tests
            .get(self.selected_test_idx)
            .cloned()
            .unwrap_or_default();
        test.contact_mode = self.contact_mode();
        test
    }

    /// Makes a live simulation of the selected test available, continuing one that already runs.
    fn ensure_live_sim(&mut self) -> bool {
        let unused_poke_session = self.live_session == LiveSession::Poke
            && self.active_poke.is_none()
            && self.active_grab.is_none();
        match &self.live_sim {
            Some(sim) if !(unused_poke_session && sim.time_s() == 0.0) => {
                self.show_live_sim();
                true
            }
            _ => self.start_live_sim(LiveSession::Test),
        }
    }

    /// Makes a live simulation available in which only pokes and drags move the parts. One that has
    /// scripted pushes left starts over without them.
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
        let mut test = self.current_sim_test();
        if session == LiveSession::Poke {
            test.pushes.clear();
        }
        self.release_parts();
        match anvil_sim::run_live_stepper(&self.assembly, None, Some(test)) {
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

    /// Ends pokes and drags.
    fn release_parts(&mut self) {
        self.active_poke = None;
        self.active_grab = None;
    }

    /// Shows the parts where the live simulation has them, instead of a keyframe.
    fn show_live_sim(&mut self) {
        if let Some(sim) = &self.live_sim {
            self.playback_playing = false;
            self.pose_source = PoseSource::LiveSim;
            self.render_options.pose_overrides = Some(sim.current_poses());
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
            // Splitting the step makes the push last exactly as long as intended.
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

    pub(crate) fn reset_live_sim(&mut self) {
        self.live_playing = false;
        self.live_error = None;
        self.release_parts();
        self.playback_playing = false;
        if let Some(sim) = &mut self.live_sim {
            sim.reset();
            self.show_live_sim();
        } else {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    pub(crate) fn rebuild_live_sim(&mut self) {
        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.release_parts();
        if self.pose_source == PoseSource::LiveSim {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    pub(crate) fn start_background_sim_test(&mut self, ctx: &egui::Context) {
        if self.sim_run.is_some() {
            return;
        }
        let assembly = Arc::clone(&self.assembly);
        let test = self.current_sim_test();
        self.spawn_sim_run(ctx, move || {
            anvil_sim::run_simulation(&assembly, None, Some(test)).map_err(|e| format!("{e:#}"))
        });
    }

    fn spawn_sim_run(
        &mut self,
        ctx: &egui::Context,
        run: impl FnOnce() -> Result<SimResult, String> + Send + 'static,
    ) {
        /// Wakes the GUI when the thread ends, also by a panic.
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
                // Locals drop in reverse order, so the channel closes before the GUI looks at it.
                let _repaint = repaint;
                let tx = tx;
                let _ = tx.send(run());
            });
        match spawned {
            Ok(_) => {
                self.sim_run = Some(SimRun {
                    design_gen: self.design_gen,
                    rx,
                });
            }
            Err(err) => self.set_status(format!("Simulation failed to start: {err}"), true),
        }
    }

    fn poll_background_sim_test(&mut self) {
        let Some(run) = &self.sim_run else {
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
        self.sim_run = None;
        match outcome {
            Ok(result) => self.load_sim_result(Some(result)),
            Err(err) => self.set_status(format!("Simulation failed: {err}"), true),
        }
    }

    pub(crate) fn load_sim_result(&mut self, result: Option<SimResult>) {
        self.sim_result = result;
        self.keyframe_idx = 0;
        self.playback_playing = false;
        self.playback_time_s = 0.0;
        if let Some(res) = &self.sim_result
            && let Some(first) = res.keyframes.first()
        {
            self.live_playing = false;
            self.active_grab = None;
            self.pose_source = PoseSource::Keyframe;
            self.render_options.pose_overrides = Some(first.poses.clone());
        } else if self.pose_source == PoseSource::Keyframe {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    pub(crate) fn select_keyframe(&mut self, idx: usize) {
        if let Some(res) = &self.sim_result
            && !res.keyframes.is_empty()
        {
            let clamped = idx.min(res.keyframes.len() - 1);
            self.keyframe_idx = clamped;
            self.playback_time_s = res.keyframes[clamped].time_s;
            self.live_playing = false;
            self.pose_source = PoseSource::Keyframe;
            self.render_options.pose_overrides = Some(res.keyframes[clamped].poses.clone());
        }
    }

    fn print_inputs(&self) -> PrintInputs {
        PrintInputs {
            nozzle_mm: self.print_nozzle_mm,
            overhang_deg: self.print_overhang_deg,
            bed_mm: self.print_bed_mm,
            clearance_mm: self.print_clearance_mm,
            design_gen: self.design_gen,
        }
    }

    pub(crate) fn run_printability_analysis(&mut self) {
        let report = anvil_sim::analyze_printability(
            &self.assembly,
            self.print_nozzle_mm,
            self.print_overhang_deg,
            self.print_bed_mm,
            self.print_clearance_mm,
        );
        self.render_options.overhang_angle_deg = self.print_overhang_deg;
        self.print_report = Some((report, self.print_inputs()));
    }

    /// Whether the design or a setting changed since the shown printability report was made.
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
                self.keyframe_idx = idx;
                self.pose_source = PoseSource::Keyframe;
                self.render_options.pose_overrides = Some(res.keyframes[idx].poses.clone());
                ctx.request_repaint();
            } else {
                self.playback_playing = false;
            }
        }
    }

    /// `hit` and `ray_dir` are in the view as drawn.
    fn handle_viewport_click(
        &mut self,
        ctx: &egui::Context,
        hit: Option<PickHit>,
        ray_dir: Option<Vec3>,
    ) {
        let drawn = Placement::drawn(&self.assembly, &self.render_options);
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
                    self.right_panel_open = true;
                    self.right_tab = RightTab::Tools;
                }
            }
            ViewportTool::Poke => {
                if let Some(h) = hit {
                    self.poke(&drawn, &h, ray_dir);
                    ctx.request_repaint();
                }
            }
            // Parts are grabbed by dragging.
            ViewportTool::Grab => {}
        }
    }

    /// Starts pushing the live simulation where `hit` is on the part as `drawn`.
    fn poke(&mut self, drawn: &Placement, hit: &PickHit, ray_dir: Option<Vec3>) {
        let name = &hit.part_name;
        let Some(part) = self.assembly.part_by_name(name) else {
            return;
        };
        if part.fixed {
            self.last_poke_feedback = Some(format!("`{name}` is fixed and cannot be poked"));
            return;
        }
        let mass_kg = part.stats.mass_g / 1000.0;
        let to_local = part.initial_pose.to_mat4().inverse();

        // Push inward into the clicked surface (along -normal, aligned with viewing ray).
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

        // The simulation may have the part in another pose than the exploded view or keyframe that
        // was clicked.
        if !self.ensure_poke_session() {
            return;
        }
        let Some(sim) = &self.live_sim else {
            return;
        };
        let live = Placement::new(&self.assembly, Some(&sim.current_poses()), 0.0);
        self.active_poke = Some(ActivePoke {
            part: name.clone(),
            local_point: to_local.transform_point3(designed_point),
            force_n: live.place_dir(name, designed_dir) * self.poke_force_n,
            remaining_s: (POKE_SPEED_M_S * mass_kg / self.poke_force_n).min(POKE_DURATION_S),
        });
        self.live_playing = true;
        self.last_poke_feedback = Some(format!(
            "Poked `{name}` with {:.1} N at ({:.1}, {:.1}, {:.1}) mm",
            self.poke_force_n, designed_point.x, designed_point.y, designed_point.z,
        ));
    }

    pub(crate) fn built_in_examples(&self) -> &'static [BuiltInExample] {
        BUILT_IN_EXAMPLES
    }

    /// Repaints an otherwise idle window when a status message expires or the age of the latest MCP
    /// command changes.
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

    /// Draws one frame of the application.
    fn draw(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();

        self.poll_bridge_updates();
        self.poll_background_sim_test();
        self.handle_history_keys(&ctx);
        self.step_simulations(&ctx);

        // Top toolbar
        egui::Panel::top("anvil_top_toolbar")
            .resizable(false)
            .show(ui, |ui| {
                self.draw_top_toolbar(ui);
            });

        // Left side panel: Parameters | Script | Parts
        let mut left_open = self.left_panel_open;
        egui::Panel::left("anvil_left_panel")
            .resizable(true)
            .default_size(310.0)
            .min_size(220.0)
            .max_size(640.0)
            .show_collapsible(ui, &mut left_open, |ui| {
                self.draw_left_panel(ui);
            });
        self.left_panel_open = left_open;

        // Right side panel: Physics | Printability | Stress | Build It | Tools
        let mut right_open = self.right_panel_open;
        egui::Panel::right("anvil_right_panel")
            .resizable(true)
            .default_size(350.0)
            .min_size(240.0)
            .max_size(560.0)
            .show_collapsible(ui, &mut right_open, |ui| {
                self.draw_right_panel(ui);
            });
        self.right_panel_open = right_open;
        self.sync_build_preview();

        // Central 3D viewport (always added last)
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let prev_camera = self.camera;
            let mut view =
                show_viewport(ui, &self.assembly, &mut self.camera, &self.render_options);
            self.update_grab(ui, &mut view, prev_camera);
            if self.camera != prev_camera && view.response.dragged() {
                self.active_view_label = "Orbit".into();
            }

            if view.response.clicked() {
                let hit = view.pick(&self.assembly, &self.render_options);
                let ray_dir = view.pointer_ray.map(|(_, d)| d);
                self.handle_viewport_click(&ctx, hit, ray_dir);
            } else if view.response.hovered() && !view.response.dragged() {
                let hover_pos = view.response.hover_pos();
                if hover_pos != self.last_hover_pos || self.camera != prev_camera {
                    self.last_hover_pos = hover_pos;
                    self.hover_part = view
                        .pick(&self.assembly, &self.render_options)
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
                Placement::drawn(&self.assembly, &self.render_options)
            } else {
                Placement::designed()
            };
            let status = self.active_status().map(|(m, e)| (m.to_owned(), e));
            let overlay = OverlayData {
                camera: &self.camera,
                rect: view.response.rect,
                tool: self.active_tool,
                active_view_label: &self.active_view_label,
                assembly: &self.assembly,
                placement: &placement,
                inspect_hit: self.inspect_hit.as_ref(),
                measure_a: self.measure_a.as_ref(),
                measure_b: self.measure_b.as_ref(),
                annotations: &self.annotations,
                pending_annotation: self.pending_annotation.as_ref(),
                grab_tether: self.grab_tether(),
                hover_part: self.hover_part.as_deref(),
                eval_error: self.eval_error.as_deref(),
                status_message: status.as_ref().map(|(m, e)| (m.as_str(), *e)),
            };
            draw_viewport_overlay(ui, &overlay);
        });

        // File / Export modal windows
        self.draw_dialogs(&ctx);
        self.schedule_timed_repaints(&ctx);
    }
}

impl eframe::App for AnvilApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw(ui);
    }
}
