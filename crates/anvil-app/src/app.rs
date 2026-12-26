//! Native `eframe` + `wgpu` CAD studio application.

use crate::bridge::{BridgeServer, BridgeSharedState, lock_state};
use crate::cli::OpenArgs;
use crate::examples::{BUILT_IN_EXAMPLES, BuiltInExample, default_example};
use crate::overlay::{OverlayData, ViewportTool, draw_viewport_overlay};
use crate::panels::{FileDialogState, LeftTab, RightTab, SectionAxis};
use anvil_core::{
    Annotation, Assembly, ContactMode, ExportFormat, ParamOverrides, PrintabilityReport, SimResult,
    SimTestDef,
};
use anvil_render::{
    OrbitCamera, PickHit, RenderOptions, SectionPlane, ViewPreset, ViewportRenderer, show_viewport,
};
use anvil_sim::LiveSim;
use anyhow::{Context, Result};
use eframe::egui;
use glam::Vec3;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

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

pub struct AnvilApp {
    pub(crate) script_editor: String,
    pub(crate) active_script: String,
    pub(crate) current_file: Option<PathBuf>,
    pub(crate) active_example_id: Option<&'static str>,
    pub(crate) params: ParamOverrides,
    pub(crate) assembly: Arc<Assembly>,
    pub(crate) eval_error: Option<String>,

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
    pub(crate) contact_mode: ContactMode,
    pub(crate) pose_source: PoseSource,
    pub(crate) live_sim: Option<LiveSim>,
    pub(crate) live_playing: bool,
    pub(crate) live_error: Option<String>,
    pub(crate) sim_rx: Option<mpsc::Receiver<Result<SimResult, String>>>,
    pub(crate) sim_running: bool,
    pub(crate) sim_result: Option<SimResult>,
    pub(crate) keyframe_idx: usize,
    pub(crate) playback_playing: bool,
    pub(crate) playback_time_s: f32,

    // Printability state
    pub(crate) print_nozzle_mm: f32,
    pub(crate) print_overhang_deg: f32,
    pub(crate) print_bed_mm: [f32; 3],
    pub(crate) print_clearance_mm: f32,
    pub(crate) print_report: Option<PrintabilityReport>,

    // Viewport interaction tools
    pub(crate) active_tool: ViewportTool,
    pub(crate) inspect_hit: Option<PickHit>,
    pub(crate) measure_a: Option<PickHit>,
    pub(crate) measure_b: Option<PickHit>,
    pub(crate) annotations: Vec<Annotation>,
    pub(crate) next_annotation_id: u64,
    pub(crate) pending_annotation: Option<PickHit>,
    pub(crate) annotation_draft: String,
    pub(crate) poke_force_n: f32,
    pub(crate) active_poke: Option<(String, [f32; 3], [f32; 3], f32)>,
    pub(crate) last_poke_feedback: Option<String>,
    pub(crate) hover_part: Option<String>,
    pub(crate) last_hover_pos: Option<egui::Pos2>,

    // Modal dialogs & status notifications
    pub(crate) dialog: Option<FileDialogState>,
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
            Ok(Box::new(AnvilApp::new(cc, bundle)))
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
    fn new(cc: &eframe::CreationContext<'_>, bundle: StartupBundle) -> Self {
        {
            let mut state = lock_state(&bundle.shared);
            state.set_egui_ctx(cc.egui_ctx.clone());
        }

        let mut camera = OrbitCamera::default();
        camera.set_view(&ViewPreset::Iso);
        camera.fit_bounds(&bundle.assembly.bounds());

        let initial_contact_mode = bundle
            .assembly
            .tests
            .first()
            .map_or(ContactMode::Hybrid, |t| t.contact_mode);

        let initial_offset = Self::default_section_offset(&bundle.assembly, SectionAxis::Z);

        Self {
            script_editor: bundle.initial_script.clone(),
            active_script: bundle.initial_script,
            current_file: bundle.current_file,
            active_example_id: bundle.active_example_id,
            params: ParamOverrides::new(),
            assembly: bundle.assembly,
            eval_error: bundle.eval_error,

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
            contact_mode: initial_contact_mode,
            pose_source: PoseSource::Design,
            live_sim: None,
            live_playing: false,
            live_error: None,
            sim_rx: None,
            sim_running: false,
            sim_result: None,
            keyframe_idx: 0,
            playback_playing: false,
            playback_time_s: 0.0,

            print_nozzle_mm: 0.4,
            print_overhang_deg: 45.0,
            print_bed_mm: [220.0, 220.0, 220.0],
            print_clearance_mm: 0.2,
            print_report: None,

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
            hover_part: None,
            last_hover_pos: None,

            dialog: None,
            status_banner: None,
        }
    }

    pub(crate) fn set_status(&mut self, msg: impl Into<String>, is_error: bool) {
        self.status_banner = Some((msg.into(), is_error, Instant::now()));
    }

    pub(crate) fn active_status(&self) -> Option<(&str, bool)> {
        let (msg, is_err, ts) = self.status_banner.as_ref()?;
        if ts.elapsed() < Duration::from_secs(6) {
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

    pub(crate) fn load_example(&mut self, example: &'static BuiltInExample) {
        self.script_editor = example.script.to_owned();
        self.current_file = None;
        self.active_example_id = Some(example.id);
        self.params.clear();
        self.evaluate_script_text(true);
    }

    pub(crate) fn open_script_file(&mut self, path: PathBuf) {
        match std::fs::read_to_string(&path) {
            Ok(contents) => {
                self.script_editor = contents;
                self.current_file = Some(path.clone());
                self.active_example_id = None;
                self.params.clear();
                self.evaluate_script_text(true);
                if self.eval_error.is_none() {
                    self.set_status(format!("Loaded {}", path.display()), false);
                }
            }
            Err(err) => {
                self.set_status(format!("Open failed: {err}"), true);
            }
        }
    }

    pub(crate) fn save_script_file(&mut self, path: PathBuf) {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
            && let Err(err) = std::fs::create_dir_all(parent)
        {
            self.set_status(format!("Save failed: {err}"), true);
            return;
        }
        match std::fs::write(&path, &self.script_editor) {
            Ok(()) => {
                self.current_file = Some(path.clone());
                self.set_status(format!("Saved {}", path.display()), false);
            }
            Err(err) => {
                self.set_status(format!("Save failed: {err}"), true);
            }
        }
    }

    pub(crate) fn export_to_path(
        &mut self,
        path: PathBuf,
        format: ExportFormat,
        include_payloads: bool,
    ) {
        match anvil_core::export_assembly(&self.assembly, &path, format, include_payloads) {
            Ok(bytes) => {
                let kb = bytes as f64 / 1024.0;
                self.set_status(format!("Exported {} ({kb:.1} KB)", path.display()), false);
            }
            Err(err) => {
                self.set_status(format!("Export failed: {err:#}"), true);
            }
        }
    }

    /// Evaluates `self.script_editor` with `self.params`. Preserves the last valid assembly on error.
    pub(crate) fn evaluate_script_text(&mut self, refit_camera: bool) {
        let prev_name = self.assembly.name.clone();
        match anvil_cad::evaluate_script(&self.script_editor, &self.params) {
            Ok(asm) => {
                self.active_script = self.script_editor.clone();
                self.eval_error = None;
                self.apply_new_assembly(Arc::new(asm), refit_camera || prev_name.is_empty(), true);
            }
            Err(err) => {
                self.eval_error = Some(format!("{err:#}"));
            }
        }
    }

    /// Re-evaluates `self.active_script` after a parameter slider edit.
    pub(crate) fn reevaluate_with_params(&mut self) {
        match anvil_cad::evaluate_script(&self.active_script, &self.params) {
            Ok(asm) => {
                self.eval_error = None;
                self.apply_new_assembly(Arc::new(asm), false, true);
            }
            Err(err) => {
                self.eval_error = Some(format!("{err:#}"));
            }
        }
    }

    fn apply_new_assembly(
        &mut self,
        assembly: Arc<Assembly>,
        refit_camera: bool,
        push_to_bridge: bool,
    ) {
        let name_changed = self.assembly.name != assembly.name;
        self.assembly = assembly;

        // Clear stale highlight if part no longer exists
        if let Some(hl) = &self.render_options.highlight_part
            && self.assembly.part_by_name(hl).is_none()
        {
            self.render_options.highlight_part = None;
        }

        // Clamp test selection and default contact mode when switching assemblies
        if self.assembly.tests.is_empty() {
            self.selected_test_idx = 0;
        } else {
            if self.selected_test_idx >= self.assembly.tests.len() || name_changed {
                self.selected_test_idx = 0;
            }
            if name_changed {
                self.contact_mode = self.assembly.tests[self.selected_test_idx].contact_mode;
            }
        }

        // Clear stale simulation and printability state
        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.sim_result = None;
        self.keyframe_idx = 0;
        self.playback_playing = false;
        self.playback_time_s = 0.0;
        self.pose_source = PoseSource::Design;
        self.render_options.pose_overrides = None;
        self.print_report = None;
        self.active_poke = None;
        self.last_poke_feedback = None;
        self.last_hover_pos = None;

        if name_changed {
            self.inspect_hit = None;
            self.measure_a = None;
            self.measure_b = None;
            self.pending_annotation = None;
        }

        if refit_camera || name_changed {
            self.camera.fit_bounds(&self.assembly.bounds());
            self.section_offset = Self::default_section_offset(&self.assembly, self.section_axis);
            self.sync_section_plane();
        }

        if push_to_bridge {
            let mut st = lock_state(&self.shared);
            st.script = self.active_script.clone();
            st.params = self.params.clone();
            st.assembly = Arc::clone(&self.assembly);
            st.sim_result = None;
            st.assembly_rev = st.assembly_rev.wrapping_add(1);
            st.sim_rev = st.sim_rev.wrapping_add(1);
            self.seen_assembly_rev = st.assembly_rev;
            self.seen_sim_rev = st.sim_rev;
        }
    }

    pub(crate) fn sync_annotations_to_bridge(&mut self) {
        let mut st = lock_state(&self.shared);
        st.annotations = self.annotations.clone();
        st.annotations_rev = st.annotations_rev.wrapping_add(1);
        self.seen_annotations_rev = st.annotations_rev;
    }

    /// Pulls updates pushed by MCP commands via the localhost bridge.
    fn poll_bridge_updates(&mut self) {
        let mut new_assembly: Option<(String, ParamOverrides, Arc<Assembly>)> = None;
        let mut new_annotations: Option<Vec<Annotation>> = None;
        let mut new_sim: Option<Option<SimResult>> = None;

        {
            let st = lock_state(&self.shared);
            self.last_mcp_event = st.last_mcp_event.clone();
            self.last_mcp_update = st.last_mcp_update;

            if st.assembly_rev != self.seen_assembly_rev {
                self.seen_assembly_rev = st.assembly_rev;
                new_assembly = Some((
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

        if let Some((script, params, assembly)) = new_assembly {
            self.script_editor = script.clone();
            self.active_script = script;
            self.params = params;
            self.eval_error = None;
            self.active_example_id = None;
            self.apply_new_assembly(assembly, false, false);
        }
        if let Some(annotations) = new_annotations {
            self.annotations = annotations;
            self.next_annotation_id = self
                .annotations
                .iter()
                .map(|a| a.id)
                .max()
                .unwrap_or(0)
                + 1;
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

    pub(crate) fn current_sim_test(&self) -> SimTestDef {
        let mut test = self
            .assembly
            .tests
            .get(self.selected_test_idx)
            .cloned()
            .unwrap_or_default();
        test.contact_mode = self.contact_mode;
        test
    }

    pub(crate) fn ensure_live_sim(&mut self) -> bool {
        if self.live_sim.is_some() {
            return true;
        }
        let test = self.current_sim_test();
        match anvil_sim::run_live_stepper(&self.assembly, None, Some(test)) {
            Ok(sim) => {
                self.live_sim = Some(sim);
                self.live_error = None;
                self.pose_source = PoseSource::LiveSim;
                self.playback_playing = false;
                true
            }
            Err(err) => {
                self.live_error = Some(format!("{err:#}"));
                self.live_playing = false;
                false
            }
        }
    }

    pub(crate) fn reset_live_sim(&mut self) {
        self.live_playing = false;
        self.live_error = None;
        self.active_poke = None;
        if let Some(sim) = &mut self.live_sim {
            sim.reset();
            self.render_options.pose_overrides = Some(sim.current_poses());
            self.pose_source = PoseSource::LiveSim;
        } else {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    pub(crate) fn rebuild_live_sim(&mut self) {
        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.active_poke = None;
        if self.pose_source == PoseSource::LiveSim {
            self.pose_source = PoseSource::Design;
            self.render_options.pose_overrides = None;
        }
    }

    pub(crate) fn start_background_sim_test(&mut self, ctx: &egui::Context) {
        if self.sim_running {
            return;
        }
        let assembly = Arc::clone(&self.assembly);
        let test = self.current_sim_test();
        let (tx, rx) = mpsc::channel();
        let ctx_clone = ctx.clone();

        self.sim_rx = Some(rx);
        self.sim_running = true;

        std::thread::Builder::new()
            .name("anvil-sim-runner".into())
            .spawn(move || {
                let res = anvil_sim::run_simulation(&assembly, None, Some(test))
                    .map_err(|e| format!("{e:#}"));
                let _ = tx.send(res);
                ctx_clone.request_repaint();
            })
            .expect("spawn sim thread");
    }

    fn poll_background_sim_test(&mut self) {
        let Some(rx) = &self.sim_rx else {
            return;
        };
        match rx.try_recv() {
            Ok(Ok(result)) => {
                self.sim_rx = None;
                self.sim_running = false;
                self.load_sim_result(Some(result));
            }
            Ok(Err(err)) => {
                self.sim_rx = None;
                self.sim_running = false;
                self.set_status(format!("Simulation failed: {err}"), true);
            }
            Err(mpsc::TryRecvError::Empty) => {}
            Err(mpsc::TryRecvError::Disconnected) => {
                self.sim_rx = None;
                self.sim_running = false;
            }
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

    pub(crate) fn run_printability_analysis(&mut self) {
        let report = anvil_sim::analyze_printability(
            &self.assembly,
            self.print_nozzle_mm,
            self.print_overhang_deg,
            self.print_bed_mm,
            self.print_clearance_mm,
        );
        self.render_options.overhang_angle_deg = self.print_overhang_deg;
        self.print_report = Some(report);
    }

    pub(crate) fn add_annotation_from_draft(&mut self) {
        let Some(hit) = self.pending_annotation.take() else {
            return;
        };
        let text = self.annotation_draft.trim().to_owned();
        if text.is_empty() {
            self.pending_annotation = Some(hit);
            return;
        }
        let id = self.next_annotation_id;
        self.next_annotation_id += 1;
        self.annotations.push(Annotation {
            id,
            part: Some(hit.part_name),
            point_mm: hit.point_mm,
            normal: hit.normal,
            text,
        });
        self.annotation_draft.clear();
        self.sync_annotations_to_bridge();
    }

    fn step_simulations(&mut self, ctx: &egui::Context) {
        let dt = ctx.input(|i| i.stable_dt).clamp(1.0 / 240.0, 0.05);

        if self.live_playing {
            if let Some(sim) = &mut self.live_sim {
                sim.step(dt);
                if let Some((part, point, force, remaining)) = &mut self.active_poke {
                    *remaining -= dt;
                    if *remaining > 0.0 {
                        sim.apply_poke(part, *point, *force);
                    } else {
                        self.active_poke = None;
                    }
                }
                self.pose_source = PoseSource::LiveSim;
                self.render_options.pose_overrides = Some(sim.current_poses());
                ctx.request_repaint();
            } else {
                self.live_playing = false;
                self.active_poke = None;
            }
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

    fn handle_viewport_click(
        &mut self,
        ctx: &egui::Context,
        hit: Option<PickHit>,
        ray_dir: Option<Vec3>,
    ) {
        match self.active_tool {
            ViewportTool::Inspect => {
                if let Some(h) = hit {
                    self.render_options.highlight_part = Some(h.part_name.clone());
                    self.inspect_hit = Some(h);
                } else {
                    self.inspect_hit = None;
                    self.render_options.highlight_part = None;
                }
            }
            ViewportTool::Measure => {
                if let Some(h) = hit {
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
                    self.pending_annotation = Some(h);
                    self.right_panel_open = true;
                    self.right_tab = RightTab::Tools;
                }
            }
            ViewportTool::Poke => {
                let Some(h) = hit else {
                    return;
                };
                if !self.ensure_live_sim() {
                    return;
                }
                // Push inward into the clicked surface (along -normal, aligned with viewing ray).
                let normal = Vec3::from(h.normal).normalize_or_zero();
                let mut push_dir = -normal;
                if let Some(rd) = ray_dir
                    && push_dir.dot(rd) < 0.0
                {
                    push_dir = rd.normalize_or_zero();
                }
                if push_dir.length_squared() < 1e-6 {
                    push_dir = ray_dir.unwrap_or(Vec3::Y).normalize_or(Vec3::Y);
                }
                let force = push_dir * self.poke_force_n;
                if let Some(sim) = &mut self.live_sim {
                    let applied = sim.apply_poke(&h.part_name, h.point_mm, force.to_array());
                    if applied {
                        self.live_playing = true;
                        self.pose_source = PoseSource::LiveSim;
                        // Sustain the tap briefly (~0.12 s) so a finger poke transfers realistic impulse.
                        self.active_poke = Some((
                            h.part_name.clone(),
                            h.point_mm,
                            force.to_array(),
                            0.12,
                        ));
                        self.last_poke_feedback = Some(format!(
                            "Poked `{}` with {:.1} N at ({:.1}, {:.1}, {:.1}) mm",
                            h.part_name,
                            self.poke_force_n,
                            h.point_mm[0],
                            h.point_mm[1],
                            h.point_mm[2],
                        ));
                        ctx.request_repaint();
                    } else {
                        self.last_poke_feedback =
                            Some(format!("`{}` is fixed and cannot be poked", h.part_name));
                    }
                }
            }
        }
    }

    pub(crate) fn built_in_examples(&self) -> &'static [BuiltInExample] {
        BUILT_IN_EXAMPLES
    }
}

impl eframe::App for AnvilApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();

        self.poll_bridge_updates();
        self.poll_background_sim_test();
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

        // Right side panel: Physics | Printability | Tools
        let mut right_open = self.right_panel_open;
        egui::Panel::right("anvil_right_panel")
            .resizable(true)
            .default_size(320.0)
            .min_size(240.0)
            .max_size(560.0)
            .show_collapsible(ui, &mut right_open, |ui| {
                self.draw_right_panel(ui);
            });
        self.right_panel_open = right_open;

        // Central 3D viewport (always added last)
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let prev_camera = self.camera;
            let view = show_viewport(ui, &self.assembly, &mut self.camera, &self.render_options);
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

            let status = self.active_status().map(|(m, e)| (m.to_owned(), e));
            let overlay = OverlayData {
                camera: &self.camera,
                rect: view.response.rect,
                tool: self.active_tool,
                active_view_label: &self.active_view_label,
                assembly: &self.assembly,
                inspect_hit: self.inspect_hit.as_ref(),
                measure_a: self.measure_a.as_ref(),
                measure_b: self.measure_b.as_ref(),
                annotations: &self.annotations,
                pending_annotation: self.pending_annotation.as_ref(),
                hover_part: self.hover_part.as_deref(),
                eval_error: self.eval_error.as_deref(),
                status_message: status.as_ref().map(|(m, e)| (m.as_str(), *e)),
            };
            draw_viewport_overlay(ui, &overlay);
        });

        // File / Export modal windows
        self.draw_dialogs(&ctx);
    }
}
