//! Tests that drive the application without a window or GPU.

use super::*;
use crate::bridge::handle_command;
use crate::examples::{EXAMPLE_SCRIPTS, MESHING_GEARS_JS, PHONE_STAND_JS};
use anvil_core::{BridgeCommand, BridgeResponse, PartMotionSummary, Pose, PushDef, SimKeyframe};
use anvil_render::pick_visible_surface;
use eframe::egui::{Color32, Pos2, Shape};
use std::collections::BTreeMap;

mod build_preview;
mod grab;
mod history;
mod parts_sidebar;
mod physics_scenes;
mod staging;
mod stress;
mod ui_controls;
mod waiting;

/// Parameters whose values are off their step grid, have no step, or have no range.
const OFF_GRID_JS: &str = r#"
    const w = param("w", 20.3, { min: 10, max: 50, step: 1 });
    const d = param("d", 12.345678, { min: 10, max: 50 });
    const h = param("h", 7.7654321);
    assembly("plate").part("body", box(w, d, h)).test("t", { duration_s: 0.1 });
"#;

const PLATE_JS: &str = r#"
    const w = param("w", 20, { min: 10, max: 50 });
    const h = param("h", 10, { min: 1, max: 30 });
    if (w > 45) throw new Error("too wide");
    assembly("plate").part("body", box(w, 20, h));
"#;

/// A free block that explodes sideways, with a scripted push that never stops.
const PUSHED_JS: &str = r#"
    assembly("pushed")
      .part("block", box(20, 20, 20), { explode_dir: [1, 0, 0] })
      .part("wall", box(5, 80, 20).translate(60, -30, 0), { fixed: true })
      .test("push", {
        duration_s: 1,
        pushes: [{ target: "block", dir: [0, 1, 0], force_n: 5, start_s: 0.0, duration_s: 60 }],
      });
"#;

struct Gui {
    ctx: egui::Context,
    app: AnvilApp,
}

impl Gui {
    fn new(script: &str) -> Self {
        let assembly = anvil_cad::evaluate_script(script, &ParamOverrides::new()).unwrap();
        let design = InitialDesign {
            script: script.to_owned(),
            assembly: Arc::new(assembly),
            ..InitialDesign::default()
        };
        Self::start(design, BridgeStatus::Disabled, false)
    }

    fn start(design: InitialDesign, bridge_status: BridgeStatus, launched_by_mcp: bool) -> Self {
        let ctx = egui::Context::default();
        let bundle = StartupBundle {
            shared: design.shared_state(),
            design,
            bridge_server: None,
            bridge_status,
            launched_by_mcp,
        };
        let app = AnvilApp::new(&ctx, bundle);
        Self { ctx, app }
    }

    fn frame(&mut self) -> egui::FullOutput {
        self.frame_with(Vec::new())
    }

    fn frame_with(&mut self, events: Vec<egui::Event>) -> egui::FullOutput {
        let size = egui::vec2(1440.0, 900.0);
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, size)),
            events,
            ..Default::default()
        };
        let app = &mut self.app;
        let mut output = self.ctx.run_ui(input, |ui| {
            app.poll_close_request(ui.ctx());
            app.draw(ui);
        });
        // Nothing uploads the textures, which egui insists on being told.
        output.textures_delta.clear();
        output
    }

    /// Everything that is drawn once the layout has settled.
    fn shapes(&mut self) -> Vec<Shape> {
        self.frame();
        self.frame();
        flat_shapes(self.frame())
    }

    /// The texts on screen with their colors and centers.
    fn texts(&mut self) -> Vec<(String, Color32, Pos2)> {
        let shapes = self.shapes().into_iter();
        shapes
            .filter_map(|shape| match shape {
                Shape::Text(text) => {
                    let job = &text.galley.job;
                    let color = job.sections.first()?.format.color;
                    Some((
                        job.text.clone(),
                        color,
                        text.visual_bounding_rect().center(),
                    ))
                }
                _ => None,
            })
            .collect()
    }

    fn text_color(&mut self, text: &str) -> Color32 {
        let texts = self.texts();
        let found = texts.iter().find(|(shown, ..)| shown == text);
        found
            .unwrap_or_else(|| panic!("no `{text}` in {texts:?}"))
            .1
    }

    fn move_to(&mut self, pos: Pos2) -> egui::FullOutput {
        self.frame_with(vec![egui::Event::PointerMoved(pos)])
    }

    /// Presses or releases the primary button.
    fn button(&mut self, pos: Pos2, pressed: bool) {
        self.frame_with(vec![egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::default(),
        }]);
    }

    /// Clicks with the pointer on the screen.
    fn click_at(&mut self, pos: Pos2) {
        self.move_to(pos);
        self.button(pos, true);
        self.button(pos, false);
    }

    /// Holds exactly these modifier keys from now on.
    fn hold_keys(&mut self, modifiers: egui::Modifiers) {
        self.frame_with(vec![egui::Event::ModifiersChanged(modifiers)]);
    }

    /// Presses a key together with `modifiers`.
    fn press(&mut self, modifiers: egui::Modifiers, key: egui::Key) {
        self.hold_keys(modifiers);
        for pressed in [true, false] {
            self.frame_with(vec![egui::Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers,
            }]);
        }
        self.hold_keys(egui::Modifiers::default());
    }

    /// Whether some text on screen contains `part`.
    fn shows_text(&mut self, part: &str) -> bool {
        self.texts().iter().any(|(text, ..)| text.contains(part))
    }

    /// Clicks the only widget with this text.
    fn click_text(&mut self, text: &str) {
        let texts = self.texts();
        let found: Vec<_> = texts.iter().filter(|(shown, ..)| shown == text).collect();
        let [(.., pos)] = found[..] else {
            panic!("{} times `{text}` in {texts:?}", found.len());
        };
        self.click_at(*pos);
    }

    /// How long the window sleeps after settling.
    fn idle_delay(&mut self) -> Duration {
        for _ in 0..10 {
            self.frame();
        }
        self.frame().viewport_output[&egui::ViewportId::ROOT].repaint_delay
    }

    fn mcp(&self, cmd: BridgeCommand) {
        let response = handle_command(&self.app.shared, cmd);
        assert!(
            matches!(response, BridgeResponse::Ok { .. }),
            "{response:?}"
        );
    }

    fn mcp_params(&self, values: &[(&str, f64)]) {
        self.mcp(BridgeCommand::UpdateParams {
            params: overrides(values),
            expected_script_hash: None,
        });
    }

    fn mcp_script(&self, script: &str) {
        self.mcp(BridgeCommand::SetScript {
            script: script.to_owned(),
            params: ParamOverrides::new(),
        });
    }

    /// Clicks the first surface along a ray through the scene as drawn.
    fn click(&mut self, origin: Vec3, dir: Vec3) {
        let hit = pick_visible_surface(&self.app.assembly, &self.app.render_options, origin, dir);
        assert!(hit.is_some(), "the ray misses every part");
        self.app
            .handle_viewport_click(&self.ctx, hit, Some(dir.normalize()));
    }

    fn pin(&mut self, text: &str) {
        self.app.pending_annotation = Some(any_hit("body"));
        self.app.annotation_draft = text.to_owned();
        self.app.add_annotation_from_draft();
    }

    /// Runs the background simulation to its end.
    fn wait_for_sim(&mut self) {
        let deadline = Instant::now() + Duration::from_secs(60);
        while self.app.sim_run.is_some() {
            assert!(Instant::now() < deadline, "the simulation never ended");
            std::thread::sleep(Duration::from_millis(5));
            self.frame();
        }
    }

    /// What the GUI and the bridge show must be the same evaluated design.
    fn assert_consistent(&self) {
        let st = lock_state(&self.app.shared);
        assert_eq!(st.script, self.app.active_script);
        assert_eq!(st.params, self.app.params);
        assert!(Arc::ptr_eq(&st.assembly, &self.app.assembly));
        assert_eq!(st.annotations.len(), self.app.annotations.len());
        let expected = anvil_cad::evaluate_script(&st.script, &st.params).unwrap();
        assert_eq!(st.assembly.name, expected.name);
        assert_eq!(
            st.assembly.parts[0].stats.size_mm,
            expected.parts[0].stats.size_mm
        );
    }
}

fn flat_shapes(output: egui::FullOutput) -> Vec<Shape> {
    fn flatten(shape: Shape, all: &mut Vec<Shape>) {
        match shape {
            Shape::Vec(shapes) => shapes.into_iter().for_each(|s| flatten(s, all)),
            shape => all.push(shape),
        }
    }
    let mut all = Vec::new();
    for clipped in output.shapes {
        flatten(clipped.shape, &mut all);
    }
    all
}

fn overrides(values: &[(&str, f64)]) -> ParamOverrides {
    values.iter().map(|&(k, v)| (k.to_owned(), v)).collect()
}

fn any_hit(part: &str) -> PickHit {
    PickHit {
        part_name: part.into(),
        point_mm: [1.0, 2.0, 3.0],
        normal: [0.0, 0.0, 1.0],
        distance: 10.0,
    }
}

fn sim_result(part: &str, poses: &[Pose]) -> SimResult {
    SimResult {
        test_name: "t".into(),
        duration_s: 1.0,
        contact_mode: ContactMode::Hybrid,
        status: anvil_core::SimStatus::Passed,
        diverged: false,
        summary: "ok".into(),
        part_summaries: vec![PartMotionSummary {
            name: part.into(),
            start_pose: Pose::default(),
            final_pose: Pose::default(),
            start_com_mm: [0.0; 3],
            final_com_mm: [0.0; 3],
            delta_position_world_mm: [0.0; 3],
            delta_position_local_mm: [0.0; 3],
            max_displacement_mm: 0.0,
            delta_rotation_world_deg: [0.0; 3],
            delta_rotation_local_deg: [0.0; 3],
            net_rotation_axis_world: [0.0; 3],
            net_rotation_axis_local: [0.0; 3],
            net_rotation_deg: 0.0,
            total_rotation_deg: 0.0,
            max_tilt_deg: 0.0,
            min_com_z_mm: 0.0,
            max_com_z_mm: 0.0,
            final_linvel_mm_s: [0.0; 3],
            final_angvel_deg_s: [0.0; 3],
        }],
        force_sweep: Vec::new(),
        interference_events: Vec::new(),
        min_observed_clearance_mm: None,
        pair_clearances: Vec::new(),
        clearance_snapshots: 0,
        resolved: anvil_core::SimResolvedInfo::default(),
        warnings: Vec::new(),
        failures: Vec::new(),
        keyframes: poses
            .iter()
            .enumerate()
            .map(|(i, pose)| SimKeyframe {
                time_s: i as f32,
                poses: BTreeMap::from([(part.to_owned(), *pose)]),
            })
            .collect(),
    }
}

fn near(a: [f32; 3], b: [f32; 3]) -> bool {
    Vec3::from(a).distance(Vec3::from(b)) < 1e-2
}

/// A directory that is removed at the end of the test.
struct TempDir(PathBuf);

impl TempDir {
    fn new(label: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("anvil_gui_{label}_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn file(&self, name: &str, contents: &str) -> PathBuf {
        let path = self.0.join(name);
        std::fs::write(&path, contents).unwrap();
        path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

// ---------------------------------------------------------------------------------------------
// Parameters and design changes
// ---------------------------------------------------------------------------------------------

#[test]
fn idle_parameter_tab_changes_neither_params_nor_sim_result() {
    let mut gui = Gui::new(OFF_GRID_JS);
    gui.app.cad_drawer_tab = CadDrawerTab::Parameters;
    for _ in 0..3 {
        gui.frame();
    }
    assert!(gui.app.params.is_empty(), "{:?}", gui.app.params);
    assert_eq!(lock_state(&gui.app.shared).assembly_rev, 0);

    // MCP values may be off the grid too, or beyond the range, which the script clamps.
    let mcp_values = [("w", 31.4159), ("d", 500.0), ("h", 3.3333333)];
    gui.mcp_params(&mcp_values);
    gui.mcp(BridgeCommand::SetSimResult {
        result: sim_result("body", &[Pose::default()]),
        expected_design_hash: None,
    });
    for _ in 0..5 {
        gui.frame();
    }
    assert_eq!(gui.app.params, overrides(&mcp_values));
    assert_eq!(gui.app.assembly.params[0].value, 31.4159);
    assert!(gui.app.sim_result.is_some());
    let st = lock_state(&gui.app.shared);
    assert_eq!(
        st.assembly_rev, 1,
        "only the MCP command changed the design"
    );
    assert!(st.sim_result.is_some());
}

#[test]
fn param_edits_keep_concurrent_mcp_edits() {
    let mut gui = Gui::new(PLATE_JS);
    gui.frame();
    // MCP is faster than the slider that the user moves in the same frame.
    gui.mcp_params(&[("w", 33.0)]);
    gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 15.0));
    assert_eq!(gui.app.params, overrides(&[("h", 15.0), ("w", 33.0)]));
    gui.assert_consistent();

    // With another script, the edit has nothing to apply to.
    gui.mcp_script(PUSHED_JS);
    gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 25.0));
    assert_eq!(gui.app.active_script, PUSHED_JS);
    assert!(gui.app.params.is_empty());
    assert!(
        gui.app
            .active_status()
            .is_some_and(|(_, is_error)| is_error)
    );
    gui.assert_consistent();
}

#[test]
fn script_evaluation_does_not_overwrite_a_concurrent_mcp_script() {
    let mut gui = Gui::new(PLATE_JS);
    let draft = PLATE_JS.replace("box(w, 20, h)", "box(w, 25, h)");

    // The same script with other parameters: both changes count.
    gui.app.script_editor = draft.clone();
    gui.mcp_params(&[("w", 33.0)]);
    gui.app.evaluate_script_text();
    assert_eq!(gui.app.active_script, draft);
    assert_eq!(gui.app.params, overrides(&[("w", 33.0)]));
    gui.assert_consistent();

    // Another script: it stays, and so does the text that the user wrote.
    let newer_draft = draft.replace("25", "26");
    gui.app.script_editor = newer_draft.clone();
    gui.mcp_script(PUSHED_JS);
    gui.app.evaluate_script_text();
    assert_eq!(gui.app.active_script, PUSHED_JS);
    assert_eq!(gui.app.script_editor, newer_draft);
    assert!(
        gui.app
            .active_status()
            .is_some_and(|(_, is_error)| is_error)
    );
    gui.assert_consistent();

    gui.mcp_script(PLATE_JS);
    let _ = gui.app.open_design(MESHING_GEARS_JS.to_owned(), None);
    assert_eq!(gui.app.active_script, PLATE_JS);
    gui.assert_consistent();
}

#[test]
fn annotation_edits_keep_concurrent_mcp_changes() {
    let mut gui = Gui::new(PLATE_JS);
    gui.pin("first");
    assert_eq!(lock_state(&gui.app.shared).annotations.len(), 1);

    gui.mcp(BridgeCommand::ClearAnnotations);
    gui.pin("second");
    let texts = |list: &[Annotation]| list.iter().map(|a| a.text.clone()).collect::<Vec<_>>();
    assert_eq!(texts(&gui.app.annotations), ["second"]);
    assert_eq!(texts(&lock_state(&gui.app.shared).annotations), ["second"]);
    assert_eq!(gui.app.annotations[0].id, 2, "ids are not reused");

    // A pin on geometry that MCP has already replaced is dropped, the text is not.
    gui.mcp_script(PUSHED_JS);
    gui.pin("third");
    assert!(gui.app.annotations.is_empty());
    assert_eq!(gui.app.annotation_draft, "third");
    gui.assert_consistent();
}

#[test]
fn mcp_params_keep_unevaluated_text_and_the_open_file() {
    let dir = TempDir::new("mcp_params");
    let path = dir.file("mine.js", PLATE_JS);
    let mut gui = Gui::new(PUSHED_JS);
    gui.app.open_script_file(&path).unwrap();
    gui.app.script_editor.push_str("// unfinished");

    gui.mcp_params(&[("w", 33.0)]);
    gui.frame();
    assert_eq!(gui.app.params, overrides(&[("w", 33.0)]));
    assert!(gui.app.script_editor.ends_with("// unfinished"));
    assert_eq!(gui.app.current_file.as_deref(), Some(path.as_path()));

    // Setting the same script with other parameters is no different.
    gui.mcp_script(PLATE_JS);
    gui.frame();
    assert!(gui.app.params.is_empty());
    assert!(gui.app.script_editor.ends_with("// unfinished"));
    assert_eq!(gui.app.current_file.as_deref(), Some(path.as_path()));

    gui.mcp_script(PUSHED_JS);
    gui.frame();
    assert_eq!(gui.app.script_editor, PUSHED_JS);
    assert_eq!(
        gui.app.current_file, None,
        "saving must not overwrite the file"
    );
}

#[test]
fn broken_scripts_change_nothing() {
    let dir = TempDir::new("broken");
    let good = dir.file("good.js", PLATE_JS);
    let broken = dir.file("broken.js", "this is not javascript {{{");
    let mut gui = Gui::new(PUSHED_JS);
    gui.app.open_script_file(&good).unwrap();
    gui.app.edit_params(|p| _ = p.insert("w".to_owned(), 30.0));
    let assembly = Arc::clone(&gui.app.assembly);

    assert!(gui.app.open_script_file(&broken).is_err());
    assert_eq!(gui.app.script_editor, PLATE_JS);
    assert_eq!(gui.app.current_file.as_deref(), Some(good.as_path()));

    gui.app.script_editor = "nor is this }}}".into();
    gui.app.evaluate_script_text();
    assert!(gui.app.eval_error.is_some());

    // A parameter value that the script refuses.
    gui.app.edit_params(|p| _ = p.insert("w".to_owned(), 48.0));
    assert!(gui.app.eval_error.as_ref().unwrap().contains("too wide"));

    gui.frame();
    assert_eq!(gui.app.active_script, PLATE_JS);
    assert_eq!(gui.app.params, overrides(&[("w", 30.0)]));
    assert!(Arc::ptr_eq(&gui.app.assembly, &assembly));
    gui.assert_consistent();
}

#[test]
fn geometry_changes_clear_picks_and_other_designs_clear_annotations() {
    let mut gui = Gui::new(PLATE_JS);
    gui.pin("note");
    let pick = |gui: &mut Gui| {
        gui.app.inspect_hit = Some(any_hit("body"));
        gui.app.measure_a = Some(any_hit("body"));
        gui.app.measure_b = Some(any_hit("body"));
        gui.app.pending_annotation = Some(any_hit("body"));
    };
    let has_picks = |gui: &Gui| {
        let app = &gui.app;
        app.inspect_hit.is_some()
            || app.measure_a.is_some()
            || app.measure_b.is_some()
            || app.pending_annotation.is_some()
    };

    pick(&mut gui);
    gui.app.edit_params(|p| _ = p.insert("w".to_owned(), 30.0));
    assert!(!has_picks(&gui));
    pick(&mut gui);
    gui.mcp_params(&[("w", 35.0)]);
    gui.frame();
    assert!(!has_picks(&gui));
    assert_eq!(gui.app.annotations.len(), 1, "still the same design");

    gui.app.open_design(PHONE_STAND_JS.to_owned(), None).unwrap();
    assert!(gui.app.annotations.is_empty());
    gui.assert_consistent();

    gui.mcp_script(PLATE_JS);
    gui.frame();
    gui.pin("note");
    gui.mcp_script(PUSHED_JS);
    gui.frame();
    assert!(gui.app.annotations.is_empty());
    gui.assert_consistent();
}

#[test]
fn contact_mode_follows_the_script_until_the_user_picks_one() {
    let script = |mode: &str| {
        format!(
            r#"assembly("plate").part("body", box(9, 9, 9)).test("t", {{ contact_mode: "{mode}" }});"#
        )
    };
    let mut gui = Gui::new(&script("hybrid"));
    let evaluate = |gui: &mut Gui, mode: &str| {
        gui.app.script_editor = script(mode);
        gui.app.evaluate_script_text();
        assert_eq!(gui.app.eval_error, None);
        gui.app.current_sim_test().contact_mode
    };
    assert_eq!(evaluate(&mut gui, "full_contact"), ContactMode::FullContact);

    gui.app.set_contact_mode(ContactMode::KinematicCoupled);
    assert_eq!(evaluate(&mut gui, "hybrid"), ContactMode::KinematicCoupled);

    // Picking the mode of the script follows it again.
    gui.app.set_contact_mode(ContactMode::Hybrid);
    assert_eq!(evaluate(&mut gui, "full_contact"), ContactMode::FullContact);

    gui.app.set_contact_mode(ContactMode::Hybrid);
    gui.app.open_design(MESHING_GEARS_JS.to_owned(), None).unwrap();
    assert_eq!(gui.app.contact_mode_override, None);
}

// ---------------------------------------------------------------------------------------------
// Background simulation
// ---------------------------------------------------------------------------------------------

#[test]
fn design_changes_discard_the_running_simulation() {
    let mut gui = Gui::new(PLATE_JS);
    let ctx = gui.ctx.clone();
    let (finish, finished) = mpsc::channel::<()>();
    gui.app.spawn_sim_run(&ctx, move || {
        let _ = finished.recv();
        Ok(sim_result("body", &[Pose::default()]))
    });
    gui.frame();
    assert!(gui.app.sim_run.is_some());

    gui.app.edit_params(|p| _ = p.insert("w".to_owned(), 30.0));
    assert!(
        gui.app.sim_run.is_none(),
        "another test can start right away"
    );
    finish.send(()).unwrap();
    std::thread::sleep(Duration::from_millis(50));
    gui.frame();
    assert!(gui.app.sim_result.is_none());

    gui.app
        .spawn_sim_run(&ctx, || Ok(sim_result("body", &[Pose::default()])));
    gui.mcp_params(&[("w", 35.0)]);
    std::thread::sleep(Duration::from_millis(50));
    gui.frame();
    assert!(gui.app.sim_run.is_none() && gui.app.sim_result.is_none());

    // A result that is tagged with an older design is never shown.
    gui.app
        .spawn_sim_run(&ctx, || Ok(sim_result("body", &[Pose::default()])));
    std::thread::sleep(Duration::from_millis(50));
    gui.app.sim_run.as_mut().unwrap().design_gen -= 1;
    gui.frame();
    assert!(gui.app.sim_run.is_none() && gui.app.sim_result.is_none());
}

#[test]
fn finished_simulation_is_shown() {
    let mut gui = Gui::new(OFF_GRID_JS);
    gui.click_text("Physics");
    let ctx = gui.ctx.clone();
    gui.app.start_background_sim_test(&ctx);
    gui.wait_for_sim();
    assert_eq!(gui.app.sim_result.as_ref().unwrap().test_name, "t");
    assert_eq!(gui.app.pose_source, PoseSource::Keyframe);

    // A background test finishing after leaving Physics mode must not overwrite the active mode's poses.
    gui.click_text("Print");
    assert_eq!(gui.app.pose_source, PoseSource::PrintBed);
    gui.app.start_background_sim_test(&ctx);
    gui.wait_for_sim();
    assert_eq!(gui.app.mode, WorkspaceMode::Print);
    assert_eq!(gui.app.pose_source, PoseSource::PrintBed);
}

#[test]
fn crashed_simulation_is_reported_and_wakes_the_window() {
    let mut gui = Gui::new(PLATE_JS);
    gui.idle_delay();
    let (repaints, repainted) = mpsc::channel();
    gui.ctx
        .set_request_repaint_callback(move |_| _ = repaints.send(()));
    let ctx = gui.ctx.clone();
    gui.app
        .spawn_sim_run(&ctx, || panic!("test panic in the simulation thread"));
    repainted.recv_timeout(Duration::from_secs(10)).unwrap();
    gui.frame();
    assert!(gui.app.sim_run.is_none());
    let (message, is_error) = gui.app.active_status().unwrap();
    assert!(
        is_error && message.contains("stopped unexpectedly"),
        "{message}"
    );
}

#[test]
fn physics_panel_lists_missed_expectations_and_warnings() {
    let mut gui = Gui::new(PLATE_JS);
    gui.app.set_mode(WorkspaceMode::Physics);
    gui.app.drawer_open = true;
    let failures = [
        "'body' moved 0.00 mm, expected at least 5.00 mm",
        "second failure",
    ];
    let warning = "motor on joint 'hinge' ('body') produced almost no motion";
    let titles = ["Failures (2):", "Warnings (1):"];
    let shows_any_title = |gui: &mut Gui| {
        let texts = gui.texts();
        texts
            .iter()
            .any(|(text, ..)| titles.contains(&text.as_str()))
    };

    gui.app.load_sim_result(Some(sim_result("body", &[])));
    assert!(!shows_any_title(&mut gui));
    assert_eq!(gui.text_color("PASS"), crate::theme::GREEN);

    gui.app.load_sim_result(Some(SimResult {
        status: anvil_core::SimStatus::Completed,
        force_sweep: vec![
            anvil_core::ForceSweepEntry {
                force_n: 1.0,
                status: anvil_core::SimStatus::Completed,
                diverged: false,
                max_tilt_deg: 2.0,
                max_displacement_mm: 0.4,
                failures: Vec::new(),
            },
            anvil_core::ForceSweepEntry {
                force_n: 5.0,
                status: anvil_core::SimStatus::Failed,
                diverged: false,
                max_tilt_deg: 38.0,
                max_displacement_mm: 12.0,
                failures: vec!["tilted too far".into()],
            },
        ],
        ..sim_result("body", &[Pose::default()])
    }));
    assert_eq!(gui.text_color("DONE"), crate::theme::TEXT_SECONDARY);
    assert_eq!(gui.text_color("FAIL"), crate::theme::RED);

    gui.app.load_sim_result(Some(SimResult {
        status: anvil_core::SimStatus::Failed,
        warnings: vec![warning.into()],
        failures: failures.map(String::from).to_vec(),
        ..sim_result("body", &[])
    }));
    let red = crate::theme::RED;
    let amber = crate::theme::AMBER;
    assert_eq!(gui.text_color(titles[0]), red);
    for failure in failures {
        assert_eq!(gui.text_color(&format!("• {failure}")), red);
    }
    assert_eq!(gui.text_color(titles[1]), amber);
    assert_eq!(gui.text_color(&format!("• {warning}")), amber);

    gui.app.load_sim_result(None);
    assert!(!shows_any_title(&mut gui));
}

// ---------------------------------------------------------------------------------------------
// Viewport tools & ViewCube
// ---------------------------------------------------------------------------------------------

#[test]
fn ortho_button_changes_only_the_projection() {
    let mut gui = Gui::new(PLATE_JS);
    let perspective = gui.app.camera;
    assert!(!perspective.orthographic);

    gui.click_text("Persp");
    let orthographic = OrbitCamera {
        orthographic: true,
        ..perspective
    };
    assert_eq!(gui.app.camera, orthographic);

    // The projection outlasts fitting and loading another design.
    gui.click_text("Fit");
    gui.app.open_design(MESHING_GEARS_JS.to_owned(), None).unwrap();
    assert!(gui.app.camera.orthographic);

    gui.click_text("Ortho");
    assert!(!gui.app.camera.orthographic);
}

#[test]
fn markers_appear_where_the_surface_was_clicked() {
    let clicked = Pos2::new(735.0, 470.0);
    // Zoomed in far enough, the eye of an orthographic camera is inside the plate.
    for (orthographic, zoom) in [(false, 1.0), (true, 1.0), (true, 40.0)] {
        let mut gui = Gui::new(PLATE_JS);
        gui.app.camera.orthographic = orthographic;
        gui.app.camera.zoom(zoom);
        gui.frame();
        gui.click_at(clicked);
        assert!(gui.app.inspect_hit.is_some(), "{orthographic} {zoom}");
        let shapes = gui.shapes();
        let marker = shapes.iter().find_map(|shape| match shape {
            Shape::Circle(circle) if circle.radius == 6.0 => Some(circle.center),
            _ => None,
        });
        let marker = marker.unwrap_or_else(|| panic!("no marker: {orthographic} {zoom}"));
        assert!(
            marker.distance(clicked) < 0.5,
            "{marker:?} instead of {clicked:?}: {orthographic} {zoom}"
        );
    }
}

/// Views in which the block of [`PUSHED_JS`] is not where it was designed.
fn displaced_views() -> [(f32, Option<Pose>); 3] {
    let tilted = Pose::from_pos_euler_deg([5.0, -40.0, 30.0], [0.0, 0.0, 90.0]);
    [(1.0, None), (0.0, Some(tilted)), (0.7, Some(tilted))]
}

/// Clicks the top of the displaced block and returns the designed point that was hit.
fn click_block_top(gui: &mut Gui) -> [f32; 3] {
    let designed = Vec3::new(4.0, 13.0, 20.0);
    let drawn = Placement::drawn(&gui.app.assembly, &gui.app.render_options);
    let top = drawn.place_point("block", designed);
    assert!(top.distance(designed) > 5.0, "the block is displaced");
    gui.click(top + Vec3::Z * 500.0, -Vec3::Z);
    designed.to_array()
}

#[test]
fn picks_are_stored_in_the_designed_pose() {
    for (explode, pose) in displaced_views() {
        let mut gui = Gui::new(PUSHED_JS);
        gui.app.render_options.explode_factor = explode;
        gui.app.render_options.pose_overrides =
            pose.map(|pose| BTreeMap::from([("block".to_owned(), pose)]));

        gui.app.active_tool = ViewportTool::Annotate;
        let designed = click_block_top(&mut gui);
        gui.app.annotation_draft = "é°–…".repeat(10);
        gui.app.add_annotation_from_draft();
        let pin = &lock_state(&gui.app.shared).annotations[0].clone();
        assert!(near(pin.point_mm, designed), "{pin:?}");
        assert!(near(pin.normal, [0.0, 0.0, 1.0]), "{pin:?}");

        gui.app.active_tool = ViewportTool::Measure;
        click_block_top(&mut gui);
        let on_wall = Vec3::new(62.0, 40.0, 20.0);
        let drawn = Placement::drawn(&gui.app.assembly, &gui.app.render_options);
        gui.click(
            drawn.place_point("wall", on_wall) + Vec3::Z * 500.0,
            -Vec3::Z,
        );
        let (a, b) = (gui.app.measure_a.clone(), gui.app.measure_b.clone());
        assert!(near(a.unwrap().point_mm, designed));
        let b = b.unwrap();
        assert_eq!(b.part_name, "wall");
        assert!(near(b.point_mm, on_wall.to_array()), "{b:?}");

        gui.app.active_tool = ViewportTool::Inspect;
        click_block_top(&mut gui);
        assert!(near(
            gui.app.inspect_hit.clone().unwrap().point_mm,
            designed
        ));

        // Drawing all of it includes the long non-ASCII annotation.
        gui.frame();
    }
}

#[test]
fn pokes_push_the_clicked_spot_without_scripted_pushes() {
    for (explode, pose) in displaced_views() {
        let mut gui = Gui::new(PUSHED_JS);
        gui.app.render_options.explode_factor = explode;
        gui.app.render_options.pose_overrides =
            pose.map(|pose| BTreeMap::from([("block".to_owned(), pose)]));
        gui.app.active_tool = ViewportTool::Poke;
        let designed = click_block_top(&mut gui);

        let poke = gui.app.active_poke.clone().unwrap();
        assert!(near(poke.local_point.to_array(), designed), "{poke:?}");
        assert!(near(poke.force_n.to_array(), [0.0, 0.0, -2.0]), "{poke:?}");
        assert!(gui.app.live_playing);

        // Pushed straight into the ground, the block stays put: no scripted push moves it.
        for _ in 0..30 {
            gui.app.advance_live_sim(1.0 / 60.0);
        }
        let moved = &gui.app.live_sim.as_ref().unwrap().motion_summaries()[0];
        assert!(moved.max_displacement_mm < 1.0, "{moved:?}");
        assert_eq!(gui.app.active_poke, None);
    }
}

#[test]
fn a_poke_nudges_parts_of_any_weight() {
    for (size, force) in [(10, 2.0), (20, 2.0), (20, 25.0), (60, 2.0), (60, 25.0)] {
        let mut gui = Gui::new(&format!(
            r#"assembly("a").part("cube", box({size}, {size}, {size}));"#
        ));
        gui.app.active_tool = ViewportTool::Poke;
        gui.app.poke_force_n = force;
        let half = size as f32 / 2.0;
        gui.click(Vec3::new(half, -500.0, half), Vec3::Y);
        for _ in 0..90 {
            gui.app.advance_live_sim(1.0 / 30.0);
        }
        let moved = &gui.app.live_sim.as_ref().unwrap().motion_summaries()[0];
        let range = 0.3..200.0;
        assert!(
            range.contains(&moved.max_displacement_mm),
            "{size} mm cube, {force} N: {moved:?}"
        );
    }

    // Stronger poke forces produce strictly larger displacement on a light (~30 g) part.
    let poke_dist = |force: f32| {
        let mut gui = Gui::new(r#"assembly("a").part("block", box(40, 40, 20), { material: "PLA", infill: 0.7 });"#);
        gui.app.active_tool = ViewportTool::Poke;
        gui.app.poke_force_n = force;
        gui.click(Vec3::new(20.0, -500.0, 10.0), Vec3::Y);
        for _ in 0..90 {
            gui.app.advance_live_sim(1.0 / 30.0);
        }
        gui.app.live_sim.as_ref().unwrap().motion_summaries()[0].max_displacement_mm
    };
    let d1 = poke_dist(1.0);
    let d5 = poke_dist(5.0);
    let d25 = poke_dist(25.0);
    assert!(
        d1 < d5 && d5 < d25,
        "expected monotonic poke displacement across 1/5/25 N, got {d1:.2} / {d5:.2} / {d25:.2}"
    );
}

#[test]
fn fixed_parts_cannot_be_poked() {
    let mut gui = Gui::new(PUSHED_JS);
    gui.app.active_tool = ViewportTool::Poke;
    gui.click(Vec3::new(62.0, 0.0, 500.0), -Vec3::Z);
    assert!(gui.app.live_sim.is_none() && !gui.app.live_playing);
    let (msg, _) = gui.app.active_status().unwrap();
    assert!(msg.contains("fixed"), "{msg}");
}

#[test]
fn scripted_pushes_run_on_play_and_stop_for_pokes() {
    let mut gui = Gui::new(PUSHED_JS);
    gui.app.live_motors_enabled = true;
    let displacement =
        |gui: &Gui| gui.app.live_sim.as_ref().unwrap().motion_summaries()[0].max_displacement_mm;
    let run = |gui: &mut Gui| {
        for _ in 0..20 {
            gui.app.advance_live_sim(1.0 / 60.0);
        }
    };
    gui.app.play_live_sim();
    run(&mut gui);
    assert!(displacement(&gui) > 50.0, "{}", displacement(&gui));

    let click_poke = |gui: &mut Gui| {
        gui.app.active_tool = ViewportTool::Poke;
        gui.click(Vec3::new(62.0, 500.0, 10.0), -Vec3::Y);
    };
    click_poke(&mut gui);
    assert_eq!(gui.app.live_session, LiveSession::Test);

    let block = gui.app.live_sim.as_ref().unwrap().current_poses()["block"];
    let top = block
        .to_mat4()
        .transform_point3(Vec3::new(10.0, 10.0, 20.0));
    gui.click(top + Vec3::Z * 500.0, -Vec3::Z);
    assert_eq!(gui.app.live_session, LiveSession::Poke);
    run(&mut gui);
    assert!(displacement(&gui) < 1.0, "{}", displacement(&gui));

    gui.app.live_playing = false;
    gui.app.play_live_sim();
    assert_eq!(gui.app.live_session, LiveSession::Poke);
    gui.app.reset_live_sim();
    gui.app.play_live_sim();
    assert_eq!(gui.app.live_session, LiveSession::Test);
    run(&mut gui);
    assert!(displacement(&gui) > 50.0, "{}", displacement(&gui));
}

#[test]
fn finished_scripted_pushes_do_not_restart_for_a_poke() {
    let mut gui = Gui::new(PLATE_JS);
    let mut assembly = Assembly::clone(&gui.app.assembly);
    assembly.tests = vec![SimTestDef {
        pushes: vec![PushDef {
            target: "body".into(),
            point: None,
            dir: [0.0, 1.0, 0.0],
            force_n: 0.2,
            start_s: 0.0,
            duration_s: 0.1,
        }],
        ..SimTestDef::default()
    }];
    gui.app.assembly = Arc::new(assembly);
    gui.app.play_live_sim();
    for _ in 0..12 {
        gui.app.advance_live_sim(1.0 / 60.0);
    }
    let sim = gui.app.live_sim.as_ref().unwrap();
    let time_s = sim.time_s();
    let center = sim.current_poses()["body"]
        .to_mat4()
        .transform_point3(Vec3::new(10.0, 10.0, 5.0));
    gui.app.active_tool = ViewportTool::Poke;
    gui.click(center + Vec3::Z * 500.0, -Vec3::Z);
    assert_eq!(gui.app.live_sim.as_ref().unwrap().time_s(), time_s);
}

#[test]
fn live_simulation_stops_keyframe_playback() {
    let playing = || {
        let mut gui = Gui::new(PLATE_JS);
        gui.click_text("Physics");
        gui.app.play_live_sim();
        let poses = [Pose::default(), Pose::default()];
        gui.app.load_sim_result(Some(sim_result("body", &poses)));
        gui.app.playback_playing = true;
        assert_eq!(gui.app.pose_source, PoseSource::Keyframe);
        gui
    };
    let starts: [fn(&mut AnvilApp); 2] = [AnvilApp::play_live_sim, AnvilApp::step_live_sim];
    for start in starts {
        let mut gui = playing();
        start(&mut gui.app);
        assert!(!gui.app.playback_playing);
        gui.app.live_playing = false;
        gui.frame();
        assert_eq!(gui.app.pose_source, PoseSource::LiveSim);
    }
    let mut gui = playing();
    gui.app.active_tool = ViewportTool::Poke;
    gui.click(Vec3::new(10.0, 10.0, 500.0), -Vec3::Z);
    assert!(gui.app.live_playing && !gui.app.playback_playing);
}

// ---------------------------------------------------------------------------------------------
// Dialogs, reports and repaints
// ---------------------------------------------------------------------------------------------

#[test]
fn native_file_picker_opens_saves_and_reports_errors() {
    let dir = TempDir::new("native_picker");
    let missing = dir.0.join("missing/model.js");
    let broken = dir.file("broken.js", "{{{");
    let not_a_dir = dir.file("file", "").join("a.js");
    let saved = dir.0.join("new/saved.js");
    let guide = dir.0.join("guide.md");

    let mut gui = Gui::new(PLATE_JS);

    // Failed open / save / guide operations surface an error banner without changing current_file.
    for (trigger, path) in [
        ("open", &missing),
        ("open", &broken),
        ("save", &not_a_dir),
        ("guide", &not_a_dir),
    ] {
        let p = path.clone();
        gui.app.file_picker_hook = Some(Box::new(move |_| Some(p.clone())));
        let ctx = gui.ctx.clone();
        match trigger {
            "open" => gui.app.open_native_script_picker(&ctx),
            "save" => gui.app.open_native_save_picker(&ctx),
            "guide" => gui.app.open_native_guide_picker(&ctx, "guide.md".into()),
            _ => unreachable!(),
        }
        gui.frame();
        assert!(
            gui.app.active_status().is_some_and(|(_, is_err)| is_err),
            "expected error for {trigger} {}",
            path.display()
        );
        assert_eq!(gui.app.current_file, None);
    }

    // Cancelling the native picker is a silent no-op.
    gui.app.status_banner = None;
    gui.app.file_picker_hook = Some(Box::new(|_| None));
    let ctx = gui.ctx.clone();
    gui.app.open_native_script_picker(&ctx);
    gui.frame();
    assert!(gui.app.active_status().is_none());
    assert_eq!(gui.app.current_file, None);

    // Saving a script writes the editor text and records current_file.
    let saved_clone = saved.clone();
    gui.app.file_picker_hook = Some(Box::new(move |req| {
        assert!(matches!(req, FilePickRequest::SaveScript { .. }));
        Some(saved_clone.clone())
    }));
    gui.app.open_native_save_picker(&ctx);
    gui.frame();
    assert_eq!(std::fs::read_to_string(&saved).unwrap(), PLATE_JS);
    assert_eq!(gui.app.current_file, Some(saved));

    // Exporting a build guide writes Markdown.
    let guide_clone = guide.clone();
    gui.app.file_picker_hook = Some(Box::new(move |req| {
        assert!(matches!(req, FilePickRequest::ExportGuide { .. }));
        Some(guide_clone.clone())
    }));
    gui.app.open_native_guide_picker(&ctx, "guide.md".into());
    gui.frame();
    assert!(std::fs::read_to_string(&guide).unwrap().contains("plate"));
}

#[test]
fn export_dialog_offers_a_print_plate() {
    let dir = TempDir::new("export_layout");
    let mut gui = Gui::new(PUSHED_JS);
    gui.app.print_auto_orient = false;
    let expected = |gui: &Gui, layout| {
        let assembly = &gui.app.assembly;
        let spacing = DEFAULT_PRINT_SPACING_MM;
        anvil_core::export_stl_bytes_with_layout(assembly, false, layout, spacing).unwrap()
    };
    let assembled = expected(&gui, ExportLayout::Assembled);
    let print_plate = expected(&gui, ExportLayout::Print);
    assert_ne!(assembled, print_plate);

    for (name, choice, contents) in [
        ("default.stl", None, &assembled),
        ("print.stl", Some("Print Plate"), &print_plate),
        ("assembled.stl", Some("Assembled"), &assembled),
    ] {
        let file = dir.0.join(name);
        let file_clone = file.clone();
        gui.app.file_picker_hook = Some(Box::new(move |req| {
            assert!(matches!(req, FilePickRequest::ExportModel { .. }));
            Some(file_clone.clone())
        }));
        gui.app.show_dialog(FileDialogState::Export {
            format: ExportFormat::Stl,
            include_payloads: false,
            layout: ExportLayout::Assembled,
        });
        if let Some(choice) = choice {
            gui.click_text(choice);
        }
        gui.click_text("Export…");
        gui.frame();
        assert!(gui.app.dialog.is_none());
        assert!(std::fs::read(&file).unwrap() == *contents, "{name}");
    }
}

#[test]
fn printability_report_is_outdated_by_any_input() {
    let edits: [fn(&mut AnvilApp); 5] = [
        |app| app.print_nozzle_mm = 0.6,
        |app| app.print_overhang_deg = 50.0,
        |app| app.print_bed_mm[1] = 100.0,
        |app| app.print_clearance_mm = 0.3,
        |app| app.edit_params(|p| _ = p.insert("w".to_owned(), 30.0)),
    ];
    let mut gui = Gui::new(PLATE_JS);
    assert!(!gui.app.print_report_outdated());
    for edit in edits {
        gui.app.refresh_print_plate();
        gui.frame();
        assert!(!gui.app.print_report_outdated());
        edit(&mut gui.app);
        gui.frame();
        assert!(gui.app.print_report.is_some() && gui.app.print_report_outdated());
    }
    gui.app.open_design(PHONE_STAND_JS.to_owned(), None).unwrap();
    assert!(gui.app.print_report.is_none(), "a report of another design");
}

#[test]
fn parts_sidebar_shows_the_collider_of_every_part() {
    let mut gui = Gui::new(MESHING_GEARS_JS);
    gui.app.parts_sidebar_open = true;
    let kinds: Vec<&str> = vec![
        "Collider: compound_convex",
        "Collider: compound_convex",
        "Collider: compound_convex",
    ];
    let texts = gui.texts();
    let shown: Vec<&str> = texts
        .iter()
        .map(|(text, ..)| text.as_str())
        .filter(|text| kinds.contains(text))
        .collect();
    assert_eq!(shown, kinds);
}

#[test]
fn timed_messages_wake_an_idle_window() {
    let mut gui = Gui::new(PLATE_JS);
    assert_eq!(gui.idle_delay(), Duration::MAX);

    gui.app.set_status("saved", false);
    assert!(gui.idle_delay() <= STATUS_DURATION);
    gui.app.status_banner = None;
    assert_eq!(gui.idle_delay(), Duration::MAX);

    gui.mcp_params(&[("w", 30.0)]);
    assert!(gui.idle_delay() <= Duration::from_secs(1));
    let age = Duration::from_secs(90);
    lock_state(&gui.app.shared).last_mcp_update = Instant::now().checked_sub(age);
    let delay = gui.idle_delay();
    assert!(
        delay > Duration::from_secs(20) && delay <= Duration::from_secs(30),
        "{delay:?}"
    );
}

#[test]
fn example_scripts_open_and_draw_across_all_modes() {
    let mut gui = Gui::new(PLATE_JS);
    for script in EXAMPLE_SCRIPTS {
        gui.app.open_design((*script).to_owned(), None).unwrap();
        for mode in WorkspaceMode::ALL {
            gui.app.set_mode(mode);
            for open in [true, false] {
                gui.app.parts_sidebar_open = open;
                gui.frame();
            }
        }
        gui.app.set_mode(WorkspaceMode::Cad);
        gui.app.drawer_open = true;
        for tab in [CadDrawerTab::Parameters, CadDrawerTab::Script] {
            gui.app.cad_drawer_tab = tab;
            gui.frame();
        }
        assert_eq!(gui.app.active_script, *script);
        assert!(gui.app.params.is_empty());
        gui.assert_consistent();
    }
}

#[test]
fn physics_mode_opens_ready_on_tabletop_with_spinning_gears() {
    // Grounded tests (like phone stand) show the Tabletop stage at the test's ground plane.
    let mut stand = Gui::new(PHONE_STAND_JS);
    stand.click_text("Physics");
    assert!(matches!(stand.app.render_options.stage, SceneStage::Tabletop { .. }));

    // Floating tests with ground_plane: false (like meshing gears) hide the tabletop.
    let mut gui = Gui::new(MESHING_GEARS_JS);
    gui.click_text("Physics");
    assert_eq!(gui.app.mode, WorkspaceMode::Physics);
    assert_eq!(gui.app.render_options.stage, SceneStage::StudioGrid);
    assert_eq!(gui.app.active_tool, ViewportTool::Grab);
    assert!(gui.app.live_motors_enabled, "as the first scene declares");
    assert!(gui.app.live_playing && gui.app.live_sim.is_some());

    // Without motors, gears that nobody touches stay stationary.
    gui.click_text("Motors: On");
    assert!(!gui.app.live_motors_enabled);
    for _ in 0..30 {
        gui.app.advance_live_sim(1.0 / 60.0);
    }
    let summary = gui.app.live_sim.as_ref().unwrap().motion_summaries();
    assert!(summary[1].total_rotation_deg < 0.5 && summary[2].total_rotation_deg < 0.5);

    // Turning Motors: On drives the gear train.
    gui.click_text("Motors: Off");
    assert!(gui.app.live_motors_enabled);
    for _ in 0..30 {
        gui.app.advance_live_sim(1.0 / 60.0);
    }
    let driven = gui.app.live_sim.as_ref().unwrap().motion_summaries();
    assert!(driven[1].total_rotation_deg > 20.0 && driven[2].total_rotation_deg > 10.0);
}

#[test]
fn print_mode_auto_orients_parts_onto_print_bed() {
    let mut gui = Gui::new(crate::examples::PIXEL8_PRO_CASE_JS);
    gui.click_text("Print");
    assert_eq!(gui.app.mode, WorkspaceMode::Print);
    assert!(matches!(gui.app.render_options.stage, SceneStage::PrintBed { .. }));
    assert!(gui.app.render_options.overhang_heatmap);
    assert!(!gui.app.render_options.show_payloads);
    let (report, _) = gui.app.print_report.as_ref().expect("auto printability report");
    assert!(report.fits_bed);
    assert!(
        report.parts.iter().all(|p| p.overhang_percent < 2.0),
        "expected flat auto-oriented parts with minimal overhang, got {:?}",
        report.parts
    );
}

#[test]
fn toolbar_controls_stay_inside_the_window() {
    let mut gui = Gui::new(PLATE_JS);
    let shapes = gui.shapes();
    let viewport = shapes.iter().find_map(|shape| match shape {
        Shape::Callback(scene) => Some(scene.rect),
        _ => None,
    });
    let toolbar_bottom = viewport.unwrap().top();
    let rects = shapes.iter().map(Shape::visual_bounding_rect);
    let toolbar: Vec<_> = rects
        .filter(|rect| rect.is_positive() && rect.bottom() < toolbar_bottom)
        .collect();
    assert!(toolbar.len() >= 10, "{toolbar:?}");
    for rect in toolbar {
        assert!(rect.right() <= 1440.0, "{rect:?}");
    }
}
