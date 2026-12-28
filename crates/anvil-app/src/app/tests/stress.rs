//! Stress mode: curated load cases, MCP pushes, custom load builder, and smooth heatmap.

use super::*;

const POLE_JS: &str = r#"
    const h = param("h", 80, { min: 10, max: 200 });
    assembly("pole")
      .payload("ball", box(10, 10, 10).translate(40, 0, 0), { mass_g: 50 })
      .part("pole", box(6, 6, h))
      .part("block", box(30, 30, 30).translate(-60, 0, 0))
      .stress("side_bending", {
        part: "pole",
        force_n: [0, -10, 0],
        description: "10 N horizontal bending check",
      });
"#;

fn in_stress(script: &str) -> Gui {
    let mut gui = Gui::new(script);
    gui.click_text("Stress");
    assert_eq!(gui.app.mode, WorkspaceMode::Stress);
    assert_eq!(gui.app.stress_error, None);
    gui
}

fn assert_heatmap_of(gui: &Gui, part: &str) {
    let heatmap = gui.app.render_options.stress_heatmap.as_ref().unwrap();
    assert_eq!(heatmap.keys().collect::<Vec<_>>(), [part]);
    let triangles = gui
        .app
        .assembly
        .part_by_name(part)
        .unwrap()
        .mesh
        .indices
        .len();
    assert_eq!(heatmap[part].len(), triangles);
    assert!(heatmap[part].iter().any(|&severity| severity > 0.0));
    assert!(gui.app.render_options.stress_fields.as_ref().unwrap().contains_key(part));
}

#[test]
fn stress_mode_automatically_prepares_curated_heatmap_and_markers() {
    let mut gui = in_stress(POLE_JS);
    assert_heatmap_of(&gui, "pole");
    assert!(gui.app.stress_overlay().is_some());
    assert!(gui.shows_text("Side Bending"));
    assert!(gui.shows_text("10 N horizontal bending check"));
}

#[test]
fn mcp_agent_stress_push_switches_to_stress_mode_and_shows_agent_case() {
    let mut gui = Gui::new(POLE_JS);
    gui.mcp(BridgeCommand::SetStressResult {
        label: Some("Agent Block Check".into()),
        load: anvil_core::LoadCase {
            part: "block".into(),
            force_n: [0.0, -25.0, 0.0],
            point_mm: None,
            support: SupportMode::MinZ,
            layer_normal: None,
            resolution: Default::default(),
            min_safety_factor: None,
        },
        ghost_parts: vec![],
        hide_parts: vec!["pole".into()],
        expected_design_hash: None,
    });
    gui.frame();
    assert_eq!(gui.app.mode, WorkspaceMode::Stress);
    assert_heatmap_of(&gui, "block");
    assert!(gui.shows_text("Agent Block Check"));
    assert_eq!(gui.app.stress_support, SupportMode::MinZ);
    // Agent-requested hide_parts hides `pole` cleanly while keeping `block` opaque.
    let ops = gui.app.render_options.part_opacity_overrides.as_ref().unwrap();
    assert_eq!(ops["block"], 1.0);
    assert_eq!(ops["pole"], 0.0);
}

#[test]
fn stress_mode_ghosts_and_isolates_surrounding_parts() {
    let mut gui = in_stress(POLE_JS);
    // Default is Ghost so internal stress points inside an assembly remain visible.
    assert_eq!(gui.app.stress_context_style, StressContextStyle::Ghost);
    let ops = gui.app.render_options.part_opacity_overrides.as_ref().unwrap();
    assert_eq!(ops["pole"], 1.0);
    assert!(ops["block"] > 0.0 && ops["block"] < 0.3);

    gui.click_text("Isolate");
    let ops = gui.app.render_options.part_opacity_overrides.as_ref().unwrap();
    assert_eq!(ops["pole"], 1.0);
    assert_eq!(ops["block"], 0.0);

    gui.click_text("Solid");
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
}

#[test]
fn heatmap_can_be_toggled_and_custom_load_errors_are_explained() {
    let mut gui = in_stress(POLE_JS);
    gui.click_text("Heatmap");
    assert!(gui.app.render_options.stress_heatmap.is_none());
    gui.click_text("Heatmap");
    assert_heatmap_of(&gui, "pole");

    gui.app.drawer_open = true;
    gui.app.stress_force_n = [0.0; 3];
    gui.click_text("Analyze Stress");
    assert!(gui.shows_text("other than zero"));
    assert!(gui.app.stress_run.is_none());

    gui.app.stress_force_n = [5.0, 0.0, 0.0];
    gui.click_text("Analyze Stress");
    assert_heatmap_of(&gui, "pole");
}

#[test]
fn legend_runs_from_blue_to_red() {
    let mut gui = in_stress(POLE_JS);
    let shapes = gui.shapes();
    let scale = shapes.iter().find_map(|shape| match shape {
        Shape::Mesh(mesh) if mesh.vertices.len() == 10 => Some(mesh),
        _ => None,
    });
    let scale = scale.expect("the floating stress colorbar is drawn");
    assert!(scale.is_valid() && scale.indices.len() == 24);
    let (first, last) = (scale.vertices[0], scale.vertices[9]);
    assert!(first.pos.x < last.pos.x);
    assert!(first.color.b() > first.color.r() && last.color.r() > last.color.b());
    assert!(gui.shows_text("0%") && gui.shows_text("100% yield"));
}

#[test]
fn agent_stress_results_clear_when_design_changes_and_updating_earlier_label_selects_it() {
    let mut gui = Gui::new(POLE_JS);
    gui.mcp(BridgeCommand::SetStressResult {
        label: Some("Case A".into()),
        load: anvil_core::LoadCase {
            part: "pole".into(),
            force_n: [0.0, -10.0, 0.0],
            point_mm: None,
            support: SupportMode::Auto,
            layer_normal: None,
            resolution: Default::default(),
            min_safety_factor: None,
        },
        ghost_parts: vec![],
        hide_parts: vec![],
        expected_design_hash: None,
    });
    gui.frame();
    gui.mcp(BridgeCommand::SetStressResult {
        label: Some("Case B".into()),
        load: anvil_core::LoadCase {
            part: "block".into(),
            force_n: [0.0, -20.0, 0.0],
            point_mm: None,
            support: SupportMode::Auto,
            layer_normal: None,
            resolution: Default::default(),
            min_safety_factor: None,
        },
        ghost_parts: vec![],
        hide_parts: vec![],
        expected_design_hash: None,
    });
    gui.frame();
    assert_eq!(gui.app.stress_run.as_ref().unwrap().label, "Case B");

    // Re-pushing Case A must select Case A, not stay on Case B.
    gui.mcp(BridgeCommand::SetStressResult {
        label: Some("Case A".into()),
        load: anvil_core::LoadCase {
            part: "pole".into(),
            force_n: [0.0, -15.0, 0.0],
            point_mm: None,
            support: SupportMode::BedContact,
            layer_normal: None,
            resolution: Default::default(),
            min_safety_factor: None,
        },
        ghost_parts: vec![],
        hide_parts: vec![],
        expected_design_hash: None,
    });
    gui.frame();
    assert_eq!(gui.app.stress_run.as_ref().unwrap().label, "Case A");
    assert_eq!(gui.app.stress_support, SupportMode::BedContact);

    // Editing a parameter clears stale agent stress results and recomputes the current design.
    let mut params = anvil_core::ParamOverrides::new();
    params.insert("h".into(), 140.0);
    gui.mcp(BridgeCommand::UpdateParams {
        params,
        expected_script_hash: None,
    });
    gui.frame();
    assert!(gui.app.agent_stress_results.is_empty());
    assert!(!gui.app.stress_run.as_ref().unwrap().from_agent);
}

#[test]
fn cad_settings_and_drawer_survive_param_edits_and_print_notes_pill_opens_drawer() {
    let mut gui = Gui::new(POLE_JS);
    gui.app.render_options.explode_factor = 0.6;
    gui.app.render_options.show_payloads = false;
    gui.app.render_options.show_grid = false;
    let mut params = anvil_core::ParamOverrides::new();
    params.insert("h".into(), 100.0);
    gui.mcp(BridgeCommand::UpdateParams {
        params,
        expected_script_hash: None,
    });
    gui.frame();
    assert!((gui.app.render_options.explode_factor - 0.6).abs() < 1e-4);
    assert!(!gui.app.render_options.show_payloads);
    assert!(!gui.app.render_options.show_grid);

    // Switch to Print mode, turn Auto-Orient off so the tall pole stands upright with a note,
    // and verify clicking the notes pill opens the Print Details drawer.
    gui.click_text("Print");
    assert!(!gui.app.drawer_open);
    gui.click_text("Auto-Orient");
    gui.click_text("1 note");
    assert!(gui.app.drawer_open);

    // Parameter edits must not auto-close the open Print drawer.
    let mut params2 = anvil_core::ParamOverrides::new();
    params2.insert("h".into(), 110.0);
    gui.mcp(BridgeCommand::UpdateParams {
        params: params2,
        expected_script_hash: None,
    });
    gui.frame();
    assert!(gui.app.drawer_open);
}

#[test]
fn part_visibility_and_opacity_work_from_parts_sidebar_and_viewport_context_menu() {
    let mut gui = Gui::new(POLE_JS);
    gui.app.parts_sidebar_open = true;
    gui.frame();

    // Hide & isolate via app controls, verify render_options reflects them and survives param edits.
    gui.app.toggle_part_hidden("block");
    gui.frame();
    assert!(gui.app.render_options.hidden_parts.contains("block"));
    assert!(gui.shows_text("1 hidden"));
    assert!(gui.shows_text("Show All"));

    gui.app.set_part_opacity("pole", 0.35);
    gui.frame();
    let ops = gui.app.render_options.part_opacity_overrides.as_ref().unwrap();
    assert!((ops["pole"] - 0.35).abs() < 1e-4);

    let mut params = anvil_core::ParamOverrides::new();
    params.insert("h".into(), 120.0);
    gui.mcp(BridgeCommand::UpdateParams {
        params,
        expected_script_hash: None,
    });
    gui.frame();
    assert!(gui.app.render_options.hidden_parts.contains("block"));
    assert!(
        (gui.app
            .render_options
            .part_opacity_overrides
            .as_ref()
            .unwrap()["pole"]
            - 0.35)
            .abs()
            < 1e-4
    );

    // Clicking Show All restores hidden parts cleanly.
    gui.click_text("Show All");
    assert!(gui.app.render_options.hidden_parts.is_empty());
    gui.app.parts_sidebar_open = false;

    // Open viewport right-click context menu on a part and hide/fade it.
    gui.app.context_menu = Some(crate::app::ViewportContextMenu {
        pos: egui::pos2(400.0, 300.0),
        part: Some("block".into()),
    });
    gui.frame();
    assert!(gui.shows_text("Hide"));
    assert!(gui.shows_text("Isolate"));
    assert!(gui.shows_text("Highlight"));
    gui.click_text("50%");
    assert!(
        (gui.app
            .render_options
            .part_opacity_overrides
            .as_ref()
            .unwrap()["block"]
            - 0.5)
            .abs()
            < 1e-4
    );
    gui.click_text("Hide");
    assert!(gui.app.render_options.hidden_parts.contains("block"));
    assert!(gui.app.context_menu.is_none());

    // Empty-space right-click context menu offers Unhide <part>.
    gui.app.context_menu = Some(crate::app::ViewportContextMenu {
        pos: egui::pos2(400.0, 300.0),
        part: None,
    });
    gui.frame();
    assert!(gui.shows_text("Unhide block"));
    gui.click_text("Unhide block");
    assert!(!gui.app.render_options.hidden_parts.contains("block"));
}

#[test]
fn follow_toggle_controls_whether_gui_tracks_mcp_views_and_modes() {
    let mut gui = Gui::new(POLE_JS);
    assert!(gui.app.follow_mcp);

    // With Follow ON, SetView applies section plane, hide/opacity, ortho, and mode.
    gui.mcp(BridgeCommand::SetView(anvil_core::ipc::BridgeViewSync {
        mode: Some("cad".into()),
        view: Some(anvil_core::StepCameraView::Preset {
            name: "right".into(),
        }),
        orthographic: Some(true),
        section_enabled: Some(true),
        section_axis: Some("x".into()),
        section_offset: Some(12.5),
        section_flip: Some(false),
        hidden_parts: Some(vec!["block".into()]),
        part_opacity: Some(BTreeMap::from([("pole".into(), 0.4)])),
        ..Default::default()
    }));
    gui.frame();
    assert!(gui.app.camera.orthographic);
    assert!(gui.app.section_enabled);
    assert_eq!(gui.app.section_axis, SectionAxis::X);
    assert!((gui.app.section_offset - 12.5).abs() < 1e-4);
    assert!(gui.app.render_options.hidden_parts.contains("block"));
    assert!(
        (gui.app
            .render_options
            .part_opacity_overrides
            .as_ref()
            .unwrap()["pole"]
            - 0.4)
            .abs()
            < 1e-4
    );

    // Clicking "Follow" turns Follow OFF; subsequent SetView & SetStressResult do not hijack the view.
    gui.click_text("Follow");
    assert!(!gui.app.follow_mcp);
    gui.mcp(BridgeCommand::SetView(anvil_core::ipc::BridgeViewSync {
        mode: Some("print".into()),
        orthographic: Some(false),
        ..Default::default()
    }));
    gui.frame();
    assert_eq!(gui.app.mode, WorkspaceMode::Cad);
    assert!(gui.app.camera.orthographic);

    gui.mcp(BridgeCommand::SetStressResult {
        label: Some("Paused Follow Stress".into()),
        load: anvil_core::LoadCase {
            part: "pole".into(),
            force_n: [0.0, -10.0, 0.0],
            point_mm: None,
            support: SupportMode::Auto,
            layer_normal: None,
            resolution: Default::default(),
            min_safety_factor: None,
        },
        ghost_parts: vec![],
        hide_parts: vec![],
        expected_design_hash: None,
    });
    gui.frame();
    assert_eq!(gui.app.mode, WorkspaceMode::Cad);
    assert_eq!(gui.app.agent_stress_results.len(), 1);
}

#[test]
fn stress_resolution_selector_updates_state_and_reruns_analysis() {
    let mut gui = in_stress(POLE_JS);
    assert_eq!(gui.app.stress_resolution, StressResolution::Standard);
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.resolution,
        StressResolution::Standard
    );

    gui.app.drawer_open = true;
    gui.frame();
    assert!(gui.shows_text("Fast"));
    assert!(gui.shows_text("Standard"));
    assert!(gui.shows_text("Fine"));

    gui.click_text("Fast");
    assert_eq!(gui.app.stress_resolution, StressResolution::Fast);
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.resolution,
        StressResolution::Fast
    );
    assert_heatmap_of(&gui, "pole");

    gui.click_text("Fine");
    assert_eq!(gui.app.stress_resolution, StressResolution::Fine);
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.resolution,
        StressResolution::Fine
    );
    assert_heatmap_of(&gui, "pole");

    // Custom stress runs also respect and re-run on resolution changes.
    gui.app.stress_force_n = [0.0, -20.0, 0.0];
    gui.click_text("Analyze Stress");
    assert!(
        gui.app
            .stress_run
            .as_ref()
            .unwrap()
            .label
            .starts_with("Custom:")
    );
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.resolution,
        StressResolution::Fine
    );

    gui.click_text("Standard");
    assert_eq!(gui.app.stress_resolution, StressResolution::Standard);
    let run = gui.app.stress_run.as_ref().unwrap();
    assert!(run.label.starts_with("Custom:"));
    assert_eq!(run.inputs.resolution, StressResolution::Standard);
    assert_heatmap_of(&gui, "pole");
}

/// A beam with a load at its tip, in the user's own length and extended to 120 mm.
const STAGED_BEAM_JS: &str = r#"
    const len = param("len", 40, { min: 20, max: 200 });
    assembly("staged_beam")
      .part("beam", box(len, 10, 10), { material: "PLA", infill: 1.0 })
      .stress("extended_check", {
        part: "beam",
        force_n: [0, 0, -5],
        support: "min_x",
        point_mm: [len, 5, 5],
        layer_normal: [0, -3, 4],
        params: { len: 120 },
      })
      .stress("plain_check", {
        part: "beam",
        force_n: [0, 0, -5],
        support: "min_x",
        point_mm: [len, 5, 5],
        layer_normal: [0, 3, 4],
      });
"#;

fn length(assembly: &Assembly) -> f32 {
    assembly.parts[0].stats.size_mm[0]
}

fn assert_design_untouched(gui: &Gui, len: f32) {
    assert!((length(&gui.app.assembly) - len).abs() < 1e-3);
    gui.assert_consistent();
}

fn assert_run(gui: &Gui, label: &str, len: f32) {
    assert_eq!(gui.app.stress_error, None);
    let run = gui.app.stress_run.as_ref().unwrap();
    assert_eq!(run.label, label);
    assert!((run.analysis.report.load_point_mm[0] - len).abs() < 1e-2);
    assert!((length(gui.app.display_assembly()) - len).abs() < 1e-3);
    assert_heatmap_of(gui, "beam");
}

fn push_stress(gui: &Gui, label: &str, part: &str) {
    gui.mcp(BridgeCommand::SetStressResult {
        label: Some(label.into()),
        load: anvil_core::LoadCase {
            part: part.into(),
            force_n: [0.0, 0.0, -5.0],
            point_mm: None,
            support: SupportMode::Auto,
            layer_normal: None,
            resolution: Default::default(),
            min_safety_factor: None,
        },
        ghost_parts: vec![],
        hide_parts: vec![],
        expected_design_hash: None,
    });
}

fn mcp_mode(gui: &Gui, mode: &str) {
    gui.mcp(BridgeCommand::SetView(BridgeViewSync {
        mode: Some(mode.into()),
        ..Default::default()
    }));
}

#[test]
fn staged_stress_case_leaves_the_design_undo_and_bridge_alone() {
    let mut gui = Gui::new(STAGED_BEAM_JS);
    let design = Arc::clone(&gui.app.assembly);
    gui.click_text("Stress");
    assert_run(&gui, "Extended Check", 120.0);
    let long = gui.app.stress_run.as_ref().unwrap().analysis.report.max_stress_mpa;

    assert!(Arc::ptr_eq(&gui.app.assembly, &design));
    assert!(gui.app.params.is_empty());
    assert_eq!(gui.app.design_gen, 0);
    assert!(!gui.app.history.can_undo());
    assert_eq!(lock_state(&gui.app.shared).assembly_rev, 0);
    assert_design_untouched(&gui, 40.0);

    // The viewport shows and picks the staged beam, 80 mm from the end of the real one.
    let hit = pick_visible_surface(
        gui.app.display_assembly(),
        &gui.app.render_options,
        Vec3::new(110.0, 5.0, 50.0),
        -Vec3::Z,
    );
    assert_eq!(hit.unwrap().part_name, "beam");

    // A case without params runs on the user's own geometry.
    gui.app.select_curated_stress(1);
    assert!(gui.app.staged_assembly.is_none());
    assert_run(&gui, "Plain Check", 40.0);
    let short = gui.app.stress_run.as_ref().unwrap().analysis.report.max_stress_mpa;
    assert!((long / short - 3.0).abs() < 0.25, "{long} / {short}");

    // Other modes show the design, and coming back brings the staged pose with its heatmap.
    gui.app.select_curated_stress(0);
    gui.click_text("CAD");
    assert!(gui.app.staged_assembly.is_none());
    assert!(Arc::ptr_eq(gui.app.display_assembly(), &design));
    gui.click_text("Stress");
    assert_run(&gui, "Extended Check", 120.0);
    assert_design_untouched(&gui, 40.0);
}

#[test]
fn staged_stress_case_follows_edits_of_the_design() {
    let mut gui = in_stress(STAGED_BEAM_JS);
    let wider = STAGED_BEAM_JS.replace("box(len, 10, 10)", "box(len, 20, 10)");
    for script in [&wider, STAGED_BEAM_JS] {
        gui.mcp_script(script);
        gui.frame();
        assert_run(&gui, "Extended Check", 120.0);
        let shown = gui.app.display_assembly().parts[0].stats.size_mm;
        assert_eq!(shown[1], gui.app.assembly.parts[0].stats.size_mm[1]);
        assert_design_untouched(&gui, 40.0);
    }

    // The case keeps its own length while the user's length changes underneath, also with undo.
    gui.mcp_params(&[("len", 60.0)]);
    gui.frame();
    assert_run(&gui, "Extended Check", 120.0);
    assert_eq!(gui.app.params, overrides(&[("len", 60.0)]));
    assert_design_untouched(&gui, 60.0);
    gui.app.select_curated_stress(1);
    assert_run(&gui, "Plain Check", 60.0);
    gui.app.undo();
    assert_run(&gui, "Plain Check", 40.0);
    assert_design_untouched(&gui, 40.0);

    // A design that already has the length of the case needs no staging.
    gui.mcp_params(&[("len", 120.0)]);
    gui.frame();
    gui.app.select_curated_stress(0);
    assert!(gui.app.staged_assembly.is_none());
    assert_run(&gui, "Extended Check", 120.0);
}

#[test]
fn stress_case_that_cannot_be_staged_is_explained_on_the_unchanged_design() {
    let script = STAGED_BEAM_JS.replace(
        "assembly(",
        "if (len > 100) throw new Error(\"too long\");\n    assembly(",
    );
    let mut gui = Gui::new(&script);
    gui.click_text("Stress");
    let error = gui.app.stress_error.clone().unwrap();
    assert!(error.contains("too long"), "{error}");
    assert!(gui.app.stress_run.is_none() && gui.app.staged_assembly.is_none());
    assert_eq!(gui.app.eval_error, None);
    assert_design_untouched(&gui, 40.0);
}

#[test]
fn agent_stress_push_survives_a_mode_switch_and_a_staged_first_case() {
    // The GUI may draw a frame between the last two commands, or see them at once.
    for frame_between in [true, false] {
        let plain = STAGED_BEAM_JS.replace("params: { len: 120 },", "");
        let mut gui = Gui::new(&plain);
        push_stress(&gui, "a", "beam");
        gui.frame();
        push_stress(&gui, "b", "beam");
        gui.frame();
        assert_eq!(gui.app.stress_run.as_ref().unwrap().label, "b");
        mcp_mode(&gui, "cad");
        gui.frame();
        assert_eq!(gui.app.mode, WorkspaceMode::Cad);

        gui.mcp_script(STAGED_BEAM_JS);
        if frame_between {
            gui.frame();
        }
        push_stress(&gui, "c", "beam");
        gui.frame();

        let labels: Vec<_> = gui.app.agent_stress_results.iter().map(|e| &e.label).collect();
        assert_eq!(labels, ["c"]);
        assert_eq!(lock_state(&gui.app.shared).stress_results.len(), 1);
        assert!(gui.app.params.is_empty());
        assert_design_untouched(&gui, 40.0);
        assert!(gui.app.staged_assembly.is_none());
        assert_eq!(gui.app.mode, WorkspaceMode::Stress);
        let run = gui.app.stress_run.as_ref().unwrap();
        assert!(run.from_agent && run.label == "c");
        assert!(gui.shows_text("★ c"));

        // The staged script case can be shown next to it without losing it.
        gui.app.select_curated_stress(1);
        assert_run(&gui, "Extended Check", 120.0);
        assert_eq!(gui.app.agent_stress_results.len(), 1);
    }
}

#[test]
fn unfollowed_agent_push_keeps_the_script_case_selected() {
    let mut gui = in_stress(STAGED_BEAM_JS);
    gui.app.follow_mcp = false;
    push_stress(&gui, "a", "beam");
    gui.frame();
    assert_run(&gui, "Extended Check", 120.0);
    let layer_normal = gui.app.stress_run.as_ref().unwrap().inputs.layer_normal;
    gui.app.set_stress_resolution(StressResolution::Fast);
    assert_run(&gui, "Extended Check", 120.0);
    let inputs = &gui.app.stress_run.as_ref().unwrap().inputs;
    assert_eq!(inputs.layer_normal, layer_normal);
    assert_eq!(inputs.resolution, StressResolution::Fast);
}

#[test]
fn curated_runs_and_custom_runs_share_visible_layer_normal_until_cleared() {
    let mut gui = in_stress(STAGED_BEAM_JS);
    let inputs = |gui: &Gui| gui.app.stress_run.as_ref().unwrap().inputs.clone();
    for (idx, y) in [(0, -0.6), (1, 0.6)] {
        gui.app.set_stress_resolution(StressResolution::Standard);
        gui.app.select_curated_stress(idx);
        for resolution in [StressResolution::Fast, StressResolution::Fine] {
            gui.app.set_stress_resolution(resolution);
            let inputs = inputs(&gui);
            assert_eq!(inputs.resolution, resolution);
            let normal = Vec3::from(inputs.layer_normal.unwrap());
            assert!(normal.abs_diff_eq(Vec3::new(0.0, y, 0.8), 1e-5), "{normal}");
        }
    }

    // Custom load inherits the visible `Layer up` override until cleared via Auto or part switch.
    gui.app.select_curated_stress(0);
    gui.app.drawer_open = true;
    gui.frame();
    assert!(gui.shows_text("Layer up"));
    gui.click_text("Analyze Stress");
    for resolution in [StressResolution::Fine, StressResolution::Fast] {
        gui.app.set_stress_resolution(resolution);
        assert_eq!(inputs(&gui).resolution, resolution);
        let normal = Vec3::from(inputs(&gui).layer_normal.unwrap());
        assert!(normal.abs_diff_eq(Vec3::new(0.0, -0.6, 0.8), 1e-5), "{normal}");
        assert_run(&gui, "Custom: beam (5.0 N)", 120.0);
    }

    // Clicking the Auto button on the Layer up row clears Layer up back to print_up (+Z default).
    let texts = gui.texts();
    let layer_y = texts
        .iter()
        .find(|(text, ..)| text == "Layer up")
        .unwrap()
        .2
        .y;
    let layer_auto = texts
        .iter()
        .filter(|(text, ..)| text == "Auto")
        .min_by(|a, b| (a.2.y - layer_y).abs().total_cmp(&(b.2.y - layer_y).abs()))
        .unwrap()
        .2;
    gui.click_at(layer_auto);
    assert_eq!(gui.app.stress_layer_normal, None);
    gui.click_text("Analyze Stress");
    assert_eq!(inputs(&gui).layer_normal, None);
    let report = &gui.app.stress_run.as_ref().unwrap().analysis.report;
    assert_eq!(report.layer_normal, [0.0, 0.0, 1.0]);
    assert_run(&gui, "Custom: beam (5.0 N)", 120.0);

    // Incoming agent stress results preserve a custom run when Follow is off.
    gui.app.follow_mcp = false;
    push_stress(&gui, "agent_check", "beam");
    gui.frame();
    assert!(gui.app.stress_is_custom);
    assert_run(&gui, "Custom: beam (5.0 N)", 120.0);

    // It is still shown on that geometry after a visit to another mode.
    gui.click_text("CAD");
    gui.click_text("Stress");
    assert_run(&gui, "Custom: beam (5.0 N)", 120.0);
    assert_design_untouched(&gui, 40.0);
}

#[test]
fn stress_mode_without_cases_does_not_invent_load_and_preserves_custom_and_resolution() {
    let bare_script = r#"
const h = param("h", 60, { min: 20, max: 120 });
assembly("bare").part("post", box(10, 10, h));
"#;
    let mut gui = in_stress(bare_script);
    assert!(gui.app.curated_stress_items().is_empty());
    assert!(gui.app.stress_run.is_none());
    assert!(gui.app.render_options.stress_heatmap.is_none());
    assert!(gui.app.drawer_open);
    gui.frame();
    assert!(gui.shows_text("No prepared .stress() cases"));

    // A custom load persists and recomputes across parameter edits.
    gui.app.stress_force_n = [0.0, -15.0, 0.0];
    gui.click_text("Analyze Stress");
    assert!(gui.app.stress_is_custom);
    let peak_short = gui.app.stress_run.as_ref().unwrap().analysis.report.max_stress_mpa;
    gui.mcp_params(&[("h", 110.0)]);
    gui.frame();
    assert!(gui.app.stress_is_custom);
    let run = gui.app.stress_run.as_ref().unwrap();
    assert!(run.label.starts_with("Custom: post (15.0 N)"));
    assert!(run.analysis.report.max_stress_mpa > peak_short);

    // Curated case declared resolution is respected on selection.
    let res_script = r#"
assembly("res")
  .part("bar", box(50, 10, 10))
  .stress("coarse", { part: "bar", force_n: [0, 0, -5], resolution: "fast" })
  .stress("detailed", { part: "bar", force_n: [0, 0, -5], resolution: "fine" });
"#;
    let mut gui = in_stress(res_script);
    assert_eq!(gui.app.stress_resolution, StressResolution::Fast);
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.resolution,
        StressResolution::Fast
    );
    gui.app.select_curated_stress(1);
    assert_eq!(gui.app.stress_resolution, StressResolution::Fine);
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.resolution,
        StressResolution::Fine
    );
}

#[test]
fn stress_mode_shows_unreliable_badge_and_preserves_custom_min_sf() {
    let portal_script = r#"
const left = box(6, 10, 60);
const right = box(6, 10, 60).translate(34, 0, 0);
const top = box(40, 10, 6).translate(0, 0, 60);
assembly("portal")
  .part("frame", left.union(right).union(top))
  .stress("portal_push", {
    part: "frame",
    force_n: [0, -2, 0],
    support: "min_z",
    min_safety_factor: 4.0,
  });
"#;
    let mut gui = in_stress(portal_script);
    assert_eq!(gui.app.stress_min_safety_factor, Some(4.0));
    gui.app.drawer_open = true;
    gui.frame();
    assert!(gui.shows_text("UNRELIABLE"));
    assert!(gui.shows_text("Min SF"));

    // Custom analysis preserves Min SF until Default clears it.
    gui.click_text("Analyze Stress");
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.min_safety_factor,
        Some(4.0)
    );
    gui.click_text("Default");
    assert_eq!(gui.app.stress_min_safety_factor, None);
    gui.click_text("Analyze Stress");
    assert_eq!(
        gui.app.stress_run.as_ref().unwrap().inputs.min_safety_factor,
        None
    );
}
