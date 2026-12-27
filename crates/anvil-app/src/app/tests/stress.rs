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
fn part_visibility_and_opacity_work_from_parts_tab_and_viewport_context_menu() {
    let mut gui = Gui::new(POLE_JS);
    gui.app.cad_drawer_tab = CadDrawerTab::Parts;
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

#[test]
fn curated_stress_preserves_layer_normal_across_resolutions_and_stages_params_cleanly() {
    let script = r#"
        const len = param("len", 40, { min: 20, max: 200 });
        assembly("staged_beam")
          .part("beam", box(len, 10, 10), { material: "PLA", infill: 1.0 })
          .stress("folded_check", {
            part: "beam",
            force_n: [0, 0, -5],
            support: "min_x",
            point_mm: [len, 5, 5],
            layer_normal: [0, 3, 4],
            params: { len: 40 },
          })
          .stress("extended_check", {
            part: "beam",
            force_n: [0, 0, -5],
            support: "min_x",
            point_mm: [len, 5, 5],
            layer_normal: [0, -3, 4],
            params: { len: 120 },
          });
    "#;
    let mut gui = in_stress(script);
    let gen_after_first = gui.app.design_gen;
    let run0 = gui.app.stress_run.as_ref().unwrap();
    assert_eq!(run0.label, "Folded Check");
    let ln0 = run0.inputs.layer_normal.expect("layer_normal preserved");
    assert!((ln0[1] - 0.6).abs() < 1e-5 && (ln0[2] - 0.8).abs() < 1e-5);
    assert!((run0.analysis.report.load_point_mm[0] - 40.0).abs() < 1e-2);
    let stress_short = run0.analysis.report.max_stress_mpa;

    // Changing resolution must preserve `layer_normal` without dropping it.
    gui.app.set_stress_resolution(StressResolution::Fast);
    let run_fast = gui.app.stress_run.as_ref().unwrap();
    assert_eq!(run_fast.inputs.resolution, StressResolution::Fast);
    assert_eq!(run_fast.inputs.layer_normal, Some(ln0));

    // Selecting the second curated stress case merges `params: { len: 120 }`, re-evaluates once
    // without recursion, syncs the bridge, and analyzes the newly staged 120 mm beam.
    gui.app.select_curated_stress(1);
    assert_eq!(gui.app.design_gen, gen_after_first + 1);
    assert_eq!(gui.app.params.get("len"), Some(&120.0));
    assert!((gui.app.assembly.parts[0].stats.size_mm[0] - 120.0).abs() < 1e-3);
    gui.assert_consistent();

    let run1 = gui.app.stress_run.as_ref().unwrap();
    assert_eq!(run1.label, "Extended Check");
    assert_eq!(run1.inputs.design_gen, gui.app.design_gen);
    let ln1 = run1.inputs.layer_normal.expect("extended layer_normal");
    assert!((ln1[1] + 0.6).abs() < 1e-5 && (ln1[2] - 0.8).abs() < 1e-5);
    assert!((run1.analysis.report.load_point_mm[0] - 120.0).abs() < 1e-2);
    assert!(
        (run1.analysis.report.max_stress_mpa / stress_short - 3.0).abs() < 0.25,
        "staged 3x longer beam should have ~3x bending stress"
    );

    // Changing resolution on the staged case keeps both the staged pose and its `layer_normal`.
    gui.app.set_stress_resolution(StressResolution::Fine);
    let run1_fine = gui.app.stress_run.as_ref().unwrap();
    assert_eq!(run1_fine.inputs.resolution, StressResolution::Fine);
    assert_eq!(run1_fine.inputs.layer_normal, Some(ln1));
    assert_eq!(gui.app.design_gen, gen_after_first + 1);
    assert_heatmap_of(&gui, "beam");

    // Switching back to case 0 re-stages `len = 40` cleanly in a single evaluation.
    gui.app.select_curated_stress(0);
    assert_eq!(gui.app.design_gen, gen_after_first + 2);
    assert_eq!(gui.app.params.get("len"), Some(&40.0));
    assert_eq!(gui.app.stress_run.as_ref().unwrap().inputs.layer_normal, Some(ln0));
    gui.assert_consistent();
}
