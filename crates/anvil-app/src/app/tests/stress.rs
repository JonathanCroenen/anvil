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
    let analysis = anvil_sim::analyze_stress(
        &gui.app.assembly,
        &anvil_core::LoadCase {
            part: "block".into(),
            force_n: [0.0, -25.0, 0.0],
            point_mm: None,
            support: SupportMode::Auto,
        },
    )
    .unwrap();
    gui.mcp(BridgeCommand::SetStressResult {
        label: Some("Agent Block Check".into()),
        analysis,
        ghost_parts: vec![],
        hide_parts: vec!["pole".into()],
        expected_design_hash: None,
    });
    gui.frame();
    assert_eq!(gui.app.mode, WorkspaceMode::Stress);
    assert_heatmap_of(&gui, "block");
    assert!(gui.shows_text("Agent Block Check"));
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
