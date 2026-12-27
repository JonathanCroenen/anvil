//! Physics tests that run with their own parameters.

use super::*;

/// A block that is raised to the height of the test, which pushes it at its top.
const RAISED_JS: &str = r#"
    const h = param("h", 20, { min: 10, max: 100 });
    assembly("raised")
      .part("block", box(20, 20, h))
      .test("tall", {
        duration_s: 0.1,
        pushes: [{ target: "block", dir: [0, 1, 0], force_n: h, start_s: 0.0, duration_s: 0.05 }],
        params: { h: 80 },
      })
      .test("plain", {
        duration_s: 0.1,
        pushes: [{ target: "block", dir: [0, 1, 0], force_n: h, start_s: 0.0, duration_s: 0.05 }],
      });
"#;

const TALL: usize = 0;
const PLAIN: usize = 1;

fn height(assembly: &Assembly) -> f32 {
    assembly.parts[0].stats.size_mm[2]
}

/// The live simulation must move the geometry on screen, which is `h` high.
fn assert_live(gui: &Gui, h: f32) {
    assert_eq!(gui.app.live_error, None);
    assert_eq!(height(gui.app.display_assembly()), h);
    assert_eq!(gui.app.current_sim_test().pushes[0].force_n, h);
    assert_eq!(gui.app.pose_source, PoseSource::LiveSim);
    assert!(gui.app.live_sim.is_some());
}

fn assert_design(gui: &Gui, h: f32) {
    assert_eq!(height(&gui.app.assembly), h);
    gui.assert_consistent();
}

#[test]
fn live_physics_stages_the_selected_test_only() {
    let mut gui = Gui::new(RAISED_JS);
    gui.click_text("Physics");
    assert_eq!(gui.app.selected_test_idx, PLAIN);
    assert_live(&gui, 20.0);

    gui.app.select_test(TALL);
    assert_live(&gui, 80.0);
    assert_eq!(gui.app.design_gen, 0);
    assert!(gui.app.params.is_empty() && !gui.app.history.can_undo());
    assert_design(&gui, 20.0);

    gui.app.reset_live_sim();
    assert_live(&gui, 80.0);
    gui.app.set_sim_gravity(false);
    assert_live(&gui, 80.0);

    // Leaving the mode ends the staging, and entering it stages the test again.
    gui.click_text("CAD");
    assert!(gui.app.staged_assembly.is_none() && gui.app.live_sim.is_none());
    assert_eq!(height(gui.app.display_assembly()), 20.0);
    gui.click_text("Physics");
    assert_live(&gui, 80.0);

    gui.app.select_test(PLAIN);
    assert!(gui.app.staged_assembly.is_none());
    assert_live(&gui, 20.0);
}

#[test]
fn design_edits_restage_live_physics() {
    let mut gui = Gui::new(RAISED_JS);
    gui.click_text("Physics");
    gui.app.select_test(TALL);
    gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 30.0));
    assert_live(&gui, 80.0);
    assert_design(&gui, 30.0);
    gui.mcp_script(&RAISED_JS.replace("box(20, 20, h)", "box(25, 20, h)"));
    gui.frame();
    assert_eq!(gui.app.display_assembly().parts[0].stats.size_mm[0], 25.0);
    assert_live(&gui, 80.0);
    assert_design(&gui, 20.0);

    gui.app.select_test(PLAIN);
    gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 30.0));
    assert_live(&gui, 30.0);
}

#[test]
fn results_play_on_the_geometry_that_was_simulated() {
    let mut gui = Gui::new(RAISED_JS);
    let ctx = gui.ctx.clone();
    gui.click_text("Physics");
    gui.app.select_test(TALL);
    gui.app.start_background_sim_test(&ctx);
    gui.wait_for_sim();
    assert_eq!(gui.app.sim_result.as_ref().unwrap().test_name, "tall");
    assert_eq!(gui.app.pose_source, PoseSource::Keyframe);
    assert_eq!(height(gui.app.display_assembly()), 80.0);
    assert_design(&gui, 20.0);

    // The result outlasts the selection of another test, and is still shown at its own height.
    gui.app.select_test(PLAIN);
    assert_live(&gui, 20.0);
    gui.app.select_keyframe(1);
    assert_eq!(gui.app.pose_source, PoseSource::Keyframe);
    assert_eq!(height(gui.app.display_assembly()), 80.0);
    gui.app.play_live_sim();
    assert_live(&gui, 20.0);

    // A run that ends in another mode does not change what that mode shows.
    gui.app.select_test(TALL);
    gui.app.start_background_sim_test(&ctx);
    gui.click_text("CAD");
    gui.wait_for_sim();
    assert_eq!(gui.app.pose_source, PoseSource::Design);
    assert!(gui.app.staged_assembly.is_none());
    assert_design(&gui, 20.0);
}

#[test]
fn physics_test_that_cannot_be_staged_is_explained() {
    let script = RAISED_JS.replace(
        "assembly(",
        "if (h > 50) throw new Error(\"too tall\");\n    assembly(",
    );
    let mut gui = Gui::new(&script);
    let ctx = gui.ctx.clone();
    gui.click_text("Physics");
    gui.app.select_test(TALL);
    let error = gui.app.live_error.clone().unwrap();
    assert!(error.contains("too tall"), "{error}");
    gui.app.start_background_sim_test(&ctx);
    assert!(gui.app.sim_run.is_none());
    let (status, is_error) = gui.app.active_status().unwrap();
    assert!(is_error && status.contains("too tall"), "{status}");
    assert_eq!(gui.app.eval_error, None);
    assert_design(&gui, 20.0);
}
