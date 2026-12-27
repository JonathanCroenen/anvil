//! Curated Physics scenes, anchoring parts in space, and verification tests next to them.

use super::grab::{hold, on_screen, start_drag};
use super::*;

const MOTORIZED: &str = "Motorized Kinematics";
const HAND_CRANK: &str = "Hand Crank (Full Contact)";

/// A lever on a base, in scenes and a test that each raise the base to their own height.
const LEVER_JS: &str = r#"
    const h = param("h", 20, { min: 10, max: 100 });
    assembly("lever")
      .part("base", box(40, 40, h))
      .part("lever", box(80, 10, 5).translate(-20, 15, h + 1))
      .joint({
        name: "pivot", kind: "revolute", parent: "base", child: "lever",
        anchor: [20, 20, h + 3], axis: [0, 0, 1], motor_velocity: 3, motor_max_force: 1,
      })
      .scene("Free", { gravity: false, ground_plane: false })
      .scene("Raised", {
        gravity: false, ground_plane: false, motors: true, params: { h: 60 },
        view: { eye: [300, 0, h], target: [0, 0, h] },
      })
      .scene("Held", { gravity: false, ground_plane: false, fixed_parts: ["base"] })
      .test("tall", { duration_s: 0.1, params: { h: 80 } });
"#;

fn height(assembly: &Assembly) -> f32 {
    assembly.part_by_name("base").unwrap().stats.size_mm[2]
}

fn assert_design_untouched(gui: &Gui) {
    assert!(gui.app.params.is_empty() && !gui.app.history.can_undo());
    assert_eq!(gui.app.design_gen, 0);
    assert_eq!(lock_state(&gui.app.shared).assembly_rev, 0);
    gui.assert_consistent();
}

fn assert_live(gui: &Gui) {
    assert_eq!(gui.app.live_error, None);
    assert_eq!(gui.app.pose_source, PoseSource::LiveSim);
    assert!(gui.app.live_sim.is_some() && gui.app.live_playing);
}

pub(super) fn right_click(gui: &mut Gui, pos: Pos2) {
    gui.move_to(pos);
    for pressed in [true, false] {
        gui.frame_with(vec![egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Secondary,
            pressed,
            modifiers: egui::Modifiers::default(),
        }]);
    }
}

fn motion(gui: &Gui, part: &str) -> PartMotionSummary {
    let summaries = gui.app.live_sim.as_ref().unwrap().motion_summaries();
    summaries.into_iter().find(|s| s.name == part).unwrap()
}

/// Opens the lever in `scene`.
fn lever_in(scene: usize) -> Gui {
    let mut gui = Gui::new(LEVER_JS);
    gui.click_text("Physics");
    gui.app.select_physics_scene(scene);
    gui.shapes();
    gui
}

const ON_LEVER: Vec3 = Vec3::new(55.0, 20.0, 26.0);
const ON_BASE: Vec3 = Vec3::new(35.0, 5.0, 20.0);

#[test]
fn scene_pills_switch_motors_and_contacts_of_the_gears() {
    let mut gui = Gui::new(MESHING_GEARS_JS);
    gui.click_text("Physics");
    assert_live(&gui);
    assert_eq!(gui.app.contact_mode(), ContactMode::KinematicCoupled);
    assert!(gui.app.live_motors_enabled);
    assert_eq!(gui.app.live_session, LiveSession::Test);
    assert!(gui.shows_text("Kinematic · Motors on"));
    assert!(gui.shows_text("Watch the 16:24 gear train"));
    // Verification lives in the drawer, which is closed.
    assert!(!gui.shows_text("Test") && !gui.shows_text("gear_drive_test"));
    hold(&mut gui, 30);
    assert!(motion(&gui, "gear_driven").total_rotation_deg > 10.0);

    gui.app.set_sim_dt(1.0 / 960.0);
    gui.click_text(HAND_CRANK);
    assert_live(&gui);
    assert_eq!(gui.app.selected_scene_idx, 1);
    assert_eq!(gui.app.current_sim_test().contact_mode, ContactMode::FullContact);
    assert!(!gui.app.live_motors_enabled);
    assert_eq!(gui.app.live_session, LiveSession::Poke);
    assert_eq!(gui.app.sim_dt_override, None);
    assert_eq!(gui.app.active_view_label, "top");
    assert!(gui.shows_text("Full Contact · Motors off"));
    hold(&mut gui, 30);
    assert!(motion(&gui, "gear_driven").total_rotation_deg < 0.5);

    // Entering the mode again brings back the motors that the scene declares.
    gui.click_text("Motors: Off");
    hold(&mut gui, 30);
    assert!(motion(&gui, "gear_drive").total_rotation_deg > 10.0);
    gui.click_text("CAD");
    gui.click_text("Physics");
    assert_eq!(gui.app.selected_scene_idx, 1);
    assert!(!gui.app.live_motors_enabled);

    gui.click_text(MOTORIZED);
    assert!(gui.app.live_motors_enabled);
    assert_eq!(gui.app.contact_mode(), ContactMode::KinematicCoupled);
    assert_design_untouched(&gui);

    gui.mcp_script(LEVER_JS);
    gui.frame();
    assert_eq!(gui.app.selected_scene_idx, 0);
    assert!(!gui.app.live_motors_enabled);
    assert_live(&gui);
}

#[test]
fn scenes_stage_their_params_and_view_only_in_physics() {
    let mut gui = Gui::new(LEVER_JS);
    gui.click_text("Physics");
    assert!(gui.app.staged_assembly.is_none());

    gui.click_text("Raised");
    assert_live(&gui);
    assert_eq!(height(gui.app.display_assembly()), 60.0);
    assert!(gui.app.live_motors_enabled);
    // The view follows the staged geometry.
    gui.app.camera_transition.as_mut().unwrap().step(&mut gui.app.camera, 10.0);
    assert!(near(gui.app.camera.target.to_array(), [0.0, 0.0, 60.0]));
    assert_design_untouched(&gui);

    gui.click_text("CAD");
    assert!(gui.app.staged_assembly.is_none() && gui.app.live_sim.is_none());
    gui.click_text("Physics");
    assert_eq!(height(gui.app.display_assembly()), 60.0);
    assert_live(&gui);

    // An edit restages the scene with the motors as the user left them, unless the script changes
    // what the scene declares.
    gui.app.set_live_motors_enabled(false);
    gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 30.0));
    assert_eq!(height(&gui.app.assembly), 30.0);
    assert_eq!(height(gui.app.display_assembly()), 60.0);
    assert!(!gui.app.live_motors_enabled);
    gui.app.select_physics_scene(0);
    gui.mcp_script(&LEVER_JS.replace("\"Free\", {", "\"Free\", { motors: true,"));
    gui.frame();
    assert!(gui.app.live_motors_enabled);
    assert_live(&gui);
}

#[test]
fn scene_that_cannot_be_staged_is_explained() {
    let script = LEVER_JS.replace("assembly(\"", "if (h > 50) throw new Error(\"too tall\");\nassembly(\"");
    let mut gui = Gui::new(&script);
    gui.click_text("Physics");
    gui.click_text("Raised");
    let (status, is_error) = gui.app.active_status().unwrap();
    assert!(is_error && status.contains("too tall"), "{status}");
    assert!(gui.app.live_sim.is_none() && gui.app.staged_assembly.is_none());

    gui.click_text("Free");
    assert_live(&gui);
    let ctx = gui.ctx.clone();
    gui.app.start_background_sim_test(&ctx);
    assert!(gui.app.sim_run.is_none());
    assert!(gui.app.active_status().unwrap().0.contains("too tall"));
    assert_live(&gui);
    assert_design_untouched(&gui);
}

#[test]
fn anchored_part_stays_while_connected_parts_move() {
    let mut gui = lever_in(0);
    let base = on_screen(&mut gui, "base", ON_BASE);
    right_click(&mut gui, base);
    assert!(!gui.shows_text("Release"));
    gui.click_text("Anchor in Space");
    assert!(gui.app.context_menu.is_none() && gui.app.is_anchored("base"));
    assert_live(&gui);
    assert_eq!(gui.text_color("1 anchored"), crate::theme::AMBER);

    // Neither tool moves it.
    start_drag(&mut gui, base, egui::vec2(0.0, -60.0));
    assert!(gui.app.active_grab.is_none());
    let (status, is_error) = gui.app.active_status().unwrap();
    assert!(!is_error && status.contains("right-click to release"), "{status}");
    gui.button(base, false);
    gui.app.active_tool = ViewportTool::Poke;
    gui.click(ON_BASE + Vec3::Z * 500.0, -Vec3::Z);
    assert_eq!(gui.app.active_poke, None);
    gui.app.active_tool = ViewportTool::Grab;

    let lever = on_screen(&mut gui, "lever", ON_LEVER);
    start_drag(&mut gui, lever, egui::vec2(200.0, 0.0));
    assert_eq!(gui.app.active_grab.as_ref().unwrap().part, "lever");
    hold(&mut gui, 60);
    assert!(motion(&gui, "lever").total_rotation_deg.abs() > 10.0);
    assert!(motion(&gui, "base").max_displacement_mm < 0.01);
    gui.button(lever, false);
    assert!(gui.app.is_anchored("base"));

    let base = on_screen(&mut gui, "base", ON_BASE);
    right_click(&mut gui, base);
    gui.click_text("Release Anchor");
    assert_eq!(gui.app.anchored_part_count(), 0);
    assert!(!gui.shows_text("anchored"));
    start_drag(&mut gui, base, egui::vec2(0.0, -60.0));
    hold(&mut gui, 60);
    assert!(motion(&gui, "base").max_displacement_mm > 1.0);
}

#[test]
fn all_anchors_are_released_at_once() {
    let mut gui = lever_in(0);
    for release in ["2 anchored", "Release All Anchors", "Reset"] {
        for part in ["base", "lever"] {
            gui.app.toggle_live_pin(part);
        }
        assert!(gui.shows_text("2 anchored"));
        if release == "Release All Anchors" {
            // Nothing is under the pointer here.
            right_click(&mut gui, Pos2::new(60.0, 450.0));
            assert_eq!(gui.app.context_menu.as_ref().unwrap().part, None);
        }
        gui.click_text(release);
        assert_eq!(gui.app.anchored_part_count(), 0, "{release}");
        assert!(!gui.app.is_anchored("base"));
    }
}

#[test]
fn an_anchored_gear_blocks_the_gear_that_meshes_with_it() {
    let mut gui = Gui::new(MESHING_GEARS_JS);
    gui.click_text("Physics");
    gui.click_text(HAND_CRANK);
    gui.app.toggle_live_pin("gear_drive");

    // The wide dock does not cover the hint in the corner.
    assert!(gui.app.explain_anchor("gear_drive"));
    let texts = gui.texts();
    let y_of = |part: &str| texts.iter().find(|(text, ..)| text.contains(part)).unwrap().2.y;
    assert!(y_of("right-click to release") < y_of("Impulse") - 20.0);

    let sim = gui.app.live_sim.as_mut().unwrap();
    for _ in 0..60 {
        assert!(sim.apply_spring_drag("gear_driven", [50.0, 0.0, 9.0], [50.0, 60.0, 9.0], 140.0, 1.0));
        sim.step(1.0 / 60.0);
    }
    assert!(motion(&gui, "gear_drive").total_rotation_deg < 0.1);
    assert!(motion(&gui, "gear_driven").total_rotation_deg < 5.0);
}

#[test]
fn parts_that_the_script_fixes_cannot_be_anchored() {
    let mut gui = lever_in(2);
    let base = on_screen(&mut gui, "base", ON_BASE);
    right_click(&mut gui, base);
    assert!(gui.app.context_menu.is_some());
    assert!(!gui.shows_text("Anchor in Space"));
    gui.app.toggle_live_pin("base");
    assert!(gui.app.active_status().unwrap().1);
    assert_eq!(gui.app.anchored_part_count(), 0);

    // Only live physics has anchors.
    gui.click_text("CAD");
    let lever = on_screen(&mut gui, "lever", ON_LEVER);
    right_click(&mut gui, lever);
    assert!(gui.app.context_menu.is_some());
    assert!(!gui.shows_text("Anchor in Space"));
}

#[test]
fn verification_test_runs_from_the_drawer_next_to_the_scenes() {
    let mut gui = Gui::new(LEVER_JS);
    gui.click_text("Physics");
    assert_eq!(gui.app.render_options.stage, SceneStage::StudioGrid);
    for back in ["Free", "Raised", "Reset"] {
        // Settings for live physics do not change what is verified.
        gui.app.set_sim_ground(false);
        gui.app.set_contact_mode(ContactMode::FullContact);
        gui.app.drawer_open = true;
        gui.click_text("Run Verification Test");
        assert!(gui.app.sim_run.is_some());
        gui.wait_for_sim();
        let result = gui.app.sim_result.as_ref().unwrap();
        assert_eq!(result.test_name, "tall");
        assert_eq!(result.contact_mode, ContactMode::Hybrid);
        assert_eq!(gui.app.pose_source, PoseSource::Keyframe);
        assert_eq!(height(gui.app.display_assembly()), 80.0);
        // The test stands on the ground, which the scenes do not have.
        assert!(matches!(
            gui.app.render_options.stage,
            SceneStage::Tabletop { .. }
        ));
        assert!(gui.shows_text("tall") && gui.shows_text("Replay"));
        assert_design_untouched(&gui);

        gui.click_text(back);
        assert_live(&gui);
        assert!(gui.app.sim_result.is_none() && !gui.shows_text("Replay"));
        assert_eq!(gui.app.render_options.stage, SceneStage::StudioGrid);
        let expected = if back == "Free" { 20.0 } else { 60.0 };
        assert_eq!(height(gui.app.display_assembly()), expected);
    }

    // A run that the user turned away from does not interrupt live physics.
    gui.click_text("Run Verification Test");
    gui.app.select_physics_scene(0);
    std::thread::sleep(Duration::from_millis(300));
    gui.frame();
    assert_live(&gui);
    assert!(gui.app.sim_result.is_none());
    assert_design_untouched(&gui);
}
