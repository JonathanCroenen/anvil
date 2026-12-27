//! Assembly mode step-by-step animation, opacities, and BOM drawer.

use super::*;

const SHELF_JS: &str = r#"
    const w = param("w", 60, { min: 40, max: 100 });
    assembly("shelf")
      .part("base", box(w, 40, 5), { fixed: true, infill: 0.2 })
      .part("post", box(5, 5, 40).translate(0, 0, 5))
      .part("left", box(20, 5, 5).translate(10, 0, 5))
      .part("right", box(20, 5, 5).translate(35, 0, 5))
      .payload("book", box(10, 10, 30).translate(20, 20, 5), { mass_g: 200 })
      .bom("M3x12 bolt", 4, { spec: "ISO 4762", notes: "stainless" })
      .step("Lay the base", { parts: ["base"], instruction: "Put it on the desk.", slide_dir: [0, 0, 1] })
      .step("Bolt the post", {
        parts: ["post"], instruction: "Tighten it.", hardware: ["2x M3x12 bolt"], slide_dir: [0, 0, 1]
      })
      .step("Add the arms", { parts: ["left", "right"], instruction: "Push them in." });
"#;

fn in_assembly(script: &str) -> Gui {
    let mut gui = Gui::new(script);
    gui.click_text("Assembly");
    gui
}

fn opacities(gui: &Gui) -> Vec<(&str, f32)> {
    let overrides = gui.app.render_options.part_opacity_overrides.as_ref();
    let overrides = overrides.expect("assembly mode opacities active");
    overrides.iter().map(|(k, &v)| (k.as_str(), v)).collect()
}

fn highlight(gui: &Gui) -> Option<&str> {
    gui.app.render_options.highlight_part.as_deref()
}

#[test]
fn assembly_mode_installs_and_animates_parts_step_by_step() {
    let mut gui = in_assembly(SHELF_JS);
    let first = [
        ("base", 1.0),
        ("book", 0.0),
        ("left", 0.0),
        ("post", 0.0),
        ("right", 0.0),
    ];
    let second = [
        ("base", 0.28),
        ("book", 0.0),
        ("left", 0.0),
        ("post", 1.0),
        ("right", 0.0),
    ];
    let third = [
        ("base", 0.28),
        ("book", 0.0),
        ("left", 1.0),
        ("post", 0.28),
        ("right", 1.0),
    ];
    assert!(gui.shows_text("STEP 1 / 3") && gui.shows_text("Lay the base"));
    assert_eq!(opacities(&gui), first);
    assert_eq!(highlight(&gui), Some("base"));

    // Mid-animation: the sliding part is displaced along slide_dir and has an insertion guide.
    gui.app.select_build_step(1);
    assert!(gui.app.assembly_anim_t < 0.01);
    let displaced_z = gui.app.render_options.pose_overrides.as_ref().unwrap()["post"].position[2];
    assert!(displaced_z > 5.0, "post should start above final pose: {displaced_z}");
    assert_eq!(gui.app.assembly_guides.len(), 1);

    // Let slide animation complete cleanly.
    gui.app.assembly_anim_t = 1.0;
    gui.app.sync_build_preview();
    let settled_z = gui.app.render_options.pose_overrides.as_ref().unwrap()["post"].position[2];
    assert!(settled_z.abs() < 1e-4);
    assert!(gui.app.assembly_guides.is_empty());

    assert!(gui.shows_text("STEP 2 / 3") && gui.shows_text("Tighten it."));
    assert!(gui.shows_text("2x M3x12 bolt"));
    assert_eq!(opacities(&gui), second);
    assert_eq!(highlight(&gui), Some("post"));

    gui.click_text("Next ▶");
    assert!(gui.shows_text("STEP 3 / 3"));
    assert_eq!(opacities(&gui), third);
    assert_eq!(highlight(&gui), None, "two parts at once");

    gui.click_text("◀ Prev");
    assert_eq!(opacities(&gui), second);

    // Leaving Assembly mode clears step opacities and restores normal CAD view.
    gui.click_text("CAD");
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
    assert_eq!(highlight(&gui), None);
}

#[test]
fn assembly_mode_handles_designs_without_authored_steps() {
    let mut gui = in_assembly(r#"assembly("a").payload("phone", box(9, 9, 9), { mass_g: 9 });"#);
    assert!(gui.shows_text("No printable parts to assemble."));
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
}

#[test]
fn assembly_drawer_lists_printed_parts_and_hardware() {
    let mut gui = in_assembly(SHELF_JS);
    gui.app.drawer_open = true;
    assert!(gui.shows_text("M3x12 bolt"));
    assert!(gui.shows_text("ISO 4762"));
    assert!(gui.shows_text("stainless"));
}

#[test]
fn assembly_choreography_rotates_camera_and_parts_relative_to_each_other() {
    let script = r#"
        assembly("hinged")
          .part("base", box(60, 40, 4))
          .part("flap", box(30, 20, 4).translate(15, 10, 4))
          .step("Place base", {
            parts: ["base"],
            instruction: "Lay base flat.",
            view: "top",
          })
          .step("Angle flap into slot", {
            parts: ["flap"],
            instruction: "Tilt flap -40 deg to engage hinge, then seat.",
            view: { yaw_deg: 135, pitch_deg: 25 },
            slide_dir: [0, 0, 1],
            slide_mm: 30,
            rot_start_deg: [-40, 0, 0],
            part_motion: {
              base: { to_rot_deg: [20, 0, 0], opacity: 0.5 }
            }
          });
    "#;
    let mut gui = in_assembly(script);
    assert!(gui.app.camera_transition.is_some(), "step 1 rotates camera to top view");

    gui.app.select_build_step(1);
    assert!(gui.app.camera_transition.is_some(), "step 2 rotates camera to custom yaw/pitch");
    // At t = 0, flap is tilted by -40 deg and lifted by 30 mm.
    let start_poses = gui.app.render_options.pose_overrides.as_ref().unwrap();
    let flap_start = start_poses["flap"];
    assert!((flap_start.rotation[0]).abs() > 0.25, "expected tilted flap at t=0: {flap_start:?}");
    assert!(flap_start.position[2] > 20.0, "expected lifted flap at t=0: {flap_start:?}");

    // At t = 1, flap settles to initial_pose while base has rotated +20 deg with 0.5 opacity.
    gui.app.assembly_anim_t = 1.0;
    gui.app.sync_build_preview();
    let end_poses = gui.app.render_options.pose_overrides.as_ref().unwrap();
    let base_end = end_poses["base"];
    assert!((base_end.rotation[0]).abs() > 0.1, "expected base rotated by +20 deg: {base_end:?}");
    let ops = gui.app.render_options.part_opacity_overrides.as_ref().unwrap();
    assert!((ops["base"] - 0.5).abs() < 1e-3);
}

#[test]
fn sync_build_preview_matches_shared_build_step_frame_mid_animation() {
    let script = r#"
        assembly("shared_frame")
          .part("base", box(60, 40, 4))
          .part("flap", box(30, 20, 4).translate(15, 10, 4))
          .step("Place base", { parts: ["base"], instruction: "Lay base flat." })
          .step("Angle flap", {
            parts: ["flap"],
            instruction: "Rotate and seat flap.",
            slide_dir: [0, 0, 1],
            slide_mm: 30,
            rot_start_deg: [-40, 0, 0],
            part_motion: {
              base: { from_offset_mm: [0, 0, 0], to_rot_deg: [20, 0, 0], opacity: 0.5 }
            }
          });
    "#;
    let mut gui = in_assembly(script);
    gui.app.select_build_step(1);
    gui.app.assembly_anim_t = 0.4;
    gui.app.sync_build_preview();

    let steps = gui.app.assembly.effective_build_steps();
    let eased = 1.0 - (1.0 - 0.4_f32).powi(3);
    let expected = gui.app.assembly.build_step_frame(&steps, 1, eased);

    let assert_poses_equal = |actual: &BTreeMap<String, Pose>, want: &BTreeMap<String, Pose>| {
        assert_eq!(actual.len(), want.len());
        for (name, want_pose) in want {
            let got = actual[name];
            assert_eq!(got.position, want_pose.position, "{name} position");
            assert_eq!(got.rotation, want_pose.rotation, "{name} rotation");
        }
    };

    assert_poses_equal(
        gui.app.render_options.pose_overrides.as_ref().unwrap(),
        &expected.poses,
    );
    assert_eq!(
        gui.app
            .render_options
            .part_opacity_overrides
            .as_ref()
            .unwrap(),
        &expected.opacities
    );
    let expected_guides: Vec<[Vec3; 2]> = expected
        .guides
        .iter()
        .map(|[a, b]| [Vec3::from(*a), Vec3::from(*b)])
        .collect();
    assert_eq!(gui.app.assembly_guides, expected_guides);
    assert!(!gui.app.assembly_guides.is_empty());
    assert_eq!(gui.app.render_options.show_payloads, expected.show_payloads);
    assert_eq!(gui.app.render_options.highlight_part, expected.highlight_part);

    // User opacity override layers cleanly on top of visible parts without disturbing poses.
    gui.app.user_part_opacity.insert("base".into(), 0.75);
    gui.app.sync_build_preview();
    let ops = gui
        .app
        .render_options
        .part_opacity_overrides
        .as_ref()
        .unwrap();
    assert!((ops["base"] - 0.75).abs() < 1e-6);
    assert_poses_equal(
        gui.app.render_options.pose_overrides.as_ref().unwrap(),
        &expected.poses,
    );
}

#[test]
fn guides_follow_the_raw_progress_of_the_animation() {
    // Guides under 1 mm are never drawn. Easing leaves 0.3% of the way at 85% of the animation, so
    // the part has to come from far away to have a longer one by then.
    let script = r#"
        assembly("far")
          .part("base", box(60, 40, 5))
          .part("lid", box(60, 40, 5).translate(0, 0, 5))
          .step("Lay the base", { parts: ["base"], instruction: "Put it down." })
          .step("Add the lid", {
            parts: ["lid"], instruction: "Lower it.", slide_dir: [0, 0, 1], slide_mm: 400
          });
    "#;
    let mut gui = in_assembly(script);
    gui.app.select_build_step(1);
    for (anim_t, visible) in [(0.0, true), (0.5, true), (0.85, true), (0.99, false), (1.0, false)] {
        gui.app.assembly_anim_t = anim_t;
        gui.app.sync_build_preview();
        assert_eq!(!gui.app.assembly_guides.is_empty(), visible, "at {anim_t}");
    }
}
