//! Headless GUI tests for physics solver controls, test selection, and the 3D section gizmo.

use super::*;
use crate::section_gizmo::{
    section_axis_chip_screen_pos, section_flip_button_screen_pos, section_handle_screen_pos,
};
use eframe::egui::Rect;

const MULTI_TEST_JS: &str = r#"
    assembly("stand_case")
      .part("body", box(40, 20, 10))
      .test("kickstand_swing", { duration_s: 0.5, gravity: false, ground_plane: false })
      .test("stand_stability", { duration_s: 0.5, gravity: true, ground_plane: true });
"#;

/// Clicks the button with `button_label` sitting on the same horizontal row as `row_label`.
fn click_row_button(gui: &mut Gui, row_label: &str, button_label: &str) {
    let texts = gui.texts();
    let row_y = texts
        .iter()
        .find(|(text, ..)| text == row_label)
        .unwrap_or_else(|| panic!("no row `{row_label}` in {texts:?}"))
        .2
        .y;
    let target = texts
        .iter()
        .filter(|(text, ..)| text == button_label)
        .min_by(|a, b| {
            (a.2.y - row_y)
                .abs()
                .total_cmp(&(b.2.y - row_y).abs())
        })
        .unwrap_or_else(|| panic!("no `{button_label}` near `{row_label}` in {texts:?}"));
    assert!(
        (target.2.y - row_y).abs() < 20.0,
        "`{button_label}` at y={} is not aligned with `{row_label}` at y={row_y}",
        target.2.y
    );
    gui.click_at(target.2);
}

fn viewport_rect(output: egui::FullOutput) -> Rect {
    flat_shapes(output)
        .into_iter()
        .find_map(|shape| match shape {
            Shape::Callback(scene) => Some(scene.rect),
            _ => None,
        })
        .expect("viewport callback rect")
}

#[test]
fn physics_drawer_solver_overrides_propagate_to_test_and_stage() {
    let mut gui = Gui::new(PHONE_STAND_JS);
    gui.click_text("Physics");
    gui.app.drawer_open = true;
    gui.frame();

    assert!(matches!(
        gui.app.render_options.stage,
        SceneStage::Tabletop { .. }
    ));
    assert_eq!(gui.app.sim_dt_override, None);
    assert_eq!(gui.app.sim_gravity_override, None);
    assert_eq!(gui.app.sim_ground_override, None);

    // Timestep pills update sim_dt_override and current_sim_test().dt_s.
    gui.click_text("1/480s");
    assert_eq!(gui.app.sim_dt_override, Some(1.0 / 480.0));
    assert!((gui.app.current_sim_test().dt_s - 1.0 / 480.0).abs() < 1e-6);

    gui.click_text("1/960s");
    assert_eq!(gui.app.sim_dt_override, Some(1.0 / 960.0));
    assert!((gui.app.current_sim_test().dt_s - 1.0 / 960.0).abs() < 1e-6);

    // Turning Gravity off sets sim_gravity_override and shows the clickable amber Zero-G pill.
    click_row_button(&mut gui, "Gravity", "Off");
    assert_eq!(gui.app.sim_gravity_override, Some(false));
    assert!(!gui.app.current_sim_test().gravity);
    assert!(gui.shows_text("Zero-G"));
    assert_eq!(gui.text_color("Zero-G"), crate::theme::AMBER);

    // Clicking the Zero-G pill re-enables gravity cleanly.
    gui.click_text("Zero-G");
    assert!(gui.app.current_sim_test().gravity);
    assert_eq!(gui.app.sim_gravity_override, None);
    assert!(!gui.shows_text("Zero-G"));

    // Turning Ground Plane off sets sim_ground_override and hides the tabletop stage.
    click_row_button(&mut gui, "Ground Plane", "Off");
    assert_eq!(gui.app.sim_ground_override, Some(false));
    assert!(!gui.app.current_sim_test().ground_plane);
    assert_eq!(gui.app.render_options.stage, SceneStage::StudioGrid);

    click_row_button(&mut gui, "Ground Plane", "On");
    assert!(gui.app.current_sim_test().ground_plane);
    assert!(matches!(
        gui.app.render_options.stage,
        SceneStage::Tabletop { .. }
    ));

    // The verification test does not touch them, but starting a scene does.
    gui.click_text("1/480s");
    gui.app.select_test(0);
    assert!(gui.app.sim_dt_override.is_some());
    gui.app.select_physics_scene(0);
    assert_eq!(gui.app.sim_dt_override, None);
    assert_eq!(gui.app.sim_gravity_override, None);
    assert_eq!(gui.app.sim_ground_override, None);
}

#[test]
fn entering_physics_mode_prefers_gravity_test_and_shows_zero_g_pill() {
    let mut gui = Gui::new(MULTI_TEST_JS);
    assert!(!gui.app.assembly.tests[0].gravity);
    assert!(gui.app.assembly.tests[1].gravity);
    assert_eq!(gui.app.selected_test_idx, 1);

    // Entering Physics mode keeps the grounded gravity test active.
    gui.click_text("Physics");
    assert_eq!(gui.app.selected_test_idx, 1);
    assert_eq!(gui.app.current_sim_test().name, "stand_stability");
    assert!(gui.app.current_sim_test().gravity);
    assert!(matches!(
        gui.app.render_options.stage,
        SceneStage::Tabletop { .. }
    ));
    assert!(!gui.shows_text("Zero-G"));
    gui.app.drawer_open = true;
    assert!(gui.shows_text("stand_stability"));

    // Explicitly selecting the zero-G test switches to StudioGrid and renders the Zero-G pill.
    gui.app.select_test(0);
    gui.frame();
    assert_eq!(gui.app.selected_test_idx, 0);
    assert!(!gui.app.current_sim_test().gravity);
    assert_eq!(gui.app.render_options.stage, SceneStage::StudioGrid);
    assert!(gui.shows_text("Zero-G"));
    assert_eq!(gui.text_color("Zero-G"), crate::theme::AMBER);

    // Leaving and re-entering Physics preserves an explicit user test choice.
    gui.click_text("CAD");
    gui.click_text("Physics");
    assert_eq!(gui.app.selected_test_idx, 0);
    assert!(!gui.app.current_sim_test().gravity);
    assert!(gui.shows_text("Zero-G"));
}

#[test]
fn preferred_interactive_test_idx_prefers_grounded_unfixed_gravity_test() {
    let script = r#"
        const open = param("open", 0, { min: 0, max: 1, step: 1 });
        assembly("multi_stage")
          .part("base", box(40, 20, 10))
          .part("arm", box(10, 10, 20).translate(0, 0, 10))
          .test("zero_g_swing", { duration_s: 0.3, gravity: false, ground_plane: false })
          .test("bench_swing", { duration_s: 0.3, gravity: true, ground_plane: true, fixed_parts: ["base"] })
          .test("staged_pose", { duration_s: 0.3, gravity: true, ground_plane: true, params: { open: 1 } })
          .test("desk_drop", { duration_s: 0.3, gravity: true, ground_plane: true });
    "#;
    let mut gui = Gui::new(script);
    assert_eq!(preferred_interactive_test_idx(&gui.app.assembly), 3);
    assert_eq!(gui.app.selected_test_idx, 3);
    assert_eq!(gui.app.current_sim_test().name, "desk_drop");

    // If selected_test_idx is stale without an explicit user choice, entering Physics mode
    // switches to the preferred interactive test.
    gui.app.selected_test_idx = 0;
    gui.app.user_selected_test = false;
    gui.click_text("Physics");
    assert_eq!(gui.app.selected_test_idx, 3);
    assert_eq!(gui.app.current_sim_test().name, "desk_drop");

    // Switching to another design resets selected_test_idx using preferred_interactive_test_idx.
    let fallback_script = r#"
        assembly("fallback_case")
          .part("body", box(20, 20, 20))
          .test("zero_g", { duration_s: 0.2, gravity: false, ground_plane: false })
          .test("fixed_grounded", { duration_s: 0.2, gravity: true, ground_plane: true, fixed_parts: ["body"] });
    "#;
    gui.mcp_script(fallback_script);
    gui.frame();
    assert_eq!(preferred_interactive_test_idx(&gui.app.assembly), 1);
    assert_eq!(gui.app.selected_test_idx, 1);
    assert_eq!(gui.app.current_sim_test().name, "fixed_grounded");

    // Pure fallback hierarchy: gravity without ground_plane beats zero-G, otherwise 0.
    let air_drop = anvil_cad::evaluate_script(
        r#"
        assembly("air")
          .part("b", box(10, 10, 10))
          .test("zero_g", { gravity: false, ground_plane: false })
          .test("freefall", { gravity: true, ground_plane: false });
        "#,
        &ParamOverrides::new(),
    )
    .unwrap();
    assert_eq!(preferred_interactive_test_idx(&air_drop), 1);

    let zero_only = anvil_cad::evaluate_script(
        r#"
        assembly("z")
          .part("b", box(10, 10, 10))
          .test("z0", { gravity: false, ground_plane: false });
        "#,
        &ParamOverrides::new(),
    )
    .unwrap();
    assert_eq!(preferred_interactive_test_idx(&zero_only), 0);
}

#[test]
fn section_gizmo_drag_updates_offset_without_losing_state_and_paints_on_top() {
    let mut gui = Gui::new(PLATE_JS);
    gui.click_text("Section");
    assert!(gui.app.section_enabled);
    assert_eq!(gui.app.section_axis, SectionAxis::Z);
    // Axis selection and flip live exclusively in the 3D viewport gizmo, not the bottom dock.
    assert!(!gui.shows_text("Flip"));

    let rect = viewport_rect(gui.frame());
    let initial_offset = gui.app.section_offset;
    let initial_camera = gui.app.camera;
    let handle_pos = section_handle_screen_pos(
        rect,
        &gui.app.camera,
        &gui.app.assembly.bounds(),
        gui.app.section_axis,
        gui.app.section_offset,
        gui.app.section_flip,
    )
    .expect("projected section handle");

    // Hover and press on the 3D handle, then drag across multiple frames.
    gui.move_to(handle_pos);
    gui.button(handle_pos, true);
    assert!(gui.app.section_drag.is_some());

    for step in 1..=3 {
        let drag_pos = handle_pos + egui::vec2(0.0, -14.0 * step as f32);
        let output = gui.move_to(drag_pos);
        assert!(
            gui.app.section_drag.is_some(),
            "drag state must persist on step {step}"
        );
        assert_eq!(
            gui.app.camera, initial_camera,
            "camera must not orbit while dragging the section handle"
        );

        let shapes = flat_shapes(output);
        let last_viewport_idx = shapes
            .iter()
            .rposition(|s| matches!(s, Shape::Callback(_)))
            .expect("viewport callback shape");
        let gizmo_label_idx = shapes
            .iter()
            .position(|s| {
                matches!(
                    s,
                    Shape::Text(text) if text.galley.job.text.starts_with("Z = ")
                )
            })
            .expect("section gizmo offset readout");
        assert!(
            gizmo_label_idx > last_viewport_idx,
            "gizmo must paint after all ViewportCallback shapes (label {gizmo_label_idx} <= callback {last_viewport_idx})"
        );
    }

    let dragged_offset = gui.app.section_offset;
    assert!(
        (dragged_offset - initial_offset).abs() > 1.0,
        "expected section offset to move from {initial_offset}, got {dragged_offset}"
    );
    let plane = gui
        .app
        .render_options
        .section_plane
        .expect("active section plane");
    assert!((plane.offset_mm - dragged_offset).abs() < 1e-4);

    // Releasing primary button ends the drag cleanly and keeps the new offset.
    gui.button(handle_pos + egui::vec2(0.0, -42.0), false);
    assert!(gui.app.section_drag.is_none());
    assert!((gui.app.section_offset - dragged_offset).abs() < 1e-4);
}

#[test]
fn section_gizmo_in_viewport_axis_and_flip_controls_work_without_orbiting() {
    let mut gui = Gui::new(PLATE_JS);
    gui.click_text("Section");
    assert!(gui.app.section_enabled);
    assert_eq!(gui.app.section_axis, SectionAxis::Z);
    assert!(!gui.app.section_flip);

    let rect = viewport_rect(gui.frame());
    let initial_camera = gui.app.camera;

    let find_axis_pos = |gui: &mut Gui, target: SectionAxis| {
        let mut found = None;
        let _ = gui.ctx.run_ui(egui::RawInput::default(), |ui| {
            found = section_axis_chip_screen_pos(
                ui,
                rect,
                &gui.app.camera,
                &gui.app.assembly.bounds(),
                gui.app.section_axis,
                gui.app.section_offset,
                gui.app.section_flip,
                target,
            );
        });
        found.expect("in-viewport axis chip position")
    };
    let find_flip_pos = |gui: &mut Gui| {
        let mut found = None;
        let _ = gui.ctx.run_ui(egui::RawInput::default(), |ui| {
            found = section_flip_button_screen_pos(
                ui,
                rect,
                &gui.app.camera,
                &gui.app.assembly.bounds(),
                gui.app.section_axis,
                gui.app.section_offset,
                gui.app.section_flip,
            );
        });
        found.expect("in-viewport flip button position")
    };

    // Click X chip inside the 3D viewport gizmo.
    let x_pos = find_axis_pos(&mut gui, SectionAxis::X);
    gui.click_at(x_pos);
    assert_eq!(gui.app.section_axis, SectionAxis::X);
    assert_eq!(gui.app.camera, initial_camera);
    assert_eq!(
        gui.app.render_options.section_plane.unwrap().axis,
        [1.0, 0.0, 0.0]
    );

    // Click Y chip inside the 3D viewport gizmo.
    let y_pos = find_axis_pos(&mut gui, SectionAxis::Y);
    gui.click_at(y_pos);
    assert_eq!(gui.app.section_axis, SectionAxis::Y);
    assert_eq!(gui.app.camera, initial_camera);
    assert_eq!(
        gui.app.render_options.section_plane.unwrap().axis,
        [0.0, 1.0, 0.0]
    );

    // Click Flip icon button inside the 3D viewport gizmo.
    let flip_pos = find_flip_pos(&mut gui);
    gui.click_at(flip_pos);
    assert!(gui.app.section_flip);
    assert_eq!(gui.app.camera, initial_camera);
    assert_eq!(
        gui.app.render_options.section_plane.unwrap().axis,
        [0.0, -1.0, 0.0]
    );
}

#[test]
fn mcp_view_sync_sets_auto_orient() {
    let script = r#"assembly("t").part("pole", box(6, 6, 80));"#;
    let mut gui = Gui::new(script);
    let sync = |gui: &mut Gui, mode: &str, auto_orient| {
        gui.mcp(BridgeCommand::SetView(BridgeViewSync {
            mode: Some(mode.into()),
            auto_orient,
            ..Default::default()
        }));
        gui.frame();
    };
    let plate = |gui: &Gui| gui.app.render_options.pose_overrides.as_ref().unwrap()["pole"].rotation;

    sync(&mut gui, "print", None);
    assert!(gui.app.print_auto_orient);
    let lying = plate(&gui);

    // The plate on screen is laid out again.
    sync(&mut gui, "print", Some(false));
    assert!(!gui.app.print_auto_orient && !gui.app.print_report_outdated());
    let standing = plate(&gui);
    assert_ne!(standing, lying);

    // From another mode, the setting applies to the next plate and no old layout is exported.
    sync(&mut gui, "cad", Some(true));
    assert!(gui.app.print_auto_orient && gui.app.print_layout_poses.is_none());
    sync(&mut gui, "print", Some(true));
    assert_eq!(plate(&gui), lying);
    sync(&mut gui, "cad", None);
    sync(&mut gui, "print", Some(false));
    assert_eq!(plate(&gui), standing);
}
