//! Dragging parts with the pointer.

use super::*;
use crate::overlay::project_world_to_screen;
use eframe::egui::Rect;

/// A designed point on top of the block of [`PUSHED_JS`].
const ON_BLOCK: Vec3 = Vec3::new(12.0, 8.0, 20.0);
/// A designed point on top of the fixed wall of [`PUSHED_JS`].
const ON_WALL: Vec3 = Vec3::new(62.0, 10.0, 20.0);

fn grabbing(script: &str) -> Gui {
    let mut gui = Gui::new(script);
    gui.app.active_tool = ViewportTool::Grab;
    gui.shapes();
    gui
}

fn scenes(output: egui::FullOutput) -> Vec<Rect> {
    let shapes = flat_shapes(output).into_iter();
    shapes
        .filter_map(|shape| match shape {
            Shape::Callback(scene) => Some(scene.rect),
            _ => None,
        })
        .collect()
}

/// Where a designed point of a part is on screen.
pub(super) fn on_screen(gui: &mut Gui, part: &str, designed: Vec3) -> Pos2 {
    let rect = scenes(gui.frame())[0];
    let drawn = Placement::drawn(gui.app.display_assembly(), &gui.app.render_options);
    let point = drawn.place_point(part, designed);
    let view_proj = gui.app.camera.view_proj(rect.aspect_ratio());
    project_world_to_screen(point, view_proj, rect).unwrap()
}

/// Presses the button and moves far enough for a drag.
pub(super) fn start_drag(gui: &mut Gui, from: Pos2, by: egui::Vec2) {
    gui.move_to(from);
    gui.button(from, true);
    gui.move_to(from + by);
}

pub(super) fn hold(gui: &mut Gui, frames: usize) {
    for _ in 0..frames {
        gui.frame();
    }
}

fn tether_mm(gui: &Gui) -> f32 {
    let [held, target] = gui.app.grab_tether().expect("a part is held");
    held.distance(target)
}

#[test]
fn a_grabbed_part_follows_the_pointer_while_the_camera_stays() {
    for orthographic in [false, true] {
        let mut gui = grabbing(PUSHED_JS);
        gui.app.camera.orthographic = orthographic;
        let camera = gui.app.camera;
        let from = on_screen(&mut gui, "block", ON_BLOCK);
        start_drag(&mut gui, from, egui::vec2(-10.0, -60.0));

        let grab = gui.app.active_grab.clone().expect("the block is held");
        assert_eq!(grab.part, "block");
        assert_eq!(grab.stiffness_n_per_m(), 140.0);
        // It is held where the button went down, not where the pointer is by now.
        assert!(
            near(grab.local_anchor.to_array(), ON_BLOCK.to_array()),
            "{grab:?}"
        );
        assert_eq!(
            gui.app.live_session,
            LiveSession::Poke,
            "no scripted pushes"
        );
        assert!(gui.app.live_playing && gui.app.pose_source == PoseSource::LiveSim);
        assert_eq!(gui.app.camera, camera);
        assert_eq!(gui.app.active_view_label, "Iso");

        let start_mm = tether_mm(&gui);
        assert!(start_mm > 5.0, "{start_mm}");
        hold(&mut gui, 90);
        assert!(
            tether_mm(&gui) < 2.0,
            "{} left of {start_mm}",
            tether_mm(&gui)
        );
        let moved = &gui.app.live_sim.as_ref().unwrap().motion_summaries()[0];
        assert!(moved.max_displacement_mm > 5.0, "{moved:?}");

        // The target is under the pointer, in the plane where the part was picked up.
        let pointer = from + egui::vec2(-90.0, -110.0);
        gui.move_to(pointer);
        hold(&mut gui, 90);
        let [held, target] = gui.app.grab_tether().unwrap();
        let rect = scenes(gui.frame())[0];
        let shown = project_world_to_screen(target, camera.view_proj(rect.aspect_ratio()), rect);
        assert!(
            shown.unwrap().distance(pointer) < 0.5,
            "{shown:?} {pointer:?}"
        );
        assert!((target - ON_BLOCK).dot(camera.basis().2).abs() < 0.01);
        assert!(held.distance(target) < 2.0);
        assert_eq!(gui.app.camera, camera);

        // Once released, the block falls back while the simulation goes on.
        gui.button(pointer, false);
        assert!(gui.app.active_grab.is_none() && gui.app.grab_tether().is_none());
        assert!(gui.app.live_playing);
        let height = |gui: &Gui| {
            let sim = gui.app.live_sim.as_ref().unwrap();
            sim.local_to_world("block", [10.0; 3]).unwrap()[2]
        };
        let released_at = height(&gui);
        assert!(released_at > 20.0, "{released_at}");
        hold(&mut gui, 60);
        assert!(height(&gui) < released_at - 5.0);
        assert_eq!(gui.app.camera, camera);
    }
}

#[test]
fn the_tether_is_drawn_from_the_part_to_the_pointer() {
    let mut gui = grabbing(PUSHED_JS);
    let from = on_screen(&mut gui, "block", ON_BLOCK);
    let by = egui::vec2(0.0, -60.0);
    start_drag(&mut gui, from, by);
    let rect = scenes(gui.frame())[0];
    let shapes = flat_shapes(gui.frame());
    let line = shapes.iter().find_map(|shape| match shape {
        Shape::LineSegment { points, stroke } if stroke.width == 2.0 => Some(*points),
        _ => None,
    });
    let [held, target] = line.expect("the tether is drawn");
    assert!(target.distance(from + by) < 0.5, "{target:?}");
    let view_proj = gui.app.camera.view_proj(rect.aspect_ratio());
    let part = project_world_to_screen(gui.app.grab_tether().unwrap()[0], view_proj, rect);
    assert!(held.distance(part.unwrap()) < 0.5, "{held:?} {part:?}");
    assert!(held.y < from.y && held.y > target.y, "{held:?}");

    gui.button(from + by, false);
    let shapes = flat_shapes(gui.frame());
    let lines = shapes
        .iter()
        .filter(|shape| matches!(shape, Shape::LineSegment { stroke, .. } if stroke.width == 2.0));
    assert_eq!(lines.count(), 0);
}

#[test]
fn the_scene_is_painted_again_from_the_camera_that_stays() {
    let mut gui = grabbing(PUSHED_JS);
    let from = on_screen(&mut gui, "block", ON_BLOCK);
    start_drag(&mut gui, from, egui::vec2(0.0, -40.0));
    // The viewport paints the scene as orbited, which the second scene covers.
    let [first, second] = scenes(gui.move_to(from + egui::vec2(0.0, -50.0)))[..] else {
        panic!("not two scenes");
    };
    assert_eq!(first, second);
    assert_eq!(scenes(gui.frame()).len(), 1, "the pointer holds still");
}

#[test]
fn displaced_parts_are_held_where_they_are_picked() {
    for (explode, pose) in displaced_views() {
        let mut gui = grabbing(PUSHED_JS);
        gui.app.render_options.explode_factor = explode;
        if let Some(pose) = pose {
            gui.app
                .load_sim_result(Some(sim_result("block", &[pose, pose])));
            gui.app.playback_playing = true;
        }
        let drawn = Placement::drawn(&gui.app.assembly, &gui.app.render_options);
        gui.app.camera.target = drawn.place_point("block", ON_BLOCK);
        let from = on_screen(&mut gui, "block", ON_BLOCK);
        start_drag(&mut gui, from, egui::vec2(0.0, -30.0));

        let grab = gui.app.active_grab.clone().expect("the block is held");
        assert!(
            near(grab.local_anchor.to_array(), ON_BLOCK.to_array()),
            "{grab:?}"
        );
        assert!(!gui.app.playback_playing);
        hold(&mut gui, 120);
        // The tether ends at the part as drawn, also in an exploded view.
        let drawn = Placement::drawn(&gui.app.assembly, &gui.app.render_options);
        let [held, target] = gui.app.grab_tether().unwrap();
        assert!(near(
            held.to_array(),
            drawn.place_point("block", ON_BLOCK).to_array()
        ));
        assert!(held.distance(target) < 2.0, "{held} {target}");
    }
}

#[test]
fn drags_that_hold_no_part_move_the_camera() {
    let by = egui::vec2(-30.0, -20.0);
    let drag = |tool, part, designed, modifiers| {
        let mut gui = grabbing(PUSHED_JS);
        gui.app.active_tool = tool;
        let before = gui.app.camera;
        let from = on_screen(&mut gui, part, designed);
        gui.hold_keys(modifiers);
        start_drag(&mut gui, from, by);
        gui.move_to(from + by * 2.0);
        assert!(gui.app.active_grab.is_none() && gui.app.live_sim.is_none());
        assert_ne!(gui.app.camera, before, "{tool:?} at {from:?}");
        (before, gui.app.camera)
    };
    let none = egui::Modifiers::NONE;
    let empty = Vec3::new(30.0, -40.0, 0.0);
    for (tool, part, designed) in [
        (ViewportTool::Grab, "wall", ON_WALL),
        (ViewportTool::Grab, "wall", empty),
        (ViewportTool::Inspect, "block", ON_BLOCK),
    ] {
        let (before, after) = drag(tool, part, designed, none);
        assert_ne!(before.yaw, after.yaw, "orbits");
    }
    let shift = egui::Modifiers::SHIFT;
    let (before, after) = drag(ViewportTool::Grab, "block", ON_BLOCK, shift);
    assert_eq!(before.yaw, after.yaw);
    assert_ne!(before.target, after.target, "pans");
}

#[test]
fn clicks_do_not_grab() {
    let mut gui = grabbing(PUSHED_JS);
    let pos = on_screen(&mut gui, "block", ON_BLOCK);
    gui.click_at(pos);
    assert!(gui.app.active_grab.is_none() && gui.app.live_sim.is_none());
}

#[test]
fn a_grab_ends_with_its_simulation() {
    let ends: [fn(&mut Gui); 4] = [
        |gui| gui.app.reset_live_sim(),
        |gui| gui.app.set_contact_mode(ContactMode::FullContact),
        |gui| {
            gui.app.mode = WorkspaceMode::Physics;
            let result = sim_result("block", &[Pose::default()]);
            gui.app.load_sim_result(Some(result));
        },
        |gui| gui.mcp_script(PLATE_JS),
    ];
    for end in ends {
        let mut gui = grabbing(PUSHED_JS);
        let from = on_screen(&mut gui, "block", ON_BLOCK);
        start_drag(&mut gui, from, egui::vec2(0.0, -40.0));
        assert!(gui.app.active_grab.is_some());
        end(&mut gui);
        gui.frame();
        assert!(gui.app.active_grab.is_none() && !gui.app.live_playing);
    }
}

#[test]
fn grab_stiffness_scales_with_part_mass() {
    let mut heavy = grabbing(r#"assembly("h").part("weight", box(40, 40, 40), { mass_g: 2000 });"#);
    let from = on_screen(&mut heavy, "weight", Vec3::new(20.0, 20.0, 40.0));
    start_drag(&mut heavy, from, egui::vec2(0.0, -40.0));
    let grab = heavy.app.active_grab.as_ref().expect("heavy block held");
    assert!(
        (grab.stiffness_n_per_m() - 1600.0).abs() < 1e-2,
        "expected 2 kg part stiffness ~1600 N/m, got {}",
        grab.stiffness_n_per_m()
    );
}
