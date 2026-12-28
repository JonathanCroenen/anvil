//! The parts sidebar on the left, which works the same in every workspace mode.

use super::*;
use crate::theme::{AMBER, TEXT_PRIMARY};

/// A design with something to show in every mode. Its first part is not fixed, `wall` is.
const DESK_JS: &str = r#"
    assembly("desk")
      .part("block", box(30, 30, 30))
      .part("wall", box(10, 80, 30).translate(60, 0, 0), { fixed: true })
      .payload("ball", box(10, 10, 10).translate(0, 60, 0), { mass_g: 50 })
      .scene("Free", { gravity: false, ground_plane: false })
      .stress("push", { part: "wall", force_n: [0, 0, -10] });
"#;

/// The controls of a part card, in the order in which they are drawn.
#[derive(Clone, Copy)]
enum Control {
    Eye,
    Isolate,
    Pin,
}

/// Opens the sidebar in `mode` from the top bar and waits until it has slid in.
fn sidebar_in(mode: WorkspaceMode) -> Gui {
    let mut gui = Gui::new(DESK_JS);
    gui.app.set_mode(mode);
    gui.click_text("Parts");
    assert!(gui.app.parts_sidebar_open);
    settle(&mut gui);
    gui
}

fn settle(gui: &mut Gui) {
    for _ in 0..12 {
        gui.frame();
    }
}

/// The texts in the sidebar with their centers, from top to bottom.
fn sidebar_texts(gui: &mut Gui) -> Vec<(String, Pos2)> {
    let mut texts: Vec<_> = gui
        .texts()
        .into_iter()
        .filter(|(.., pos)| pos.x < 248.0 && pos.y > 45.0)
        .map(|(text, _, pos)| (text, pos))
        .collect();
    texts.sort_by(|a, b| a.1.y.total_cmp(&b.1.y));
    texts
}

/// The first `text` at or below the title of the card of `part`.
fn in_card(gui: &mut Gui, part: &str, text: &str) -> Pos2 {
    let texts = sidebar_texts(gui);
    let mut below = texts.iter().skip_while(|(shown, _)| shown != part);
    let found = below.find(|(shown, _)| shown.starts_with(text));
    found
        .unwrap_or_else(|| panic!("no `{text}` for `{part}` in {texts:?}"))
        .1
}

/// Clicks an icon button, which are 25 points wide and 5 apart, one row below the collider.
fn click_control(gui: &mut Gui, part: &str, control: Control) {
    let collider = in_card(gui, part, "Collider");
    let left = 1.0 + 12.0 + 9.0;
    let pos = Pos2::new(left + 12.0 + 29.5 * control as u8 as f32, collider.y + 28.0);
    gui.click_at(pos);
}

fn opacity(gui: &Gui, part: &str) -> f32 {
    let opacities = gui.app.render_options.part_opacity_overrides.as_ref();
    opacities.and_then(|o| o.get(part).copied()).unwrap_or(1.0)
}

fn is_drawn(gui: &Gui, part: &str) -> bool {
    !gui.app.render_options.hidden_parts.contains(part)
}

#[test]
fn sidebar_hides_and_fades_parts_in_every_mode() {
    for mode in WorkspaceMode::ALL {
        let mut gui = sidebar_in(mode);
        assert_eq!(gui.app.mode, mode);
        for title in ["Parts (3)", "PRINTED PARTS (2)", "PAYLOADS (1)"] {
            assert!(gui.shows_text(title), "{title} in {mode:?}");
        }
        assert!(!gui.shows_text("Show All") && !gui.shows_text("Reset Opacity"));
        if mode == WorkspaceMode::Assembly {
            // The last step has every part in the scene.
            let last = gui.app.assembly.effective_build_steps().len() - 1;
            gui.app.select_build_step(last);
        }

        for part in ["block", "wall"] {
            click_control(&mut gui, part, Control::Eye);
            assert!(!is_drawn(&gui, part), "{part} in {mode:?}");
            click_control(&mut gui, part, Control::Eye);
            assert!(is_drawn(&gui, part), "{part} in {mode:?}");

            for (preset, expected) in [("50%", 0.5), ("20%", 0.2), ("100%", 1.0)] {
                let pos = in_card(&mut gui, part, preset);
                gui.click_at(pos);
                let shown = opacity(&gui, part);
                assert!((shown - expected).abs() < 1e-4, "{part} {shown} in {mode:?}");
            }
        }

        let default = {
            gui.app.reset_part_opacity();
            opacity(&gui, "block")
        };
        let pos = in_card(&mut gui, "block", "50%");
        gui.click_at(pos);
        gui.click_text("Reset Opacity");
        assert_eq!(opacity(&gui, "block"), default, "{mode:?}");
        assert!(!gui.shows_text("Reset Opacity"));

        click_control(&mut gui, "wall", Control::Isolate);
        assert!(is_drawn(&gui, "wall") && !is_drawn(&gui, "block") && !is_drawn(&gui, "ball"));
        gui.click_text("Show All");
        assert!(gui.app.render_options.hidden_parts.is_empty(), "{mode:?}");
    }
}

#[test]
fn sidebar_stays_as_the_user_left_it_across_modes() {
    let mut gui = Gui::new(DESK_JS);
    assert!(!gui.app.parts_sidebar_open && !gui.shows_text("Parts (3)"));
    gui.click_text("Parts");
    for mode in WorkspaceMode::ALL.into_iter().rev() {
        gui.click_text(mode.label());
        assert_eq!(gui.app.mode, mode);
        assert!(gui.shows_text("Parts (3)"), "{mode:?}");
    }
    settle(&mut gui);
    gui.click_text("×");
    settle(&mut gui);
    assert!(!gui.app.parts_sidebar_open);
    for mode in WorkspaceMode::ALL {
        gui.app.set_mode(mode);
        assert!(!gui.shows_text("Parts (3)"), "{mode:?}");
    }
}

#[test]
fn hovering_and_clicking_anywhere_on_a_part_card_highlights_it() {
    let mut gui = sidebar_in(WorkspaceMode::Cad);
    let wall_collider = in_card(&mut gui, "wall", "Collider");
    let block_collider = in_card(&mut gui, "block", "Collider");

    // Hovering anywhere on a card previews the highlight without mutating the pinned highlight.
    gui.move_to(wall_collider);
    assert_eq!(gui.app.sidebar_hover_part.as_deref(), Some("wall"));
    assert_eq!(
        gui.app.effective_render_options().highlight_part.as_deref(),
        Some("wall")
    );
    assert_eq!(gui.app.render_options.highlight_part, None);

    // Moving the pointer out of the sidebar clears the transient hover highlight.
    gui.move_to(Pos2::new(700.0, 450.0));
    assert_eq!(gui.app.sidebar_hover_part, None);
    assert_eq!(gui.app.effective_render_options().highlight_part, None);

    // Clicking anywhere on the card body (not just the name) toggles the persistent highlight.
    gui.click_at(wall_collider);
    assert_eq!(gui.app.render_options.highlight_part.as_deref(), Some("wall"));

    // Hovering another card previews it while preserving the pinned highlight once unhovered.
    gui.move_to(block_collider);
    assert_eq!(
        gui.app.effective_render_options().highlight_part.as_deref(),
        Some("block")
    );
    gui.move_to(Pos2::new(700.0, 450.0));
    assert_eq!(
        gui.app.effective_render_options().highlight_part.as_deref(),
        Some("wall")
    );

    // Clicking an inner card control (Eye / 50%) does NOT toggle the card highlight.
    click_control(&mut gui, "wall", Control::Eye);
    assert_eq!(gui.app.render_options.highlight_part.as_deref(), Some("wall"));
    click_control(&mut gui, "wall", Control::Eye);
    let opacity_btn = in_card(&mut gui, "wall", "50%");
    gui.click_at(opacity_btn);
    assert_eq!(gui.app.render_options.highlight_part.as_deref(), Some("wall"));

    // Clicking the card body again clears the persistent highlight.
    gui.click_at(wall_collider);
    assert_eq!(gui.app.render_options.highlight_part, None);
}

#[test]
fn part_hidden_from_the_physics_viewport_is_restored_in_the_sidebar() {
    let mut gui = Gui::new(DESK_JS);
    gui.click_text("Physics");
    let block = grab::on_screen(&mut gui, "block", Vec3::new(15.0, 15.0, 30.0));
    physics_scenes::right_click(&mut gui, block);
    gui.click_text("Hide");
    assert!(!is_drawn(&gui, "block"));

    // The top bar tells while the sidebar is closed, and opens it.
    assert_eq!(gui.text_color("Parts · 1 hidden"), AMBER);
    gui.click_text("Parts · 1 hidden");
    settle(&mut gui);
    click_control(&mut gui, "block", Control::Eye);
    assert!(is_drawn(&gui, "block"));
    assert_eq!(gui.app.mode, WorkspaceMode::Physics);
    assert!(gui.app.live_sim.is_some() && gui.app.live_playing);
    assert!(gui.shows_text("Parts") && !gui.shows_text("hidden"));
}

#[test]
fn sidebar_anchors_and_releases_parts_in_physics() {
    let mut gui = sidebar_in(WorkspaceMode::Physics);
    click_control(&mut gui, "block", Control::Pin);
    assert!(gui.app.is_anchored("block"));
    click_control(&mut gui, "block", Control::Pin);
    assert!(!gui.app.is_anchored("block"));
    assert!(!gui.shows_text("Release Anchors"));

    for part in ["block", "ball"] {
        click_control(&mut gui, part, Control::Pin);
        assert!(gui.app.is_anchored(part));
    }
    gui.click_text("Release Anchors");
    assert_eq!(gui.app.anchored_part_count(), 0);
    assert!(!gui.shows_text("Release Anchors"));

    // The script holds the wall, so its card has no button there.
    click_control(&mut gui, "wall", Control::Pin);
    assert_eq!(gui.app.anchored_part_count(), 0);
    assert_eq!(gui.app.active_status().unwrap().0, "Released all anchored parts");
}

#[test]
fn top_bar_counts_hidden_and_anchored_parts() {
    let mut gui = Gui::new(DESK_JS);
    assert_eq!(gui.text_color("Parts"), TEXT_PRIMARY);
    gui.click_text("Physics");
    gui.app.toggle_live_pin("block");
    assert_eq!(gui.text_color("Parts · 1 anchored"), AMBER);
    gui.app.set_part_hidden("wall", true);
    gui.app.set_part_hidden("ball", true);
    assert_eq!(gui.text_color("Parts · 2 hidden · 1 anchored"), AMBER);
    assert!(!gui.app.parts_sidebar_open);

    // Anchors only hold parts in physics, but a hidden part is hidden everywhere.
    for mode in WorkspaceMode::ALL {
        if mode != WorkspaceMode::Physics {
            gui.app.set_mode(mode);
            assert_eq!(gui.text_color("Parts · 2 hidden"), AMBER, "{mode:?}");
        }
    }
    gui.app.show_all_parts();
    assert_eq!(gui.text_color("Parts"), TEXT_PRIMARY);
}

#[test]
fn faded_part_is_opaque_again_once_it_is_the_one_to_analyze() {
    let mut gui = sidebar_in(WorkspaceMode::Stress);
    let pos = in_card(&mut gui, "block", "20%");
    gui.click_at(pos);
    assert_eq!(opacity(&gui, "block"), 0.2);
    gui.app.stress_part_choice = Some("block".into());
    gui.app.run_stress_analysis();
    assert_eq!(gui.app.stress_error, None);
    assert_eq!(opacity(&gui, "block"), 1.0);
}

#[test]
fn parts_that_the_assembly_step_leaves_out_offer_no_opacity() {
    let mut gui = sidebar_in(WorkspaceMode::Assembly);
    let steps = gui.app.assembly.effective_build_steps();
    let left_out = |gui: &mut Gui| {
        let texts = sidebar_texts(gui).into_iter();
        texts.filter(|(text, _)| text == "Not in this step").count()
    };
    // No step of this design adds the payload.
    assert_eq!(steps.len(), 2);
    gui.app.select_build_step(0);
    assert_eq!(left_out(&mut gui), 2);
    gui.app.select_build_step(1);
    assert_eq!(left_out(&mut gui), 1);
}
