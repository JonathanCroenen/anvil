//! Undo and redo.

use super::super::history::MAX_UNDO_STEPS;
use super::*;
use eframe::egui::{Event, Key, Modifiers};

const REDO: Modifiers = Modifiers::COMMAND.plus(Modifiers::SHIFT);

fn set_param(gui: &mut Gui, name: &str, value: f64) {
    gui.app
        .edit_params(|p| _ = p.insert(name.to_owned(), value));
}

fn width(gui: &Gui) -> f64 {
    gui.app.assembly.params[0].value
}

/// Position on the slider of the first parameter of [`PLATE_JS`], as a share of its width.
fn on_slider(gui: &mut Gui, share: f32) -> Pos2 {
    let value = format!("{:.1}", width(gui));
    let texts = gui.texts();
    let (.., pos) = texts.iter().find(|(text, ..)| *text == value).unwrap();
    // The slider rail lies directly to the left of its numeric value box.
    Pos2::new(pos.x - 145.0 + share * 115.0, pos.y)
}

#[test]
fn undo_and_redo_restore_scripts_and_parameters_on_the_bridge() {
    let edited = PLATE_JS.replace("box(w, 20, h)", "box(w, 25, h)");
    let mut gui = Gui::new(PLATE_JS);
    assert!(!gui.app.history.can_undo() && !gui.app.history.can_redo());
    set_param(&mut gui, "w", 30.0);
    gui.app.script_editor = edited.clone();
    gui.app.evaluate_script_text();
    set_param(&mut gui, "h", 15.0);

    let states = [
        (PLATE_JS, overrides(&[])),
        (PLATE_JS, overrides(&[("w", 30.0)])),
        (&edited, overrides(&[("w", 30.0)])),
        (&edited, overrides(&[("h", 15.0), ("w", 30.0)])),
    ];
    let assert_shows = |gui: &Gui, (script, params): &(&str, ParamOverrides)| {
        assert_eq!(gui.app.active_script, *script);
        assert_eq!(gui.app.script_editor, *script);
        assert_eq!(gui.app.params, *params);
        gui.assert_consistent();
    };
    assert_shows(&gui, &states[3]);
    for state in states[..3].iter().rev() {
        let revision = lock_state(&gui.app.shared).assembly_rev;
        gui.app.undo();
        assert_shows(&gui, state);
        assert_eq!(lock_state(&gui.app.shared).assembly_rev, revision + 1);
        gui.frame();
        assert_shows(&gui, state);
    }
    assert!(!gui.app.history.can_undo() && gui.app.history.can_redo());
    gui.app.undo();
    assert_shows(&gui, &states[0]);

    for state in &states[1..] {
        gui.app.redo();
        assert_shows(&gui, state);
    }
    assert!(gui.app.history.can_undo() && !gui.app.history.can_redo());

    // Another change after an undo starts a new branch.
    gui.app.undo();
    set_param(&mut gui, "h", 20.0);
    assert!(!gui.app.history.can_redo());
    gui.app.undo();
    assert_shows(&gui, &states[2]);
}

#[test]
fn undoing_a_switch_brings_back_the_design_and_its_file() {
    let dir = TempDir::new("undo_switch");
    let file = dir.file("mine.js", PLATE_JS);
    let gears_file = dir.file("gears.js", MESHING_GEARS_JS);
    let stand_file = dir.file("stand.js", PHONE_STAND_JS);
    let mut gui = Gui::new(PUSHED_JS);
    gui.app.open_script_file(&file).unwrap();
    set_param(&mut gui, "w", 30.0);
    gui.app.open_script_file(&gears_file).unwrap();
    gui.app.open_script_file(&stand_file).unwrap();
    set_param(&mut gui, "width", 80.0);

    gui.app.undo();
    assert_eq!(gui.app.current_file.as_deref(), Some(stand_file.as_path()));
    assert!(gui.app.params.is_empty());
    gui.app.undo();
    assert_eq!(gui.app.current_file.as_deref(), Some(gears_file.as_path()));
    assert_eq!(gui.app.script_editor, MESHING_GEARS_JS);
    let bounds = gui.app.assembly.bounds();
    assert!(near(gui.app.camera.target.to_array(), bounds.center()));
    gui.app.undo();
    assert_eq!(gui.app.active_script, PLATE_JS);
    assert_eq!(gui.app.params, overrides(&[("w", 30.0)]));
    assert_eq!(gui.app.current_file.as_deref(), Some(file.as_path()));
    gui.assert_consistent();

    // A file that this design was saved to since the change is not forgotten.
    let copy = dir.0.join("copy.js");
    gui.app.save_script_file(&copy).unwrap();
    gui.app.undo();
    assert!(gui.app.params.is_empty());
    assert_eq!(gui.app.current_file.as_deref(), Some(copy.as_path()));
    gui.app.undo();
    assert_eq!(gui.app.active_script, PUSHED_JS);
    assert_eq!(gui.app.current_file, None);
    gui.app.redo();
    assert_eq!(gui.app.active_script, PLATE_JS);
    assert_eq!(gui.app.current_file.as_deref(), Some(copy.as_path()));
    gui.assert_consistent();
}

#[test]
fn only_changes_can_be_undone() {
    let mut gui = Gui::new(PLATE_JS);
    gui.app.evaluate_script_text();
    gui.app.script_editor = "nonsense {{{".into();
    gui.app.evaluate_script_text();
    set_param(&mut gui, "w", 48.0);
    assert!(gui.app.eval_error.as_ref().unwrap().contains("too wide"));
    assert!(!gui.app.history.can_undo());

    // Text that was never evaluated outlasts undoing a parameter.
    set_param(&mut gui, "w", 30.0);
    gui.app.undo();
    assert_eq!(width(&gui), 20.0);
    assert_eq!(gui.app.script_editor, "nonsense {{{");
}

#[test]
fn history_is_bounded() {
    let mut gui = Gui::new(PLATE_JS);
    let last = MAX_UNDO_STEPS + 10;
    for step in 1..=last {
        set_param(&mut gui, "h", 1.0 + step as f64 / 10.0);
    }
    let mut undone = 0;
    while gui.app.history.can_undo() {
        gui.app.undo();
        undone += 1;
    }
    assert_eq!(undone, MAX_UNDO_STEPS);
    assert_eq!(gui.app.params["h"], 2.0);
    for _ in 0..undone {
        gui.app.redo();
    }
    assert_eq!(gui.app.params["h"], 1.0 + last as f64 / 10.0);
    assert!(!gui.app.history.can_redo());
}

#[test]
fn a_slider_drag_is_undone_at_once() {
    let mut gui = Gui::new(PLATE_JS);
    let drag = |gui: &mut Gui, stops: &[f32]| {
        let stops: Vec<Pos2> = stops.iter().map(|&share| on_slider(gui, share)).collect();
        gui.move_to(stops[0]);
        gui.button(stops[0], true);
        let mut widths = Vec::new();
        for &stop in &stops[1..] {
            gui.move_to(stop);
            widths.push(width(gui));
        }
        gui.button(stops[stops.len() - 1], false);
        widths
    };

    let widths = drag(&mut gui, &[0.25, 0.4, 0.5, 0.6]);
    assert!(widths.is_sorted() && widths[0] < widths[2], "{widths:?}");
    let first = width(&gui);
    drag(&mut gui, &[0.6, 0.7, 0.8]);
    let second = width(&gui);
    assert!(second > first && first > 20.0);

    gui.app.undo();
    assert_eq!(width(&gui), first);
    gui.app.undo();
    assert_eq!(width(&gui), 20.0);
    assert!(!gui.app.history.can_undo());
    gui.app.redo();
    gui.app.redo();
    assert_eq!(width(&gui), second);
    gui.assert_consistent();
}

#[test]
fn a_gesture_that_returns_to_its_start_leaves_nothing_to_undo() {
    let mut gui = Gui::new(PLATE_JS);
    set_param(&mut gui, "w", 25.0);
    let tick = |gui: &mut Gui, value: f64| {
        gui.app
            .edit_params_during(Some("w"), |p| _ = p.insert("w".to_owned(), value));
    };
    tick(&mut gui, 30.0);
    tick(&mut gui, 25.0);
    gui.app.undo();
    assert_eq!(width(&gui), 20.0);

    // It may also go on from there.
    gui.app.redo();
    for value in [30.0, 25.0, 35.0, 40.0] {
        tick(&mut gui, value);
    }
    gui.app.undo();
    assert_eq!(width(&gui), 25.0);
}

#[test]
fn typing_a_value_is_undone_at_once() {
    let mut gui = Gui::new(PLATE_JS);
    gui.click_text("20.0");
    for digit in ["3", "5"] {
        gui.frame_with(vec![Event::Text(digit.into())]);
    }
    assert_eq!(width(&gui), 35.0);
    // While the value is being typed, the keys belong to the text field.
    gui.press(Modifiers::COMMAND, Key::Y);
    assert!(gui.app.history.can_undo() && !gui.app.history.can_redo());
    gui.press(Modifiers::NONE, Key::Enter);
    gui.frame();
    assert_eq!(width(&gui), 35.0);

    gui.press(Modifiers::COMMAND, Key::Z);
    assert_eq!(width(&gui), 20.0);
    assert!(!gui.app.history.can_undo());
}

#[test]
fn keys_and_buttons_undo_and_redo() {
    let mut gui = Gui::new(PLATE_JS);
    let undo: [fn(&mut Gui); 1] = [|gui| gui.press(Modifiers::COMMAND, Key::Z)];
    let redo: [fn(&mut Gui); 2] = [
        |gui| gui.press(REDO, Key::Z),
        |gui| gui.press(Modifiers::COMMAND, Key::Y),
    ];
    // Nothing to undo or redo yet.
    undo.iter().chain(&redo).for_each(|act| act(&mut gui));
    assert_eq!(lock_state(&gui.app.shared).assembly_rev, 0);

    set_param(&mut gui, "w", 30.0);
    set_param(&mut gui, "w", 40.0);
    for undo in undo {
        for redo in redo {
            undo(&mut gui);
            assert_eq!(width(&gui), 30.0);
            redo(&mut gui);
            assert_eq!(width(&gui), 40.0);
        }
    }
    gui.assert_consistent();
}

#[test]
fn the_script_editor_keeps_its_own_undo() {
    let mut gui = Gui::new(PLATE_JS);
    set_param(&mut gui, "w", 30.0);
    gui.app.cad_drawer_tab = CadDrawerTab::Script;
    // Right-hand inspector drawer spans x ~= 1130..1440
    gui.click_at(Pos2::new(1250.0, 300.0));
    assert!(gui.ctx.text_edit_focused());
    gui.frame_with(vec![Event::Text("typed".into())]);
    assert!(gui.app.script_editor.contains("typed"));
    for modifiers in [Modifiers::COMMAND, REDO] {
        gui.press(modifiers, Key::Z);
        assert_eq!(width(&gui), 30.0);
    }

    // Elsewhere, the keys act on the design again.
    gui.click_at(Pos2::new(500.0, 470.0));
    assert!(!gui.ctx.text_edit_focused());
    gui.press(Modifiers::COMMAND, Key::Z);
    assert_eq!(width(&gui), 20.0);
}

#[test]
fn changes_by_mcp_are_steps_of_their_own() {
    let mut gui = Gui::new(PLATE_JS);
    set_param(&mut gui, "w", 30.0);
    gui.mcp_params(&[("w", 35.0)]);
    gui.frame();
    gui.mcp_script(PUSHED_JS);
    gui.frame();
    assert_eq!(gui.app.active_script, PUSHED_JS);

    for expected in [35.0, 30.0, 20.0] {
        gui.app.undo();
        assert_eq!(gui.app.active_script, PLATE_JS);
        assert_eq!(gui.app.script_editor, PLATE_JS);
        assert_eq!(width(&gui), expected);
        gui.assert_consistent();
    }
    for _ in 0..3 {
        gui.app.redo();
    }
    assert_eq!(gui.app.active_script, PUSHED_JS);
}

#[test]
fn undo_does_not_overwrite_a_concurrent_mcp_change() {
    let mut gui = Gui::new(PLATE_JS);
    set_param(&mut gui, "w", 30.0);
    gui.mcp_params(&[("h", 15.0)]);
    gui.app.undo();
    assert_eq!(gui.app.params, overrides(&[("h", 15.0), ("w", 30.0)]));
    assert!(
        gui.app
            .active_status()
            .is_some_and(|(_, is_error)| is_error)
    );
    gui.assert_consistent();

    gui.app.undo();
    assert_eq!(gui.app.params, overrides(&[("w", 30.0)]));
    gui.app.undo();
    assert!(gui.app.params.is_empty());
    gui.assert_consistent();
}
