//! Build It tab and step preview.

use super::*;

/// Parts in three authored steps, of which the last one installs two at once.
const SHELF_JS: &str = r#"
    const w = param("w", 60, { min: 40, max: 100 });
    assembly("shelf")
      .part("base", box(w, 40, 5), { fixed: true, infill: 0.2 })
      .part("post", box(5, 5, 40).translate(0, 0, 5))
      .part("left", box(20, 5, 5).translate(10, 0, 5))
      .part("right", box(20, 5, 5).translate(35, 0, 5))
      .payload("book", box(10, 10, 30).translate(20, 20, 5), { mass_g: 200 })
      .bom("M3x12 bolt", 4, { spec: "ISO 4762", notes: "stainless" })
      .step("Lay the base", { parts: ["base"], instruction: "Put it on the desk." })
      .step("Bolt the post", {
        parts: ["post"], instruction: "Tighten it.", hardware: ["2x M3x12 bolt"],
      })
      .step("Add the arms", { parts: ["left", "right"], instruction: "Push them in." });
"#;

fn preview(script: &str) -> Gui {
    let mut gui = Gui::new(script);
    gui.click_text("Build It");
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
    gui.click_text("Step Preview");
    gui
}

fn opacities(gui: &Gui) -> Vec<(&str, f32)> {
    let overrides = gui.app.render_options.part_opacity_overrides.as_ref();
    let overrides = overrides.expect("the preview is on");
    overrides.iter().map(|(k, &v)| (k.as_str(), v)).collect()
}

fn highlight(gui: &Gui) -> Option<&str> {
    gui.app.render_options.highlight_part.as_deref()
}

#[test]
fn preview_installs_the_parts_step_by_step() {
    let mut gui = preview(SHELF_JS);
    let camera = gui.app.camera;
    let first = [
        ("base", 1.0),
        ("book", 0.0),
        ("left", 0.0),
        ("post", 0.0),
        ("right", 0.0),
    ];
    let second = [
        ("base", 0.30),
        ("book", 0.0),
        ("left", 0.0),
        ("post", 1.0),
        ("right", 0.0),
    ];
    let third = [
        ("base", 0.30),
        ("book", 0.0),
        ("left", 1.0),
        ("post", 0.30),
        ("right", 1.0),
    ];
    assert!(gui.shows_text("Step 1 of 3") && gui.shows_text("Lay the base"));
    assert_eq!(opacities(&gui), first);
    assert_eq!(highlight(&gui), Some("base"));
    gui.click_text("Prev");
    assert_eq!(gui.app.build_step, 0);

    gui.click_text("Next");
    assert!(gui.shows_text("Step 2 of 3") && gui.shows_text("Tighten it."));
    assert!(gui.shows_text("- 2x M3x12 bolt"));
    assert_eq!(opacities(&gui), second);
    assert_eq!(highlight(&gui), Some("post"));

    gui.click_text("Next");
    assert!(gui.shows_text("Step 3 of 3"));
    assert_eq!(opacities(&gui), third);
    assert_eq!(highlight(&gui), None, "two parts at once");
    gui.click_text("Next");
    assert_eq!(gui.app.build_step, 2);

    gui.click_text("Prev");
    assert_eq!(opacities(&gui), second);
    assert_eq!(gui.app.camera, camera, "the view holds still");

    gui.click_text("Step Preview");
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
    assert_eq!(highlight(&gui), None);
    assert!(gui.shows_text("Step 2 of 3"), "the text stays");
}

#[test]
fn preview_ends_when_its_controls_are_gone() {
    let leave: [fn(&mut Gui); 4] = [
        |gui| gui.click_text("Physics"),
        |gui| gui.app.right_panel_open = false,
        |gui| {
            gui.mcp(BridgeCommand::SetSimResult {
                result: sim_result("base", &[]),
                expected_design_hash: None,
            });
            gui.frame();
        },
        |gui| gui.app.load_example(&BUILT_IN_EXAMPLES[1]),
    ];
    for leave in leave {
        let mut gui = preview(SHELF_JS);
        gui.click_text("Next");
        assert_eq!(highlight(&gui), Some("post"));
        leave(&mut gui);
        gui.frame();
        assert!(gui.app.render_options.part_opacity_overrides.is_none());
        assert_eq!(highlight(&gui), None);
    }

    // Coming back continues where the user was, but not with another design.
    let mut gui = preview(SHELF_JS);
    gui.click_text("Next");
    gui.click_text("Physics");
    gui.click_text("Build It");
    assert_eq!(opacities(&gui)[3], ("post", 1.0));
    gui.app.load_example(&BUILT_IN_EXAMPLES[1]);
    gui.frame();
    assert!(!gui.app.build_preview && gui.app.build_step == 0);
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
}

#[test]
fn preview_follows_edits_of_the_design() {
    let mut gui = preview(SHELF_JS);
    gui.click_text("Next");
    gui.app.edit_params(|p| _ = p.insert("w".to_owned(), 70.0));
    gui.frame();
    assert_eq!(gui.app.build_step, 1);
    assert_eq!(opacities(&gui)[3], ("post", 1.0));

    let (shorter, _) = SHELF_JS.split_once(".step(\"Bolt").unwrap();
    gui.app.script_editor = shorter.to_owned();
    gui.app.evaluate_script_text();
    assert_eq!(gui.app.eval_error, None);
    assert_eq!(gui.app.build_step, 0);
    assert_eq!(opacities(&gui)[0], ("base", 1.0));
}

#[test]
fn preview_leaves_the_highlight_of_the_user_alone() {
    let mut gui = preview(SHELF_JS);
    gui.app.render_options.highlight_part = Some("left".into());
    gui.frame();
    assert_eq!(highlight(&gui), Some("left"));
    gui.click_text("Step Preview");
    assert_eq!(highlight(&gui), Some("left"));
}

#[test]
fn designs_without_steps_get_generated_ones() {
    let mut gui = preview(MESHING_GEARS_JS);
    assert!(gui.shows_text("No hardware declared"));
    assert_eq!(
        opacities(&gui),
        [
            ("base_plate", 1.0),
            ("gear_drive", 0.0),
            ("gear_driven", 0.0)
        ]
    );
    gui.click_text("Next");
    assert_eq!(
        opacities(&gui),
        [
            ("base_plate", 0.30),
            ("gear_drive", 1.0),
            ("gear_driven", 0.0)
        ]
    );

    // With nothing to build, nothing is hidden either.
    let mut gui = Gui::new(r#"assembly("a").payload("phone", box(9, 9, 9), { mass_g: 9 });"#);
    gui.app.right_tab = RightTab::BuildIt;
    gui.app.build_preview = true;
    assert!(gui.shows_text("Nothing to assemble."));
    assert!(gui.app.render_options.part_opacity_overrides.is_none());
}

#[test]
fn build_tab_lists_printed_parts_and_hardware() {
    let mut gui = Gui::new(SHELF_JS);
    gui.app.right_tab = RightTab::BuildIt;
    let total: f32 = gui
        .app
        .assembly
        .printable_parts()
        .map(|p| p.stats.mass_g)
        .sum();
    for text in [
        "Printed Parts (4)",
        &format!("Total filament: {total:.1} g"),
        "60.0 x 40.0 x 5.0",
        "Hardware (1)",
        "4x",
        "M3x12 bolt",
        "ISO 4762",
        "stainless",
    ] {
        assert!(gui.shows_text(text), "{text}");
    }
}

#[test]
fn build_guide_is_exported_as_markdown() {
    let dir = TempDir::new("guide");
    let mut gui = Gui::new(SHELF_JS);
    gui.app.right_tab = RightTab::BuildIt;
    gui.click_text("Export Build Guide (.md)");
    let file = dir.0.join("new/guide.md");
    match &mut gui.app.dialog {
        Some(FileDialogState::ExportGuide { path }) => {
            assert_eq!(path, "shelf_build_guide.md");
            *path = file.display().to_string();
        }
        other => panic!("unexpected {other:?}"),
    }
    gui.click_text("Export");
    assert!(gui.app.dialog.is_none(), "{:?}", gui.app.dialog_error);
    let guide = std::fs::read_to_string(&file).unwrap();
    assert_eq!(guide, gui.app.assembly.build_guide_markdown());
    assert!(guide.contains("Bolt the post"));
}
