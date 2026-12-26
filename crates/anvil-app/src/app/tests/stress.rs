//! Stress tab and heatmap.

use super::*;

/// A tall flagpole behind a payload, which is the first part.
const POLE_JS: &str = r#"
    const h = param("h", 80, { min: 10, max: 200 });
    assembly("pole")
      .payload("ball", box(10, 10, 10).translate(40, 0, 0), { mass_g: 50 })
      .part("pole", box(6, 6, h))
      .part("block", box(30, 30, 30).translate(-60, 0, 0));
"#;

fn analyzed(force_n: [f32; 3]) -> Gui {
    let mut gui = Gui::new(POLE_JS);
    gui.app.right_tab = RightTab::Stress;
    gui.app.stress_force_n = force_n;
    gui.click_text("Analyze Stress");
    assert_eq!(gui.app.stress_error, None);
    gui
}

/// The heatmap has one value per triangle of the only part in it.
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
}

#[test]
fn analysis_shows_a_heatmap_until_the_design_changes() {
    let changes: [fn(&mut Gui); 3] = [
        |gui| gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 90.0)),
        |gui| gui.mcp_params(&[("h", 90.0)]),
        |gui| {
            gui.app.script_editor = POLE_JS.replace("box(6, 6, h)", "box(7, 6, h)");
            gui.app.evaluate_script_text();
        },
    ];
    for change in changes {
        let mut gui = analyzed([0.0, -10.0, 0.0]);
        assert_heatmap_of(&gui, "pole");
        assert!(!gui.shows_text("OUTDATED"));

        change(&mut gui);
        assert!(gui.shows_text("OUTDATED"), "the report stays to compare");
        assert!(gui.app.render_options.stress_heatmap.is_none());

        // The heatmap does not come back for triangles of another mesh.
        gui.click_text("Show Heatmap");
        gui.click_text("Show Heatmap");
        assert!(gui.app.show_stress_heatmap);
        assert!(gui.app.render_options.stress_heatmap.is_none());

        gui.click_text("Analyze Stress");
        assert_heatmap_of(&gui, "pole");
        assert!(!gui.shows_text("OUTDATED"));
    }

    let mut gui = analyzed([0.0, -10.0, 0.0]);
    gui.app.load_example(&BUILT_IN_EXAMPLES[0]);
    assert!(gui.app.stress_run.is_none(), "a report of another design");
    assert!(gui.app.render_options.stress_heatmap.is_none());
    assert_eq!(gui.app.stress_part(), Some("stand"));
}

#[test]
fn heatmap_can_be_turned_off() {
    let mut gui = analyzed([0.0, -10.0, 0.0]);
    gui.click_text("Show Heatmap");
    assert!(gui.app.render_options.stress_heatmap.is_none());
    gui.click_text("Analyze Stress");
    assert!(gui.app.render_options.stress_heatmap.is_none());
    gui.click_text("Show Heatmap");
    assert_heatmap_of(&gui, "pole");
}

#[test]
fn first_printable_part_is_analyzed_unless_the_user_picks_another() {
    let mut gui = Gui::new(POLE_JS);
    assert_eq!(gui.app.stress_part(), Some("pole"));
    gui.app.right_tab = RightTab::Stress;
    // The first text is the name of the design, the second one the selected part.
    let texts = gui.texts();
    let (.., select) = texts.iter().rfind(|(text, ..)| text == "pole").unwrap();
    gui.click_at(*select);
    gui.click_text("block");
    assert_eq!(gui.app.stress_part(), Some("block"));
    gui.click_text("Analyze Stress");
    assert_heatmap_of(&gui, "block");

    // The choice outlasts edits for as long as the part exists.
    gui.app.edit_params(|p| _ = p.insert("h".to_owned(), 90.0));
    assert_eq!(gui.app.stress_part(), Some("block"));
    gui.app.script_editor = POLE_JS.replace("\"block\"", "\"brick\"");
    gui.app.evaluate_script_text();
    assert_eq!(gui.app.stress_part(), Some("pole"));
}

#[test]
fn other_loads_outdate_the_report() {
    let edits: [fn(&mut AnvilApp); 3] = [
        |app| app.stress_force_n[0] = 3.0,
        |app| app.stress_support = SupportMode::MaxZ,
        |app| app.stress_part_choice = Some("block".into()),
    ];
    for edit in edits {
        let mut gui = analyzed([0.0, -10.0, 0.0]);
        assert!(!gui.app.stress_outdated());
        edit(&mut gui.app);
        assert!(gui.app.stress_outdated());
        assert_heatmap_of(&gui, "pole");
    }
}

#[test]
fn unusable_loads_are_explained() {
    let mut gui = analyzed([0.0, -10.0, 0.0]);
    gui.app.stress_force_n = [0.0; 3];
    gui.click_text("Analyze Stress");
    assert!(gui.shows_text("other than zero"));
    assert!(gui.app.stress_run.is_none());
    assert!(gui.app.render_options.stress_heatmap.is_none());

    gui.app.stress_force_n = [5.0, 0.0, 0.0];
    gui.click_text("Analyze Stress");
    assert!(!gui.shows_text("other than zero"));
    assert_heatmap_of(&gui, "pole");
}

#[test]
fn report_colors_safety_factors_by_their_margin() {
    let green = Color32::from_rgb(74, 222, 128);
    let amber = Color32::from_rgb(251, 191, 36);
    let red = Color32::from_rgb(248, 113, 113);

    let factors = |gui: &Gui| {
        let report = &gui.app.stress_run.as_ref().unwrap().analysis.report;
        (report.safety_factor, report.layer_safety_factor)
    };
    // Stress is proportional to the force.
    let (_, layer_factor) = factors(&analyzed([0.0, -1.0, 0.0]));
    for (wanted, color) in [(3.0, green), (1.2, amber), (0.5, red)] {
        let mut gui = analyzed([0.0, -layer_factor / wanted, 0.0]);
        let (factor, layer_factor) = factors(&gui);
        assert!((layer_factor - wanted).abs() < 0.02, "{layer_factor}");
        assert_eq!(gui.text_color(&format!("{layer_factor:.2}")), color);
        assert!(factor > layer_factor, "layers are the weak spot");
        assert_eq!(gui.shows_text("Warnings ("), wanted < 1.5);

        let report = gui.app.stress_run.as_ref().unwrap().analysis.report.clone();
        let [x, y, z] = report.critical_point_mm;
        for shown in [
            format!("{:.2} MPa", report.max_stress_mpa),
            format!("{:.2} MPa", report.max_layer_peel_mpa),
            format!("({x:.1}, {y:.1}, {z:.1}) mm"),
        ] {
            assert!(gui.shows_text(&shown), "{shown}");
        }
    }
}

#[test]
fn legend_runs_from_blue_to_red() {
    let mut gui = Gui::new(POLE_JS);
    gui.app.right_tab = RightTab::Stress;
    let shapes = gui.shapes();
    let scale = shapes.iter().find_map(|shape| match shape {
        Shape::Mesh(mesh) if mesh.vertices.len() == 10 => Some(mesh),
        _ => None,
    });
    let scale = scale.expect("the color scale is drawn");
    assert!(scale.is_valid() && scale.indices.len() == 24);
    let (first, last) = (scale.vertices[0], scale.vertices[9]);
    assert!(first.pos.x < last.pos.x);
    assert!(first.color.b() > first.color.r() && last.color.r() > last.color.b());
    assert!(gui.shows_text("0%") && gui.shows_text("100%"));
}
