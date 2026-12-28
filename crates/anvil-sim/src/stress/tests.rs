use super::*;
use crate::test_meshes::{
    assembly, box_mesh, cylinder_mesh, grid_solid, joint, part, part_at, sphere_mesh,
};
use anvil_core::{JointDef, Material, Pose};
use glam::Quat;

/// `count` equal steps from `from` to `to`.
fn steps(from: f32, to: f32, count: usize) -> Vec<f32> {
    (0..=count)
        .map(|i| from + (to - from) * i as f32 / count as f32)
        .collect()
}

/// 10 x 10 x 100 mm beam along Z, divided into 40 slices.
fn post_mesh() -> MeshData {
    let across = steps(-5.0, 5.0, 4);
    grid_solid(&across, &across, &steps(0.0, 100.0, 40), |_, _, _| true)
}

/// The same beam along X, on the bed.
fn beam_mesh() -> MeshData {
    let (y, z) = (steps(-5.0, 5.0, 4), steps(0.0, 10.0, 4));
    grid_solid(&steps(0.0, 100.0, 40), &y, &z, |_, _, _| true)
}

fn load(part: &str, force_n: [f32; 3], support: SupportMode) -> LoadCase {
    LoadCase {
        part: part.into(),
        force_n,
        point_mm: None,
        support,
        layer_normal: None,
        resolution: Default::default(),
        min_safety_factor: None,
    }
}

fn at(point: [f32; 3], load: LoadCase) -> LoadCase {
    LoadCase {
        point_mm: Some(point),
        ..load
    }
}

fn analyze(part: Part, load: LoadCase) -> StressAnalysis {
    analyze_jointed(vec![part], vec![], load)
}

fn analyze_jointed(parts: Vec<Part>, joints: Vec<JointDef>, load: LoadCase) -> StressAnalysis {
    let scene = assembly(parts, joints);
    let analysis = analyze_stress(&scene, &load).unwrap();
    let triangles = scene.part_by_name(&load.part).unwrap().mesh.indices.len();
    check_sound(&analysis, triangles);
    analysis
}

fn check_sound(analysis: &StressAnalysis, triangles: usize) {
    assert_eq!(analysis.severity_per_triangle.len(), triangles);
    let severity = analysis.severity_per_triangle.iter();
    assert!(severity.copied().all(|s| (0.0..=1.0).contains(&s)));
    let report = &analysis.report;
    // Non-finite numbers would turn into null, as would a missing value.
    let json = serde_json::to_string(report).unwrap();
    assert!(!json.contains("null"), "{json}");
    assert!(report.safety_factor <= 999.0 && report.layer_safety_factor <= 999.0);
    let layer_worst = report
        .max_layer_peel_mpa
        .hypot(3.0_f32.sqrt() * report.max_layer_shear_mpa)
        / report.effective_layer_yield_mpa;
    let worst = (report.max_stress_mpa / report.effective_yield_mpa).max(layer_worst);
    let hottest = analysis
        .severity_per_triangle
        .iter()
        .copied()
        .fold(0.0, f32::max);
    assert!(hottest <= worst.min(1.0) + 1e-4, "{hottest} {worst}");
}

fn assert_close(value: f32, expected: f32, tolerance: f32) {
    assert!(
        (value - expected).abs() <= tolerance * expected.abs(),
        "{value} instead of {expected}"
    );
}

/// Severities of the triangles whose center passes the filter.
fn severities(
    part: &Part,
    analysis: &StressAnalysis,
    filter: impl Fn([f32; 3]) -> bool,
) -> Vec<f32> {
    let mesh = part.mesh.transformed(part.initial_pose.to_mat4());
    let center = |tri: &[u32; 3]| -> [f32; 3] {
        std::array::from_fn(|k| {
            tri.iter()
                .map(|&v| mesh.positions[v as usize][k])
                .sum::<f32>()
                / 3.0
        })
    };
    let found: Vec<f32> = std::iter::zip(&mesh.indices, &analysis.severity_per_triangle)
        .filter(|(tri, _)| filter(center(tri)))
        .map(|(_, &severity)| severity)
        .collect();
    assert!(!found.is_empty(), "no triangle passes the filter");
    found
}

fn highest(values: Vec<f32>) -> f32 {
    values.into_iter().fold(0.0, f32::max)
}

#[test]
fn cantilever_matches_beam_theory() {
    // 6 F L / (b h²) = 6 MPa at the root, whichever way the beam points.
    let cases = [
        (post_mesh(), [10.0, 0.0, 0.0], SupportMode::MinZ, 2, 0.0),
        (post_mesh(), [0.0, -10.0, 0.0], SupportMode::Auto, 2, 0.0),
        (post_mesh(), [0.0, 10.0, 0.0], SupportMode::MaxZ, 2, 100.0),
        (beam_mesh(), [0.0, 0.0, -10.0], SupportMode::MinX, 0, 0.0),
        (beam_mesh(), [0.0, 10.0, 0.0], SupportMode::MaxX, 0, 100.0),
    ];
    for (mesh, force, support, axis, root) in cases {
        let beam = part("beam", mesh);
        let analysis = analyze(beam.clone(), load("beam", force, support));
        let report = &analysis.report;
        assert_close(report.max_stress_mpa, 6.0, 0.02);
        assert_close(report.safety_factor, 50.0 / 6.0, 0.02);
        assert!(
            (report.critical_point_mm[axis] - root).abs() < 2.0,
            "{report:?}"
        );
        assert!(
            (report.support_point_mm[axis] - root).abs() < 0.01,
            "{report:?}"
        );
        assert!(
            (report.load_point_mm[axis] - (100.0 - root)).abs() < 0.01,
            "{report:?}"
        );

        let near = |distance: f32, from: f32| {
            highest(severities(&beam, &analysis, |c| {
                (c[axis] - from).abs() < distance
            }))
        };
        let (at_root, at_middle, at_tip) =
            (near(3.0, root), near(3.0, 50.0), near(3.0, 100.0 - root));
        let overall = analysis
            .severity_per_triangle
            .iter()
            .copied()
            .fold(0.0, f32::max);
        assert_eq!(at_root, overall);
        assert_close(at_middle, 0.5 * at_root, 0.1);
        assert!(at_tip < 0.05 * at_root, "{at_tip} {at_root}");
        assert!(report.warnings.is_empty(), "{:?}", report.warnings);
    }
}

#[test]
fn coarse_mesh_gives_the_same_peak() {
    let beam = part("beam", box_mesh([0.0, -5.0, 0.0], [100.0, 5.0, 10.0]));
    let report = analyze(beam, load("beam", [0.0, 0.0, -10.0], SupportMode::MinX)).report;
    assert_close(report.max_stress_mpa, 6.0, 0.02);
}

#[test]
fn skew_bending_uses_the_principal_axes() {
    // A 10 x 20 mm profile, turned by 30° about its length.
    let mut beam = part("beam", box_mesh([-5.0, -10.0, 0.0], [5.0, 10.0, 100.0]));
    beam.initial_pose = Pose::from_pos_euler_deg([30.0, -10.0, 5.0], [0.0, 0.0, 30.0]);
    beam.recompute_stats();
    let report = analyze(beam, load("beam", [10.0, 0.0, 0.0], SupportMode::MinZ)).report;
    let (along_x, along_y) = (30.0_f32.to_radians().cos(), 30.0_f32.to_radians().sin());
    let expected = 6.0 * 1000.0 * (along_x / (20.0 * 100.0) + along_y / (10.0 * 400.0));
    assert_close(report.max_stress_mpa, expected, 0.02);
}

#[test]
fn hollow_section_and_direct_tension() {
    // Square tube, 10 mm outside and 8 mm inside, closed at its top.
    let across = [-5.0, -4.0, 4.0, 5.0];
    let tube = |i: usize, j: usize, k: usize| k == 1 || i != 1 || j != 1;
    let mesh = grid_solid(&across, &across, &[0.0, 98.0, 100.0], tube);
    let bent = analyze(
        part("tube", mesh.clone()),
        load("tube", [10.0, 0.0, 0.0], SupportMode::MinZ),
    );
    let modulus = (10_000.0 - 4096.0) / 12.0 / 5.0;
    assert_close(bent.report.max_stress_mpa, 1000.0 / modulus, 0.02);

    let pulled = analyze(
        part("tube", mesh.clone()),
        load("tube", [0.0, 0.0, 360.0], SupportMode::MinZ),
    );
    assert_close(pulled.report.max_stress_mpa, 10.0, 0.01);
    assert_close(pulled.report.max_layer_peel_mpa, 10.0, 0.01);
    // Pressure keeps the layers together.
    let pressed = analyze(
        part("tube", mesh),
        load("tube", [0.0, 0.0, -360.0], SupportMode::MinZ),
    );
    assert_close(pressed.report.max_stress_mpa, 10.0, 0.01);
    assert_eq!(pressed.report.max_layer_peel_mpa, 0.0);
    assert_eq!(pressed.report.layer_safety_factor, 999.0);
}

#[test]
fn sealed_cavity_weakens_the_section_around_it() {
    let across = [-5.0, -4.0, 4.0, 5.0];
    let mesh = grid_solid(&across, &across, &[0.0, 10.0, 90.0, 100.0], |i, j, k| {
        [i, j, k] != [1, 1, 1]
    });
    let report = analyze(
        part("box", mesh),
        load("box", [0.0, 0.0, 360.0], SupportMode::MinZ),
    )
    .report;
    assert_close(report.max_stress_mpa, 10.0, 0.01);
}

#[test]
fn twisted_shaft_matches_torsion_theory() {
    // The force passes beside a round post of 10 mm: 16 T / (π d³) at its surface.
    let post = part("post", cylinder_mesh(5.0, 0.0, 100.0, 64));
    let case = load("post", [0.0, 10.0, 0.0], SupportMode::MinZ);
    let report = analyze(post, at([400.0, 0.0, 100.0], case)).report;
    let twist = 16.0 * 4000.0 / (std::f32::consts::PI * 1000.0);
    let bending = 2.0 * 16.0 * 1000.0 / (std::f32::consts::PI * 1000.0);
    assert_close(
        report.max_stress_mpa,
        bending.hypot(3.0_f32.sqrt() * twist),
        0.02,
    );
    assert!(
        report.warnings.iter().any(|w| w.contains("395 mm away")),
        "{:?}",
        report.warnings
    );
}

/// The beam with a slot that leaves the lower 4 mm of it between x = 50 and `50 + width`.
fn notched_beam(width: f32) -> MeshData {
    let mut x = steps(0.0, 50.0, 20);
    x.extend(steps(50.0 + width, 100.0, 20));
    grid_solid(&x, &steps(-5.0, 5.0, 4), &[0.0, 4.0, 10.0], |i, _, k| {
        i != 20 || k == 0
    })
}

#[test]
fn notch_attracts_the_peak_however_narrow() {
    let case = || load("beam", [0.0, 0.0, -10.0], SupportMode::MinX);
    let plain = analyze(part("beam", beam_mesh()), case()).report;
    for width in [10.0, 0.3] {
        let beam = part("beam", notched_beam(width));
        let analysis = analyze(beam.clone(), case());
        let report = &analysis.report;
        // 6 F L / (b h²) over the remaining 4 mm.
        assert_close(report.max_stress_mpa, 6.0 * 500.0 / (10.0 * 16.0), 0.03);
        assert!(report.max_stress_mpa > 2.5 * plain.max_stress_mpa);
        let critical = report.critical_point_mm;
        assert!((49.9..50.1).contains(&critical[0]), "{critical:?}");
        assert!(critical[2] <= 4.01, "{critical:?}");
        let in_notch = highest(severities(&beam, &analysis, |c| {
            c[0] > 50.0 && c[0] < 50.0 + width && c[2] < 4.1
        }));
        let elsewhere = highest(severities(&beam, &analysis, |c| {
            c[0] < 49.9 || c[0] > 50.1 + width
        }));
        assert!(in_notch > 2.0 * elsewhere, "{in_notch} {elsewhere}");
    }
}

#[test]
fn layers_are_the_weak_spot_of_a_bent_post_but_not_of_a_flat_beam() {
    let post = analyze(
        part("post", post_mesh()),
        load("post", [30.0, 0.0, 0.0], SupportMode::MinZ),
    )
    .report;
    assert_close(post.max_layer_peel_mpa, 18.0, 0.02);
    assert_close(post.layer_safety_factor, 22.5 / 18.0, 0.02);
    assert!(post.layer_safety_factor < post.safety_factor);
    let [warning] = &post.warnings[..] else {
        panic!("one warning expected: {:?}", post.warnings);
    };
    assert!(
        warning.contains("delamination") && warning.contains("re-orient"),
        "{warning}"
    );

    let flat = analyze(
        part("beam", beam_mesh()),
        load("beam", [0.0, 0.0, -30.0], SupportMode::MinX),
    )
    .report;
    assert_close(flat.max_stress_mpa, post.max_stress_mpa, 0.01);
    assert_eq!(flat.max_layer_peel_mpa, 0.0);
    assert!(flat.warnings.is_empty(), "{:?}", flat.warnings);
}

#[test]
fn overload_is_reported_and_saturates_the_heatmap() {
    let case = load("post", [100.0, 0.0, 0.0], SupportMode::MinZ);
    let analysis = analyze(part("post", post_mesh()), case);
    let report = &analysis.report;
    assert!(report.safety_factor < 1.0 && report.layer_safety_factor < 1.0);
    assert!(
        report
            .warnings
            .iter()
            .any(|w| w.contains("expected to fail"))
    );
    assert!(
        report
            .warnings
            .iter()
            .any(|w| w.contains("expected to split"))
    );
    assert!(analysis.severity_per_triangle.contains(&1.0));

    // Metal has no layers to come apart.
    let mut steel = part("post", post_mesh());
    steel.material = Material::preset("steel");
    let case = load("post", [350.0, 0.0, 0.0], SupportMode::MinZ);
    let report = analyze(steel, case).report;
    assert!(
        report.safety_factor < 1.5 && report.warnings.len() == 1,
        "{report:?}"
    );
}

#[test]
fn infill_lowers_the_strength_of_prints_only() {
    let case = || load("post", [10.0, 0.0, 0.0], SupportMode::MinZ);
    let strength = |infill: f32, is_payload: bool| {
        let mut post = part("post", post_mesh());
        post.infill = infill;
        post.is_payload = is_payload;
        let report = analyze(post, case()).report;
        assert_close(report.max_stress_mpa, 6.0, 0.02);
        assert_close(report.safety_factor, report.effective_yield_mpa / 6.0, 0.02);
        (report.effective_yield_mpa, report.effective_layer_yield_mpa)
    };
    assert_eq!(strength(1.0, false), (50.0, 22.5));
    let (in_plane, across) = strength(0.2, false);
    assert_close(in_plane, 50.0 * 0.48, 1e-5);
    assert_close(across, 22.5 * 0.48, 1e-5);
    assert_eq!(strength(f32::NAN, false).0, 50.0 * 0.35);
    assert_eq!(strength(0.2, true), (50.0, 50.0));
}

/// Phone stand of 72 mm width: a base of 96 x 5 mm, a lip of 14 mm at its front and a back plate of
/// 5 mm that leans back by 25° from the vertical and is 90 mm high.
fn phone_stand() -> Part {
    let mut z = vec![0.0, 5.0, 12.0, 19.0];
    z.extend(steps(25.0, 95.0, 14));
    let y = [-48.0, -43.0, -29.0, -23.5, 0.0, 48.0];
    let mut mesh = grid_solid(&steps(-36.0, 36.0, 12), &y, &z, |_, j, k| {
        k == 0 || j == 2 || j == 0 && k < 3
    });
    for p in &mut mesh.positions {
        if p[1] > -40.0 && p[1] < -10.0 {
            p[1] += (p[2] - 5.0).max(0.0) * 25.0_f32.to_radians().tan();
        }
    }
    let mut stand = part("stand", mesh);
    stand.infill = 0.25;
    assert!(stand.stats.watertight);
    stand
}

#[test]
fn leaning_phone_stand_is_weakest_at_the_foot_of_its_back() {
    let stand = phone_stand();
    let analysis = analyze(
        stand.clone(),
        load("stand", [0.0, 10.0, 0.0], SupportMode::Auto),
    );
    let report = &analysis.report;
    assert_eq!(report.support_point_mm[2], 0.0);
    assert_close(report.load_point_mm[2], 95.0, 0.001);
    // A horizontal section of the plate is 72 x 5.5 mm. The cuts across the line from the support to
    // the load are neither horizontal nor square to the plate, and err on the safe side.
    let expected = 6.0 * 10.0 * 90.0 / (72.0 * 5.5 * 5.5);
    let excess = report.max_layer_peel_mpa / expected;
    assert!((0.97..1.12).contains(&excess), "{report:?}");
    assert!(report.max_stress_mpa >= report.max_layer_peel_mpa);
    assert!(
        (4.0..12.0).contains(&report.critical_point_mm[2]),
        "{report:?}"
    );
    assert!(report.layer_safety_factor < report.safety_factor);
    assert!(report.summary.contains("25% infill"), "{}", report.summary);

    let lip = highest(severities(&stand, &analysis, |c| {
        c[1] < -42.9 && c[2] > 5.1
    }));
    let foot = highest(severities(&stand, &analysis, |c| {
        c[1] > -30.0 && c[1] < -20.0 && c[2] > 5.1 && c[2] < 13.0
    }));
    let overall = analysis
        .severity_per_triangle
        .iter()
        .copied()
        .fold(0.0, f32::max);
    assert_eq!(lip, 0.0);
    assert_eq!(foot, overall);
}

/// Gallows: a post of 10 x 10 x 100 mm with an arm of 10 x 10 mm that reaches out to x = 85, on a
/// foot of 60 x 40 x 5 mm.
fn gallows() -> Part {
    let mut x = vec![-30.0, -5.0];
    x.extend(steps(5.0, 85.0, 16));
    let mut z = vec![0.0, 5.0];
    z.extend(steps(10.0, 90.0, 16));
    z.push(100.0);
    part(
        "gallows",
        grid_solid(&x, &[-20.0, -5.0, 5.0, 20.0], &z, |i, j, k| {
            k == 0 && i < 7 || j == 1 && (i == 1 || k == 18 && i > 1)
        }),
    )
}

#[test]
fn bracket_is_strained_in_its_post_and_in_its_arm() {
    let gallows = gallows();
    let case = at(
        [85.0, 0.0, 95.0],
        load("gallows", [0.0, 0.0, -5.0], SupportMode::Auto),
    );
    let analysis = analyze(gallows.clone(), case);
    let report = &analysis.report;
    // The whole post is bent by F · 85 mm and pressed by F.
    assert_close(report.max_stress_mpa, 6.0 * 425.0 / 1000.0 + 0.05, 0.02);
    assert_close(report.max_layer_peel_mpa, 6.0 * 425.0 / 1000.0 - 0.05, 0.02);
    let severity =
        |filter: &dyn Fn([f32; 3]) -> bool| highest(severities(&gallows, &analysis, filter));
    let post = severity(&|c| c[2] > 40.0 && c[2] < 60.0);
    assert_close(post, 2.5 / 22.5, 0.05);
    // The arm, along the layers, is bent by F · 80 mm at its root and by nothing at its tip.
    let arm = severity(&|c| c[0] > 5.0 && c[0] < 9.0 && c[2] > 90.0);
    assert_close(arm, 6.0 * 385.0 / 1000.0 / 50.0, 0.1);
    assert!(severity(&|c| c[0] > 82.0) < 0.1 * arm);
    assert!(severity(&|c| c[2] < 5.1 && c[0].abs() > 15.0) < 0.2 * post);
}

#[test]
fn joints_hold_a_part_in_auto_mode() {
    let arm = part("arm", beam_mesh());
    let base = part_at("base", box_mesh([0.0; 3], [5.0; 3]), [0.0, 0.0, -50.0]);
    let anchored = |kind: JointKind, x: f32| JointDef {
        anchor: [x, 0.0, 5.0],
        ..joint("j", kind, "base", "arm")
    };
    let solve = |joints: Vec<JointDef>, support: SupportMode| {
        let case = load("arm", [0.0, 0.0, -10.0], support);
        analyze_jointed(vec![base.clone(), arm.clone()], joints, case).report
    };
    // Held at the end, by a point inside the arm and by one next to it.
    for x in [0.0, 0.5, -3.0] {
        let report = solve(vec![anchored(JointKind::Revolute, x)], SupportMode::Auto);
        assert!(
            (report.support_point_mm[0] - x.max(0.0)).abs() < 1e-3,
            "{report:?}"
        );
        assert_close(report.load_point_mm[0], 100.0, 1e-3);
        assert_close(report.max_stress_mpa, 0.06 * (100.0 - x.max(0.0)), 0.02);
    }
    // A rigid joint has precedence, and gears hold nothing.
    let joints = vec![
        anchored(JointKind::Gear, 90.0),
        anchored(JointKind::Revolute, 0.0),
        anchored(JointKind::Fixed, 40.0),
    ];
    let report = solve(joints.clone(), SupportMode::Auto);
    assert_close(report.support_point_mm[0], 40.0, 1e-3);
    assert_close(report.max_stress_mpa, 3.6, 0.02);
    // An explicit support ignores the joints.
    let report = solve(joints, SupportMode::MinX);
    assert_close(report.max_stress_mpa, 6.0, 0.02);
    // A gear alone does not hold the arm, so it rests on its underside.
    let report = solve(vec![anchored(JointKind::Gear, 90.0)], SupportMode::Auto);
    assert_eq!(report.support_point_mm[2], 0.0);
}

#[test]
fn arm_on_a_pin_is_weakest_at_the_hole() {
    // The hole of 6 x 6 mm leaves two strips of 2 mm on either side of the pin.
    let mut x = vec![-8.0, -3.0, 3.0];
    x.extend(steps(8.0, 100.0, 20));
    let mesh = grid_solid(&x, &[-5.0, -3.0, 3.0, 5.0], &[0.0, 10.0], |i, j, _| {
        [i, j] != [1, 1]
    });
    let hinge = JointDef {
        anchor: [0.0, 0.0, 5.0],
        ..joint("pin", JointKind::Revolute, "ground", "arm")
    };
    let case = load("arm", [0.0, 0.0, -10.0], SupportMode::Auto);
    let report = analyze_jointed(vec![part("arm", mesh)], vec![hinge], case).report;
    assert_eq!(report.support_point_mm, [0.0, 0.0, 5.0]);
    assert_close(report.max_stress_mpa, 6.0 * 1000.0 / (4.0 * 100.0), 0.03);
    assert!(report.critical_point_mm[0].abs() < 1.0, "{report:?}");
}

#[test]
fn free_branch_and_overhang_carry_nothing() {
    // Two posts on one foot, of which only the left one is loaded halfway up.
    let mut z = vec![0.0, 5.0];
    z.extend(steps(10.0, 100.0, 18));
    let mesh = grid_solid(&[0.0, 10.0, 40.0, 50.0], &[0.0, 10.0], &z, |i, _, k| {
        k == 0 || i != 1
    });
    let fork = part("fork", mesh);
    let case = at(
        [0.0, 5.0, 50.0],
        load("fork", [10.0, 0.0, 0.0], SupportMode::BedContact),
    );
    let analysis = analyze(fork.clone(), case);
    assert_close(analysis.report.max_stress_mpa, 6.0 * 450.0 / 1000.0, 0.03);
    let severity =
        |filter: &dyn Fn([f32; 3]) -> bool| highest(severities(&fork, &analysis, filter));
    assert_eq!(severity(&|c| c[0] > 30.0 && c[2] > 5.1), 0.0);
    assert!(severity(&|c| c[0] < 11.0 && c[2] > 5.1 && c[2] < 10.0) > 0.1);
    assert!(severity(&|c| c[0] < 11.0 && c[2] > 65.0) < 1e-3);
}

#[test]
fn push_on_a_corner_does_not_count_the_corner_itself() {
    let case = load("post", [10.0, 0.0, 0.0], SupportMode::MinZ);
    let centered = analyze(part("post", post_mesh()), case.clone()).report;
    let corner = analyze(part("post", post_mesh()), at([5.0, 0.0, 100.0], case)).report;
    assert_close(corner.max_stress_mpa, centered.max_stress_mpa, 0.02);
    assert!(corner.critical_point_mm[2] < 1.0, "{corner:?}");
}

#[test]
fn load_on_the_support_does_not_bend_the_part() {
    let case = at([0.0; 3], load("post", [10.0, 0.0, 0.0], SupportMode::MinZ));
    let report = analyze(part("post", post_mesh()), case).report;
    assert!(report.max_stress_mpa < 0.5, "{report:?}");
    assert!(
        report
            .warnings
            .iter()
            .any(|w| w.contains("right at the support"))
    );
}

#[test]
fn winding_and_loose_shells_do_not_matter() {
    let case = || load("post", [10.0, 0.0, 0.0], SupportMode::MinZ);
    let mut inside_out = post_mesh();
    for tri in &mut inside_out.indices {
        tri.swap(0, 1);
    }
    let report = analyze(part("post", inside_out), case()).report;
    assert_close(report.max_stress_mpa, 6.0, 0.02);

    // A post imported as two blocks that touch but share no vertex.
    let mut stacked = box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 50.0]);
    let top = box_mesh([-5.0, -5.0, 50.0005], [5.0, 5.0, 100.0]);
    let first = stacked.positions.len() as u32;
    stacked.positions.extend(top.positions);
    stacked
        .indices
        .extend(top.indices.iter().map(|t| t.map(|v| v + first)));
    let report = analyze(part("post", stacked), case()).report;
    assert_close(report.max_stress_mpa, 6.0, 0.02);
}

#[test]
fn round_and_detailed_parts_work() {
    let ball = part_at("ball", sphere_mesh(20.0, 200), [0.0, 0.0, 20.0]);
    assert!(ball.mesh.indices.len() > 30_000);
    let analysis = analyze(ball, load("ball", [5.0, 0.0, 0.0], SupportMode::Auto));
    assert!(
        analysis.report.max_stress_mpa > 0.0,
        "{:?}",
        analysis.report
    );
}

#[test]
fn unusable_loads_are_errors() {
    let empty = part("empty", MeshData::default());
    let sheet = MeshData::new(
        vec![[0.0; 3], [9.0, 0.0, 0.0], [0.0, 9.0, 0.0]],
        vec![[0, 1, 2]],
    );
    let scene = assembly(
        vec![part("post", post_mesh()), empty, part("sheet", sheet)],
        vec![],
    );
    let push = [1.0, 0.0, 0.0];
    let auto = SupportMode::Auto;
    let error = |case: LoadCase| analyze_stress(&scene, &case).unwrap_err().to_string();
    let unknown = error(load("nope", push, auto));
    assert!(
        unknown.contains("nope") && unknown.contains("post"),
        "{unknown}"
    );
    assert!(error(load("empty", push, auto)).contains("no geometry"));
    assert!(error(load("sheet", push, auto)).contains("no solid cross-section"));
    assert!(error(load("post", [0.0; 3], auto)).contains("force"));
    assert!(error(load("post", [f32::NAN, 0.0, 1.0], auto)).contains("force"));
    assert!(error(load("post", [f32::INFINITY, 0.0, 1.0], auto)).contains("force"));
    let nowhere = at([0.0, f32::NAN, 0.0], load("post", push, auto));
    assert!(error(nowhere).contains("point"));

    // Extreme but finite loads still give finite numbers.
    analyze(
        part("post", post_mesh()),
        load("post", [f32::MAX, 0.0, 0.0], auto),
    );
    let far = at(
        [0.0, 0.0, f32::MAX],
        load("post", [f32::MAX, 0.0, 0.0], auto),
    );
    analyze(part("post", post_mesh()), far);
    analyze(
        part("post", post_mesh()),
        load("post", [1.0e-30, 0.0, 0.0], auto),
    );
}

#[test]
fn tilted_bar_standing_on_an_edge_does_not_spike_at_the_corner() {
    // 20 x 10 x 60 mm bar under 1 N lateral load: analytical root stress is 6 * 1 * 60 / (20 * 100)
    // = 0.18 MPa. Tilting the bar so it stands on its bottom edge must not produce a knife-edge
    // cross-section singularity at min Z.
    for tilt_deg in [0.0_f32, 5.0, 20.0, 45.0, 60.0] {
        let mut bar = part("bar", box_mesh([-10.0, -5.0, 0.0], [10.0, 5.0, 60.0]));
        bar.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [tilt_deg, 0.0, 0.0]);
        bar.recompute_stats();
        let analysis = analyze(bar, load("bar", [0.0, 1.0, 0.0], SupportMode::BedContact));
        let stress = analysis.report.max_stress_mpa;
        assert!(
            stress < 1.0 && stress > 0.05,
            "tilt {tilt_deg}° gave unexpected stress {stress} MPa: {:?}",
            analysis.report
        );
        assert!(
            analysis.report.safety_factor > 10.0,
            "tilt {tilt_deg}° should not fail under 1 N: {:?}",
            analysis.report
        );
    }
}

/// Corners of the display mesh, triangle by triangle.
fn field_triangles(analysis: &StressAnalysis) -> Vec<[Vec3; 3]> {
    let field = analysis.stress_field.as_ref().unwrap();
    assert_eq!(field.positions.len(), field.severity.len());
    assert_eq!(field.positions.len(), field.normals.len());
    let (triangles, rest) = field.positions.as_chunks::<3>();
    assert!(rest.is_empty());
    triangles.iter().map(|t| t.map(Vec3::from)).collect()
}

fn longest_edge(triangles: &[[Vec3; 3]]) -> f32 {
    let longest = |[a, b, c]: &[Vec3; 3]| a.distance(*b).max(b.distance(*c)).max(c.distance(*a));
    triangles.iter().map(longest).fold(0.0, f32::max)
}

/// Checks that every edge in the plane z = 0 away from its rim has a triangle on both sides, so
/// that no corner of one lies in the middle of an edge of another.
fn assert_seamless_at_the_bottom(triangles: &[[Vec3; 3]], is_rim: impl Fn(Vec3) -> bool) {
    let mut sides: std::collections::HashMap<[[u32; 3]; 2], (usize, Vec3)> = Default::default();
    for t in triangles.iter().filter(|t| t.iter().all(|p| p.z == 0.0)) {
        for (p, q) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let mut key = [p, q].map(|v| (v + 0.0).to_array().map(f32::to_bits));
            key.sort_unstable();
            sides.entry(key).or_insert((0, 0.5 * (p + q))).0 += 1;
        }
    }
    assert!(!sides.is_empty());
    for (count, middle) in sides.into_values() {
        assert!(count == 2 || count == 1 && is_rim(middle), "{count} at {middle}");
    }
}

#[test]
fn resolution_sets_the_density_of_the_display_mesh_and_the_cuts() {
    let run = |resolution| {
        let case = LoadCase {
            resolution,
            ..load("beam", [0.0, 0.0, -10.0], SupportMode::MinX)
        };
        let beam = part("beam", box_mesh([0.0, -5.0, 0.0], [100.0, 5.0, 10.0]));
        analyze(beam, case)
    };
    let mut previous = 0;
    for (resolution, min_edge, max_tris) in [
        (StressResolution::Fast, 3.0, 16_000),
        (StressResolution::Standard, 1.8, 48_000),
        (StressResolution::Fine, 1.0, 120_000),
    ] {
        let analysis = run(resolution);
        let triangles = field_triangles(&analysis);
        assert!(triangles.len() > previous, "{resolution:?}");
        assert!(triangles.len() <= max_tris, "{resolution:?}");
        assert!(longest_edge(&triangles) <= min_edge, "{resolution:?}");
        previous = triangles.len();
        // 6 F L / (b h²)
        assert_close(analysis.report.max_stress_mpa, 6.0, 0.02);
    }

    let [fast, standard, fine] = [
        StressResolution::Fast,
        StressResolution::Standard,
        StressResolution::Fine,
    ]
    .map(|resolution| {
        let beam = part("beam", box_mesh([0.0, -5.0, 0.0], [100.0, 5.0, 10.0]));
        let mesh = beam.mesh;
        let surface = Surface::new(&mesh).unwrap();
        let problem = Problem {
            surface: &surface,
            force: DVec3::NEG_Z,
            load: &Region::face(&surface, 0, true),
            support: &Region::face(&surface, 0, false),
            fused: false,
            slicing: Detail::of(resolution).slicing,
        };
        Cuts::new(&problem, DVec3::X).unwrap().sections.len()
    });
    assert!(fast < standard && standard < fine, "{fast} {standard} {fine}");
}

#[test]
fn large_flat_face_of_a_detailed_mesh_is_divided_evenly() {
    // The rim of the disc has thousands of facets, and its bottom consists of slivers that all meet
    // in the middle.
    let mut plate = part("plate", cylinder_mesh(60.0, 0.0, 4.0, 4000));
    plate.recompute_stats();
    let source = plate.mesh.indices.len();
    assert!(source > 15_000);
    let mut counts = Vec::new();
    for resolution in [
        StressResolution::Fast,
        StressResolution::Standard,
        StressResolution::Fine,
    ] {
        let case = LoadCase {
            resolution,
            ..load("plate", [0.0, 0.0, -5.0], SupportMode::MinX)
        };
        let analysis = analyze(plate.clone(), case);
        let triangles = field_triangles(&analysis);
        let budget = Detail::of(resolution).max_tris.max(source + 16_000);
        assert!(triangles.len() <= budget, "{resolution:?}");
        assert!(triangles.len() > source, "{resolution:?}");
        assert_seamless_at_the_bottom(&triangles, |p| p.truncate().length() > 59.9);
        counts.push((triangles.len(), longest_edge(&triangles)));
    }
    // Halving equal slivers only gives steps of a factor of two.
    assert!(counts.is_sorted_by(|a, b| a.0 <= b.0 && a.1 >= b.1), "{counts:?}");
    assert!(counts[0].0 < counts[2].0, "{counts:?}");
}

#[test]
fn two_triangle_backplate_next_to_dense_corners_gets_no_seam() {
    // The bottom and the top are two triangles each, while the rest of the mesh is a detailed ball
    // that comes first in the index order.
    let mut mesh = sphere_mesh(5.0, 112);
    for p in &mut mesh.positions {
        p[2] += 40.0;
    }
    let first = mesh.positions.len() as u32;
    let plate = box_mesh([-80.0, -40.0, 0.0], [80.0, 40.0, 3.0]);
    mesh.positions.extend(&plate.positions);
    let shifted = plate.indices.iter().map(|t| t.map(|v| v + first));
    mesh.indices.extend(shifted);
    mesh.recompute_normals();
    assert!(mesh.indices.len() > 12_000);
    let mut previous = (0, f32::INFINITY);
    for (resolution, coarsest) in [
        (StressResolution::Fast, 5.0),
        (StressResolution::Standard, 3.0),
        (StressResolution::Fine, 1.5),
    ] {
        let case = LoadCase {
            resolution,
            ..load("case", [0.0, 0.0, -5.0], SupportMode::MinX)
        };
        let triangles = field_triangles(&analyze(part("case", mesh.clone()), case));
        assert_seamless_at_the_bottom(&triangles, |p| p.x.abs() == 80.0 || p.y.abs() == 40.0);
        let current = (triangles.len(), longest_edge(&triangles));
        assert!(current.0 > previous.0 && current.1 < previous.1, "{current:?} {previous:?}");
        assert!(current.1 <= coarsest, "{resolution:?}: {current:?}");
        previous = current;
    }
}

#[test]
fn unusable_corners_do_not_stop_the_division() {
    let mut mesh = post_mesh();
    let first = mesh.positions.len() as u32;
    mesh.positions
        .extend([[f32::NAN, 0.0, 0.0], [f32::INFINITY, 0.0, 9.0]]);
    mesh.indices.extend([[0, 1, first], [0, 1, first + 1]]);
    let detail = Detail::of(StressResolution::Standard);
    assert_eq!(uniform_edge_length(&mesh, &detail), detail.min_edge);

    let push = || load("post", [1.0, 0.0, 0.0], SupportMode::BedContact);
    let damaged = field_triangles(&analyze(part("post", mesh), push()));
    let sound = field_triangles(&analyze(part("post", post_mesh()), push()));
    assert_eq!(damaged.len(), sound.len());
}

/// A beam held by a rigid joint, which can be turned about the origin along with its load and its
/// print direction.
struct Cantilever {
    mesh: MeshData,
    anchor: Vec3,
    point: Vec3,
    force: Vec3,
    print_up: Vec3,
}

impl Cantilever {
    /// 10 x 10 x 100 mm along a horizontal axis on the bed, with 30 N on its tip.
    fn along(direction: Vec3, force: Vec3, print_up: Vec3) -> Self {
        let mesh = if direction == Vec3::X {
            beam_mesh()
        } else {
            let (x, z) = (steps(-5.0, 5.0, 4), steps(0.0, 10.0, 4));
            grid_solid(&x, &steps(0.0, 100.0, 40), &z, |_, _, _| true)
        };
        let anchor = Vec3::Z * 5.0;
        Self {
            mesh,
            anchor,
            point: anchor + direction * 100.0,
            force: force * 30.0,
            print_up,
        }
    }

    /// Analyzes the turned beam, with the direction of its layers set on the load or on the part.
    fn analyze(&self, rotation: Quat, on_load: bool) -> StressAnalysis {
        let turned = |v: Vec3| (rotation * v).to_array();
        let mut beam = part("beam", self.mesh.clone());
        beam.initial_pose.rotation = rotation.to_array();
        beam.recompute_stats();
        let hold = JointDef {
            anchor: turned(self.anchor),
            ..joint("hold", JointKind::Fixed, "ground", "beam")
        };
        let mut case = at(
            turned(self.point),
            load("beam", turned(self.force), SupportMode::Auto),
        );
        if on_load {
            case.layer_normal = Some(turned(self.print_up));
        } else {
            beam.print_up = Some(self.print_up.to_array());
        }
        analyze_jointed(vec![beam], vec![hold], case)
    }
}

#[test]
fn turning_a_part_with_its_layers_changes_nothing() {
    let close = |a: f32, b: f32| (a - b).abs() <= 1e-3 * b.abs().max(1.0);
    let rotations = [
        Quat::from_rotation_x(64.0_f32.to_radians()),
        Quat::from_rotation_x(-20.0_f32.to_radians()),
        Quat::from_rotation_y(45.0_f32.to_radians()),
        Quat::from_euler(glam::EulerRot::XYZ, 0.4, -1.1, 2.0),
    ];
    for direction in [Vec3::X, Vec3::Y] {
        // The layers run along the beam, across it, and at an angle to it.
        for (print_up, peel) in [
            (Vec3::Z, 0.0),
            (direction, 18.0),
            (direction * 0.6 + Vec3::Z * 0.8, 18.0 * 0.36),
        ] {
            for force in [Vec3::Z, Vec3::NEG_Z] {
                let beam = Cantilever::along(direction, force, print_up);
                let flat = beam.analyze(Quat::IDENTITY, false);
                assert_close(flat.report.max_stress_mpa, 18.0, 0.02);
                assert!(
                    close(flat.report.max_layer_peel_mpa, peel),
                    "{:?}",
                    flat.report
                );
                for rotation in rotations {
                    for on_load in [false, true] {
                        let tilted = beam.analyze(rotation, on_load);
                        let normal = Vec3::from(tilted.report.layer_normal);
                        assert!(normal.distance(rotation * print_up) < 1e-5, "{normal}");
                        let key = |a: &StressAnalysis| {
                            let r = &a.report;
                            [
                                r.max_stress_mpa,
                                r.max_layer_peel_mpa,
                                r.safety_factor,
                                r.layer_safety_factor,
                                highest(a.severity_per_triangle.clone()),
                                highest(a.stress_field.as_ref().unwrap().severity.clone()),
                            ]
                        };
                        let (now, before) = (key(&tilted), key(&flat));
                        assert!(
                            std::iter::zip(now, before).all(|(a, b)| close(a, b)),
                            "{direction} {print_up} {rotation}: {now:?} instead of {before:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn tilted_layers_are_cut_along_their_own_planes() {
    let tilted = DVec3::new(0.0, 0.6, 0.8);
    let directions = cutting_directions(DVec3::X, tilted);
    assert_eq!(directions.len(), 8);
    assert!(directions.contains(&tilted) && directions.contains(&-tilted));
    // World axes and the main axis are not repeated.
    assert_eq!(cutting_directions(DVec3::X, DVec3::Z).len(), 6);
    assert_eq!(cutting_directions(tilted, DVec3::NEG_Z).len(), 7);
    assert_eq!(cutting_directions(tilted, tilted).len(), 8);
}

#[test]
fn layers_are_horizontal_by_default() {
    let solve = |layer_normal: Option<[f32; 3]>| {
        let case = LoadCase {
            layer_normal,
            ..load("stand", [0.0, 10.0, 0.0], SupportMode::Auto)
        };
        analyze(phone_stand(), case)
    };
    let default = solve(None);
    assert_eq!(default.report.layer_normal, [0.0, 0.0, 1.0]);
    // Only the direction matters.
    for normal in [[0.0, 0.0, 1.0], [0.0, 0.0, 20.0]] {
        let explicit = solve(Some(normal));
        assert_eq!(
            serde_json::to_string(&explicit.report).unwrap(),
            serde_json::to_string(&default.report).unwrap()
        );
        assert_eq!(
            explicit.severity_per_triangle,
            default.severity_per_triangle
        );
        assert_eq!(
            explicit.stress_field.unwrap().severity,
            default.stress_field.as_ref().unwrap().severity
        );
    }
}

#[test]
fn layer_normal_of_the_load_overrides_the_print_direction_of_the_part() {
    let solve = |print_up: Option<[f32; 3]>, layer_normal: Option<[f32; 3]>| {
        let mut post = part("post", post_mesh());
        post.print_up = print_up;
        let case = LoadCase {
            layer_normal,
            ..load("post", [30.0, 0.0, 0.0], SupportMode::MinZ)
        };
        analyze(post, case).report
    };
    let lying = solve(Some([0.0, 5.0, 0.0]), None);
    assert_eq!(lying.layer_normal, [0.0, 1.0, 0.0]);
    assert_eq!(lying.max_layer_peel_mpa, 0.0);
    assert!(lying.warnings.is_empty(), "{:?}", lying.warnings);

    let standing = solve(Some([0.0, 5.0, 0.0]), Some([0.0, 0.0, 2.0]));
    assert_eq!(standing.layer_normal, [0.0, 0.0, 1.0]);
    assert_close(standing.max_layer_peel_mpa, 18.0, 0.02);
    assert!(
        standing.warnings.iter().any(|w| w.contains("delamination")),
        "{:?}",
        standing.warnings
    );
}

#[test]
fn unusable_layer_directions_are_errors() {
    let solve = |print_up: Option<[f32; 3]>, layer_normal: Option<[f32; 3]>| {
        let mut post = part("post", post_mesh());
        post.print_up = print_up;
        let case = LoadCase {
            layer_normal,
            ..load("post", [1.0, 0.0, 0.0], SupportMode::MinZ)
        };
        analyze_stress(&assembly(vec![post], vec![]), &case).map_err(|e| e.to_string())
    };
    for bad in [
        [0.0; 3],
        [0.0, 1.0e-7, 0.0],
        [f32::NAN, 0.0, 1.0],
        [0.0, f32::INFINITY, 0.0],
    ] {
        let error = solve(None, Some(bad)).unwrap_err();
        assert!(
            error.contains("layer_normal") && error.contains("'post'"),
            "{error}"
        );
        let error = solve(Some(bad), None).unwrap_err();
        assert!(
            error.contains("print_up") && error.contains("'post'"),
            "{error}"
        );
        // The load has precedence, for better or worse.
        assert!(solve(Some(bad), Some([0.0, 0.0, 1.0])).is_ok());
        assert!(solve(Some([0.0, 0.0, 1.0]), Some(bad)).is_err());
    }
    assert!(solve(None, Some([f32::MAX; 3])).is_ok());
}

#[test]
fn print_up_rotates_with_initial_pose() {
    let mut flat = part("beam", beam_mesh());
    flat.print_up = Some([0.0, 0.0, 1.0]);
    let flat_report = analyze(
        flat.clone(),
        load("beam", [0.0, 0.0, -10.0], SupportMode::MinX),
    )
    .report;
    assert_eq!(flat_report.max_layer_peel_mpa, 0.0);

    // Rotate the same flat-printed beam 90 deg around Y via initial_pose; print_up stays local [0,0,1]
    // and rotates into world [-1,0,0], so bending still runs cleanly along the print layers.
    let mut tilted = flat;
    tilted.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [0.0, -90.0, 0.0]);
    tilted.recompute_stats();
    let tilted_report = analyze(
        tilted,
        load("beam", [10.0, 0.0, 0.0], SupportMode::MinZ),
    )
    .report;
    assert_close(tilted_report.layer_normal[0], -1.0, 1e-4);
    assert!(tilted_report.max_layer_peel_mpa < 1e-4, "{:?}", tilted_report);
    assert_close(
        tilted_report.layer_safety_factor,
        flat_report.layer_safety_factor,
        1e-3,
    );
}

#[test]
fn multi_member_frame_and_disconnected_shells_lower_confidence() {
    // Two-legged portal frame (two 6 x 10 mm legs separated by a 28 mm air gap, joined by a top
    // bar) splits cross-sections across most of the load-to-support span.
    let frame = grid_solid(
        &[0.0, 6.0, 34.0, 40.0],
        &[0.0, 10.0],
        &steps(0.0, 50.0, 20),
        |i, _, k| i != 1 || k >= 18,
    );
    let report = analyze(
        part("frame", frame),
        load("frame", [10.0, 0.0, 0.0], SupportMode::MinZ),
    )
    .report;
    assert_eq!(report.confidence, StressConfidence::Low, "{report:?}");
    assert!(
        report.warnings.iter().any(|w| w.contains("multiple load-bearing members")),
        "{:?}",
        report.warnings
    );

    // A hollow tube stays a single monolithic cross-section (1 outer loop + 1 cavity) => Approximate.
    let tube = grid_solid(
        &[-5.0, -4.0, 4.0, 5.0],
        &[-5.0, -4.0, 4.0, 5.0],
        &[0.0, 98.0, 100.0],
        |i, j, k| k == 1 || i != 1 || j != 1,
    );
    let tube_report = analyze(
        part("tube", tube),
        load("tube", [10.0, 0.0, 0.0], SupportMode::MinZ),
    )
    .report;
    assert_eq!(tube_report.confidence, StressConfidence::Approximate, "{tube_report:?}");

    // Disconnected shells between load and support set Low confidence and warn explicitly.
    let mut disconnected = box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 20.0]);
    let upper = box_mesh([-5.0, -5.0, 30.0], [5.0, 5.0, 50.0]);
    let base = disconnected.positions.len() as u32;
    disconnected.positions.extend(upper.positions);
    disconnected
        .indices
        .extend(upper.indices.iter().map(|t| t.map(|v| v + base)));
    let disc_report = analyze(
        part("disc", disconnected),
        load("disc", [10.0, 0.0, 0.0], SupportMode::MinZ),
    )
    .report;
    assert_eq!(disc_report.confidence, StressConfidence::Low);
    assert!(
        disc_report.warnings.iter().any(|w| w.contains("disconnected mesh shells")),
        "{:?}",
        disc_report.warnings
    );
}

#[test]
fn interlayer_shear_is_captured_on_short_vertical_peg() {
    // 10 x 10 x 6 mm vertical peg printed along Z, loaded in strong horizontal shear near its root.
    let peg = part("peg", box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 6.0]));
    let report = analyze(
        peg,
        at([0.0, 0.0, 2.0], load("peg", [800.0, 0.0, 0.0], SupportMode::MinZ)),
    )
    .report;
    // Transverse shear on 100 mm² = 1.5 * 800 / 100 = 12 MPa; sqrt(3) * 12 ≈ 20.8 MPa vs 22.5 MPa layer yield.
    assert!(report.max_layer_shear_mpa > 10.0, "{report:?}");
    assert!(
        report.layer_safety_factor < 1.5,
        "interlayer shear should lower layer_safety_factor below 1.5, got {:?}",
        report
    );
    assert!(
        report.warnings.iter().any(|w| w.contains("delamination") && w.contains("shear")),
        "{:?}",
        report.warnings
    );
    assert!(report.summary.contains("layer shear"), "{}", report.summary);
}

#[test]
fn cantilever_deflection_and_euler_buckling_match_theory() {
    // 10 x 10 x 100 mm solid PLA cantilever (E = 3500 MPa, I = 833.33 mm⁴) under 10 N transverse tip load:
    // delta_bend = F L³ / (3 E I) = 10 * 1e6 / (3 * 3500 * 833.333) = 1.143 mm (+ tiny shear ~0.01 mm).
    let beam = part("beam", beam_mesh());
    let bent = analyze(
        beam,
        load("beam", [0.0, 0.0, -10.0], SupportMode::MinX),
    )
    .report;
    let delta = bent.max_deflection_mm.expect("deflection should be computed");
    assert!((delta - 1.15).abs() < 0.08, "expected ~1.15 mm deflection, got {delta}");
    assert_eq!(bent.buckling_load_n, None);
    assert_eq!(bent.buckling_safety_factor, None);

    // Large deflection (> 5% of span) triggers an advisory warning.
    let flexy = part("beam", beam_mesh());
    let big_flex = analyze(
        flexy,
        load("beam", [0.0, 0.0, -60.0], SupportMode::MinX),
    )
    .report;
    assert!(big_flex.max_deflection_mm.unwrap() > 5.0, "{big_flex:?}");
    assert!(
        big_flex.warnings.iter().any(|w| w.contains("deflection")),
        "{:?}",
        big_flex.warnings
    );

    // Slender 6 x 6 x 120 mm solid PLA column (I = 6^4 / 12 = 108 mm⁴, E = 3500 MPa):
    // Fixed-free Euler P_cr = π² * 3500 * 108 / (2 * 120)² = 64.77 N.
    let col = part("col", box_mesh([-3.0, -3.0, 0.0], [3.0, 3.0, 120.0]));
    let compressed = analyze(
        col.clone(),
        load("col", [0.0, 0.0, -60.0], SupportMode::MinZ),
    )
    .report;
    let p_cr = compressed.buckling_load_n.expect("compression should compute buckling");
    assert_close(p_cr, 64.77, 0.05);
    assert_close(compressed.buckling_safety_factor.unwrap(), p_cr / 60.0, 0.02);
    assert!(
        compressed.warnings.iter().any(|w| w.contains("buckl")),
        "{:?}",
        compressed.warnings
    );

    // Tension leaves buckling_load_n == None.
    let pulled = analyze(col, load("col", [0.0, 0.0, 60.0], SupportMode::MinZ)).report;
    assert_eq!(pulled.buckling_load_n, None);
    assert_eq!(pulled.buckling_safety_factor, None);

    // Rotated transverse beam leaves buckling_load_n == None despite floating-point rotation noise.
    let angle = 37.0_f32.to_radians();
    let rot_z = glam::Quat::from_rotation_z(angle);
    let mut rotated_mesh = beam_mesh();
    for p in &mut rotated_mesh.positions {
        *p = (rot_z * glam::Vec3::from(*p)).to_array();
    }
    for n in &mut rotated_mesh.normals {
        *n = (rot_z * glam::Vec3::from(*n)).to_array();
    }
    let perp = (rot_z * glam::Vec3::Y * -10.0).to_array();
    let mut rot_load = load("rot", perp, SupportMode::MinX);
    rot_load.point_mm = Some((rot_z * glam::Vec3::new(100.0, 0.0, 5.0)).to_array());
    let rot_rep = analyze(part("rot", rotated_mesh), rot_load).report;
    assert_eq!(rot_rep.buckling_load_n, None);
    assert_eq!(rot_rep.buckling_safety_factor, None);
}

#[test]
fn auto_support_handles_joint_parents_fixed_parts_and_custom_min_sf() {
    let arm = part("arm", beam_mesh());
    let mut wall = part_at("wall", box_mesh([0.0; 3], [5.0; 3]), [0.0, 0.0, -50.0]);
    wall.fixed = true;
    // Non-fixed `arm` is the PARENT of a Fixed joint to `fixed: true` `wall`: Auto must anchor at it.
    let weld = JointDef {
        anchor: [20.0, 0.0, 5.0],
        ..joint("mount", JointKind::Fixed, "arm", "wall")
    };
    let rep = analyze_jointed(
        vec![arm.clone(), wall.clone()],
        vec![weld],
        load("arm", [0.0, 0.0, -10.0], SupportMode::Auto),
    )
    .report;
    assert_eq!(rep.support_source, "fixed_joint:mount");
    assert_eq!(rep.load_source, "longest_lever_face");
    assert_close(rep.support_point_mm[0], 20.0, 1e-3);

    // A `fixed: true` parent of a moving hinge still supports on bed_contact (not on its moving child).
    let hinge = JointDef {
        anchor: [20.0, 0.0, 5.0],
        ..joint("h", JointKind::Revolute, "wall", "arm")
    };
    let wall_rep = analyze_jointed(
        vec![wall, arm],
        vec![hinge],
        load("wall", [1.0, 0.0, 0.0], SupportMode::Auto),
    )
    .report;
    assert_eq!(wall_rep.support_source, "bed_contact");
    assert_eq!(wall_rep.load_source, "opposite_face");

    // Custom min_safety_factor overrides the 1.5 advisory threshold and rejects <= 0 / NaN.
    let beam = part("beam", beam_mesh());
    // 10 x 10 x 100 mm PLA under 30 N => 18 MPa, SF = 50/18 = 2.78.
    let strict = LoadCase {
        min_safety_factor: Some(3.5),
        ..load("beam", [0.0, 0.0, -30.0], SupportMode::MinX)
    };
    let strict_rep = analyze(beam.clone(), strict).report;
    assert_eq!(strict_rep.min_safety_factor, Some(3.5));
    assert!(
        strict_rep.warnings.iter().any(|w| w.contains("target 3.50")),
        "{:?}",
        strict_rep.warnings
    );

    let relaxed = LoadCase {
        min_safety_factor: Some(1.1),
        ..load("beam", [0.0, 0.0, -70.0], SupportMode::MinX)
    };
    // 42 MPa => SF = 50/42 = 1.19 > 1.1 (no strength warning).
    let relaxed_rep = analyze(beam.clone(), relaxed).report;
    assert!(
        !relaxed_rep.warnings.iter().any(|w| w.contains("safety factor")),
        "{:?}",
        relaxed_rep.warnings
    );

    let scene = assembly(vec![beam], vec![]);
    for bad in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        let case = LoadCase {
            min_safety_factor: Some(bad),
            ..load("beam", [0.0, 0.0, -10.0], SupportMode::MinX)
        };
        assert!(analyze_stress(&scene, &case).is_err(), "expected error for {bad}");
    }
}
