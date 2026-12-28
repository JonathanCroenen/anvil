//! End-to-end tests of script evaluation through the public API.

use anvil_cad::{
    EvalLimits, evaluate_script, evaluate_script_with_limits, scripting_api_reference,
};
use anvil_core::{
    Assembly, ColliderHint, ContactMode, ExportFormat, JointKind, ParamOverrides, Part,
    StressResolution, export_assembly, export_stl_bytes, export_threemf_bytes,
};
use glam::Vec3;
use std::io::{Cursor, Read};
use std::time::{Duration, Instant};

const PHONE_STAND: &str = include_str!("../../../examples/phone_stand.js");
const MESHING_GEARS: &str = include_str!("../../../examples/meshing_gears.js");

fn eval(script: &str) -> Assembly {
    evaluate_script(script, &ParamOverrides::new()).unwrap_or_else(|e| panic!("{e:#}"))
}

fn eval_with(script: &str, overrides: &[(&str, f64)]) -> Assembly {
    let overrides = overrides.iter().map(|(k, v)| (k.to_string(), *v)).collect();
    evaluate_script(script, &overrides).unwrap_or_else(|e| panic!("{e:#}"))
}

fn eval_err(script: &str) -> String {
    match evaluate_script(script, &ParamOverrides::new()) {
        Ok(a) => panic!("expected an error, got {} parts", a.parts.len()),
        Err(e) => e.to_string(),
    }
}

fn part<'a>(assembly: &'a Assembly, name: &str) -> &'a Part {
    assembly.part_by_name(name).unwrap()
}

fn assert_sound(assembly: &Assembly) {
    assert!(!assembly.parts.is_empty());
    for p in &assembly.parts {
        let s = &p.stats;
        assert!(s.triangle_count > 0, "{} is empty", p.name);
        assert!(s.watertight, "{} is not watertight", p.name);
        assert!(s.volume_mm3 > 0.0 && s.mass_g > 0.0 && s.surface_area_mm2 > 0.0);
        assert!(s.bounds_mm.is_valid() && s.size_mm.iter().all(|d| *d > 0.0));
        assert_eq!(p.mesh.normals.len(), p.mesh.positions.len());

        // Outward winding: the signed volume is positive.
        let vertex = |i: u32| Vec3::from(p.mesh.positions[i as usize]).as_dvec3();
        let signed: f64 = p
            .mesh
            .indices
            .iter()
            .map(|&[a, b, c]| vertex(a).dot(vertex(b).cross(vertex(c))) / 6.0)
            .sum();
        assert!(signed > 0.0, "{} is inside out", p.name);
    }
}

fn assert_close(a: f32, b: f32, tolerance: f32) {
    assert!(
        (a - b).abs() <= tolerance,
        "{a} != {b} (tolerance {tolerance})"
    );
}

// ── Examples ────────────────────────────────────────────────────────

#[test]
fn phone_stand_example() {
    let a = eval(PHONE_STAND);
    assert_sound(&a);
    assert_eq!(a.name, "phone_stand");
    assert_eq!(a.params.len(), 6);
    assert_eq!(a.params[0].name, "base_length");
    assert_eq!(a.params[0].unit.as_deref(), Some("mm"));
    assert_eq!(
        (a.params[0].min, a.params[0].max),
        (Some(55.0), Some(140.0))
    );

    let stand = part(&a, "stand");
    assert!(!stand.is_payload);
    assert_eq!(stand.stats.bounds_mm.min[2], 0.0);
    assert_close(stand.stats.size_mm[0], 72.0, 1e-3);
    assert_close(stand.infill, 0.25, 1e-6);
    assert!(
        (20.0..200.0).contains(&stand.stats.mass_g),
        "{} g",
        stand.stats.mass_g
    );
    assert!(matches!(stand.collider_hint, ColliderHint::AutoVhacd));

    let phone = part(&a, "phone");
    assert!(phone.is_payload);
    assert_eq!(phone.stats.mass_g, 200.0);
    assert_eq!(phone.material.name, "Aluminum");
    assert!((phone.stats.volume_mm3 - 78.0 * 10.0 * 155.0).abs() < 1.0);
    assert!(matches!(phone.collider_hint, ColliderHint::ConvexHull));

    let test = &a.tests[0];
    assert_eq!(test.name, "tip_stability");
    assert_eq!(test.pushes[0].target, "phone");
    assert_close(test.pushes[0].duration_s, 0.6, 1e-6);
    assert_eq!(
        test.sweep_forces_n.as_deref(),
        Some(&[1.0, 2.0, 3.0, 5.0][..])
    );
    assert_eq!(test.contact_mode, ContactMode::Hybrid);
}

#[test]
fn meshing_gears_example() {
    let a = eval(MESHING_GEARS);
    assert_sound(&a);
    assert_eq!(a.parts.len(), 3);
    assert!(part(&a, "base_plate").fixed);

    for (name, teeth) in [("gear_drive", 16), ("gear_driven", 24)] {
        let p = part(&a, name);
        let gear = p.stats.gear.as_ref().unwrap();
        assert_eq!(gear.teeth, teeth);
        assert_close(gear.pitch_radius_mm, teeth as f32, 1e-6);
        let ColliderHint::CompoundConvex(hulls) = &p.collider_hint else {
            panic!("{name} has collider {:?}", p.collider_hint);
        };
        assert_eq!(hulls.len(), teeth as usize + 1);

        // The collider follows the part's transforms: its extent matches the mesh.
        let (mut min, mut max) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for &point in hulls.iter().flatten() {
            min = min.min(Vec3::from(point));
            max = max.max(Vec3::from(point));
        }
        let bounds = p.mesh.bounds();
        assert!(
            min.abs_diff_eq(Vec3::from(bounds.min), 1e-3),
            "{min} {bounds:?}"
        );
        assert!(
            max.abs_diff_eq(Vec3::from(bounds.max), 1e-3),
            "{max} {bounds:?}"
        );
    }

    let kinds: Vec<JointKind> = a.joints.iter().map(|j| j.kind).collect();
    assert_eq!(
        kinds,
        [JointKind::Revolute, JointKind::Revolute, JointKind::Gear]
    );
    assert_close(
        a.joints[0].motor_velocity.unwrap(),
        std::f32::consts::PI,
        1e-4,
    );
    assert_close(a.joints[2].gear_ratio.unwrap(), -16.0 / 24.0, 1e-6);
    assert!(!a.tests[0].gravity && !a.tests[0].ground_plane);
}

#[test]
fn overrides_change_geometry() {
    let a = eval_with(PHONE_STAND, &[("width", 100.0), ("base_length", 120.0)]);
    let stand = part(&a, "stand");
    assert_close(stand.stats.size_mm[0], 100.0, 1e-3);
    assert_close(stand.stats.bounds_mm.max[1], 60.0, 1e-3);
    let width = a.params.iter().find(|p| p.name == "width").unwrap();
    assert_eq!((width.default, width.value), (72.0, 100.0));

    let a = eval_with(MESHING_GEARS, &[("module", 3.0), ("teeth_drive", 12.0)]);
    assert_sound(&a);
    let gear = part(&a, "gear_drive").stats.gear.as_ref().unwrap();
    assert_eq!(
        (gear.teeth, gear.module_mm, gear.pitch_radius_mm),
        (12, 3.0, 18.0)
    );
}

#[test]
fn overrides_are_clamped_and_unknown_or_invalid_ones_ignored() {
    let overrides = [
        ("width", 9999.0),
        ("wall_thickness", f64::NAN),
        ("nope", 1.0),
    ];
    let a = eval_with(PHONE_STAND, &overrides);
    let value = |name: &str| a.params.iter().find(|p| p.name == name).unwrap().value;
    assert_eq!(value("width"), 110.0);
    assert_eq!(value("wall_thickness"), 5.0);
    assert_eq!(a.params.len(), 6);
}

#[test]
fn examples_export_to_stl_and_3mf() {
    for (script, printable) in [(PHONE_STAND, 1), (MESHING_GEARS, 3)] {
        let a = eval(script);
        for include_payloads in [false, true] {
            let parts: Vec<&Part> = a
                .parts
                .iter()
                .filter(|p| include_payloads || !p.is_payload)
                .collect();
            if !include_payloads {
                assert_eq!(parts.len(), printable);
            }
            let triangles: usize = parts.iter().map(|p| p.stats.triangle_count).sum();
            let stl = export_stl_bytes(&a, include_payloads).unwrap();
            assert_eq!(stl.len(), 84 + 50 * triangles);
            assert_eq!(stl[80..84], (triangles as u32).to_le_bytes());

            let threemf = export_threemf_bytes(&a, include_payloads).unwrap();
            let mut archive = zip::ZipArchive::new(Cursor::new(threemf)).unwrap();
            let mut model = String::new();
            let mut file = archive.by_name("3D/3dmodel.model").unwrap();
            file.read_to_string(&mut model).unwrap();
            assert_eq!(model.matches("<triangle ").count(), triangles);
            for p in parts {
                assert!(model.contains(&format!("name=\"{}\" type=\"model\"", p.name)));
            }
        }
    }
}

// ── Script API ──────────────────────────────────────────────────────

#[test]
fn every_primitive_and_method_works_from_scripts() {
    let a = eval(
        r##"
        const parts = {
          box: box(1, 2, 3), box_centered: box(1, 2, 3, { centered: true }),
          cube: cube(4), cube_centered: cube(4, true),
          rounded: roundedBox(10, 8, 3, 2), rounded_segs: roundedBox(10, 8, 3, 2, 16, { centered: true }),
          rounded_centered: roundedBox(10, 8, 3, 2, { centered: true }),
          chamfered: chamferedBox(10, 8, 6, 1),
          cylinder: cylinder(3, 5), cone: cone(3, 0, 5, 24), sphere: sphere(3), torus: torus(8, 2),
          nut: hexNut(5.5, 2.4), screw: countersunkHole(1.5, 3, 1.5, 8),
          gear: spurGear({ teeth: 12, module: 1, thickness: 4, bore: 3, helix_deg: 15, backlash: 0.05 }),
          rack: rack({ teeth: 5, module: 1, thickness: 4 }),
          rect: rect(4, 3).extrude(2), rect_centered: rect(4, 3, { centered: true }).extrude(2),
          rounded_rect: roundedRect(6, 4, 1).extrude(2),
          pentagon: regularPolygon(5, 3).rotate(10).scale(2).extrude(2, 4, 30, 0.5),
          tapered: circle(3).scale(1, 2).extrude(4, 0, 0, [0.5, 0.25]),
          ring: circle(5).subtract(circle(3)).translate(10, 0).revolve(48, 270),
          joined: rect(4, 4).union(rect(2, 8), circle(3)).intersect(circle(6)).offset(0.5, "miter").extrude(1),
          corners: rect(6, 4).fillet(1).subtract(rect(2, 1).chamfer(0.2).translate(2, 1)).extrude(2),
          beveled: rect(6, 4).extrude(3, { chamferTop: 0.5, filletBottom: 1, segs: 24 }),
          options: rect(6, 4).extrude(3, { divisions: 4, twistDeg: 20, scaleTop: [0.5, 0.25] }),
          hull2d: rect(2, 2).union(rect(2, 2).translate(8, 0)).hull().offset(1).extrude(1),
          add: cube(4).add(cube(4).translate(2, 0, 0)).sub(cube(1)),
          intersect: cube(4).intersect(sphere(4)),
          transformed: box(1, 2, 3).scale(2).scale(1, 2, 3).mirror(1, 0, 0).rotate(10, 20, 30).placeOnZ(5),
          centered: box(1, 2, 3).center().centerXY().placeOnZ(),
          hull: hull(sphere(2), sphere(2).translate(0, 0, 10)), hull_method: cube(2).add(cube(1).translate(4, 0, 0)).hull(),
          union: union([cube(1), cube(1).translate(0.5, 0, 0)], cube(3)),
        };
        const asm = assembly();
        for (const [name, solid] of Object.entries(parts)) asm.part(name, solid);
        "##,
    );
    assert_sound(&a);
    assert_eq!(a.parts.len(), 34);
    assert_eq!(a.name, "assembly");

    let size = |name: &str| part(&a, name).stats.size_mm;
    assert_eq!(size("rounded_rect"), [6.0, 4.0, 2.0]);
    assert_eq!(
        part(&a, "box_centered").stats.bounds_mm.min,
        [-0.5, -1.0, -1.5]
    );
    assert_eq!(
        part(&a, "rounded_centered").stats.bounds_mm.min,
        [-5.0, -4.0, -1.5]
    );
    assert_eq!(part(&a, "transformed").stats.bounds_mm.min[2], 5.0);
    assert_eq!(size("hull2d"), [12.0, 4.0, 1.0]);
}

#[test]
fn extrusion_bevels_follow_outer_edges_concave_corners_and_holes() {
    let a = eval(
        r#"
        const near = (a, b, tolerance, what) => {
          if (!(Math.abs(a - b) <= tolerance)) throw new Error(`${what}: ${a} != ${b}`);
        };
        const W = 24, D = 16, H = 6;
        const block = rect(W, D);
        const chamfered = block.extrude(H, { chamfer: 1.5 });
        near(chamfered.volume(), chamferedBox(W, D, H, 1.5).volume(), 1e-3, "chamfered box");
        const rounded = block.extrude(H, { fillet: 1.5 });
        if (!(rounded.volume() < W * D * H && rounded.volume() > chamfered.volume()))
          throw new Error("a fillet removes less than a chamfer");

        // `chamfer` sets both ends, and the variant for one end overrides it.
        near(block.extrude(H, { chamfer: 1, chamferTop: 2 }).volume(),
          block.extrude(H, { chamferBottom: 1, chamferTop: 2 }).volume(), 1e-9, "override");
        near(block.extrude(H, { twistDeg: 30, divisions: 5, scaleTop: 0.5 }).volume(),
          block.extrude(H, 5, 30, 0.5).volume(), 1e-9, "option form");
        near(block.extrude(H, null).volume(), W * D * H, 1e-6, "null");
        near(block.extrude(H, {}).volume(), W * D * H, 1e-6, "empty options");

        // Volume removed by a 45° chamfer from the perimeter P, with the sum K of the corner terms:
        // -1 per convex and +PI/4 per concave right angle, and +PI for a round hole.
        const removed = (c, P, K) => P * c * c / 2 + K * c * c * c / 3;
        const mixed = { chamferTop: 1.0, chamferBottom: 0.5, segs: 128 };
        const angle = polygon([[0, 0], [30, 0], [30, 8], [8, 8], [8, 25], [0, 25]]);
        const plate = rect(30, 20, { centered: true }).subtract(circle(5, 128));
        const shapes = [
          ["angle", angle, 110, -5 + Math.PI / 4],
          ["plate", plate, 100 + 10 * Math.PI, -4 + Math.PI],
        ];
        const asm = assembly("bevels").part("chamfered", chamfered).part("rounded", rounded);
        for (const [name, profile, P, K] of shapes) {
          const plain = profile.extrude(H);
          const cut = profile.extrude(H, mixed);
          near(plain.volume() - cut.volume(), removed(1, P, K) + removed(0.5, P, K), 0.02, name);
          const round = profile.extrude(H, { filletTop: 1.5, chamferBottom: 0.5, segs: 128 });
          const top = plain.volume() - round.volume() - removed(0.5, P, K);
          const r = 1.5;
          near(top, P * r * r * (1 - Math.PI / 4) + K * r * r * r * (5 / 3 - Math.PI / 2), 0.12, name + " fillet");
          asm.part(name + "_cut", cut).part(name + "_round", round);
        }
        "#,
    );
    assert_sound(&a);
    for (name, size) in [
        ("chamfered", [24.0, 16.0, 6.0]),
        ("rounded", [24.0, 16.0, 6.0]),
        ("angle_cut", [30.0, 25.0, 6.0]),
        ("angle_round", [30.0, 25.0, 6.0]),
        ("plate_cut", [30.0, 20.0, 6.0]),
        ("plate_round", [30.0, 20.0, 6.0]),
    ] {
        assert_eq!(part(&a, name).stats.size_mm, size, "{name}");
    }
}

#[test]
fn solids_are_immutable_and_measurable() {
    eval(
        r#"
        const same = (a, b) => { if (JSON.stringify(a) !== JSON.stringify(b)) throw new Error(`${JSON.stringify(a)} != ${JSON.stringify(b)}`); };
        const a = box(2, 4, 6);
        a.translate(100, 0, 0).scale(3);
        same(a.bounds(), { min: [0, 0, 0], max: [2, 4, 6], size: [2, 4, 6], center: [1, 2, 3] });
        same(a.volume(), 48);
        same(a.scale(2, 3).bounds().size, [4, 12, 6]);
        same(cube(1).intersect(cube(1).translate(5, 0, 0)).volume(), 0);
        assembly("ok").part("a", a);
        "#,
    );
}

#[test]
fn initial_pose_equals_rotate_then_translate() {
    let a = eval(
        r#"
        const s = box(10, 20, 30);
        assembly()
          .part("posed", s, { at: [5, 6, 7], rot: [20, 30, 40] })
          .part("moved", s.rotate(20, 30, 40).translate(5, 6, 7));
        "#,
    );
    let (posed, moved) = (part(&a, "posed"), part(&a, "moved"));
    for i in 0..3 {
        assert_close(
            posed.stats.bounds_mm.min[i],
            moved.stats.bounds_mm.min[i],
            1e-3,
        );
        assert_close(
            posed.stats.bounds_mm.max[i],
            moved.stats.bounds_mm.max[i],
            1e-3,
        );
    }
}

#[test]
fn part_options_are_applied() {
    let a = eval(
        r##"
        const gear = spurGear({ teeth: 10, module: 1, thickness: 3 });
        assembly()
          .part("a", gear, { material: "petg", infill: 1, color: [1, 0, 0, 0.5], fixed: true, explode_dir: [0, 0, 2] })
          .part("b", gear, { collider: "convex", mass_g: 12, color: "#00ff00" })
          .part("c", gear, { collider: "trimesh" })
          .part("d", gear.subtract(cylinder(1, 9)))
          .part("e", gear, { collider: "compound" })
          .part("f", gear.subtract(box(20, 2, 9, { centered: true })));
        "##,
    );
    let first = part(&a, "a");
    assert_eq!(first.material.name, "PETG");
    assert_eq!((first.color, first.fixed), ([1.0, 0.0, 0.0, 0.5], true));
    assert_eq!(first.explode_dir, Some([0.0, 0.0, 2.0]));
    assert_close(
        first.stats.mass_g,
        first.stats.volume_mm3 as f32 / 1000.0 * 1.27,
        1e-3,
    );
    assert_eq!(part(&a, "b").stats.mass_g, 12.0);
    assert_eq!(part(&a, "b").color, [0.0, 1.0, 0.0, 1.0]);
    assert!(matches!(
        part(&a, "b").collider_hint,
        ColliderHint::ConvexHull
    ));
    assert!(matches!(part(&a, "c").collider_hint, ColliderHint::TriMesh));
    assert!(matches!(
        part(&a, "d").collider_hint,
        ColliderHint::CompoundConvex(_)
    ));
    assert!(matches!(
        part(&a, "e").collider_hint,
        ColliderHint::CompoundConvex(_)
    ));
    assert!(matches!(
        part(&a, "f").collider_hint,
        ColliderHint::AutoVhacd
    ));
}

#[test]
fn joints_get_defaults_and_unit_axes() {
    let a = eval(
        r#"
        const gear = (teeth) => spurGear({ teeth, module: 1, thickness: 3 });
        assembly()
          .joint({ name: "mesh", kind: "gear", parent: "a", child: "b" })
          .joint({ name: "slide", kind: "prismatic", parent: "ground", child: "a", anchor: [1, 2, 3], axis: [0, 3, 4], limits: [-1, 5] })
          .part("a", gear(10)).part("b", gear(20));
        "#,
    );
    assert_eq!(a.joints[0].gear_ratio, Some(-0.5));
    assert_eq!(a.joints[1].axis, [0.0, 0.6, 0.8]);
    assert_eq!(a.joints[1].limits, Some([-1.0, 5.0]));
}

#[test]
fn reference_documents_every_function_and_its_example_runs() {
    let reference = scripting_api_reference();
    let names = eval_err(
        r#"
        const skip = new Set(["constructor"]);
        const list = (o) => Object.getOwnPropertyNames(o).filter((n) => !skip.has(n));
        const methods = (o) => list(Object.getPrototypeOf(o)).map((n) => "." + n);
        const builtins = ["rect", "circle", "polygon", "roundedRect", "regularPolygon", "box", "cube", "roundedBox",
          "chamferedBox", "cylinder", "cone", "sphere", "torus", "hexNut", "countersunkHole", "spurGear", "rack",
          "union", "hull", "importStl", "import3mf", "import3mfParts", "param", "assembly"];
        for (const n of builtins) if (typeof globalThis[n] !== "function") throw new Error("missing " + n);
        const propNames = list(props).map((n) => "props." + n);
        throw new Error("NAMES " + [...builtins, ...propNames, ...methods(cube(1)), ...methods(circle(1)), ...methods(assembly())].join(" ") + " END");
        "#,
    );
    let names = names
        .split("NAMES ")
        .nth(1)
        .unwrap()
        .split(" END")
        .next()
        .unwrap();
    assert!(names.split(' ').count() > 45, "{names}");
    for name in names.split(' ') {
        assert!(
            reference.contains(&format!("{name}(")),
            "{name} is not documented"
        );
    }

    let example = reference
        .split("```js")
        .nth(1)
        .unwrap()
        .split("```")
        .next()
        .unwrap();
    assert_sound(&eval(example));

    let bevels = reference
        .split("### Chamfers and fillets")
        .nth(1)
        .and_then(|section| section.split("```").nth(1))
        .and_then(|block| block.strip_prefix("text"))
        .unwrap();
    assert_sound(&eval(&format!(
        "{bevels}\nassembly().part('bracket', bracket);"
    )));
}

// ── Errors and limits ───────────────────────────────────────────────

#[test]
fn errors_point_at_the_script_line_and_explain_the_fix() {
    let cases: &[(&str, &[&str])] = &[
        (
            "const a = 1;\nconst b = ;",
            &["SyntaxError", "line 2", "const b = ;"],
        ),
        (
            "let w;\n\nbox(1, w, 3);",
            &["box(): `y`", "undefined", "usage: box(x, y, z", "line 3"],
        ),
        (
            "function f() {\n  return cube('4');\n}\nf();",
            &["`size`", "\"4\"", "line 2", "at f "],
        ),
        ("nope(1);", &["ReferenceError", "nope", "line 1"]),
        (
            "const box = box(1, 2, 3);",
            &["hint: a variable named `box`"],
        ),
        (
            "cube(1).union(circle(2));",
            &["Solid.union()", "Profile2D", ".extrude()"],
        ),
        ("cube(1).fillet(2);", &["TypeError", "not a function"]),
        (
            "rect(5, 5).fillet(-1);",
            &["Profile2D.fillet()", "`r` must be greater than 0"],
        ),
        (
            "rect(5, 5).chamfer(0);",
            &["Profile2D.chamfer()", "`d` must be greater than 0"],
        ),
        (
            "rect(5, 5).extrude(4, { fillet: -1 });",
            &["`fillet` must be greater than 0, got -1"],
        ),
        (
            "rect(5, 5).extrude(4, { chamferTop: 1, filletTop: 1 });",
            &["`chamferTop` and `filletTop`", "same end"],
        ),
        (
            "rect(5, 5).extrude(4, { chamfer: 1, filletBottom: 1 });",
            &["`chamferBottom` and `filletBottom`", "same end"],
        ),
        (
            "rect(5, 5).extrude(4, { chamferTop: 2, filletBottom: 2 });",
            &["bottom (2) and top (2)", "smaller than `height` (4)"],
        ),
        (
            "rect(5, 5).extrude(4, { chamfer: 1, twistDeg: 10 });",
            &["cannot be combined with `twistDeg`"],
        ),
        (
            "rect(5, 5).extrude(4, { fillet: 1, scaleTop: [1, 0.5] });",
            &["cannot be combined", "`scaleTop`"],
        ),
        (
            "rect(5, 5).extrude(4, { bevel: 1 });",
            &["unknown option `bevel`", "chamferTop"],
        ),
        (
            "rect(5, 5).extrude(4, { chamfer: 1 }, 10);",
            &["inside the options object"],
        ),
        (
            "rect(5, 5).extrude(4, circle(1));",
            &["expected an options object", "Profile2D"],
        ),
        (
            "polygon([[0, 0], [1, 0], [1]]);",
            &["`points[2]`", "array of 2"],
        ),
        (
            "spurGear({ teeth: 12.5, module: 1, thickness: 2 });",
            &["`teeth`", "Math.round"],
        ),
        (
            "spurGear({ teeth: 12, module: 1 });",
            &["spurGear()", "`thickness` is required"],
        ),
        (
            "spurGear({ teeth: 12, modul: 1 });",
            &["unknown option `modul`", "module"],
        ),
        ("param('w', 5, { min: 10 });", &["param(\"w\")", "outside"]),
        ("cylinder(5, 0);", &["`h` must be greater than 0"]),
        ("throw 'custom';", &["uncaught custom"]),
        (
            "console.log('size', 5, [1, 2]); null.x;",
            &["console output", "size 5 [1,2]"],
        ),
        ("assembly('a'); assembly('b');", &["exactly one assembly"]),
        ("cube(1);", &["defined no parts"]),
        (
            "assembly().part('a', cube(1).subtract(cube(2)));",
            &["part(\"a\")", "empty"],
        ),
        (
            "assembly().part('a', cube(1)).part('a', cube(1));",
            &["already exists"],
        ),
        (
            "assembly().part('a', cube(1), { colour: 'red' });",
            &["unknown option `colour`", "color"],
        ),
        (
            "assembly().part('a', cube(1), { color: 'red' });",
            &["hex string"],
        ),
        (
            "assembly().part('a', cube(1), { infill: 25 });",
            &["`infill`", "0.25"],
        ),
        (
            "assembly().part('a', cube(1), { collider: 'box' });",
            &["\"trimesh\"", "\"box\""],
        ),
        (
            "assembly().joint({ name: 'j', kind: 'hinge' });",
            &["hinge", "revolute"],
        ),
        (
            "assembly().part('a', cube(1)).joint({ name: 'j', kind: 'revolute', parent: 'ground', child: 'a', axis: [0, 0, 1] });",
            &["joint(\"j\")", "`anchor` is required"],
        ),
        (
            "assembly().part('a', cube(1)).joint({ name: 'j', kind: 'fixed', parent: 'b', child: 'a' });",
            &["joint(\"j\")", "\"b\" is not a part", "parts: a"],
        ),
        (
            "assembly().part('a', cube(1)).part('b', cube(1)).joint({ name: 'j', kind: 'gear', parent: 'a', child: 'b' });",
            &["`gear_ratio` is required"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { pushes: [{ target: 'a', dir: [0, 0, 0], force_n: 1 }] });",
            &["test(\"t\") pushes[0]", "`dir`"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { pushes: [{ target: 'x', dir: [1, 0, 0], force_n: 1 }] });",
            &["push target \"x\""],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { contact_mode: 'soft' });",
            &["soft", "full_contact"],
        ),
        ("const f = () => f(); f();", &["stack"]),
    ];
    for (script, expected) in cases {
        let message = eval_err(script);
        for text in *expected {
            assert!(
                message.contains(text),
                "{text:?} is missing for {script:?}:\n{message}"
            );
        }
    }
}

fn eval_limited(script: &str, timeout: Duration) -> (String, Duration) {
    let limits = EvalLimits {
        timeout,
        ..EvalLimits::default()
    };
    let start = Instant::now();
    let result = evaluate_script_with_limits(script, &ParamOverrides::new(), &limits);
    (result.unwrap_err().to_string(), start.elapsed())
}

#[test]
fn endless_scripts_time_out() {
    let scripts = [
        "while (true) {}",
        "while (true) { try { cube(1).add(sphere(3, 256)); } catch (e) {} }",
        "let s = cube(1); for (;;) s = s.add(sphere(5, 128).translate(Math.random() * 50, 0, 0));",
        "for (;;) { try { for (;;) {} } finally { continue; } }",
        "/(a+)+$/.test('a'.repeat(40) + 'b');",
    ];
    for script in scripts {
        let (message, elapsed) = eval_limited(script, Duration::from_millis(300));
        assert!(
            message.contains("timed out after 0.3 s"),
            "{script}: {message}"
        );
        assert!(
            elapsed < Duration::from_secs(5),
            "{script} took {elapsed:?}"
        );
    }
}

#[test]
fn memory_use_is_limited() {
    let message = eval_err("const a = []; for (;;) a.push(new Array(1000).fill(1.5));");
    assert!(message.contains("out of memory"), "{message}");
    let message = eval_err("const a = []; for (;;) a.push(sphere(10, 512));");
    assert!(message.contains("triangles in total"), "{message}");
}

#[test]
fn scripts_have_no_host_access() {
    eval(
        r#"
        for (const name of ["require", "process", "fetch", "std", "os", "load", "setTimeout"]) {
          if (typeof globalThis[name] !== "undefined") throw new Error(name + " is reachable");
        }
        assembly().part("a", cube(1));
        "#,
    );
    assert!(eval_err("import fs from 'fs';").contains("SyntaxError"));
}

#[test]
fn evaluations_are_independent_and_repeatable() {
    let threads: Vec<_> = (0..4)
        .map(|_| std::thread::spawn(|| eval(MESHING_GEARS)))
        .collect();
    let results: Vec<Assembly> = threads.into_iter().map(|t| t.join().unwrap()).collect();
    for r in &results[1..] {
        for (a, b) in r.parts.iter().zip(&results[0].parts) {
            assert_eq!(a.mesh.positions, b.mesh.positions);
            assert_eq!(a.mesh.indices, b.mesh.indices);
        }
    }
}

#[test]
fn reentrant_error_formatting_and_dangling_exceptions_do_not_panic() {
    // Re-entrant `console.log()` inside thrown object's `toJSON()` and Error getters.
    let err = eval_err(r#"throw { toJSON() { console.log("boom"); return { ok: true }; } };"#);
    assert!(err.contains("boom"), "{err}");
    assert!(err.contains("{\"ok\":true}"), "{err}");

    let err = eval_err(
        r#"
        const e = new Error("orig");
        Object.defineProperty(e, "name", { get() { console.log("from-name"); return "CustomErr"; } });
        Object.defineProperty(e, "message", { get() { console.log("from-msg"); return "hello"; } });
        Object.defineProperty(e, "stack", { get() { console.log("from-stack"); return "    at f (script.js:2)"; } });
        throw e;
        "#,
    );
    assert!(err.contains("CustomErr: hello"), "{err}");
    assert!(err.contains("from-name"), "{err}");
    assert!(err.contains("from-msg"), "{err}");
    assert!(err.contains("from-stack"), "{err}");
    assert!(err.contains("at line 2:"), "{err}");

    // Dangling exceptions from circular objects or throwing toJSON() are cleared cleanly.
    let a = eval(
        r#"
        const circ = {};
        circ.self = circ;
        console.log(circ);
        console.log({ toJSON() { throw new Error("ignored"); } });
        assembly().part("ok", cube(1));
        "#,
    );
    assert_eq!(a.parts.len(), 1);

    // Throwing getters / toJSON on a thrown value still format cleanly.
    let err = eval_err(r#"throw { toJSON() { throw new Error("nested"); } };"#);
    assert!(err.contains("uncaught object"), "{err}");

    let err = eval_err(
        r#"
        const e = new Error("x");
        Object.defineProperty(e, "name", { get() { throw new Error("bad-name"); } });
        throw e;
        "#,
    );
    assert!(err.contains("script error:"), "{err}");
}

#[test]
fn sandbox_limits_assembly_triangles_profiles_gc_and_console() {
    let generous = EvalLimits {
        timeout: Duration::from_secs(30),
        ..EvalLimits::default()
    };

    // Cumulative triangles in assembly.parts are capped (~1.8M tris per part -> 4th part hits 8M).
    let err = evaluate_script_with_limits(
        r#"
        const p = circle(10, 450).union(circle(10, 450).translate(30, 0));
        const s = p.extrude(10, 1000);
        const asm = assembly();
        for (let i = 0; i < 6; i++) asm.part("p" + i, s);
        "#,
        &ParamOverrides::new(),
        &generous,
    )
    .unwrap_err()
    .to_string();
    assert!(err.contains("triangles in total"), "{err}");

    // Cyclic garbage holding solids cannot be freed by refcounting alone and relies on
    // `ctx.run_gc()` retry when `track_triangles` hits MAX_LIVE_TRIANGLES.
    let a = evaluate_script_with_limits(
        r#"
        const p = circle(10, 450).union(circle(10, 450).translate(30, 0));
        const base = p.extrude(10, 1000);
        for (let i = 0; i < 6; i++) {
          const cycle = { solid: base.translate(i, 0, 0) };
          cycle.self = cycle;
        }
        assembly().part("ok", cube(1));
        "#,
        &ParamOverrides::new(),
        &generous,
    )
    .unwrap();
    assert_eq!(a.parts.len(), 1);

    // Total live Profile2D vertices are capped, while cyclic garbage is reclaimed via GC retry.
    let err = eval_err(
        r#"
        const kept = [];
        for (let i = 0; i < 1200; i++) kept.push(circle(10, 512));
        "#,
    );
    assert!(err.contains("vertices in total"), "{err}");

    let a = eval(
        r#"
        for (let i = 0; i < 1200; i++) {
          const cycle = { profile: circle(10, 512) };
          cycle.self = cycle;
        }
        assembly().part("ok", cube(1));
        "#,
    );
    assert_eq!(a.parts.len(), 1);

    // Oversized polygon() input is rejected before kernel allocation.
    let err = eval_err(
        r#"
        const pts = new Array(100001);
        for (let i = 0; i < pts.length; i++) pts[i] = [i, 0];
        polygon(pts);
        "#,
    );
    assert!(err.contains("at most 100000 points"), "{err}");

    // Extrusion triangle pre-check triggers before calling the kernel.
    let err = eval_err(
        r#"
        let p = circle(1, 512);
        for (let i = 1; i < 6; i++) p = p.union(circle(1, 512).translate(i * 3, 0));
        p.extrude(10, 1000);
        "#,
    );
    assert!(err.contains("extrusion would produce"), "{err}");

    // Console log lines are truncated cleanly even with multi-byte UTF-8 characters.
    let err = eval_err(
        r#"
        console.log("é".repeat(5000));
        throw new Error("after");
        "#,
    );
    assert!(err.contains("... (truncated)"), "{err}");
    let logged = err.split("console output:\n").nth(1).unwrap();
    assert!(logged.len() <= 2048, "console line len {}", logged.len());
}

#[test]
fn f32_bounds_and_unknown_material_are_rejected() {
    let cases: &[(&str, &[&str])] = &[
        (
            "assembly().part('a', cube(1), { material: 'aluminun' });",
            &["unknown material", "aluminun", "PLA", "aluminum", "steel"],
        ),
        (
            "assembly().part('a', cube(1), { mass_g: 1e-100 });",
            &["`mass_g`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1), { mass_g: 1e300 });",
            &["`mass_g`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1), { at: [1e300, 0, 0] });",
            &["`at`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1).translate(1e100, 0, 0));",
            &["32-bit float"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { dt_s: 1e-100 });",
            &["`dt_s`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { duration_s: 1e-100 });",
            &["`duration_s`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { duration_s: 1e300 });",
            &["`duration_s`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { pushes: [{ target: 'a', dir: [1, 0, 0], force_n: 1, duration_s: 1e-100 }] });",
            &["`duration_s`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { pushes: [{ target: 'a', dir: [1, 0, 0], force_n: 1e300 }] });",
            &["`force_n`", "32-bit float"],
        ),
    ];
    for (script, expected) in cases {
        let message = eval_err(script);
        for text in *expected {
            assert!(
                message.contains(text),
                "{text:?} is missing for {script:?}:\n{message}"
            );
        }
    }
}

#[test]
fn binding_and_ux_fixes() {
    // Profile2D.intersect folds across all operands and arrays.
    let a = eval(
        r#"
        const p = rect(10, 10).intersect(rect(6, 10), rect(10, 4));
        const q = rect(10, 10).intersect([rect(5, 10), rect(10, 3)]);
        assembly().part("p", p.extrude(1)).part("q", q.extrude(1));
        "#,
    );
    assert_eq!(part(&a, "p").stats.size_mm, [6.0, 4.0, 1.0]);
    assert_eq!(part(&a, "q").stats.size_mm, [5.0, 3.0, 1.0]);

    // Opts::new rejects Solid, Profile2D, and Assembly instances.
    assert!(eval_err("box(1, 2, 3, cube(1));").contains("expected an options object, got a Solid"));
    assert!(
        eval_err("box(1, 2, 3, circle(1));")
            .contains("expected an options object, got a Profile2D")
    );
    assert!(
        eval_err("box(1, 2, 3, assembly());")
            .contains("expected an options object, got an Assembly")
    );

    // Solid.scale rejects missing `sy` when `sz` is given.
    let err = eval_err("cube(1).scale(2, undefined, 3);");
    assert!(err.contains("`sy`") && err.contains("undefined"), "{err}");
    let err = eval_err("cube(1).scale(2, null, 3);");
    assert!(err.contains("`sy`") && err.contains("null"), "{err}");
    let err = eval_err("cube(1).scale(2, undefined, 'bad');");
    assert!(err.contains("`sz`"), "{err}");
}

#[test]
fn gear_and_rack_compound_colliders_survive_common_booleans() {
    let a = eval(
        r#"
        const thickness = 8;
        const g16 = spurGear({ teeth: 16, module: 2, thickness });
        const g24 = spurGear({ teeth: 24, module: 2, thickness });
        const r8 = rack({ teeth: 8, module: 2, thickness });

        const gearWithKnob = g16.add(cylinder(5, 10).translate(0, 0, thickness));
        const rackWithFoot = r8.add(box(40, 6, thickness).translate(0, -10, 0));
        const boredGear = g24.sub(cylinder(3, 20, { centered: true }));
        const hexTrapGear = g16.sub(hexNut(5.5, 20).center());
        const slicedGear = g16.sub(box(40, 3, 20, { centered: true }));

        assembly("booleans")
          .part("gear_knob", gearWithKnob)
          .part("rack_foot", rackWithFoot)
          .part("gear_bored", boredGear)
          .part("gear_hex", hexTrapGear)
          .part("gear_sliced", slicedGear)
          .joint({ name: "mesh", kind: "gear", parent: "gear_knob", child: "gear_bored" });
        "#,
    );
    assert_sound(&a);

    let knob = part(&a, "gear_knob");
    assert_eq!(knob.stats.collider_kind, "compound_convex");
    assert!(matches!(
        &knob.collider_hint,
        ColliderHint::CompoundConvex(hulls) if hulls.len() == 16 + 1 + 1
    ));
    assert_eq!(knob.stats.gear.as_ref().unwrap().teeth, 16);

    let foot = part(&a, "rack_foot");
    assert_eq!(foot.stats.collider_kind, "compound_convex");
    assert!(matches!(
        &foot.collider_hint,
        ColliderHint::CompoundConvex(hulls) if hulls.len() == 8 + 1 + 1
    ));

    let bored = part(&a, "gear_bored");
    assert_eq!(bored.stats.collider_kind, "compound_convex");
    assert!(matches!(
        &bored.collider_hint,
        ColliderHint::CompoundConvex(hulls) if hulls.len() == 24 + 1
    ));
    assert_eq!(bored.stats.gear.as_ref().unwrap().teeth, 24);

    // GearMeta survived both the knob union and hub bore, so gear_ratio was inferred automatically.
    assert_close(a.joints[0].gear_ratio.unwrap(), -16.0 / 24.0, 1e-6);

    let hex = part(&a, "gear_hex");
    assert_eq!(hex.stats.collider_kind, "compound_convex");
    assert!(hex.stats.gear.is_some());

    let sliced = part(&a, "gear_sliced");
    assert_eq!(sliced.stats.collider_kind, "auto_vhacd");
    assert!(matches!(sliced.collider_hint, ColliderHint::AutoVhacd));
    assert!(sliced.stats.gear.is_none());
}

#[test]
fn test_expectations_are_parsed_and_validated() {
    let a = eval(
        r#"
        assembly("exp")
          .test("check", {
            duration_s: 1.0,
            expect: [
              { part: "slider", min_travel_mm: 5, max_travel_mm: 20 },
              { part: "rotor", min_rotation_deg: 90, max_rotation_deg: 90 },
              { part: "anchor", max_travel_mm: 0, max_rotation_deg: 1.5 },
            ],
          })
          .test("empty_exp", { expect: [] })
          .part("slider", cube(5))
          .part("rotor", cube(5).translate(10, 0, 0))
          .part("anchor", cube(5).translate(20, 0, 0));
        "#,
    );
    assert_eq!(a.tests.len(), 2);
    let exp = &a.tests[0].expect;
    assert_eq!(exp.len(), 3);
    assert_eq!(exp[0].part, "slider");
    assert_eq!(exp[0].min_travel_mm, Some(5.0));
    assert_eq!(exp[0].max_travel_mm, Some(20.0));
    assert_eq!(exp[0].min_rotation_deg, None);
    assert_eq!(exp[0].max_rotation_deg, None);
    assert_eq!(exp[1].part, "rotor");
    assert_eq!(exp[1].min_rotation_deg, Some(90.0));
    assert_eq!(exp[1].max_rotation_deg, Some(90.0));
    assert_eq!(exp[2].part, "anchor");
    assert_eq!(exp[2].max_travel_mm, Some(0.0));
    assert_eq!(exp[2].max_rotation_deg, Some(1.5));
    assert!(a.tests[1].expect.is_empty());

    let bad_cases: &[(&str, &[&str])] = &[
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'ghost', min_travel_mm: 1 }] });",
            &["test(\"t\")", "expect part \"ghost\"", "is not a part"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: '', min_travel_mm: 1 }] });",
            &["test(\"t\") expect[0]", "`part` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ min_travel_mm: 1 }] });",
            &["test(\"t\") expect[0]", "`part` is required"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a' }] });",
            &["test(\"t\") expect[0]", "at least one bound"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', min_travel_mm: -1 }] });",
            &["test(\"t\") expect[0]", "`min_travel_mm`", ">= 0"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', max_rotation_deg: -0.5 }] });",
            &["test(\"t\") expect[0]", "`max_rotation_deg`", ">= 0"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', min_travel_mm: NaN }] });",
            &["test(\"t\") expect[0]", "`min_travel_mm`", "finite"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', min_travel_mm: 1e300 }] });",
            &["test(\"t\") expect[0]", "`min_travel_mm`", "32-bit float"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', min_travel_mm: 10, max_travel_mm: 5 }] });",
            &[
                "test(\"t\") expect[0]",
                "`min_travel_mm`",
                "greater than",
                "`max_travel_mm`",
            ],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', min_rotation_deg: 180, max_rotation_deg: 45 }] });",
            &[
                "test(\"t\") expect[0]",
                "`min_rotation_deg`",
                "greater than",
                "`max_rotation_deg`",
            ],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', min_travel_mm: 1, bogus: 2 }] });",
            &["test(\"t\") expect[0]", "unknown option `bogus`"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: 'nope' });",
            &["test(\"t\")", "`expect`", "array of objects"],
        ),
    ];
    assert_rejected(bad_cases);
}

fn assert_rejected(cases: &[(&str, &[&str])]) {
    for (script, expected) in cases {
        let message = eval_err(script);
        for text in *expected {
            assert!(
                message.contains(text),
                "{text:?} is missing for {script:?}:\n{message}"
            );
        }
    }
}

#[test]
fn per_test_fixed_parts_motors_and_tilt_are_parsed_and_validated() {
    let a = eval(
        r#"
        assembly("lamp")
          .test("swing", {
            fixed_parts: ["base", "arm"],
            motors: false,
            expect: [{ part: "arm", max_tilt_deg: 2.5 }],
          })
          .test("driven", {
            motors: true,
            expect: [{ part: "arm", min_rotation_deg: 10, max_tilt_deg: 0 }],
          })
          .test("defaults", { expect: [{ part: "arm", max_travel_mm: 1 }] })
          .part("base", cube(5))
          .part("arm", cube(5).translate(10, 0, 0));
        "#,
    );
    let [swing, driven, defaults] = a.tests.as_slice() else {
        panic!("expected 3 tests, got {}", a.tests.len());
    };
    assert_eq!(swing.fixed_parts, ["base", "arm"]);
    assert_eq!(swing.motors, Some(false));
    assert_eq!(swing.expect[0].max_tilt_deg, Some(2.5));
    assert_eq!(swing.expect[0].max_rotation_deg, None);
    assert!(a.parts.iter().all(|p| !p.fixed));

    assert_eq!(driven.motors, Some(true));
    assert_eq!(driven.expect[0].min_rotation_deg, Some(10.0));
    assert_eq!(driven.expect[0].max_tilt_deg, Some(0.0));

    assert!(defaults.fixed_parts.is_empty());
    assert_eq!(defaults.motors, None);
    assert_eq!(defaults.expect[0].max_tilt_deg, None);

    assert_rejected(&[
        (
            "assembly().part('a', cube(1)).test('t', { fixed_parts: ['a', 'ghost'] });",
            &["test(\"t\")", "fixed_parts \"ghost\"", "is not a part"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { fixed_parts: 'a' });",
            &["test(\"t\")", "`fixed_parts`", "array of strings"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { motors: 'off' });",
            &["test(\"t\")", "`motors`"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a', max_tilt_deg: -1 }] });",
            &["test(\"t\") expect[0]", "`max_tilt_deg`", ">= 0"],
        ),
        (
            "assembly().part('a', cube(1)).test('t', { expect: [{ part: 'a' }] });",
            &["at least one bound", "`max_tilt_deg`"],
        ),
    ]);
}

#[test]
fn stress_resolution_is_parsed_and_validated() {
    let a = eval(
        r#"
        assembly("beam")
          .part("beam", box(40, 5, 5))
          .stress("default", { part: "beam", force_n: [0, 0, -10] })
          .stress("fast", { part: "beam", force_n: [0, 0, -10], resolution: "fast" })
          .stress("standard", { part: "beam", force_n: [0, 0, -10], resolution: "standard" })
          .stress("fine", { part: "beam", force_n: [0, 0, -10], resolution: "fine" });
        "#,
    );
    let resolutions: Vec<_> = a.stress_cases.iter().map(|c| c.load.resolution).collect();
    assert_eq!(
        resolutions,
        [
            StressResolution::Standard,
            StressResolution::Fast,
            StressResolution::Standard,
            StressResolution::Fine,
        ]
    );

    assert_rejected(&[(
        "assembly().part('a', cube(1)).stress('s', { part: 'a', force_n: [0, 0, -1], resolution: 'ultra' });",
        &["stress(\"s\")", "`resolution`", "ultra", "`fast`", "`standard`", "`fine`"],
    )]);
}

#[test]
fn bom_and_build_steps_are_authored_and_validated() {
    let a = eval(
        r#"
        assembly("widget")
          .step("Press bearing into base", {
            parts: ["base"],
            instruction: "Press the 608 bearing flush into the central bore.",
            hardware: ["1x 608 bearing"],
          })
          .bom("M3x12 SHCS", 4, { spec: "DIN 912", notes: "stainless" })
          .bom("608 bearing", 1)
          .part("base", box(40, 40, 10))
          .part("cap", box(40, 40, 4).translate(0, 0, 10))
          .step("Attach cap", {
            parts: ["base", "cap"],
            instruction: "Fasten the cap to the base using four M3 bolts.",
          });
        "#,
    );
    assert_sound(&a);
    assert_eq!(a.bom.len(), 2);
    assert_eq!(a.bom[0].name, "M3x12 SHCS");
    assert_eq!(a.bom[0].qty, 4);
    assert_eq!(a.bom[0].spec.as_deref(), Some("DIN 912"));
    assert_eq!(a.bom[0].notes.as_deref(), Some("stainless"));
    assert_eq!(a.bom[1].name, "608 bearing");
    assert_eq!(a.bom[1].qty, 1);
    assert_eq!(a.bom[1].spec, None);
    assert_eq!(a.bom[1].notes, None);

    assert_eq!(a.build_steps.len(), 2);
    assert_eq!(a.build_steps[0].title, "Press bearing into base");
    assert_eq!(a.build_steps[0].parts, vec!["base"]);
    assert_eq!(a.build_steps[0].hardware, vec!["1x 608 bearing"]);
    assert_eq!(a.build_steps[1].title, "Attach cap");
    assert_eq!(a.build_steps[1].parts, vec!["base", "cap"]);
    assert!(a.build_steps[1].hardware.is_empty());

    let guide = a.build_guide_markdown();
    assert!(guide.contains("M3x12 SHCS"), "{guide}");
    assert!(guide.contains("Press bearing into base"), "{guide}");

    let bad_cases: &[(&str, &[&str])] = &[
        (
            "assembly().part('a', cube(1)).bom('', 1);",
            &["bom(\"\")", "`name` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).bom('   ', 1);",
            &["`name` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).bom('M3 bolt', 0);",
            &["bom(\"M3 bolt\")", "`qty`", ">= 1"],
        ),
        (
            "assembly().part('a', cube(1)).bom('M3 bolt', -2);",
            &["`qty`"],
        ),
        (
            "assembly().part('a', cube(1)).bom('M3 bolt', 1.5);",
            &["`qty`"],
        ),
        (
            "assembly().part('a', cube(1)).bom('M3 bolt', 2, { vendor: 'acme' });",
            &["unknown option `vendor`"],
        ),
        (
            "assembly().part('a', cube(1)).step('', { parts: ['a'], instruction: 'do it' });",
            &["`title` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { parts: ['a'], instruction: '  ' });",
            &["`instruction` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { parts: ['a'] });",
            &["`instruction` is required"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { instruction: 'do it' });",
            &["`parts` is required"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { parts: [''], instruction: 'do it' });",
            &["`parts[0]` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { parts: ['missing'], instruction: 'do it' });",
            &["step(\"s\")", "part \"missing\" is not a part"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { parts: ['a'], instruction: 'do it', hardware: [''] });",
            &["`hardware[0]` must not be empty"],
        ),
        (
            "assembly().part('a', cube(1)).step('s', { parts: ['a'], instruction: 'do it', extra: 1 });",
            &["unknown option `extra`"],
        ),
    ];
    for (script, expected) in bad_cases {
        let message = eval_err(script);
        for text in *expected {
            assert!(
                message.contains(text),
                "{text:?} is missing for {script:?}:\n{message}"
            );
        }
    }
}

#[test]
fn import_stl_and_3mf_roundtrip_and_boolean_subtract() {
    let dir = std::env::temp_dir().join(format!(
        "anvil_cad_import_test_{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&dir).unwrap();

    // Build a 2-part assembly (30x20x10 block + 10x10x10 cube = 7000 mm^3) and export both STL and 3MF.
    let src = eval(
        r#"
        assembly("roundtrip_src")
          .part("block", box(30, 20, 10))
          .part("post", cube(10).translate(40, 0, 0));
        "#,
    );
    let stl_path = dir.join("export.stl");
    let threemf_path = dir.join("export.3mf");
    let ascii_path = dir.join("ascii_box.stl");

    export_assembly(&src, &stl_path, ExportFormat::Stl, false).unwrap();
    export_assembly(&src, &threemf_path, ExportFormat::ThreeMf, false).unwrap();

    // Also write an ASCII STL (20x20x10 box = 4000 mm^3).
    let ascii_stl = r#"solid box20
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 0 20 0
      vertex 20 20 0
    endloop
  endfacet
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 20 20 0
      vertex 20 0 0
    endloop
  endfacet
  facet normal 0 0 1
    outer loop
      vertex 0 0 10
      vertex 20 20 10
      vertex 0 20 10
    endloop
  endfacet
  facet normal 0 0 1
    outer loop
      vertex 0 0 10
      vertex 20 0 10
      vertex 20 20 10
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 20 0 0
      vertex 20 0 10
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 20 0 10
      vertex 0 0 10
    endloop
  endfacet
  facet normal 0 1 0
    outer loop
      vertex 0 20 0
      vertex 20 20 10
      vertex 20 20 0
    endloop
  endfacet
  facet normal 0 1 0
    outer loop
      vertex 0 20 0
      vertex 0 20 10
      vertex 20 20 10
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 0 10
      vertex 0 20 10
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 20 10
      vertex 0 20 0
    endloop
  endfacet
  facet normal 1 0 0
    outer loop
      vertex 20 0 0
      vertex 20 20 10
      vertex 20 0 10
    endloop
  endfacet
  facet normal 1 0 0
    outer loop
      vertex 20 0 0
      vertex 20 20 0
      vertex 20 20 10
    endloop
  endfacet
endsolid box20
"#;
    std::fs::write(&ascii_path, ascii_stl).unwrap();

    let script = format!(
        r#"
        const hole = cylinder(4, 14, 64).translate(15, 10, -2);
        const fromStl = importStl({stl}).sub(hole);
        const from3mf = import3mf({tmf}).sub(hole);
        const fromAscii = importStl({ascii}).sub(box(4, 4, 14).translate(8, 8, -2));
        assembly("reimported")
          .part("from_stl", fromStl)
          .part("from_3mf", from3mf)
          .part("from_ascii", fromAscii);
        "#,
        stl = serde_json::to_string(&stl_path.to_string_lossy().as_ref()).unwrap(),
        tmf = serde_json::to_string(&threemf_path.to_string_lossy().as_ref()).unwrap(),
        ascii = serde_json::to_string(&ascii_path.to_string_lossy().as_ref()).unwrap(),
    );

    let reimported = eval(&script);
    assert_sound(&reimported);

    let expected_drilled = 7000.0 - std::f64::consts::PI * 16.0 * 10.0;
    let stl_vol = part(&reimported, "from_stl").stats.volume_mm3;
    let tmf_vol = part(&reimported, "from_3mf").stats.volume_mm3;
    let ascii_vol = part(&reimported, "from_ascii").stats.volume_mm3;

    assert!(
        (stl_vol - expected_drilled).abs() < 2.0,
        "stl_vol={stl_vol} expected={expected_drilled}"
    );
    assert!(
        (tmf_vol - expected_drilled).abs() < 2.0,
        "tmf_vol={tmf_vol} expected={expected_drilled}"
    );
    assert!((stl_vol - tmf_vol).abs() < 1e-2, "{stl_vol} vs {tmf_vol}");
    assert!(
        (ascii_vol - 3840.0).abs() < 1e-2,
        "ascii_vol={ascii_vol} expected=3840"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn import_3mf_applies_transforms_units_custom_rels_and_components() {
    use std::io::Write;
    use zip::write::SimpleFileOptions;

    let dir = std::env::temp_dir().join(format!(
        "anvil_cad_3mf_xform_{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("transformed.3mf");

    let mut cursor = Cursor::new(Vec::new());
    {
        let mut zip = zip::ZipWriter::new(&mut cursor);
        let opts = SimpleFileOptions::default();
        zip.start_file("_rels/.rels", opts).unwrap();
        zip.write_all(
            br#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="r1" Target="/Custom/scene.model" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>"#,
        )
        .unwrap();

        // Unit is centimeter -> 1x2x1 unit box becomes 10x20x10 mm (2000 mm^3).
        // Component wrapper shifts it by +2 cm (+20 mm) in X.
        // Build instantiates two items: one at identity, one rotated 90 deg about Z and shifted +5 cm in Y.
        let model_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="centimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0"/>
          <vertex x="1" y="0" z="0"/>
          <vertex x="1" y="2" z="0"/>
          <vertex x="0" y="2" z="0"/>
          <vertex x="0" y="0" z="1"/>
          <vertex x="1" y="0" z="1"/>
          <vertex x="1" y="2" z="1"/>
          <vertex x="0" y="2" z="1"/>
        </vertices>
        <triangles>
          <triangle v1="0" v2="2" v3="1"/>
          <triangle v1="0" v2="3" v3="2"/>
          <triangle v1="4" v2="5" v3="6"/>
          <triangle v1="4" v2="6" v3="7"/>
          <triangle v1="0" v2="1" v3="5"/>
          <triangle v1="0" v2="5" v3="4"/>
          <triangle v1="2" v2="3" v3="7"/>
          <triangle v1="2" v2="7" v3="6"/>
          <triangle v1="0" v2="4" v3="7"/>
          <triangle v1="0" v2="7" v3="3"/>
          <triangle v1="1" v2="2" v3="6"/>
          <triangle v1="1" v2="6" v3="5"/>
        </triangles>
      </mesh>
    </object>
    <object id="2" type="model">
      <components>
        <component objectid="1" transform="1 0 0 0 1 0 0 0 1 2 0 0"/>
      </components>
    </object>
  </resources>
  <build>
    <item objectid="2"/>
    <item objectid="1" transform="0 1 0 -1 0 0 0 0 1 0 5 0"/>
  </build>
</model>"#;
        zip.start_file("Custom/scene.model", opts).unwrap();
        zip.write_all(model_xml.as_bytes()).unwrap();
        zip.finish().unwrap();
    }
    std::fs::write(&path, cursor.into_inner()).unwrap();

    let script = format!(
        "assembly('xform').part('m', import3mf({p}));",
        p = serde_json::to_string(&path.to_string_lossy().as_ref()).unwrap()
    );
    let a = eval(&script);
    assert_sound(&a);
    let m = part(&a, "m");
    // Two disjoint 10x20x10 mm blocks -> 4000 mm^3 total.
    assert!(
        (m.stats.volume_mm3 - 4000.0).abs() < 1e-2,
        "vol={}",
        m.stats.volume_mm3
    );
    // Item 1: X=[20,30], Y=[0,20], Z=[0,10].
    // Item 2 (90° CCW in XY: (x,y)->(-y,x), then +50 in Y): X=[-20,0], Y=[50,60], Z=[0,10].
    assert_close(m.stats.bounds_mm.min[0], -20.0, 1e-3);
    assert_close(m.stats.bounds_mm.max[0], 30.0, 1e-3);
    assert_close(m.stats.bounds_mm.min[1], 0.0, 1e-3);
    assert_close(m.stats.bounds_mm.max[1], 60.0, 1e-3);
    assert_close(m.stats.bounds_mm.min[2], 0.0, 1e-3);
    assert_close(m.stats.bounds_mm.max[2], 10.0, 1e-3);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn import_sandbox_and_error_handling() {
    let dir = std::env::temp_dir().join(format!(
        "anvil_cad_import_errs_{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&dir).unwrap();

    let sandbox = EvalLimits {
        allow_file_imports: false,
        ..EvalLimits::default()
    };
    for script in [
        "importStl('/nonexistent/file.stl');",
        "import3mf('/nonexistent/file.3mf');",
    ] {
        let err = evaluate_script_with_limits(script, &ParamOverrides::new(), &sandbox)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("file imports are disabled in this sandbox"),
            "{err}"
        );
    }

    // Directory path is rejected.
    let dir_script = format!(
        "importStl({});",
        serde_json::to_string(&dir.to_string_lossy().as_ref()).unwrap()
    );
    assert!(eval_err(&dir_script).contains("not a regular file"));

    // Truncated binary STL is rejected.
    let bad_stl = dir.join("truncated.stl");
    let mut bad_bytes = vec![0u8; 100];
    bad_bytes[80..84].copy_from_slice(&5u32.to_le_bytes());
    std::fs::write(&bad_stl, bad_bytes).unwrap();
    let bad_stl_script = format!(
        "importStl({});",
        serde_json::to_string(&bad_stl.to_string_lossy().as_ref()).unwrap()
    );
    assert!(eval_err(&bad_stl_script).contains("size mismatch"));

    // Invalid ZIP is rejected by import3mf.
    let bad_3mf = dir.join("not_a_zip.3mf");
    std::fs::write(&bad_3mf, b"not a zip file").unwrap();
    let bad_3mf_script = format!(
        "import3mf({});",
        serde_json::to_string(&bad_3mf.to_string_lossy().as_ref()).unwrap()
    );
    assert!(eval_err(&bad_3mf_script).contains("valid 3MF ZIP archive"));

    // Tilde expansion resolves against HOME.
    if let Some(home) = std::env::var_os("HOME") {
        let err = eval_err("importStl('~/__anvil_nonexistent_mesh_98765__.stl');");
        assert!(
            err.contains(&home.to_string_lossy().into_owned()),
            "expected expanded HOME in error: {err}"
        );
    }

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn staging_props_dimensions_placement_immutability_and_readonly() {
    let a = eval(
        r#"
        const phone = props.phone();
        const phoneDrilled = phone.translate(0, 0, 10).sub(cylinder(5, 30, { centered: true }).translate(0, 0, 50));

        // Verify props is frozen and read-only.
        if (!Object.isFrozen(props)) throw new Error("props must be frozen");
        let threwProp = false;
        try { props.phone = () => cube(1); } catch (e) { threwProp = true; }
        if (!threwProp) throw new Error("mutating props.phone should throw");
        let threwAdd = false;
        try { props.extra = 1; } catch (e) { threwAdd = true; }
        if (!threwAdd) throw new Error("adding property to props should throw");
        let threwGlobal = false;
        try { globalThis.props = {}; } catch (e) { threwGlobal = true; }
        if (!threwGlobal) throw new Error("reassigning globalThis.props should throw");

        assembly("props_test")
          .payload("phone", phone, { mass_g: 200 })
          .payload("phone_drilled", phoneDrilled, { mass_g: 190 })
          .payload("tablet", props.tablet(), { mass_g: 480 })
          .payload("can", props.sodaCan(), { mass_g: 380 })
          .payload("aa", props.aaBattery(), { mass_g: 23 })
          .payload("bearing", props.bearing608(), { mass_g: 12 })
          .payload("bolt12", props.m3Bolt(), { mass_g: 1.5 })
          .payload("bolt20", props.m3Bolt(20), { mass_g: 2.0 })
          .payload("card", props.creditCard(), { mass_g: 5 });
        "#,
    );
    assert_sound(&a);

    let check_prop = |name: &str, expected_size: [f32; 3]| {
        let p = part(&a, name);
        let b = &p.stats.bounds_mm;
        for (i, exp) in expected_size.into_iter().enumerate() {
            assert_close(p.stats.size_mm[i], exp, 0.05);
        }
        // Centered on XY, resting on Z = 0.
        assert_close(0.5 * (b.min[0] + b.max[0]), 0.0, 0.02);
        assert_close(0.5 * (b.min[1] + b.max[1]), 0.0, 0.02);
        assert_close(b.min[2], 0.0, 1e-4);
    };

    check_prop("phone", [75.0, 8.5, 155.0]);
    check_prop("tablet", [180.0, 7.0, 250.0]);
    check_prop("can", [66.0, 66.0, 122.0]);
    check_prop("aa", [14.5, 14.5, 50.5]);
    check_prop("bearing", [22.0, 22.0, 7.0]);
    check_prop("bolt12", [5.5, 5.5, 15.0]);
    check_prop("bolt20", [5.5, 5.5, 23.0]);
    check_prop("card", [85.6, 53.98, 0.76]);

    // 608 bearing has an 8 mm ID bore: volume = pi * (11^2 - 4^2) * 7.
    let expected_bearing_vol = std::f64::consts::PI * (121.0 - 16.0) * 7.0;
    let bearing_vol = part(&a, "bearing").stats.volume_mm3;
    assert!(
        (bearing_vol - expected_bearing_vol).abs() < 5.0,
        "bearing_vol={bearing_vol} expected={expected_bearing_vol}"
    );

    // Original phone was untouched by `.translate().sub()`.
    assert!(part(&a, "phone_drilled").stats.volume_mm3 < part(&a, "phone").stats.volume_mm3);

    // Invalid m3Bolt length is rejected.
    assert!(eval_err("props.m3Bolt(0);").contains("`length_mm`"));
    assert!(eval_err("props.m3Bolt(-5);").contains("`length_mm`"));
}

#[test]
fn print_up_layer_normal_and_case_params_are_parsed_and_validated() {
    let a = eval(
        r#"
        const open = param("open", 0, { min: 0, max: 1, step: 1 });
        assembly("case_params")
          .part("leg", box(10, 50, 4).centerXY(), { print_up: [0, 3, 4] })
          .test("standing", {
            params: { open: 1 },
            motors: false,
            expect: [{ part: "leg", max_tilt_deg: 2 }],
          })
          .stress("loaded", {
            part: "leg",
            force_n: [0, 0, -5],
            layer_normal: [0, -3, 4],
            params: { open: 1 },
          });
        "#,
    );
    let leg = part(&a, "leg");
    let pu = leg.print_up.expect("print_up should be set");
    assert_close(pu[0], 0.0, 1e-5);
    assert_close(pu[1], 0.6, 1e-5);
    assert_close(pu[2], 0.8, 1e-5);

    assert_eq!(a.tests[0].params.get("open"), Some(&1.0));
    let sc = a.stress_case_by_name("loaded").expect("stress case");
    assert_eq!(sc.params.get("open"), Some(&1.0));
    let ln = sc.load.layer_normal.expect("layer_normal");
    assert_close(ln[0], 0.0, 1e-5);
    assert_close(ln[1], -0.6, 1e-5);
    assert_close(ln[2], 0.8, 1e-5);

    // Reject zero vectors and unknown/invalid params keys.
    assert!(eval_err("assembly().part('a', cube(5), { print_up: [0, 0, 0] });").contains("print_up"));
    assert!(
        eval_err(
            "assembly().part('a', cube(5)).stress('s', { part: 'a', force_n: [1,0,0], layer_normal: [0,0,0] });"
        )
        .contains("layer_normal")
    );
    assert!(
        eval_err("assembly().part('a', cube(5)).test('t', { params: { nope: 1 } });")
            .contains("is not a declared param()")
    );
    assert!(
        eval_err(
            "assembly().part('a', cube(5)).stress('s', { part: 'a', force_n: [1,0,0], params: { nope: 1 } });"
        )
        .contains("is not a declared param()")
    );
    assert!(
        eval_err(
            "const x = param('x', 1); assembly().part('a', cube(5)).test('t', { params: { x: 'hi' } });"
        )
        .contains("finite number")
    );
}

#[test]
fn physics_scenes_are_parsed_and_validated() {
    let a = eval(
        r#"
        const open = param("open", 0, { min: 0, max: 1, step: 1 });
        assembly("scene_demo")
          .part("frame", cube(20))
          .part("crank", box(4, 20, 4).translate(20, 0, 0))
          .scene("Motorized Kinematics", {
            description: "Watch the mechanism spin smoothly",
            gravity: false,
            ground_plane: false,
            contact_mode: "kinematic_coupled",
            fixed_parts: ["frame"],
            motors: true,
            params: { open: 1 },
            view: "front",
          })
          .scene("Hand Crank", {
            contact_mode: "full_contact",
            fixed_parts: ["frame"],
          });
        "#,
    );
    assert_eq!(a.physics_scenes.len(), 2);
    let s0 = a.scene_by_name("Motorized Kinematics").unwrap();
    assert_eq!(s0.description.as_deref(), Some("Watch the mechanism spin smoothly"));
    assert!(!s0.gravity);
    assert!(!s0.ground_plane);
    assert!(s0.motors);
    assert_eq!(s0.fixed_parts, vec!["frame"]);
    assert_eq!(s0.params.get("open"), Some(&1.0));
    assert!(s0.view.is_some());

    let s1 = a.scene_by_name("Hand Crank").unwrap();
    assert!(s1.gravity);
    assert!(s1.ground_plane);
    assert!(!s1.motors);

    assert!(eval_err("assembly().part('a', cube(5)).scene('', {});").contains("must not be empty"));
    assert!(
        eval_err("assembly().part('a', cube(5)).scene('s', { fixed_parts: ['missing'] });")
            .contains("is not a part")
    );
    assert!(
        eval_err("assembly().part('a', cube(5)).scene('s', { params: { missing: 1 } });")
            .contains("is not a declared param()")
    );
    assert!(
        eval_err("assembly().part('a', cube(5)).scene('s', {}).scene('s', {});")
            .contains("already exists")
    );
}

#[test]
fn convex_unions_and_custom_collider_solids_produce_compound_colliders() {
    let a = eval(
        r#"
        const base = box(40, 20, 4);
        const leftWall = box(4, 20, 16).translate(0, 0, 4);
        const rightWall = box(4, 20, 16).translate(36, 0, 4);

        // Union of convex pieces automatically keeps an exact compound_convex collider.
        const autoUnion = union(base, leftWall, rightWall);

        // Filleted/concave visual mesh can carry separate exact convex collider pieces
        // via an array or a compound Solid, keeping visual mesh intact.
        const prettyVisual = polygon([[0, 0], [40, 0], [40, 20], [36, 20], [36, 4], [4, 4], [4, 20], [0, 20]])
          .fillet(1.5)
          .extrude(20, { fillet: 0.8 })
          .rotate(90, 0, 0)
          .translate(0, 20, 0);

        const singlePiece = box(10, 10, 10).translate(5, 0, 0);

        assembly("colliders")
          .part("auto_union", autoUnion)
          .part("custom_array", prettyVisual, { collider: [base, leftWall, rightWall] })
          .part("custom_solid", prettyVisual, { collider: autoUnion })
          .payload("custom_single", prettyVisual, { collider: singlePiece });
        "#,
    );

    let auto_union = a.part_by_name("auto_union").unwrap();
    assert!(
        matches!(&auto_union.collider_hint, ColliderHint::CompoundConvex(h) if h.len() == 3),
        "expected 3-hull CompoundConvex on auto_union, got {:?}",
        auto_union.collider_hint
    );

    let custom_array = a.part_by_name("custom_array").unwrap();
    assert!(
        matches!(&custom_array.collider_hint, ColliderHint::CompoundConvex(h) if h.len() == 3),
        "expected 3-hull CompoundConvex on custom_array, got {:?}",
        custom_array.collider_hint
    );
    // Visual mesh stays the detailed filleted solid, not the coarse collider blocks.
    assert!(
        custom_array.mesh.indices.len() > auto_union.mesh.indices.len(),
        "custom collider should preserve the detailed visual mesh"
    );

    let custom_solid = a.part_by_name("custom_solid").unwrap();
    assert!(
        matches!(&custom_solid.collider_hint, ColliderHint::CompoundConvex(h) if h.len() == 3),
        "expected 3-hull CompoundConvex on custom_solid, got {:?}",
        custom_solid.collider_hint
    );

    let custom_single = a.part_by_name("custom_single").unwrap();
    assert!(
        matches!(&custom_single.collider_hint, ColliderHint::CompoundConvex(h) if h.len() == 1),
        "expected 1-hull CompoundConvex on custom_single, got {:?}",
        custom_single.collider_hint
    );

    // Concave solid in a union still falls back cleanly to AutoVhacd.
    let fallback = eval(
        r#"
        const concave = cube(20).subtract(cube(10).translate(5, 5, 5));
        assembly("fb").part("p", union(concave, box(4, 4, 4).translate(20, 0, 0)));
        "#,
    );
    assert!(matches!(
        fallback.part_by_name("p").unwrap().collider_hint,
        ColliderHint::AutoVhacd
    ));

    // Validation of invalid custom collider inputs.
    assert_rejected(&[
        (
            "assembly().part('a', cube(5), { collider: [] });",
            &["`collider` array must not be empty"],
        ),
        (
            "assembly().part('a', cube(5), { collider: [cube(5), 'bad'] });",
            &["`collider[1]` must be a Solid"],
        ),
        (
            "const c = cube(10).subtract(cube(6).translate(2, 2, 2)); assembly().part('a', c, { collider: c });",
            &["`collider` solid is concave"],
        ),
        (
            "const c = cube(10).subtract(cube(6).translate(2, 2, 2)); assembly().part('a', c, { collider: [cube(2), c] });",
            &["`collider[1]` is concave"],
        ),
        (
            "const empty = cube(5).subtract(cube(5)); assembly().part('a', cube(5), { collider: empty });",
            &["`collider` solid is empty"],
        ),
        (
            "assembly().part('a', cube(5), { collider: 42 });",
            &["`collider` must be"],
        ),
    ]);
}

#[test]
fn joint_contacts_and_test_clearance_options_parse_and_validate() {
    let a = eval(
        r#"
        assembly("hinge")
          .part("base", cube(20), { fixed: true })
          .part("lid", cube(20).translate(0, 0, 22))
          .joint({
            name: "h",
            kind: "revolute",
            parent: "base",
            child: "lid",
            anchor: [0, 0, 20],
            axis: [1, 0, 0],
            contacts: true,
          })
          .test("t", {
            allow_overlap: [{ a: "base", b: "lid", max_mm: 0.15 }],
            clearance_samples: 80,
          });
        "#,
    );
    assert!(a.joints[0].contacts);
    assert_eq!(a.tests[0].clearance_samples, Some(80));
    assert_eq!(a.tests[0].allow_overlap.len(), 1);
    assert_eq!(a.tests[0].allow_overlap[0].a, "base");
    assert_eq!(a.tests[0].allow_overlap[0].b, "lid");
    assert!((a.tests[0].allow_overlap[0].max_mm - 0.15).abs() < 1e-6);

    assert_rejected(&[
        (
            r#"assembly().part("a", cube(5)).part("b", cube(5)).joint({
              name: "w", kind: "fixed", parent: "a", child: "b", contacts: true
            });"#,
            &["`contacts: true` is only supported"],
        ),
        (
            r#"assembly().part("a", cube(5)).part("b", cube(5)).joint({
              name: "g", kind: "gear", parent: "a", child: "b", gear_ratio: -1, contacts: true
            });"#,
            &["`contacts: true` is only supported"],
        ),
        (
            r#"assembly().part("a", cube(5)).part("b", cube(5)).joint({
              name: "r", kind: "rack_and_pinion", parent: "a", child: "b", gear_ratio: 10, contacts: true
            });"#,
            &["`contacts: true` is only supported"],
        ),
        (
            r#"assembly().part("a", cube(5)).test("t", { allow_overlap: [{ a: "a", b: "a", max_mm: 0.1 }] });"#,
            &["`a` and `b` are both"],
        ),
        (
            r#"assembly().part("a", cube(5)).part("b", cube(5)).test("t", { allow_overlap: [{ a: "a", b: "b", max_mm: -0.1 }] });"#,
            &["`max_mm`"],
        ),
        (
            r#"assembly().part("a", cube(5)).part("b", cube(5)).test("t", {
              allow_overlap: [{ a: "a", b: "b", max_mm: 0.1 }, { a: "b", b: "a", max_mm: 0.2 }]
            });"#,
            &["more than once"],
        ),
        (
            r#"assembly().part("a", cube(5)).test("t", { allow_overlap: [{ a: "a", b: "ghost", max_mm: 0.1 }] });"#,
            &["allow_overlap.b", "ghost"],
        ),
        (
            r#"assembly().part("a", cube(5)).test("t", { clearance_samples: 1 });"#,
            &["`clearance_samples` must be between 2 and 2000"],
        ),
        (
            r#"assembly().part("a", cube(5)).test("t", { clearance_samples: 2001 });"#,
            &["`clearance_samples` must be between 2 and 2000"],
        ),
        (
            r#"assembly().part("a", cube(5)).stress("s", { part: "a", force_n: [1, 0, 0], min_safety_factor: 0 });"#,
            &["`min_safety_factor`"],
        ),
        (
            r#"assembly().part("a", cube(5)).stress("s", { part: "a", force_n: [1, 0, 0], min_safety_factor: -2 });"#,
            &["`min_safety_factor`"],
        ),
        (
            r#"assembly().part("a", cube(5)).stress("s", { part: "a", force_n: [1, 0, 0], min_safety_factor: 1e-100 });"#,
            &["`min_safety_factor`", "32-bit float"],
        ),
    ]);

    let s = eval(
        r#"
        assembly("sf")
          .part("beam", box(100, 10, 10))
          .stress("load", { part: "beam", force_n: [0, 0, -10], min_safety_factor: 2.5 });
        "#,
    );
    assert_eq!(s.stress_cases[0].load.min_safety_factor, Some(2.5));
}

#[test]
fn custom_materials_joint_springs_gravity_colliders_console_and_multipart_imports() {
    let asm = eval(
        r#"
        console.log("building", 42);
        const r = rack({ teeth: 6, module: 2, thickness: 8, base_height: 8 });
        const hole = cylinder(1.5, 10).translate(10, -7, -1);
        const rackWithHole = r.subtract(hole);
        const rackWithBoss = rackWithHole.union(box(6, 4, 8).translate(20, -10, 0));
        const g = spurGear({ teeth: 12, module: 2, thickness: 6 });
        const slicedGear = g.intersect(box(20, 20, 10, { centered: true }));
        const cutConvex = box(10, 10, 10).intersect(box(10, 10, 10).translate(5, 0, 0));

        assembly("topic4")
          .part("nylon", box(20, 10, 10), {
            material: {
              base: "PETG",
              name: "Nylon-CF",
              density_g_cm3: 1.18,
              friction: 0.25,
              restitution: 0.1,
              youngs_modulus_mpa: 6500,
              yield_strength_mpa: 85,
              layer_yield_ratio: 0.4,
            },
          })
          .part("alloy", box(10, 10, 10).translate(30, 0, 0), {
            material: { base: "Aluminum", name: "6061-T6" },
          })
          .part("standalone_mat", box(10, 10, 10).translate(30, 30, 0), {
            material: { density_g_cm3: 1.5, friction: 0.7 },
          })
          .part("rack_part", rackWithBoss.translate(0, 30, 0))
          .part("sliced_gear", slicedGear.translate(60, 0, 0))
          .part("cut_convex", cutConvex.translate(60, 30, 0))
          .payload("cell", props.aaBattery().translate(-30, 0, 0), { mass_g: 23 })
          .payload("screw", props.m3Bolt(10).translate(-50, 0, 0), { mass_g: 1.5 })
          .joint({
            name: "spring_hinge",
            kind: "revolute",
            parent: "ground",
            child: "nylon",
            anchor: [0, 5, 5],
            axis: [0, 1, 0],
            stiffness: 0.5,
            damping: 0.05,
            rest_pos: 0.2,
            friction: 0.1,
          })
          .test("tilted_g", { gravity: [0, -9.81, 0] })
          .test("zero_vec_g", { gravity: [0, 0, 0] })
          .scene("wall_scene", { gravity: [0, -9.81, 0] });
        "#,
    );

    assert_eq!(asm.console, vec!["building 42"]);

    let nylon = asm.part_by_name("nylon").unwrap();
    assert_eq!(nylon.material.name, "Nylon-CF");
    assert!((nylon.material.density_g_cm3 - 1.18).abs() < 1e-4);
    assert!((nylon.material.yield_strength_mpa() - 85.0).abs() < 1e-4);
    assert!((nylon.material.layer_yield_strength_mpa() - 34.0).abs() < 1e-4);

    // Renamed base material preserves Aluminum's yield (270 MPa) and isotropic ratio (1.0).
    let alloy = asm.part_by_name("alloy").unwrap();
    assert_eq!(alloy.material.name, "6061-T6");
    assert!((alloy.material.yield_strength_mpa() - 270.0).abs() < 1e-4);
    assert!((alloy.material.layer_yield_strength_mpa() - 270.0).abs() < 1e-4);

    // Standalone custom material without base defaults name to "Custom" and inherits PLA yield/ratio.
    let standalone = asm.part_by_name("standalone_mat").unwrap();
    assert_eq!(standalone.material.name, "Custom");
    assert!((standalone.material.density_g_cm3 - 1.5).abs() < 1e-4);
    assert!((standalone.material.yield_strength_mpa() - 50.0).abs() < 1e-4);
    assert!((standalone.material.layer_yield_strength_mpa() - 22.5).abs() < 1e-4);

    // Rack base-bar hole & backing union keep compound_convex; intersect drops gear meta & keeps convex.
    assert_eq!(
        asm.part_by_name("rack_part").unwrap().stats.collider_kind,
        "compound_convex"
    );
    assert!(asm.part_by_name("sliced_gear").unwrap().stats.gear.is_none());
    assert_eq!(
        asm.part_by_name("cut_convex").unwrap().stats.collider_kind,
        "convex_hull"
    );
    assert_eq!(
        asm.part_by_name("cell").unwrap().stats.collider_kind,
        "compound_convex"
    );
    assert_eq!(
        asm.part_by_name("screw").unwrap().stats.collider_kind,
        "compound_convex"
    );

    // Tooth-spanning cutter drops rack's compound_convex collider.
    let ruined_rack = eval(
        r#"
        const r = rack({ teeth: 4, module: 2, thickness: 8, base_height: 6 });
        const cutter = box(4, 20, 20).translate(5, -5, -6);
        assembly("r").part("bad", r.subtract(cutter));
        "#,
    );
    assert_eq!(
        ruined_rack.part_by_name("bad").unwrap().stats.collider_kind,
        "auto_vhacd"
    );

    // Joint passive mechanics and gravity vectors.
    assert_eq!(asm.joints[0].stiffness, Some(0.5));
    assert_eq!(asm.joints[0].damping, Some(0.05));
    assert_eq!(asm.joints[0].rest_pos, Some(0.2));
    assert_eq!(asm.joints[0].friction, Some(0.1));
    assert!(asm.tests[0].gravity);
    assert_eq!(asm.tests[0].gravity_mps2, Some([0.0, -9.81, 0.0]));
    assert!(!asm.tests[1].gravity);
    assert_eq!(asm.tests[1].gravity_mps2, None);
    assert_eq!(asm.physics_scenes[0].gravity_mps2, Some([0.0, -9.81, 0.0]));

    // Validation rejections.
    assert_rejected(&[
        (
            r#"assembly().part("a", cube(5), { material: 42 });"#,
            &["`material`"],
        ),
        (
            r#"assembly().part("a", cube(5), { material: { base: "Unobtanium" } });"#,
            &["Unobtanium"],
        ),
        (
            r#"assembly().part("a", cube(5), { material: { name: "   " } });"#,
            &["`name` must not be empty"],
        ),
        (
            r#"assembly().part("a", cube(5), { material: { layer_yield_ratio: 1.5 } });"#,
            &["`layer_yield_ratio`"],
        ),
        (
            r#"assembly().part("a", cube(5)).joint({ name: "j", kind: "fixed", parent: "ground", child: "a", stiffness: 1 });"#,
            &["revolute", "prismatic"],
        ),
        (
            r#"assembly().part("a", cube(5)).joint({ name: "j", kind: "revolute", parent: "ground", child: "a", anchor: [0,0,0], axis: [0,0,1], rest_pos: 0.5 });"#,
            &["`rest_pos` requires `stiffness` > 0"],
        ),
        (
            r#"assembly().part("a", cube(5)).joint({ name: "j", kind: "revolute", parent: "ground", child: "a", anchor: [0,0,0], axis: [0,0,1], motor_velocity: 1, friction: 0.2 });"#,
            &["`motor_velocity` cannot be combined"],
        ),
        (
            r#"assembly().part("a", cube(5)).test("t", { gravity: "down" });"#,
            &["`gravity`"],
        ),
    ]);

    // Multi-part 3MF export -> import3mfParts with scale, plus STL scale/weld options & duplicate 3MF names.
    let dir = std::env::temp_dir().join(format!("anvil_cad_t4_3mf_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let threemf_path = dir.join("multi.3mf");
    let src_asm = eval(
        r#"
        assembly("src")
          .part("block_a", box(10, 10, 10))
          .part("block_b", box(10, 10, 10).translate(20, 0, 0));
        "#,
    );
    let bytes = anvil_core::export_threemf_bytes(&src_asm, false).unwrap();
    std::fs::write(&threemf_path, bytes).unwrap();
    let stl_path = dir.join("block.stl");
    let stl_bytes = anvil_core::export_stl_bytes(&eval(r#"assembly("s").part("b", box(10, 10, 10));"#), false).unwrap();
    std::fs::write(&stl_path, stl_bytes).unwrap();
    let script = format!(
        r#"
        const items = import3mfParts({path:?}, {{ scale: 2.0, weld_tol_mm: 1e-4 }});
        if (items.length !== 2) throw new Error("expected 2 parts, got " + items.length);
        const scaledStl = importStl({stl:?}, {{ scale: 2.0, weld_tol_mm: 1e-4 }});
        const a = assembly("reimported");
        for (const item of items) a.part(item.name, item.solid);
        a.part("stl_part", scaledStl.translate(0, 40, 0));
        a;
        "#,
        path = threemf_path.to_string_lossy(),
        stl = stl_path.to_string_lossy()
    );
    let reimported = eval(&script);
    assert_eq!(reimported.parts.len(), 3);
    assert_eq!(reimported.parts[0].name, "block_a");
    assert_eq!(reimported.parts[1].name, "block_b");
    assert!((reimported.parts[0].stats.size_mm[0] - 20.0).abs() < 0.1);
    // Transform offset (20 mm) also scaled by 2.0 -> 40 mm.
    assert!((reimported.parts[1].stats.bounds_mm.min[0] - 40.0).abs() < 0.1);
    assert!((reimported.parts[2].stats.size_mm[0] - 20.0).abs() < 0.1);

    // Duplicate object names in a 3MF archive are disambiguated with _2, _3.
    let dup_path = dir.join("dup.3mf");
    let mut dup_src = src_asm.clone();
    dup_src.parts[1].name = "block_a".into();
    let dup_bytes = anvil_core::export_threemf_bytes(&dup_src, false).unwrap();
    std::fs::write(&dup_path, dup_bytes).unwrap();
    let dup_script = format!(
        r#"
        const items = import3mfParts({path:?});
        const a = assembly("dups");
        for (const item of items) a.part(item.name, item.solid);
        a;
        "#,
        path = dup_path.to_string_lossy()
    );
    let dup_asm = eval(&dup_script);
    assert_eq!(dup_asm.parts[0].name, "block_a");
    assert_eq!(dup_asm.parts[1].name, "block_a_2");
    let _ = std::fs::remove_dir_all(&dir);
}
