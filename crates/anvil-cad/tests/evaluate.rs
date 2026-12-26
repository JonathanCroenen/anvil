//! End-to-end tests of script evaluation through the public API.

use anvil_cad::{
    EvalLimits, evaluate_script, evaluate_script_with_limits, scripting_api_reference,
};
use anvil_core::{
    Assembly, ColliderHint, ContactMode, JointKind, ParamOverrides, Part, export_stl_bytes,
    export_threemf_bytes,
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
    assert_eq!(a.parts.len(), 31);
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
          .part("e", gear, { collider: "compound" });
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
        ColliderHint::AutoVhacd
    ));
    assert!(matches!(
        part(&a, "e").collider_hint,
        ColliderHint::CompoundConvex(_)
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
          "union", "hull", "param", "assembly"];
        for (const n of builtins) if (typeof globalThis[n] !== "function") throw new Error("missing " + n);
        throw new Error("NAMES " + [...builtins, ...methods(cube(1)), ...methods(circle(1)), ...methods(assembly())].join(" ") + " END");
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
