//! Expectations, warnings, clearance events and the summary.

use super::working_loads::{full_contact_test, loaded_test, vise};
use super::*;
use crate::test_meshes::grid_solid;

/// A slider at 10 mm/s and a hinge at 0.5 rad/s: 20 mm and 57.3° within the two seconds of a test.
fn slider_and_hinge() -> Assembly {
    let cube = box_mesh([-5.0; 3], [5.0; 3]);
    let mut rail = joint("rail", JointKind::Prismatic, "ground", "slider");
    rail.axis = [1.0, 0.0, 0.0];
    rail.motor_velocity = Some(10.0);
    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "rotor");
    hinge.anchor = [0.0, 50.0, 0.0];
    hinge.motor_velocity = Some(0.5);
    assembly(
        vec![
            part("slider", cube.clone()),
            part_at("rotor", cube, [0.0, 50.0, 0.0]),
        ],
        vec![rail, hinge],
    )
}

fn run_expecting(expect: Vec<MotionExpectation>) -> SimResult {
    let test = SimTestDef {
        expect,
        ..mechanism_test()
    };
    run_simulation(&slider_and_hinge(), None, Some(test)).unwrap()
}

#[test]
fn met_expectations_pass() {
    let result = run_expecting(vec![
        MotionExpectation {
            // The slider ends at 20 mm but for rounding.
            min_travel_mm: Some(20.0),
            max_travel_mm: Some(20.0),
            max_rotation_deg: Some(0.0),
            ..expecting("slider")
        },
        MotionExpectation {
            max_travel_mm: Some(0.0),
            min_rotation_deg: Some(57.0),
            max_rotation_deg: Some(58.0),
            ..expecting("rotor")
        },
    ]);
    assert!(result.is_passed(), "{}", result.summary);
    assert!(result.failures.is_empty());
    assert!(result.warnings.is_empty(), "{:?}", result.warnings);
}

#[test]
fn every_missed_limit_fails_the_test_and_is_explained() {
    let cases = [
        (
            MotionExpectation {
                min_travel_mm: Some(25.0),
                ..expecting("slider")
            },
            "'slider' moved 20.00 mm, expected at least 25.00 mm",
        ),
        (
            MotionExpectation {
                max_travel_mm: Some(15.0),
                ..expecting("slider")
            },
            "'slider' moved 20.00 mm, expected at most 15.00 mm",
        ),
        (
            MotionExpectation {
                min_rotation_deg: Some(90.0),
                ..expecting("rotor")
            },
            "'rotor' turned 57.30°, expected at least 90.00°",
        ),
        (
            MotionExpectation {
                max_rotation_deg: Some(45.0),
                ..expecting("rotor")
            },
            "'rotor' turned 57.30°, expected at most 45.00°",
        ),
    ];
    for (expected, message) in &cases {
        let result = run_expecting(vec![expected.clone()]);
        assert!(result.is_failed(), "{}", result.summary);
        assert_eq!(result.failures, [*message]);
        assert!(result.summary.starts_with("FAIL"), "{}", result.summary);
        assert!(result.summary.contains(message), "{}", result.summary);
    }
    let all = run_expecting(cases.iter().map(|(expected, _)| expected.clone()).collect());
    assert_eq!(all.failures.len(), cases.len());
}

#[test]
fn expectation_for_an_unknown_part_is_an_error() {
    let test = SimTestDef {
        expect: vec![expecting("ghost")],
        ..mechanism_test()
    };
    let scene = slider_and_hinge();
    let error = run_simulation(&scene, None, Some(test.clone())).unwrap_err();
    assert!(error.to_string().contains("unknown part 'ghost'"));
    assert!(run_live_stepper(&scene, None, Some(test)).is_err());
}

#[test]
fn motors_without_strength_are_called_out() {
    let mut scene = slider_and_hinge();
    for joint in &mut scene.joints {
        joint.motor_max_force = Some(0.0);
    }
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    let [slider, hinge] = &result.warnings[..] else {
        panic!("{:?}", result.warnings);
    };
    assert!(slider.contains("joint 'rail' ('slider')"), "{slider}");
    assert!(hinge.contains("joint 'hinge' ('rotor')"), "{hinge}");
    for warning in [slider, hinge] {
        assert!(warning.contains("motor_max_force is 0"), "{warning}");
        assert!(result.summary.contains(warning), "{}", result.summary);
    }
    // Only an expectation makes standing still a failure.
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);

    // Something else may move a joint whose motor has no strength.
    let load = push("slider", [1.0, 0.0, 0.0], 0.01);
    let test = SimTestDef {
        pushes: vec![load],
        ..mechanism_test()
    };
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    assert!(motion(&result, "slider").max_displacement_mm > 1.0);
    assert!(result.warnings[0].contains("cannot drive anything"));
}

#[test]
fn blocked_motor_is_called_out() {
    let test = SimTestDef {
        check_interference: false,
        ..full_contact_test()
    };
    // The rack already touches the block, so that the pinion can only take up the backlash.
    for contact_mode in [ContactMode::Hybrid, ContactMode::FullContact] {
        let mut scene = vise(0.0);
        // Too weak to press into the compliant contact of the hybrid mode.
        scene.joints[0].motor_max_force = Some(0.01);
        let test = SimTestDef {
            contact_mode,
            ..test.clone()
        };
        let result = run_simulation(&scene, None, Some(test)).unwrap();
        let [warning] = &result.warnings[..] else {
            panic!("{contact_mode:?}: {}", result.summary);
        };
        assert!(warning.contains("joint 'shaft' ('pinion')"), "{warning}");
        assert!(warning.contains("stalled or blocked"), "{warning}");
        assert!(result.summary.contains(warning), "{}", result.summary);
    }
    // Clamping something after a stretch of free travel is what a vise is for.
    let result = run_simulation(&vise(5.0), None, Some(test)).unwrap();
    assert!(result.warnings.is_empty(), "{:?}", result.warnings);
}

#[test]
fn stall_is_judged_by_the_motion_of_the_joint_itself() {
    let mut scene = slider_and_hinge();
    // The rotor rides on the slider, held in place by the stops of its own hinge.
    scene.joints[1].parent = "slider".into();
    scene.joints[1].limits = Some([0.0, 0.0]);
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    assert!(motion(&result, "rotor").max_displacement_mm > 19.0);
    let [warning] = &result.warnings[..] else {
        panic!("{}", result.summary);
    };
    assert!(warning.contains("'hinge'"), "{warning}");

    // A motor may carry its joint's parent past a child that stands still.
    let mut scene = slider_and_hinge();
    scene.parts.truncate(1);
    scene.joints.truncate(1);
    let mut post = part_at("post", box_mesh([-5.0; 3], [5.0; 3]), [0.0, 50.0, 0.0]);
    post.fixed = true;
    scene.parts.push(post);
    scene.joints[0].parent = "slider".into();
    scene.joints[0].child = "post".into();
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    assert!(motion(&result, "slider").max_displacement_mm > 19.0);
    assert!(result.warnings.is_empty(), "{:?}", result.warnings);

    // A slow motor that does what it is told has not stalled.
    let mut scene = slider_and_hinge();
    scene.joints[0].motor_velocity = Some(0.02);
    scene.joints[1].motor_velocity = Some(0.002);
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    assert!(result.warnings.is_empty(), "{:?}", result.warnings);
}

/// Every event has to be covered by the smallest clearance.
fn assert_consistent(result: &SimResult) {
    let least = result.min_observed_clearance_mm.unwrap();
    for event in &result.interference_events {
        assert!(event.signed_distance_mm >= least, "{event:?} vs {least}");
    }
}

#[test]
fn only_overlapping_teeth_are_events() {
    let test = |force_n| SimTestDef {
        min_clearance_mm: 0.2,
        ..loaded_test(force_n)
    };
    let mut scene = vise(100.0);
    let loaded = run_simulation(&scene, None, Some(test(10.0))).unwrap();
    assert_eq!(loaded.status, SimStatus::Completed, "{}", loaded.summary);
    assert!(!loaded.interference_events.is_empty());
    for event in &loaded.interference_events {
        assert!(event.signed_distance_mm < -0.001, "{event:?}");
    }
    assert_consistent(&loaded);
    assert!(loaded.summary.contains("tooth overlap"));
    assert!(!loaded.summary.contains("below the"), "{}", loaded.summary);

    // The rack coasts within the backlash, touching the pinion now and then.
    scene.joints[0].motor_velocity = Some(0.2);
    let idle = run_simulation(&scene, None, Some(full_contact_test())).unwrap();
    assert!(idle.min_observed_clearance_mm.unwrap() < 0.1);
    for event in &idle.interference_events {
        assert!(event.signed_distance_mm < -0.001, "{event:?}");
    }
    assert_consistent(&idle);
}

#[test]
fn tight_gap_next_to_a_mesh_is_still_reported() {
    // A guide that runs 0.1 mm below the rack.
    let mut scene = vise(100.0);
    let bottom = -16.0 - 2.25 * 2.0 - 2.0;
    let corners = ([-60.0, bottom - 5.1, 0.0], [60.0, bottom - 0.1, 8.0]);
    let mut guide = part("guide", box_mesh(corners.0, corners.1));
    guide.fixed = true;
    scene.parts.push(guide);
    let result = run_simulation(&scene, None, Some(loaded_test(10.0))).unwrap();
    let guide = result
        .interference_events
        .iter()
        .find(|e| e.part_b == "guide")
        .expect("the gap is below the default target");
    assert_eq!(guide.part_a, "rack");
    assert!((guide.signed_distance_mm - 0.1).abs() < 0.02, "{guide:?}");
    assert!(
        result
            .summary
            .contains("mm between rack and guide, below the 0.20 mm target"),
        "{}",
        result.summary
    );
    assert_consistent(&result);
}

#[test]
fn parts_that_stop_each_other_may_touch_but_not_come_close() {
    let slider = |name: &str, x: f32| part(name, box_mesh([x, 0.0, 0.0], [x + 10.0, 10.0, 10.0]));
    let rail = |child: &str| {
        let mut rail = joint(child, JointKind::Prismatic, "ground", child);
        rail.axis = [1.0, 0.0, 0.0];
        rail
    };
    let events = |gap_mm: f32, contact_mode| {
        let parts = vec![slider("a", 0.0), slider("b", 10.0 + gap_mm)];
        let scene = assembly(parts, vec![rail("a"), rail("b")]);
        let test = SimTestDef {
            contact_mode,
            min_clearance_mm: 0.2,
            ..mechanism_test()
        };
        let plan = Plan::new(&scene, test).unwrap();
        let mut monitor = ClearanceMonitor::new(&scene, &plan);
        let poses: Vec<Pose> = scene.parts.iter().map(|p| p.initial_pose).collect();
        monitor.sample(0.0, &poses);
        monitor.events.len()
    };
    for (gap_mm, expected) in [(0.3, 0), (0.1, 1), (0.0, 0), (-0.02, 1)] {
        let found = events(gap_mm, ContactMode::FullContact);
        assert_eq!(found, expected, "{gap_mm} mm");
    }
    assert_eq!(events(0.0, ContactMode::Hybrid), 1);
}

#[test]
fn vise_passes_after_clamping_its_block() {
    let result = run_simulation(&vise(5.0), None, Some(full_contact_test())).unwrap();
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert_consistent(&result);
}

#[test]
fn jammed_payload_counts_towards_the_smallest_clearance() {
    let mut stand = part("stand", box_mesh([-20.0, -20.0, 0.0], [20.0, 20.0, 10.0]));
    stand.fixed = true;
    let payload = part("payload", box_mesh([-5.0, -5.0, 8.0], [5.0, 5.0, 18.0]));
    let result = run_simulation(&assembly(vec![stand, payload], vec![]), None, None).unwrap();
    assert!(result.is_failed());
    assert!(result.min_observed_clearance_mm.unwrap() < -1.9);
    assert_consistent(&result);
}

#[test]
fn summary_describes_what_the_scene_contains() {
    let test = SimTestDef {
        expect: vec![MotionExpectation {
            min_travel_mm: Some(50.0),
            ..expecting("slider")
        }],
        ..mechanism_test()
    };
    let mechanism = run_simulation(&slider_and_hinge(), None, Some(test)).unwrap();
    let summary = &mechanism.summary;
    assert!(summary.starts_with("FAIL 'default'"), "{summary}");
    assert!(
        summary.contains("largest displacement 20.0 mm (slider)"),
        "{summary}"
    );
    assert!(
        summary.contains("slider moved 20.0 mm, rotor turned 57.3°"),
        "{summary}"
    );
    assert!(summary.contains("expected at least 50.00 mm"), "{summary}");

    let standing = run_simulation(&assembly(vec![tall_block()], vec![]), None, None).unwrap();
    let summary = &standing.summary;
    assert!(summary.starts_with("DONE"), "{summary}");
    assert!(
        summary.contains("largest tilt 0.0° (block), largest displacement 0.0 mm (block)"),
        "{summary}"
    );
    assert!(!summary.contains("moved"), "{summary}");

    let mut fixed = tall_block();
    fixed.fixed = true;
    let still = run_simulation(&assembly(vec![fixed], vec![]), None, None).unwrap();
    assert!(!still.summary.contains("largest"), "{}", still.summary);
}

#[test]
fn tilt_beyond_its_limit_fails_the_test() {
    let run = |limit: f32| {
        let mut hinge = joint("hinge", JointKind::Revolute, "ground", "lid");
        hinge.axis = [1.0, 0.0, 0.0];
        hinge.motor_velocity = Some(0.5);
        let scene = assembly(vec![part("lid", box_mesh([-5.0; 3], [5.0; 3]))], vec![hinge]);
        let test = SimTestDef {
            expect: vec![MotionExpectation {
                max_tilt_deg: Some(limit),
                ..expecting("lid")
            }],
            ..mechanism_test()
        };
        run_simulation(&scene, None, Some(test)).unwrap()
    };
    // One radian in two seconds.
    let within = run(58.0);
    assert!(within.is_passed(), "{}", within.summary);

    let beyond = run(15.0);
    assert!(beyond.is_failed());
    let [failure] = &beyond.failures[..] else {
        panic!("{:?}", beyond.failures);
    };
    assert!(
        failure.contains("'lid' tilted 57.") && failure.contains("at most 15.00°"),
        "{failure}"
    );
    assert!(beyond.summary.contains(failure), "{}", beyond.summary);
}

#[test]
fn joint_contacts_enables_parent_child_backstop_collision() {
    // Fixed L-shaped base (floor + vertical backstop wall at y = -8..-2, z = 0..25) and a hinged
    // arm rotating toward -Y into the backstop.
    let backstop = grid_solid(
        &[-10.0, 10.0],
        &[-8.0, -2.0, 12.0],
        &[0.0, 4.0, 25.0],
        |_, j, k| k == 0 || j == 0,
    );
    let mut base = part("base", backstop);
    base.fixed = true;
    // Lid starts tilted slightly away from the backstop (+Y side) and rotates around +X toward -Y.
    let lid = part("lid", box_mesh([-8.0, 4.0, 6.0], [8.0, 8.0, 24.0]));
    let build = |contacts: bool, contact_mode: ContactMode| {
        let mut hinge = joint("hinge", JointKind::Revolute, "base", "lid");
        hinge.anchor = [0.0, 6.0, 6.0];
        hinge.axis = [1.0, 0.0, 0.0];
        hinge.motor_velocity = Some(1.5);
        hinge.motor_max_force = Some(0.002);
        hinge.contacts = contacts;
        let test = SimTestDef {
            duration_s: 1.0,
            gravity: false,
            ground_plane: false,
            contact_mode,
            ..SimTestDef::default()
        };
        run_simulation(&assembly(vec![base.clone(), lid.clone()], vec![hinge]), None, Some(test))
            .unwrap()
    };

    // With contacts: false, the lid swings unimpeded straight through the backstop (> 80°).
    let ghost = build(false, ContactMode::Hybrid);
    assert!(motion(&ghost, "lid").total_rotation_deg > 70.0, "{}", ghost.summary);

    // With contacts: true, the lid collides with the backstop and stops well before 45°, in both
    // Hybrid and KinematicCoupled modes, without jamming.
    for mode in [ContactMode::Hybrid, ContactMode::KinematicCoupled] {
        let stopped = build(true, mode);
        assert!(!stopped.is_failed(), "{mode:?}: {}", stopped.summary);
        assert!(
            motion(&stopped, "lid").total_rotation_deg < 45.0,
            "{mode:?}: lid should stop on backstop, got {}",
            stopped.summary
        );
        assert!(
            stopped.resolved.ignored_contact_pairs.is_empty(),
            "{mode:?}: {:?}",
            stopped.resolved.ignored_contact_pairs
        );
        let pair = stopped
            .pair_clearances
            .iter()
            .find(|p| p.part_a == "base" && p.part_b == "lid")
            .expect("base-lid pair should appear in pair_clearances");
        assert!(pair.contact_enabled);
        assert!(pair.start_distance_mm > 1.0);
    }

    // contacts: true on ("base", "lid") does NOT leak across world_group to an unrelated fixed part
    // under KinematicCoupled mode.
    let mut other_fixed = part("other_fixed", box_mesh([40.0, 0.0, 0.0], [50.0, 10.0, 10.0]));
    other_fixed.fixed = true;
    let mut hinge = joint("hinge", JointKind::Revolute, "base", "lid");
    hinge.anchor = [0.0, 6.0, 6.0];
    hinge.axis = [1.0, 0.0, 0.0];
    hinge.contacts = true;
    let kc = run_simulation(
        &assembly(vec![base, lid, other_fixed], vec![hinge]),
        None,
        Some(SimTestDef {
            duration_s: 0.2,
            gravity: false,
            ground_plane: false,
            contact_mode: ContactMode::KinematicCoupled,
            ..SimTestDef::default()
        }),
    )
    .unwrap();
    assert!(
        kc.resolved
            .ignored_contact_pairs
            .contains(&["lid".to_string(), "other_fixed".to_string()]),
        "unrelated fixed part should stay ignored in KinematicCoupled: {:?}",
        kc.resolved.ignored_contact_pairs
    );
    assert!(
        !kc.resolved
            .ignored_contact_pairs
            .contains(&["base".to_string(), "lid".to_string()]),
        "explicit contacts: true pair must stay active: {:?}",
        kc.resolved.ignored_contact_pairs
    );
}

#[test]
fn allow_overlap_clearance_samples_and_resolved_info_work_end_to_end() {
    // Two fixed-axis sliders overlapping by 0.08 mm (exceeds default PENETRATION_MM = 0.05).
    let mut a = part("a", box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
    a.fixed = true;
    let mut b = part("b", box_mesh([9.92, 0.0, 0.0], [19.92, 10.0, 10.0]));
    b.collider_hint = anvil_core::ColliderHint::TriMesh;
    let mut rail = joint("rail", JointKind::Prismatic, "a", "b");
    rail.axis = [0.0, 1.0, 0.0];
    rail.motor_velocity = Some(5.0);
    let scene = assembly(vec![a.clone(), b.clone()], vec![rail.clone()]);

    // Default test jams at 0.08 mm overlap, emits dynamic trimesh fallback warning, and records resolved info.
    let default_res = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    assert!(default_res.is_failed(), "{}", default_res.summary);
    assert_eq!(default_res.resolved.colliders.get("a").map(String::as_str), Some("trimesh"));
    assert_eq!(default_res.resolved.colliders.get("b").map(String::as_str), Some("convex_hull"));
    assert!(
        default_res.warnings.iter().any(|w| w.contains("trimesh") && w.contains("dynamic")),
        "{:?}",
        default_res.warnings
    );
    assert_eq!(default_res.resolved.default_motor_limits, vec!["rail".to_string()]);
    assert_eq!(default_res.resolved.ground_z_mm, None);
    assert_eq!(default_res.clearance_snapshots, 42);

    // With allow_overlap: 0.15 mm and custom clearance_samples: 12, the press-fit completes cleanly
    // with exact snapshot count.
    let allowed = SimTestDef {
        allow_overlap: vec![anvil_core::OverlapAllowance {
            a: "b".into(),
            b: "a".into(),
            max_mm: 0.15,
        }],
        clearance_samples: Some(12),
        ..mechanism_test()
    };
    let ok_res = run_simulation(&scene, None, Some(allowed.clone())).unwrap();
    assert_eq!(ok_res.status, SimStatus::Completed, "{}", ok_res.summary);
    assert!(ok_res.interference_events.is_empty(), "{:?}", ok_res.interference_events);
    assert_eq!(ok_res.clearance_snapshots, 12);
    let summary = ok_res
        .pair_clearances
        .iter()
        .find(|p| p.part_a == "a" && p.part_b == "b")
        .expect("pair summary missing");
    assert!((summary.start_distance_mm + 0.08).abs() < 0.01, "{summary:?}");
    assert!((summary.min_distance_mm + 0.08).abs() < 0.01, "{summary:?}");
    assert!(summary.max_overlap_growth_mm < 0.01, "{summary:?}");
    assert!(!summary.contact_enabled);

    // Unrelated 3rd part jamming is still caught even when (a, b) has allow_overlap.
    let mut blocker = part("blocker", box_mesh([9.92, 12.0, 0.0], [19.92, 22.0, 10.0]));
    blocker.fixed = true;
    let blocked_scene = assembly(vec![a, b, blocker], vec![rail]);
    let blocked = run_simulation(
        &blocked_scene,
        None,
        Some(SimTestDef {
            contact_mode: ContactMode::KinematicCoupled,
            ..allowed
        }),
    )
    .unwrap();
    assert!(blocked.is_failed(), "{}", blocked.summary);
    let pair_bc = blocked
        .pair_clearances
        .iter()
        .find(|p| p.part_a == "b" && p.part_b == "blocker")
        .expect("b-blocker pair missing");
    assert!(pair_bc.start_distance_mm > 1.5, "{pair_bc:?}");
    assert!(pair_bc.max_overlap_growth_mm > 0.5, "{pair_bc:?}");

    // check_interference: false records 0 snapshots; sweep_forces_n populates resolved.sweep_push & ground_z_mm.
    let sweep_res = run_simulation(
        &assembly(vec![tall_block()], vec![]),
        None,
        Some(SimTestDef {
            duration_s: 0.2,
            check_interference: false,
            sweep_forces_n: Some(vec![0.5]),
            ..SimTestDef::default()
        }),
    )
    .unwrap();
    assert_eq!(sweep_res.clearance_snapshots, 0);
    assert_eq!(sweep_res.resolved.ground_z_mm, Some(0.0));
    assert_eq!(
        sweep_res.resolved.sweep_push.as_ref().map(|p| p.target.as_str()),
        Some("block")
    );

    // Full-contact idle teeth summary reports exact requested sample count.
    let mut gear_scene = vise(100.0);
    gear_scene.joints[0].motor_velocity = Some(0.05);
    let gear_res = run_simulation(
        &gear_scene,
        None,
        Some(SimTestDef {
            duration_s: 0.3,
            clearance_samples: Some(15),
            ..full_contact_test()
        }),
    )
    .unwrap();
    assert_eq!(gear_res.clearance_snapshots, 15);
    assert!(
        gear_res.summary.contains("in 15 samples") || gear_res.summary.contains("tooth overlap"),
        "{}",
        gear_res.summary
    );
}
