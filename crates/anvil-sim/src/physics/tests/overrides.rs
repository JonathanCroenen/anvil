//! Parts pinned and motors switched off for a single test, and parts standing on a thin edge.

use super::*;

fn pushed_block() -> SimTestDef {
    SimTestDef {
        pushes: vec![push("block", [1.0, 0.0, 0.0], 2.0)],
        ..SimTestDef::default()
    }
}

#[test]
fn fixed_parts_are_pinned_for_one_test_only() {
    let scene = assembly(vec![tall_block()], vec![]);
    let pinned = SimTestDef {
        fixed_parts: vec!["block".into()],
        sweep_forces_n: Some(vec![2.0]),
        ..pushed_block()
    };
    let result = run_simulation(&scene, None, Some(pinned.clone())).unwrap();
    let block = motion(&result, "block");
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert_eq!((block.max_displacement_mm, block.max_tilt_deg), (0.0, 0.0));
    let [sweep] = &result.force_sweep[..] else {
        panic!("{:?}", result.force_sweep);
    };
    assert_eq!(sweep.status, SimStatus::Completed, "{sweep:?}");
    assert_eq!((sweep.max_displacement_mm, sweep.max_tilt_deg), (0.0, 0.0));

    let result = run_simulation(&scene, None, Some(pushed_block())).unwrap();
    assert!(motion(&result, "block").max_tilt_deg > 80.0);
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);

    let mut sim = LiveSim::new(&scene, pinned).unwrap();
    assert!(!sim.apply_poke("block", [0.0, 0.0, 90.0], [5.0, 0.0, 0.0]));
    sim.step(0.2);
    assert_eq!(sim.motion_summaries()[0].max_displacement_mm, 0.0);
    let mut free = LiveSim::new(&scene, SimTestDef::default()).unwrap();
    assert!(free.apply_poke("block", [0.0, 0.0, 90.0], [5.0, 0.0, 0.0]));
}

#[test]
fn unknown_fixed_part_is_an_error_that_names_the_choices() {
    let scene = assembly(vec![tall_block(), wide_base()], vec![]);
    let test = SimTestDef {
        fixed_parts: vec!["block".into(), "blok".into()],
        ..SimTestDef::default()
    };
    let live = LiveSim::new(&scene, test.clone()).err().unwrap();
    let run = run_simulation(&scene, None, Some(test)).unwrap_err();
    for error in [live.to_string(), run.to_string()] {
        for text in ["'blok'", "fixed_parts", "\"block\"", "\"base\""] {
            assert!(error.contains(text), "{error}");
        }
    }
}

#[test]
fn pinned_gear_locks_its_partner() {
    let scene = coupled_cylinders(-0.5, 3.0);
    let test = SimTestDef {
        fixed_parts: vec!["driven".into()],
        ..mechanism_test()
    };
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    for name in ["drive", "driven"] {
        let turned = motion(&result, name).total_rotation_deg;
        assert!(turned < 1.0, "{name} turned {turned}°");
    }
}

/// Two arms on horizontal hinges with a 20 g tip: one driven, one held by a motor at zero speed.
fn driven_and_braked_arms() -> Assembly {
    let bar = box_mesh([0.0, -3.0, -3.0], [60.0, 3.0, 3.0]);
    let hinge = |child: &str, y: f32, speed: f32| {
        let mut hinge = joint(child, JointKind::Revolute, "ground", child);
        hinge.anchor = [0.0, y, 0.0];
        hinge.axis = [0.0, -1.0, 0.0];
        hinge.motor_velocity = Some(speed);
        hinge.motor_max_force = Some(1.0);
        hinge
    };
    assembly(
        vec![
            part("driven", bar.clone()),
            part_at("braked", bar, [0.0, 40.0, 0.0]),
        ],
        vec![hinge("driven", 0.0, 1.0), hinge("braked", 40.0, 0.0)],
    )
}

#[test]
fn motors_off_frees_drives_but_keeps_joints_and_brakes() {
    let scene = driven_and_braked_arms();
    let run = |motors: Option<bool>| {
        let test = SimTestDef {
            gravity: true,
            duration_s: 1.0,
            motors,
            ..mechanism_test()
        };
        run_simulation(&scene, None, Some(test)).unwrap()
    };
    let tip_height = |result: &SimResult| {
        let pose = motion(result, "driven").final_pose;
        assert!(Vector::from_array(pose.position).length() < 0.5, "{pose:?}");
        pose_mm(&pose).transform_point(Vector::new(60.0, 0.0, 0.0)).z
    };
    for motors in [None, Some(true)] {
        let on = run(motors);
        assert!((tip_height(&on) - 60.0 * 1.0_f32.sin()).abs() < 1.0);
        assert!(motion(&on, "braked").total_rotation_deg < 1.0);
    }

    let off = run(Some(false));
    let driven = motion(&off, "driven");
    assert!(driven.total_rotation_deg > 90.0, "{driven:?}");
    let lowest = off.keyframes.iter().map(|frame| {
        let pose = pose_mm(&frame.poses["driven"]);
        pose.transform_point(Vector::new(60.0, 0.0, 0.0)).z
    });
    assert!(lowest.fold(0.0, f32::min) < -50.0, "it swings down freely");
    let braked = motion(&off, "braked");
    assert!(braked.total_rotation_deg < 1.0, "{braked:?}");
    assert_eq!(off.warnings, Vec::<String>::new());
}

#[test]
fn part_on_a_thin_edge_stands_still() {
    // A phone case on its long and on its short side, and a tall block.
    let mut long_side = part("long_side", box_mesh([-80.0, -5.0, 0.0], [80.0, 5.0, 75.0]));
    long_side.stats.mass_g = 40.0;
    let mut short_side = part("short_side", box_mesh([-37.5, -5.0, 0.0], [37.5, 5.0, 160.0]));
    short_side.stats.mass_g = 40.0;
    for standing in [long_side, short_side, tall_block()] {
        let test = SimTestDef {
            duration_s: 4.0,
            ..SimTestDef::default()
        };
        let result = run_simulation(&assembly(vec![standing], vec![]), None, Some(test)).unwrap();
        let part = &result.part_summaries[0];
        assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
        assert!(part.max_tilt_deg < 0.1, "{part:?}");
        assert!(part.max_displacement_mm < 0.1, "{part:?}");
        assert!(part.total_rotation_deg < 0.2, "{part:?}");
    }
}
