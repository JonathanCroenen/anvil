mod drag;
mod overrides;
mod report;
mod telemetry;
mod verdicts;
mod working_loads;

use super::*;
use crate::test_meshes::{
    assembly, box_mesh, cylinder_mesh, gear, joint, part, part_at, u_channel_mesh,
};
use anvil_core::{ColliderHint, MeshData, Part, SimStatus};

fn push(target: &str, dir: [f32; 3], force_n: f32) -> PushDef {
    PushDef {
        target: target.into(),
        point: None,
        dir,
        force_n,
        start_s: 0.3,
        duration_s: 0.5,
    }
}

fn motion<'a>(result: &'a SimResult, name: &str) -> &'a PartMotionSummary {
    result
        .part_summaries
        .iter()
        .find(|p| p.name == name)
        .unwrap()
}

fn expecting(part: &str) -> MotionExpectation {
    MotionExpectation {
        part: part.into(),
        min_travel_mm: None,
        max_travel_mm: None,
        min_rotation_deg: None,
        max_rotation_deg: None,
        max_tilt_deg: None,
    }
}

/// Expects a part to lean no more than 20°, beyond which the parts of these tests topple.
fn upright(part: &str) -> MotionExpectation {
    MotionExpectation {
        max_tilt_deg: Some(20.0),
        ..expecting(part)
    }
}

fn sweep_statuses(result: &SimResult) -> Vec<SimStatus> {
    result.force_sweep.iter().map(|e| e.status).collect()
}

/// 20 x 20 x 100 mm block, 50 g.
fn tall_block() -> Part {
    let mut block = part("block", box_mesh([-10.0, -10.0, 0.0], [10.0, 10.0, 100.0]));
    block.stats.mass_g = 50.0;
    block
}

/// 120 x 120 x 20 mm slab, 1.5 kg.
fn wide_base() -> Part {
    let mut base = part("base", box_mesh([-60.0, -60.0, 0.0], [60.0, 60.0, 20.0]));
    base.stats.mass_g = 1500.0;
    base
}

fn mechanism_test() -> SimTestDef {
    SimTestDef {
        gravity: false,
        ground_plane: false,
        duration_s: 2.0,
        ..SimTestDef::default()
    }
}

/// Two cylinders on hinges, the first driven at `speed` rad/s, coupled at `ratio`.
fn coupled_cylinders(ratio: f32, speed: f32) -> Assembly {
    let mesh = |r| cylinder_mesh(r, 0.0, 8.0, 48);
    let mut drive_shaft = joint("drive_shaft", JointKind::Revolute, "ground", "drive");
    drive_shaft.motor_velocity = Some(speed);
    drive_shaft.motor_max_force = Some(2.0);
    let mut driven_shaft = joint("driven_shaft", JointKind::Revolute, "ground", "driven");
    driven_shaft.anchor = [30.5, 0.0, 0.0];
    let mut mesh_joint = joint("mesh", JointKind::Gear, "drive", "driven");
    mesh_joint.gear_ratio = Some(ratio);
    assembly(
        vec![
            part("drive", mesh(10.0)),
            part_at("driven", mesh(20.0), [30.5, 0.0, 0.0]),
        ],
        vec![drive_shaft, driven_shaft, mesh_joint],
    )
}

/// A 16:24 involute pair, meshing at its pitch circles, driven at half a turn per second.
fn gear_pair(backlash_mm: f32) -> Assembly {
    let mut driven = gear("driven", 24, 2.0, 8.0, 180.0 + 180.0 / 24.0, backlash_mm);
    driven.initial_pose.position = [40.0, 0.0, 0.0];
    driven.recompute_stats();
    let mut scene = coupled_cylinders(-16.0 / 24.0, std::f32::consts::PI);
    scene.parts = vec![gear("drive", 16, 2.0, 8.0, 0.0, backlash_mm), driven];
    scene.joints[1].anchor = [40.0, 0.0, 0.0];
    scene
}

#[test]
fn tall_block_tips_and_wide_base_does_not() {
    for (part, expect_tip) in [(tall_block(), true), (wide_base(), false)] {
        let name = part.name.clone();
        let test = SimTestDef {
            pushes: vec![push(&name, [1.0, 0.0, 0.0], 2.0)],
            expect: vec![upright(&name)],
            ..SimTestDef::default()
        };
        let result = run_simulation(&assembly(vec![part], vec![]), None, Some(test)).unwrap();
        let block = motion(&result, &name);
        assert_eq!(result.is_failed(), expect_tip, "{}", result.summary);
        assert_eq!(result.is_passed(), !expect_tip, "{}", result.summary);
        if expect_tip {
            assert!(block.max_tilt_deg > 80.0, "{block:?}");
        } else {
            assert!(block.max_tilt_deg < 1.0, "{block:?}");
        }
    }
}

#[test]
fn resting_block_stays_put() {
    let result = run_simulation(&assembly(vec![tall_block()], vec![]), None, None).unwrap();
    let block = motion(&result, "block");
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert!(block.max_displacement_mm < 0.1, "{block:?}");
    assert!(block.total_rotation_deg < 0.2, "{block:?}");
    assert!((30..=60).contains(&result.keyframes.len()));
    assert_eq!(result.keyframes[0].time_s, 0.0);
    assert!((result.keyframes.last().unwrap().time_s - result.duration_s).abs() < 1e-4);
}

#[test]
fn force_sweep_separates_safe_from_toppling_forces() {
    // Statically the block tips once F * 50 mm exceeds 0.49 N * 10 mm, i.e. just below 0.1 N.
    let test = SimTestDef {
        pushes: vec![push("block", [1.0, 0.0, 0.0], 0.05)],
        sweep_forces_n: Some(vec![0.05, 0.08, 0.5, 2.0]),
        expect: vec![upright("block")],
        ..SimTestDef::default()
    };
    let result = run_simulation(&assembly(vec![tall_block()], vec![]), None, Some(test)).unwrap();
    let (pass, fail) = (SimStatus::Passed, SimStatus::Failed);
    let sweep = &result.force_sweep;
    assert_eq!(
        sweep_statuses(&result),
        [pass, pass, fail, fail],
        "{sweep:?}"
    );
    assert!(sweep[3].max_tilt_deg > 80.0 && sweep[3].max_displacement_mm > 10.0);
    assert!(
        sweep[3].failures[0].starts_with("'block' tilted"),
        "{sweep:?}"
    );
    assert!(
        result.is_passed(),
        "the gentle main push must not fail the test"
    );
    assert!(
        result
            .summary
            .contains("force sweep: passed at 0.05, 0.08 N; failed at 0.5, 2 N"),
        "{}",
        result.summary
    );
}

#[test]
fn round_post_tips_at_its_static_limit_in_every_direction() {
    // 0.981 N * 20 mm / 70 mm = 0.28 N, slightly less for a suddenly applied push.
    let mut post = part("post", cylinder_mesh(20.0, 0.0, 80.0, 48));
    post.stats.mass_g = 100.0;
    let cylinder = ColliderHint::Cylinder {
        half_height: 40.0,
        radius: 20.0,
    };
    for hint in [ColliderHint::ConvexHull, cylinder] {
        post.collider_hint = hint;
        for dir in [[1.0, 0.0, 0.0], [-0.7, 0.7, 0.0], [0.38, -0.92, 0.0]] {
            let mut high = push("post", dir, 0.0);
            high.point = Some([0.0, 0.0, 70.0]);
            let test = SimTestDef {
                pushes: vec![high],
                sweep_forces_n: Some(vec![0.0, 0.25, 0.31]),
                expect: vec![upright("post")],
                check_interference: false,
                ..SimTestDef::default()
            };
            let scene = assembly(vec![post.clone()], vec![]);
            let result = run_simulation(&scene, None, Some(test)).unwrap();
            let (pass, fail) = (SimStatus::Passed, SimStatus::Failed);
            assert_eq!(
                sweep_statuses(&result),
                [pass, pass, fail],
                "{dir:?} {:?}",
                result.force_sweep
            );
        }
    }
}

#[test]
fn sliding_block_stops_without_tripping() {
    // Friction at the floor acts 35 mm below the center of mass, which sits 20 mm inside the
    // edges: the block only trips above a friction coefficient of 0.57.
    let mut block = part("block", box_mesh([-20.0, -20.0, 0.0], [20.0, 20.0, 70.0]));
    block.stats.mass_g = 100.0;
    block.material.friction = 0.45;
    let test = SimTestDef {
        pushes: vec![push("block", [0.0, 1.0, 0.0], 1.0)],
        sweep_forces_n: Some(vec![0.6, 0.8, 1.0, 1.5, 2.0]),
        ground_friction: 0.45,
        check_interference: false,
        ..SimTestDef::default()
    };
    let result = run_simulation(&assembly(vec![block], vec![]), None, Some(test)).unwrap();
    let slid = |i: usize| result.force_sweep[i].max_displacement_mm;
    let sweep = &result.force_sweep;
    assert!(slid(0) > 10.0 && slid(4) > 500.0, "{sweep:?}");
    assert!(sweep.iter().all(|e| e.max_tilt_deg < 20.0), "{sweep:?}");
    assert_eq!(sweep_statuses(&result), [SimStatus::Completed; 5]);
}

#[test]
fn sweep_without_pushes_targets_the_free_part() {
    let test = SimTestDef {
        sweep_forces_n: Some(vec![0.05, 2.0]),
        expect: vec![upright("block")],
        ..SimTestDef::default()
    };
    let result = run_simulation(&assembly(vec![tall_block()], vec![]), None, Some(test)).unwrap();
    // The push of the sweep is not part of the test itself.
    assert!(result.is_passed(), "{}", result.summary);
    assert!(motion(&result, "block").max_displacement_mm < 0.1);
    assert_eq!(
        sweep_statuses(&result),
        [SimStatus::Passed, SimStatus::Failed]
    );
}

#[test]
fn push_at_a_point_turns_the_part() {
    let mut slab = wide_base();
    slab.stats.mass_g = 100.0;
    let mut off_center = push("base", [0.0, 1.0, 0.0], 3.0);
    off_center.point = Some([55.0, 0.0, 10.0]);
    let test = SimTestDef {
        pushes: vec![off_center],
        ground_friction: 0.1,
        ..SimTestDef::default()
    };
    let result = run_simulation(&assembly(vec![slab], vec![]), None, Some(test)).unwrap();
    assert!(motion(&result, "base").total_rotation_deg > 5.0);
}

#[test]
fn coupled_cylinders_turn_at_the_exact_ratio() {
    let speed = std::f32::consts::PI;
    for ratio in [-0.5, -2.0, 1.5] {
        let scene = coupled_cylinders(ratio, speed);
        let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
        let drive = motion(&result, "drive").total_rotation_deg;
        let driven = motion(&result, "driven").total_rotation_deg;
        assert!((drive - 360.0).abs() < 2.0, "ratio {ratio}: {drive}");
        assert!(
            (driven - 360.0 * ratio.abs()).abs() < 3.0,
            "ratio {ratio}: {driven}"
        );
        assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);

        let mut sim = LiveSim::new(&scene, mechanism_test()).unwrap();
        for _ in 0..60 {
            sim.step(1.0 / 60.0);
        }
        let omega = |i: usize| sim.world.bodies[sim.bodies[i]].angvel().z;
        assert!((omega(0) - speed).abs() < 1e-2, "{}", omega(0));
        assert!((omega(1) - ratio * omega(0)).abs() < 1e-3, "{}", omega(1));
    }
}

#[test]
fn small_pinion_spins_up_a_heavy_gear_without_lag() {
    let mut scene = coupled_cylinders(-0.1, 10.0);
    scene.parts[1] = part_at(
        "driven",
        cylinder_mesh(100.0, 0.0, 8.0, 48),
        [110.5, 0.0, 0.0],
    );
    scene.joints[1].anchor = [110.5, 0.0, 0.0];
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    let expected = 20.0_f32.to_degrees();
    let drive = motion(&result, "drive").total_rotation_deg;
    assert!(
        (drive / expected - 1.0).abs() < 0.01,
        "{drive} vs {expected}"
    );
}

#[test]
fn weak_motor_accelerates_the_reflected_inertia() {
    let torque = 1.0e-5;
    let mut scene = coupled_cylinders(-1.0, 1000.0);
    scene.parts[1] = part_at(
        "driven",
        cylinder_mesh(10.0, 0.0, 8.0, 48),
        [30.5, 0.0, 0.0],
    );
    scene.joints[0].motor_max_force = Some(torque);
    let mut sim = LiveSim::new(&scene, mechanism_test()).unwrap();
    for _ in 0..60 {
        sim.step(1.0 / 240.0);
    }
    let inertia = sim.plan.parts[0].mass.inertia.z_axis.z as f32;
    let expected = torque * 0.25 / (2.0 * inertia);
    let omega = sim.world.bodies[sim.bodies[0]].angvel().z;
    assert!(
        (omega / expected - 1.0).abs() < 0.02,
        "{omega} vs {expected}"
    );
}

#[test]
fn hybrid_gears_keep_their_clearance() {
    let scene = gear_pair(0.2);
    let test = SimTestDef {
        min_clearance_mm: 0.05,
        ..mechanism_test()
    };
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert!(result.interference_events.is_empty(), "{}", result.summary);
    let clearance = result.min_observed_clearance_mm.unwrap();
    assert!((0.05..0.25).contains(&clearance), "{clearance}");
}

#[test]
fn wrong_gear_ratio_is_reported_as_jamming() {
    let mut scene = gear_pair(0.2);
    scene.joints[2].gear_ratio = Some(-0.5);
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    assert!(result.is_failed());
    assert!(result.min_observed_clearance_mm.unwrap() < -0.5);
    assert!(result.summary.contains("overlap"), "{}", result.summary);
}

#[test]
fn full_contact_teeth_drive_each_other() {
    let test = SimTestDef {
        contact_mode: ContactMode::FullContact,
        ..mechanism_test()
    };
    let result = run_simulation(&gear_pair(0.2), None, Some(test)).unwrap();
    let drive = motion(&result, "drive").total_rotation_deg;
    let driven = motion(&result, "driven").total_rotation_deg;
    assert!((drive - 360.0).abs() < 3.0, "{drive}");
    assert!((driven - 240.0).abs() < 3.0, "{driven}");
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert!(
        result.min_observed_clearance_mm.unwrap() > -0.05,
        "{}",
        result.summary
    );
}

#[test]
fn rack_follows_its_pinion() {
    let mut shaft = joint("shaft", JointKind::Revolute, "ground", "pinion");
    shaft.motor_velocity = Some(2.0);
    let mut rail = joint("rail", JointKind::Prismatic, "ground", "rack");
    rail.axis = [1.0, 0.0, 0.0];
    let mut mesh = joint("mesh", JointKind::RackAndPinion, "pinion", "rack");
    mesh.gear_ratio = Some(12.0);
    let parts = vec![
        part("pinion", cylinder_mesh(12.0, 0.0, 8.0, 48)),
        part("rack", box_mesh([-40.0, -20.0, 0.0], [40.0, -12.5, 8.0])),
    ];
    let mut scene = assembly(parts, vec![shaft, rail, mesh]);
    for swapped in [false, true] {
        if swapped {
            scene.joints[2].parent = "rack".into();
            scene.joints[2].child = "pinion".into();
        }
        let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
        let rack = motion(&result, "rack").final_pose.position;
        assert!((rack[0] - 48.0).abs() < 0.5, "{rack:?}");
        assert!(rack[1].abs() < 0.05 && rack[2].abs() < 0.05, "{rack:?}");
    }
}

/// A pinion that lifts a 10 g rack with a payload of the given mass standing on top, at 10 mm/s.
fn rack_lift(payload_g: f32) -> Assembly {
    let mut shaft = joint("shaft", JointKind::Revolute, "ground", "pinion");
    shaft.anchor = [-12.0, 0.0, 0.0];
    shaft.axis = [0.0, 1.0, 0.0];
    shaft.motor_velocity = Some(1.0);
    let rail = joint("rail", JointKind::Prismatic, "ground", "rack");
    let mut mesh = joint("mesh", JointKind::RackAndPinion, "pinion", "rack");
    mesh.axis = [0.0, 1.0, 0.0];
    mesh.gear_ratio = Some(10.0);
    let mut payload = part("payload", box_mesh([1.0, -4.0, 40.0], [9.0, 4.0, 50.0]));
    payload.stats.mass_g = payload_g;
    payload.is_payload = true;
    let parts = vec![
        part("pinion", box_mesh([-22.0, -4.0, -5.0], [-2.0, 4.0, 5.0])),
        part("rack", box_mesh([0.0, -5.0, -40.0], [10.0, 5.0, 40.0])),
        payload,
    ];
    assembly(parts, vec![shaft, rail, mesh])
}

/// Two seconds under gravity without a floor or interference checks.
fn lifting_test() -> SimTestDef {
    SimTestDef {
        ground_plane: false,
        duration_s: 2.0,
        check_interference: false,
        ..SimTestDef::default()
    }
}

#[test]
fn rack_lifts_a_payload_much_heavier_than_itself() {
    for payload_g in [10.0, 200.0, 1000.0] {
        let result = run_simulation(&rack_lift(payload_g), None, Some(lifting_test())).unwrap();
        for name in ["rack", "payload"] {
            let height = motion(&result, name).final_pose.position[2];
            assert!(
                (height - 20.0).abs() < 0.5,
                "{name}, {payload_g} g: {height}"
            );
        }
    }
}

#[test]
fn overloaded_rack_gives_way() {
    // 2 N of payload on a pinion that can push 0.5 N.
    let mut scene = rack_lift(200.0);
    scene.joints[0].motor_max_force = Some(0.005);
    let result = run_simulation(&scene, None, Some(lifting_test())).unwrap();
    let height = motion(&result, "rack").final_pose.position[2];
    assert!(height < -100.0, "{height}");
}

/// A horizontal 80 mm arm on a hinge at the origin with a tip of the given mass welded to its end,
/// raised at `speed` rad/s.
fn arm(parent: &str, tip_g: f32, speed: f32) -> (Vec<Part>, Vec<JointDef>) {
    let mut hinge = joint("hinge", JointKind::Revolute, parent, "arm");
    hinge.axis = [0.0, -1.0, 0.0];
    hinge.motor_velocity = Some(speed);
    let mut tip = part("tip", box_mesh([80.0, -5.0, -5.0], [90.0, 5.0, 5.0]));
    tip.stats.mass_g = tip_g;
    let beam = part("arm", box_mesh([0.0, -5.0, -5.0], [80.0, 5.0, 5.0]));
    let glue = joint("glue", JointKind::Fixed, "arm", "tip");
    (vec![beam, tip], vec![hinge, glue])
}

#[test]
fn motor_raises_an_off_center_arm_at_its_set_speed() {
    for tip_g in [5.0, 50.0, 500.0] {
        let (parts, joints) = arm("ground", tip_g, 1.0);
        let result = run_simulation(&assembly(parts, joints), None, Some(lifting_test())).unwrap();
        let turned = motion(&result, "arm").total_rotation_deg;
        let expected = 2.0_f32.to_degrees();
        assert!(
            (turned - expected).abs() < 1.0,
            "{tip_g} g: {turned} vs {expected}"
        );
    }
}

#[test]
fn weak_motor_cannot_hold_a_heavy_arm() {
    // 50 g at 85 mm need 0.042 N·m.
    for (torque, holds) in [(0.1, true), (0.02, false)] {
        let (parts, mut joints) = arm("ground", 50.0, 0.0);
        joints[0].motor_max_force = Some(torque);
        let result = run_simulation(&assembly(parts, joints), None, Some(lifting_test())).unwrap();
        let turned = motion(&result, "arm").total_rotation_deg;
        assert_eq!(turned < 0.5, holds, "{torque} N·m: {turned}");
    }
}

#[test]
fn crane_tips_a_base_that_is_too_light() {
    // Arm and tip act 30 and 75 mm outside the base, whose own weight sits 40 mm inside: 120 g
    // balance them.
    for (base_g, expect_tip) in [(140.0, false), (100.0, true)] {
        let (mut parts, joints) = arm("base", 60.0, 0.0);
        let mut base = part("base", box_mesh([-70.0, -20.0, -60.0], [10.0, 20.0, -50.0]));
        base.stats.mass_g = base_g;
        parts.push(base);
        let test = SimTestDef {
            check_interference: false,
            duration_s: 1.5,
            ..SimTestDef::default()
        };
        let result = run_simulation(&assembly(parts, joints), None, Some(test)).unwrap();
        let base = motion(&result, "base");
        assert_eq!(base.max_tilt_deg > 20.0, expect_tip, "{base_g} g: {base:?}");
        if !expect_tip {
            assert!(base.max_tilt_deg < 0.5, "{base:?}");
        }
    }
}

#[test]
fn four_bar_linkage_turns_and_stays_closed() {
    // Crank-rocker in the XZ plane, starting with the crank upright.
    let (a, b, d) = ([0.0, 0.0], [0.0, 15.0], [60.0, 0.0]);
    let c: [f32; 2] = [48.372, 27.646];
    let link = |name: &str, from: [f32; 2], to: [f32; 2], y: f32| {
        let (dx, dz) = (to[0] - from[0], to[1] - from[1]);
        let mesh = box_mesh([0.0, y, -2.0], [dx.hypot(dz), y + 4.0, 2.0]);
        let mut link = part(name, mesh);
        link.initial_pose = Pose::from_pos_euler_deg(
            [from[0], 0.0, from[1]],
            [0.0, -dz.atan2(dx).to_degrees(), 0.0],
        );
        link
    };
    let hinge = |parent: &str, child: &str, at: [f32; 2]| {
        let mut hinge = joint(
            &format!("{parent}-{child}"),
            JointKind::Revolute,
            parent,
            child,
        );
        hinge.anchor = [at[0], 0.0, at[1]];
        hinge.axis = [0.0, 1.0, 0.0];
        hinge
    };
    let mut joints = vec![
        hinge("ground", "crank", a),
        hinge("crank", "coupler", b),
        hinge("ground", "rocker", d),
        hinge("rocker", "coupler", c),
    ];
    joints[0].motor_velocity = Some(std::f32::consts::PI);
    let parts = vec![
        link("crank", a, b, 0.0),
        link("coupler", b, c, 5.0),
        link("rocker", d, c, 0.0),
    ];
    let result = run_simulation(&assembly(parts, joints), None, Some(lifting_test())).unwrap();
    let turned = motion(&result, "crank").total_rotation_deg;
    assert!((turned - 360.0).abs() < 2.0, "{turned}");
    for frame in &result.keyframes {
        let end = |name: &str, length: f32| {
            pose_mm(&frame.poses[name]).transform_point(Vector::new(length, 0.0, 0.0))
        };
        let gap = (end("coupler", 50.0) - end("rocker", 30.0)).length();
        assert!(gap < 0.2, "{gap} mm at {} s", frame.time_s);
    }
}

/// Sun 12, planet 12, fixed ring 36 teeth: the carrier turns at 12 / (12 + 36) of the sun.
fn planetary_stage() -> Assembly {
    let disc = |r| cylinder_mesh(r, 0.0, 5.0, 32);
    let mut ring = part_at("ring", disc(5.0), [0.0, 0.0, 40.0]);
    ring.fixed = true;
    let parts = vec![
        part("sun", disc(12.0)),
        part_at("carrier", disc(20.0), [0.0, 0.0, 10.0]),
        part_at("planet", disc(12.0), [24.0, 0.0, 0.0]),
        ring,
    ];
    let mut sun_shaft = joint("sun_shaft", JointKind::Revolute, "ground", "sun");
    sun_shaft.motor_velocity = Some(4.0);
    let carrier_shaft = joint("carrier_shaft", JointKind::Revolute, "ground", "carrier");
    let mut pin = joint("pin", JointKind::Revolute, "carrier", "planet");
    pin.anchor = [24.0, 0.0, 0.0];
    let mut inner = joint("inner", JointKind::Gear, "sun", "planet");
    inner.gear_ratio = Some(-1.0);
    let mut outer = joint("outer", JointKind::Gear, "planet", "ring");
    outer.gear_ratio = Some(12.0 / 36.0);
    assembly(parts, vec![sun_shaft, carrier_shaft, pin, inner, outer])
}

#[test]
fn planetary_stage_reduces_through_its_carrier() {
    let test = SimTestDef {
        check_interference: false,
        ..mechanism_test()
    };
    let result = run_simulation(&planetary_stage(), None, Some(test)).unwrap();
    let turned = |name: &str| motion(&result, name).total_rotation_deg;
    assert!(
        (turned("sun") - 8.0_f32.to_degrees()).abs() < 5.0,
        "{}",
        turned("sun")
    );
    let ratio = turned("carrier") / turned("sun");
    assert!((ratio - 0.25).abs() < 0.01, "{ratio}");
}

#[test]
fn correcting_a_coupling_keeps_nested_joints_together() {
    let mut sim = LiveSim::new(&planetary_stage(), mechanism_test()).unwrap();
    let [sun, carrier, planet] = [0, 1, 2].map(|i| sim.bodies[i]);
    // Turn the planet on its pin, which leaves both of its gears out of phase.
    let mut skipped = *sim.world.bodies[planet].position();
    skipped.rotation = Rotation::from_rotation_z(1.5);
    sim.world.bodies[planet].set_position(skipped, true);
    let mut train = sim.train.take().unwrap();
    train.correct(&mut sim.world.bodies, &sim.bodies);

    let pose = |body: RigidBodyHandle| *sim.world.bodies[body].position();
    let angle = |body: RigidBodyHandle| {
        let q = pose(body).rotation;
        2.0 * q.z.atan2(q.w)
    };
    assert!(angle(carrier).abs() > 0.05, "{}", angle(carrier));
    let pin = pose(carrier).transform_point(Vector::new(24.0, 0.0, -10.0) * SCALE);
    let gap = (pin - pose(planet).translation).length() / SCALE;
    assert!(gap < 1e-3, "the planet is {gap} mm off its pin");
    // Relative to the carrier, both gear pairs are back in phase.
    let [sun, planet] = [sun, planet].map(|body| angle(body) - angle(carrier));
    assert!((sun + planet).abs() < 1e-3, "{sun} {planet}");
    let ring = -angle(carrier);
    assert!(
        (ring - planet * 12.0 / 36.0).abs() < 1e-3,
        "{ring} {planet}"
    );
}

#[test]
fn coupling_without_a_shaft_is_an_error() {
    let mut scene = coupled_cylinders(-1.0, 1.0);
    scene.joints.remove(1);
    let error = run_simulation(&scene, None, Some(mechanism_test())).unwrap_err();
    let text = error.to_string();
    assert!(
        text.contains("driven") && text.contains("revolute"),
        "{text}"
    );
}

#[test]
fn hinge_and_slider_respect_limits() {
    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "arm");
    hinge.limits = Some([-0.5, 0.5]);
    hinge.motor_velocity = Some(2.0);
    hinge.motor_max_force = Some(0.05);
    let mut slide = joint("slide", JointKind::Prismatic, "ground", "sled");
    slide.anchor = [0.0, 100.0, 0.0];
    slide.axis = [1.0, 0.0, 0.0];
    slide.limits = Some([0.0, 15.0]);
    slide.motor_velocity = Some(20.0);
    slide.motor_max_force = Some(5.0);
    let parts = vec![
        part("arm", box_mesh([0.0, -2.0, 0.0], [40.0, 2.0, 4.0])),
        part("sled", box_mesh([0.0, 90.0, 0.0], [20.0, 110.0, 10.0])),
    ];
    let result = run_simulation(
        &assembly(parts, vec![hinge, slide]),
        None,
        Some(mechanism_test()),
    )
    .unwrap();
    let arm = motion(&result, "arm");
    assert!(
        (arm.total_rotation_deg - 0.5_f32.to_degrees()).abs() < 1.0,
        "{arm:?}"
    );
    assert!(arm.max_tilt_deg < 0.1, "{arm:?}");
    let sled = motion(&result, "sled").final_pose.position;
    assert!((sled[0] - 15.0).abs() < 0.2, "{sled:?}");
}

#[test]
fn spherical_joint_swings_and_fixed_joint_holds() {
    let mut ball = joint("ball", JointKind::Spherical, "ground", "bob");
    ball.anchor = [0.0, 0.0, 100.0];
    let glue = joint("glue", JointKind::Fixed, "bob", "tag");
    let parts = vec![
        part("bob", box_mesh([50.0, -5.0, 95.0], [60.0, 5.0, 105.0])),
        part("tag", box_mesh([60.0, -5.0, 95.0], [65.0, 5.0, 105.0])),
    ];
    let test = SimTestDef {
        ground_plane: false,
        duration_s: 1.0,
        ..SimTestDef::default()
    };
    let result = run_simulation(&assembly(parts, vec![ball, glue]), None, Some(test)).unwrap();
    let bob = motion(&result, "bob");
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert!(bob.max_displacement_mm > 40.0, "{bob:?}");
    assert!(bob.start_com_mm[2] - bob.min_com_z_mm > 40.0, "{bob:?}");
    for frame in &result.keyframes {
        let (bob, tag) = (frame.poses["bob"], frame.poses["tag"]);
        let drift = vector(bob.position) - vector(tag.position);
        assert!(drift.length() < 0.2, "{drift:?}");
    }
}

#[test]
fn payload_rests_in_a_concave_stand() {
    let stand = part("stand", u_channel_mesh());
    let mut payload = part("payload", box_mesh([-12.0, -10.0, 6.0], [12.0, 10.0, 20.0]));
    payload.is_payload = true;
    let result = run_simulation(&assembly(vec![stand, payload], vec![]), None, None).unwrap();
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert!(result.interference_events.is_empty());
    let rest = motion(&result, "payload").final_pose.position[2];
    assert!(
        (rest + 1.0).abs() < 0.2,
        "payload should settle on the floor: {rest}"
    );
}

#[test]
fn overlapping_payload_is_reported() {
    let mut stand = part("stand", u_channel_mesh());
    stand.fixed = true;
    let payload = part("payload", box_mesh([-12.0, -10.0, 3.0], [12.0, 10.0, 20.0]));
    let result = run_simulation(&assembly(vec![stand, payload], vec![]), None, None).unwrap();
    assert!(result.is_failed());
    let first = &result.interference_events[0];
    assert!(
        first.time_s == 0.0 && first.signed_distance_mm < -1.5,
        "{first:?}"
    );
}

#[test]
fn separate_axle_does_not_fight_the_hinge() {
    let mut axle = part("axle", cylinder_mesh(3.0, -5.0, 15.0, 32));
    axle.fixed = true;
    let mut wheel = gear("wheel", 16, 2.0, 8.0, 0.0, 0.1);
    // The convex hub of the collider fills the bore around the axle.
    assert!(matches!(
        wheel.collider_hint,
        ColliderHint::CompoundConvex(_)
    ));
    wheel.initial_pose.position = [0.0, 0.0, 1.0];
    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "wheel");
    hinge.motor_velocity = Some(3.0);
    let test = SimTestDef {
        check_interference: false,
        ..mechanism_test()
    };
    let result = run_simulation(&assembly(vec![axle, wheel], vec![hinge]), None, Some(test));
    let turned = motion(&result.unwrap(), "wheel").total_rotation_deg;
    assert!((turned - 6.0_f32.to_degrees()).abs() < 5.0, "{turned}");
}

#[test]
fn live_sim_pokes_and_resets() {
    let scene = assembly(vec![tall_block()], vec![]);
    let mut sim = run_live_stepper(&scene, None, None).unwrap();
    let start = sim.current_poses()["block"];
    assert!(!sim.apply_poke("nope", [0.0; 3], [1.0, 0.0, 0.0]));
    for _ in 0..10 {
        assert!(sim.apply_poke("block", [-10.0, 0.0, 90.0], [1.0, 0.0, 0.0]));
        sim.step(1.0 / 60.0);
    }
    assert!((sim.time_s() - 10.0 / 60.0).abs() < 1e-5);
    for _ in 0..60 {
        sim.step(1.0 / 60.0);
    }
    assert!(sim.motion_summaries()[0].max_tilt_deg > 80.0);

    sim.reset();
    assert_eq!(sim.time_s(), 0.0);
    let pose = sim.current_poses()["block"];
    assert_eq!(pose.position, start.position);
    assert_eq!(sim.motion_summaries()[0].max_tilt_deg, 0.0);
    sim.step(f32::NAN);
    assert_eq!(sim.time_s(), 0.0);
}

#[test]
fn live_sim_can_move_to_a_worker_thread() {
    fn assert_send<T: Send>() {}
    assert_send::<LiveSim>();
}

#[test]
fn test_selection_and_validation() {
    let mut scene = assembly(vec![tall_block()], vec![]);
    let named = |name: &str| SimTestDef {
        name: name.into(),
        duration_s: 0.1,
        ..SimTestDef::default()
    };
    scene.tests = vec![named("first"), named("second")];
    let ran = |name| run_simulation(&scene, name, None).map(|r| r.test_name);
    assert_eq!(ran(None).unwrap(), "first");
    assert_eq!(ran(Some("second")).unwrap(), "second");
    let error = ran(Some("third")).unwrap_err().to_string();
    assert!(error.contains("second"), "{error}");

    let mut bad_push = named("bad");
    bad_push.pushes = vec![push("ghost", [1.0, 0.0, 0.0], 1.0)];
    assert!(run_simulation(&scene, None, Some(bad_push)).is_err());
    let mut endless = named("endless");
    endless.dt_s = 0.0;
    assert!(run_simulation(&scene, None, Some(endless)).is_err());
}

#[test]
fn detailed_round_post_stands_and_tips_like_a_simple_one() {
    let mut post = part("post", cylinder_mesh(20.0, 0.0, 80.0, 512));
    post.stats.mass_g = 100.0;
    for dir in [[1.0, 0.0, 0.0], [0.38, -0.92, 0.0]] {
        let mut high = push("post", dir, 0.0);
        high.point = Some([0.0, 0.0, 70.0]);
        let test = SimTestDef {
            pushes: vec![high],
            sweep_forces_n: Some(vec![0.0, 0.25, 0.31]),
            expect: vec![upright("post")],
            check_interference: false,
            ..SimTestDef::default()
        };
        let scene = assembly(vec![post.clone()], vec![]);
        let result = run_simulation(&scene, None, Some(test)).unwrap();
        let (pass, fail) = (SimStatus::Passed, SimStatus::Failed);
        assert_eq!(
            sweep_statuses(&result),
            [pass, pass, fail],
            "{:?}",
            result.force_sweep
        );
        assert!(motion(&result, "post").max_displacement_mm < 0.1);
    }
}

#[test]
fn contact_loads_only_count_the_points_that_carry_the_part() {
    // A post that slides and turns keeps changing the points it stands on.
    let mut post = part("post", cylinder_mesh(20.0, 0.0, 20.0, 48));
    post.stats.mass_g = 100.0;
    let mut off_center = push("post", [1.0, 0.0, 0.0], 0.6);
    off_center.point = Some([0.0, 15.0, 5.0]);
    off_center.start_s = 0.0;
    let test = SimTestDef {
        pushes: vec![off_center],
        ..SimTestDef::default()
    };
    let mut sim = LiveSim::new(&assembly(vec![post], vec![]), test).unwrap();
    let mut heaviest = 0.0_f64;
    for _ in 0..240 {
        sim.step(1.0 / 240.0);
        let part_of = |collider| part_of_collider(&sim.world.colliders, collider);
        let load = contact_loads(&sim.world, 1, part_of, 1.0 / 240.0)[0];
        heaviest = heaviest.max(load.force.z);
    }
    assert!(sim.motion_summaries()[0].total_rotation_deg > 5.0);
    assert!((heaviest - 0.981).abs() < 0.1, "{heaviest} N");
}

#[test]
fn limits_of_a_driven_joint_stop_the_motor() {
    let turned = |result: &SimResult, name: &str| motion(result, name).total_rotation_deg;

    // The rack of the lift may travel 5 mm, half a radian of the pinion. Driving it by its own
    // weight in the other direction ends at the lower limit.
    for (speed, stop) in [(1.0, 5.0), (-1.0, -5.0)] {
        let mut scene = rack_lift(50.0);
        scene.joints[0].motor_velocity = Some(speed);
        scene.joints[1].limits = Some([-5.0, 5.0]);
        let result = run_simulation(&scene, None, Some(lifting_test())).unwrap();
        for frame in &result.keyframes {
            let height = frame.poses["rack"].position[2];
            assert!(height.abs() < 5.05, "{height} at {} s", frame.time_s);
        }
        let height = motion(&result, "rack").final_pose.position[2];
        assert!((height - stop).abs() < 0.05, "{height} at speed {speed}");
        let pinion = turned(&result, "pinion");
        assert!((pinion - 0.5_f32.to_degrees()).abs() < 0.5, "{pinion}");
    }

    // The output shaft of a gear pair, with its hinge defined from either side.
    for reversed in [false, true] {
        let mut scene = coupled_cylinders(-0.5, 3.0);
        scene.joints[1].limits = Some([-0.4, 3.0]);
        if reversed {
            let mut frame = part_at("frame", box_mesh([0.0; 3], [5.0; 3]), [0.0, 0.0, 50.0]);
            frame.fixed = true;
            scene.parts.push(frame);
            scene.joints[1].parent = "driven".into();
            scene.joints[1].child = "frame".into();
            scene.joints[1].limits = Some([-3.0, 0.4]);
        }
        let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
        let (drive, driven) = (turned(&result, "drive"), turned(&result, "driven"));
        assert!((driven - 0.4_f32.to_degrees()).abs() < 0.5, "{driven}");
        assert!((drive - 0.8_f32.to_degrees()).abs() < 0.5, "{drive}");
    }
}

#[test]
fn motor_on_a_light_loose_base_turns_at_its_set_speed() {
    // The rotor weighs thirty times as much as the base, which does most of the turning.
    let mut shaft = joint("shaft", JointKind::Revolute, "base", "rotor");
    shaft.motor_velocity = Some(4.0);
    let mut idler_shaft = joint("idler_shaft", JointKind::Revolute, "base", "idler");
    idler_shaft.anchor = [40.5, 0.0, 0.0];
    let mut mesh = joint("mesh", JointKind::Gear, "rotor", "idler");
    mesh.gear_ratio = Some(-3.0);
    let parts = vec![
        part("base", box_mesh([-5.0, -5.0, -10.0], [45.0, 5.0, -8.0])),
        part("rotor", cylinder_mesh(30.0, 0.0, 10.0, 48)),
        part_at(
            "idler",
            cylinder_mesh(10.0, 0.0, 10.0, 48),
            [40.5, 0.0, 0.0],
        ),
    ];
    for coupled in [false, true] {
        let mut joints = vec![shaft.clone(), idler_shaft.clone()];
        joints.extend(coupled.then(|| mesh.clone()));
        let mut sim = LiveSim::new(&assembly(parts.clone(), joints), mechanism_test()).unwrap();
        let spin = |sim: &LiveSim, i: usize| sim.world.bodies[sim.bodies[i]].angvel().z;
        for step in 0..240 {
            sim.step(1.0 / 240.0);
            // The motor starts at full speed, which the hinges on the light base take a moment to
            // absorb.
            if step < 12 {
                continue;
            }
            let base = spin(&sim, 0);
            let rate = spin(&sim, 1) - base;
            assert!(
                (rate - 4.0).abs() < 0.05,
                "{rate} in step {step}, {coupled}"
            );
            if coupled {
                let idler = spin(&sim, 2) - base;
                assert!((idler + 12.0).abs() < 0.15, "{idler} in step {step}");
            }
        }
        assert!(!sim.has_diverged());
        // Nothing holds the mechanism, so that its momentum stays zero.
        let momentum: Vector = sim
            .bodies
            .iter()
            .map(|&b| sim.world.bodies[b].linvel() * sim.world.bodies[b].mass())
            .sum();
        assert!(momentum.length() < 1e-4, "{momentum:?}");
    }
}

#[test]
fn coupled_part_without_inertia_does_not_blow_up() {
    // An open sheet encloses no volume, and neither does its flat collider.
    let mut scene = coupled_cylinders(-0.5, 3.0);
    let sheet = MeshData::new(
        vec![[-5.0, -5.0, 0.0], [5.0, -5.0, 0.0], [5.0, 5.0, 0.0]],
        vec![[0, 1, 2]],
    );
    scene.parts[1] = part_at("driven", sheet, [30.5, 0.0, 0.0]);
    scene.parts[1].collider_hint = ColliderHint::Box {
        half_extents: [5.0, 5.0, 0.0],
    };
    let sim = LiveSim::new(&scene, mechanism_test()).unwrap();
    assert_eq!(sim.plan.parts[1].mass.inertia, glam::DMat3::ZERO);
    let result = run_simulation(&scene, None, Some(mechanism_test())).unwrap();
    assert!(!result.diverged, "{}", result.summary);
    let drive = motion(&result, "drive").total_rotation_deg;
    assert!((drive - 6.0_f32.to_degrees()).abs() < 5.0, "{drive}");
}

#[test]
fn diverged_sweep_run_fails_without_failing_the_test() {
    // No float can hold the spin that the largest force gives to the part.
    let mut low = push("base", [1.0, 0.0, 0.0], 0.0);
    low.point = Some([0.0; 3]);
    let test = SimTestDef {
        pushes: vec![low],
        sweep_forces_n: Some(vec![0.01, f32::MAX]),
        check_interference: false,
        duration_s: 1.0,
        ..SimTestDef::default()
    };
    let result = run_simulation(&assembly(vec![wide_base()], vec![]), None, Some(test)).unwrap();
    let [gentle, extreme] = &result.force_sweep[..] else {
        panic!("{:?}", result.force_sweep);
    };
    assert_eq!(gentle.status, SimStatus::Completed, "{gentle:?}");
    assert!(!gentle.diverged && gentle.failures.is_empty());
    assert_eq!(extreme.status, SimStatus::Failed, "{extreme:?}");
    assert!(extreme.diverged && extreme.failures[0].contains("diverged"));
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert!(!result.diverged && result.failures.is_empty());
}

#[test]
fn diverged_live_sim_freezes_until_reset() {
    let scene = assembly(vec![wide_base()], vec![]);
    let mut sim = run_live_stepper(&scene, None, None).unwrap();
    sim.step(1.0 / 60.0);
    // No float can hold the spin that the largest force gives to the part.
    assert!(sim.apply_poke("base", [0.0; 3], [f32::MAX, 0.0, 0.0]));
    sim.step(1.0 / 60.0);
    assert!(sim.has_diverged());
    let frozen = sim.current_poses()["base"];
    assert!(
        frozen
            .position
            .iter()
            .chain(&frozen.rotation)
            .all(|c| c.is_finite())
    );
    assert!(!sim.apply_poke("base", [0.0; 3], [1.0, 0.0, 0.0]));
    let time = sim.time_s();
    sim.step(1.0 / 60.0);
    assert_eq!(sim.time_s(), time);
    assert_eq!(sim.current_poses()["base"].position, frozen.position);

    sim.reset();
    assert!(!sim.has_diverged());
    sim.step(1.0 / 60.0);
    assert!(sim.time_s() > 0.0 && !sim.has_diverged());
}

#[test]
fn poke_off_a_table_reports_the_drop() {
    let mut table = part("table", box_mesh([-30.0, -30.0, 0.0], [30.0, 30.0, 100.0]));
    table.fixed = true;
    let mut puck = part("puck", box_mesh([-10.0, -10.0, 100.0], [10.0, 10.0, 105.0]));
    puck.stats.mass_g = 50.0;
    let mut sim = run_live_stepper(&assembly(vec![table, puck], vec![]), None, None).unwrap();
    for step in 0..60 {
        if step < 6 {
            assert!(sim.apply_poke("puck", [0.0, 0.0, 102.5], [2.0, 0.0, 0.0]));
        }
        sim.step(1.0 / 60.0);
    }
    let puck = &sim.motion_summaries()[1];
    assert!((puck.start_com_mm[2] - 102.5).abs() < 1e-3, "{puck:?}");
    assert!(puck.start_com_mm[2] - puck.min_com_z_mm > 85.0, "{puck:?}");
    sim.reset();
    sim.step(1.0 / 60.0);
    let puck = &sim.motion_summaries()[1];
    assert!(
        puck.max_com_z_mm - puck.min_com_z_mm < 0.1 && puck.max_displacement_mm < 0.1,
        "{puck:?}"
    );
}

#[test]
fn contact_compliance_is_not_a_jam_unless_the_joint_disables_contact() {
    // Two arms on hinges of their own, overlapping by 0.1 mm, and a clevis hinged to the first.
    let arm = |name: &str, y: f32| part(name, box_mesh([0.0, y, 0.0], [40.0, y + 5.0, 5.0]));
    let parts = vec![arm("left", 0.0), arm("right", 4.9), arm("clevis", -4.9)];
    let joints = vec![
        joint("a", JointKind::Revolute, "ground", "left"),
        joint("b", JointKind::Revolute, "ground", "right"),
        joint("c", JointKind::Revolute, "left", "clevis"),
    ];
    let scene = assembly(parts, joints);
    let modes = [
        ContactMode::Hybrid,
        ContactMode::KinematicCoupled,
        ContactMode::FullContact,
    ];
    for contact_mode in modes {
        let test = SimTestDef {
            contact_mode,
            ..mechanism_test()
        };
        let plan = Plan::new(&scene, test).unwrap();
        let mut monitor = ClearanceMonitor::new(&scene, &plan);
        let poses: Vec<Pose> = scene.parts.iter().map(|p| p.initial_pose).collect();
        monitor.sample(0.0, &poses);
        let jammed: Vec<(usize, usize)> = monitor.jams.keys().copied().collect();
        assert_eq!(jammed, [(0, 2)], "{contact_mode:?}");
    }
}

#[test]
fn freehand_gears_stay_still_until_grabbed_and_turn_in_sync() {
    let mut base = part("base", box_mesh([-40.0, -30.0, 0.0], [80.0, 30.0, 5.0]));
    base.fixed = true;
    let drive = part("drive", box_mesh([-16.0, -16.0, 6.0], [16.0, 16.0, 14.0]));
    let driven = part("driven", box_mesh([24.0, -24.0, 6.0], [72.0, 24.0, 14.0]));
    let mut shaft_a = joint("shaft_a", JointKind::Revolute, "base", "drive");
    shaft_a.anchor = [0.0, 0.0, 10.0];
    shaft_a.axis = [0.0, 0.0, 1.0];
    shaft_a.motor_velocity = Some(std::f32::consts::PI);
    shaft_a.motor_max_force = Some(2.0);

    let mut shaft_b = joint("shaft_b", JointKind::Revolute, "base", "driven");
    shaft_b.anchor = [48.0, 0.0, 10.0];
    shaft_b.axis = [0.0, 0.0, 1.0];

    let mut mesh = joint("mesh", JointKind::Gear, "drive", "driven");
    mesh.anchor = [16.0, 0.0, 10.0];
    mesh.axis = [0.0, 0.0, 1.0];
    mesh.gear_ratio = Some(-16.0 / 24.0);

    let scene = assembly(vec![base, drive, driven], vec![shaft_a, shaft_b, mesh]);
    let mut sim = run_live_stepper_with_motors(&scene, None, Some(mechanism_test()), false).unwrap();

    // Without input, freehand gears remain stationary (motor is off).
    for _ in 0..30 {
        sim.step(1.0 / 60.0);
    }
    let idle = sim.motion_summaries();
    assert!(
        idle[1].total_rotation_deg < 0.5 && idle[2].total_rotation_deg < 0.5,
        "idle gears moved: {idle:?}"
    );

    // Grabbing and pulling a point on the drive gear rotates BOTH gears in exact ratio!
    let local_anchor = sim.world_to_local("drive", [14.0, 0.0, 10.0]).unwrap();
    for _ in 0..45 {
        assert!(sim.apply_spring_drag("drive", local_anchor, [10.0, 14.0, 10.0], 80.0, 1.0));
        sim.step(1.0 / 60.0);
    }
    let moved = sim.motion_summaries();
    assert!(moved[1].total_rotation_deg > 10.0, "drive didn't turn: {moved:?}");
    let expected_driven = moved[1].total_rotation_deg * (16.0 / 24.0);
    assert!(
        (moved[2].total_rotation_deg - expected_driven).abs() < 3.0,
        "driven gear out of sync: {moved:?}"
    );
}

#[test]
fn simulation_respects_wall_clock_timeout() {
    let cube = part("cube", box_mesh([0.0; 3], [20.0; 3]));
    let scene = assembly(vec![cube], vec![]);
    for (duration_s, dt_s) in [(30.0, 1.0 / 240.0), (3.0, 0.1)] {
        let long = SimTestDef {
            name: "long_run".into(),
            duration_s,
            dt_s,
            ..SimTestDef::default()
        };
        let err = run_simulation_with_timeout(&scene, None, Some(long), Some(Duration::ZERO))
            .expect_err("zero timeout must abort cleanly even with few outer steps");
        let message = format!("{err:#}");
        assert!(message.contains("timed out"), "{message}");
        assert!(message.contains("long_run"), "{message}");
    }
}

#[test]
fn fast_motor_bar_stops_against_thin_fixed_post() {
    // 50 mm motorized bar rotating at 10 rad/s hits a fixed 1 mm post at 90° and must not tunnel.
    let bar = part("bar", box_mesh([-5.0, -3.0, 0.0], [50.0, 3.0, 6.0]));
    let mut post = part("post", box_mesh([-0.5, 29.5, -2.0], [0.5, 30.5, 10.0]));
    post.fixed = true;

    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "bar");
    hinge.anchor = [0.0, 0.0, 3.0];
    hinge.axis = [0.0, 0.0, 1.0];
    hinge.motor_velocity = Some(10.0);
    hinge.motor_max_force = Some(0.5);

    let scene = assembly(vec![bar, post], vec![hinge]);
    let test = SimTestDef {
        name: "bar_hits_post".into(),
        duration_s: 1.5,
        gravity: false,
        ground_plane: false,
        contact_mode: ContactMode::FullContact,
        check_interference: false,
        ..SimTestDef::default()
    };
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    let bar_rot = result.part_summaries[0].total_rotation_deg;
    assert!(
        bar_rot < 120.0,
        "bar tunneled through 1 mm post: rotated {bar_rot:.1}°"
    );
}

#[test]
fn thin_blade_dropped_onto_plate_does_not_tunnel() {
    let mut plate = part("plate", box_mesh([-30.0, -30.0, 0.0], [30.0, 30.0, 3.0]));
    plate.fixed = true;
    // Drop a 0.4 mm thin blade from multiple heights (20..60 mm) onto the 3 mm plate.
    for drop_z in [20.0_f32, 35.0, 50.0, 65.0] {
        let mut blade = part(
            "blade",
            box_mesh([-0.2, -10.0, drop_z], [0.2, 10.0, drop_z + 15.0]),
        );
        blade.stats.mass_g = 2.0;
        let scene = assembly(vec![plate.clone(), blade], vec![]);
        let test = SimTestDef {
            name: "blade_drop".into(),
            duration_s: 0.6,
            ground_plane: false,
            check_interference: false,
            ..SimTestDef::default()
        };
        let result = run_simulation(&scene, None, Some(test)).unwrap();
        let final_z = result.part_summaries[1].final_pose.position[2];
        assert!(
            final_z > -drop_z + 2.0,
            "0.4 mm blade tunneled through 3 mm plate from z={drop_z}: dz={final_z:.2} mm"
        );
    }
}

#[test]
fn fast_full_contact_gears_stay_meshed_without_skipping() {
    let mut base = part("base", box_mesh([-30.0, -30.0, -4.0], [70.0, 30.0, 0.0]));
    base.fixed = true;
    let drive = gear("drive", 16, 2.0, 8.0, 0.0, 1.0);
    let mut driven = gear("driven", 24, 2.0, 8.0, 180.0 + 180.0 / 24.0, 1.0);
    driven.initial_pose.position = [40.05, 0.0, 0.0];

    let mut shaft_a = joint("shaft_a", JointKind::Revolute, "base", "drive");
    shaft_a.anchor = [0.0, 0.0, 5.0];
    shaft_a.axis = [0.0, 0.0, 1.0];
    shaft_a.motor_velocity = Some(25.0);
    shaft_a.motor_max_force = Some(0.5);

    let mut shaft_b = joint("shaft_b", JointKind::Revolute, "base", "driven");
    shaft_b.anchor = [40.05, 0.0, 5.0];
    shaft_b.axis = [0.0, 0.0, 1.0];

    let scene = assembly(vec![base, drive, driven], vec![shaft_a, shaft_b]);
    let test = SimTestDef {
        name: "fast_gears".into(),
        duration_s: 0.6,
        contact_mode: ContactMode::FullContact,
        check_interference: true,
        ..SimTestDef::default()
    };
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    assert!(
        !result.is_failed(),
        "25 rad/s full-contact gears failed: {} (min_clearance={:?})",
        result.summary, result.min_observed_clearance_mm
    );
    assert!(
        result.min_observed_clearance_mm.unwrap_or(0.0) > -0.3,
        "excessive tooth overlap: {:?}",
        result.min_observed_clearance_mm
    );
}

#[test]
fn passive_joint_spring_friction_and_custom_gravity_work() {
    // 1. Revolute spring pulls an arm toward rest_pos = 0.5 rad and settles.
    let mut arm = part("arm", box_mesh([0.0, -5.0, -5.0], [40.0, 5.0, 5.0]));
    arm.stats.mass_g = 20.0;
    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "arm");
    hinge.anchor = [0.0, 0.0, 0.0];
    hinge.axis = [0.0, 0.0, 1.0];
    hinge.stiffness = Some(0.2);
    hinge.damping = Some(0.03);
    hinge.rest_pos = Some(0.5);
    let spring_scene = assembly(vec![arm], vec![hinge]);
    let spring_res = run_simulation(
        &spring_scene,
        None,
        Some(SimTestDef {
            gravity: false,
            ground_plane: false,
            duration_s: 1.5,
            check_interference: false,
            motors: Some(false), // Passive spring stays active even when motors: false.
            ..SimTestDef::default()
        }),
    )
    .unwrap();
    let arm_motion = motion(&spring_res, "arm");
    let target_deg = 0.5_f32.to_degrees();
    assert!(
        (arm_motion.net_rotation_deg - target_deg).abs() < 3.0,
        "expected arm to settle near {target_deg:.1}°, got {:.1}° (axis {:?})",
        arm_motion.net_rotation_deg,
        arm_motion.net_rotation_axis_world
    );
    assert!(
        arm_motion.net_rotation_axis_world[2] > 0.9,
        "expected +Z rotation, got {:?}",
        arm_motion.net_rotation_axis_world
    );

    // 2. Prismatic joint with spring + passive Coulomb friction holds stiction below threshold
    //    (0.4 N < 1.0 N friction) and slides above threshold (3.0 N > 1.0 N friction).
    let slider_scene = || {
        let mut slider = part("slider", box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 10.0]));
        slider.stats.mass_g = 50.0;
        let mut rail = joint("rail", JointKind::Prismatic, "ground", "slider");
        rail.anchor = [0.0, 0.0, 5.0];
        rail.axis = [1.0, 0.0, 0.0];
        rail.stiffness = Some(0.05); // 50 N/m
        rail.damping = Some(0.005);
        rail.friction = Some(1.0); // 1.0 N static & kinetic friction
        assembly(vec![slider], vec![rail])
    };
    let held = run_simulation(
        &slider_scene(),
        None,
        Some(SimTestDef {
            gravity: false,
            ground_plane: false,
            duration_s: 0.6,
            check_interference: false,
            motors: Some(false),
            pushes: vec![PushDef {
                target: "slider".into(),
                point: None,
                dir: [1.0, 0.0, 0.0],
                force_n: 0.4,
                start_s: 0.0,
                duration_s: 0.6,
            }],
            ..SimTestDef::default()
        }),
    )
    .unwrap();
    assert!(
        motion(&held, "slider").max_displacement_mm < 0.2,
        "expected static friction to hold 0.4 N push, moved {:.2} mm",
        motion(&held, "slider").max_displacement_mm
    );

    let pushed = run_simulation(
        &slider_scene(),
        None,
        Some(SimTestDef {
            gravity: false,
            ground_plane: false,
            duration_s: 0.6,
            check_interference: false,
            motors: Some(false),
            pushes: vec![PushDef {
                target: "slider".into(),
                point: None,
                dir: [1.0, 0.0, 0.0],
                force_n: 3.0,
                start_s: 0.0,
                duration_s: 0.6,
            }],
            ..SimTestDef::default()
        }),
    )
    .unwrap();
    assert!(
        motion(&pushed, "slider").delta_position_world_mm[0] > 15.0,
        "expected 3.0 N push to overcome 1.0 N friction, delta {:?}",
        motion(&pushed, "slider").delta_position_world_mm
    );

    // 3. Custom gravity vector [0, 9.81, 0] accelerates a free body along +Y and is reported.
    let block = part("block", box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 10.0]));
    let g_res = run_simulation(
        &assembly(vec![block], vec![]),
        None,
        Some(SimTestDef {
            gravity: true,
            gravity_mps2: Some([0.0, 9.81, 0.0]),
            ground_plane: false,
            duration_s: 0.5,
            check_interference: false,
            ..SimTestDef::default()
        }),
    )
    .unwrap();
    assert_eq!(g_res.resolved.gravity_mps2, [0.0, 9.81, 0.0]);
    let dy = motion(&g_res, "block").delta_position_world_mm[1];
    // 0.5 * 9.81 * 0.5^2 = 1.226 m = 1226 mm
    assert!((dy - 1226.0).abs() < 40.0, "expected ~1226 mm +Y drop, got {dy}");

    // 4. Custom Material overrides propagate to stress yield, layer yield, and deflection.
    let mut custom_beam = part("beam", box_mesh([0.0, 0.0, 0.0], [100.0, 10.0, 10.0]));
    custom_beam.infill = 1.0;
    custom_beam.material.name = "Nylon-CF".into();
    custom_beam.material.youngs_modulus_mpa = 7000.0;
    custom_beam.material.yield_strength_mpa = Some(100.0);
    custom_beam.material.layer_yield_ratio = Some(0.8);
    let stress_load = anvil_core::LoadCase {
        part: "beam".into(),
        force_n: [0.0, 0.0, -10.0],
        support: anvil_core::SupportMode::MinX,
        ..anvil_core::LoadCase::default()
    };
    let custom_rep =
        crate::analyze_stress(&assembly(vec![custom_beam], vec![]), &stress_load)
            .unwrap()
            .report;
    assert!((custom_rep.effective_yield_mpa - 100.0).abs() < 0.1);
    assert!((custom_rep.effective_layer_yield_mpa - 80.0).abs() < 0.1);
    // Double Young's modulus (7000 vs PLA 3500) halves cantilever deflection (~0.57 mm).
    assert!(
        (custom_rep.max_deflection_mm.unwrap() - 0.57).abs() < 0.06,
        "{:?}",
        custom_rep.max_deflection_mm
    );
}
