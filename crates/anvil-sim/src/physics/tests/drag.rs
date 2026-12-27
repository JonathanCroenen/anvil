//! Dragging parts of a live simulation by a spring.

use super::*;

const FRAME_S: f32 = 1.0 / 60.0;

fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    (vector(a) - vector(b)).length()
}

/// 20 mm cube around its own origin.
fn cube(mass_g: f32, position: [f32; 3]) -> Part {
    let mut cube = part_at("cube", box_mesh([-10.0; 3], [10.0; 3]), position);
    cube.stats.mass_g = mass_g;
    cube
}

/// 100 x 10 x 5 mm arm that turns about a vertical axis through its left end.
fn hinged_arm() -> Assembly {
    assembly(
        vec![part("arm", box_mesh([0.0, -5.0, 0.0], [100.0, 5.0, 5.0]))],
        vec![joint("hinge", JointKind::Revolute, "ground", "arm")],
    )
}

/// Drags a point for a number of frames and returns the path it takes.
fn drag(
    sim: &mut LiveSim,
    part: &str,
    anchor: [f32; 3],
    target: [f32; 3],
    stiffness: f32,
    frames: usize,
) -> Vec<[f32; 3]> {
    (0..frames)
        .map(|_| {
            assert!(sim.apply_spring_drag(part, anchor, target, stiffness, 1.0));
            sim.step(FRAME_S);
            assert!(!sim.has_diverged());
            sim.local_to_world(part, anchor).unwrap()
        })
        .collect()
}

#[test]
fn local_and_world_points_convert_both_ways_on_a_moving_part() {
    let mut block = cube(50.0, [120.0, -40.0, 60.0]);
    block.initial_pose = Pose::from_pos_euler_deg([120.0, -40.0, 60.0], [20.0, -35.0, 70.0]);
    let start = block.initial_pose;
    let mut sim = LiveSim::new(&assembly(vec![block], vec![]), mechanism_test()).unwrap();
    let corner = [10.0, -10.0, 10.0];
    let expected = start.to_mat4().transform_point3(corner.into()).to_array();
    assert!(distance(sim.local_to_world("cube", corner).unwrap(), expected) < 1e-3);

    for _ in 0..30 {
        let held = sim.local_to_world("cube", corner).unwrap();
        assert!(sim.apply_poke("cube", held, [0.05, 0.1, -0.08]));
        sim.step(FRAME_S);
    }
    let motion = &sim.motion_summaries()[0];
    assert!(motion.total_rotation_deg > 45.0, "{motion:?}");
    assert!(motion.max_displacement_mm > 20.0, "{motion:?}");
    for local in [corner, [0.0; 3], [-3.0, 8.5, 1.25]] {
        let world = sim.local_to_world("cube", local).unwrap();
        let pose = sim.current_poses()["cube"].to_mat4();
        let expected = pose.transform_point3(local.into()).to_array();
        assert!(distance(world, expected) < 1e-3, "{world:?} {expected:?}");
        let back = sim.world_to_local("cube", world).unwrap();
        assert!(distance(back, local) < 1e-3, "{back:?} {local:?}");
    }

    assert_eq!(sim.world_to_local("nope", [0.0; 3]), None);
    assert_eq!(sim.local_to_world("nope", [0.0; 3]), None);
    assert_eq!(sim.world_to_local("cube", [f32::NAN, 0.0, 0.0]), None);
}

#[test]
fn free_block_is_dragged_to_the_target_and_settles() {
    let target = [80.0, 30.0, 90.0];
    // Light and heavy parts, soft and very stiff springs.
    for (mass_g, stiffness) in [(5.0, 50.0), (5.0, 1.0e5), (50.0, 200.0), (4000.0, 5000.0)] {
        let scene = assembly(vec![cube(mass_g, [0.0, 0.0, 10.0])], vec![]);
        let mut sim = LiveSim::new(&scene, SimTestDef::default()).unwrap();
        let path = drag(&mut sim, "cube", [0.0; 3], target, stiffness, 180);
        let case = format!("{mass_g} g at {stiffness} N/m");
        let length: f32 = path.windows(2).map(|p| distance(p[0], p[1])).sum();
        assert!(
            length < 1.3 * distance([0.0, 0.0, 10.0], target),
            "{case}: {length}"
        );
        let sag = 1000.0 * mass_g / 1000.0 * 9.81 / stiffness;
        let end = path[path.len() - 1];
        assert!(distance(end, target) < sag + 0.5, "{case}: {end:?}");
        assert!(
            distance(end, path[path.len() - 10]) < 0.05,
            "{case}: {end:?}"
        );
    }
}

#[test]
fn block_held_by_a_corner_hangs_still() {
    let scene = assembly(vec![cube(20.0, [0.0, 0.0, 10.0])], vec![]);
    let mut sim = LiveSim::new(&scene, SimTestDef::default()).unwrap();
    let corner = [10.0, 10.0, 10.0];
    let path = drag(&mut sim, "cube", corner, [40.0, 0.0, 120.0], 200.0, 240);
    let held = path[path.len() - 1];
    assert!(distance(held, [40.0, 0.0, 120.0]) < 2.0, "{held:?}");
    let center = sim.local_to_world("cube", [0.0; 3]).unwrap();
    let below = [held[0], held[1], held[2] - 300.0_f32.sqrt()];
    assert!(distance(center, below) < 1.0, "{center:?} {below:?}");
}

#[test]
fn drag_acts_for_one_step_only() {
    let scene = assembly(vec![cube(50.0, [0.0; 3])], vec![]);
    let mut sim = LiveSim::new(&scene, mechanism_test()).unwrap();
    let pull = |sim: &mut LiveSim| {
        assert!(sim.apply_spring_drag("cube", [0.0; 3], [50.0, 0.0, 0.0], 20.0, 0.0));
    };
    pull(&mut sim);
    sim.step(FRAME_S);
    let velocity = |sim: &LiveSim| sim.world.bodies[sim.bodies[0]].linvel().x;
    let released = velocity(&sim);
    // 1 N on 50 g for a sixtieth of a second.
    assert!((released - FRAME_S / 0.05).abs() < 0.02, "{released}");
    sim.step(FRAME_S);
    assert!((velocity(&sim) - released).abs() < 1e-4);

    // Calls that are repeated while the simulation is paused do not add up.
    sim.reset();
    for _ in 0..20 {
        pull(&mut sim);
    }
    sim.step(FRAME_S);
    assert!((velocity(&sim) - released).abs() < 1e-4);

    pull(&mut sim);
    sim.reset();
    sim.step(FRAME_S);
    assert_eq!(velocity(&sim), 0.0);
}

#[test]
fn hinged_arm_follows_the_target_around() {
    let mut sim = LiveSim::new(&hinged_arm(), mechanism_test()).unwrap();
    let tip = [100.0, 0.0, 2.5];
    let on_circle = |angle: f32| [100.0 * angle.cos(), 100.0 * angle.sin(), 2.5];
    let mut angle = 0.0_f32;
    // Half a turn in two seconds, and then a moment to settle.
    for frame in 0..180 {
        let goal = (frame as f32 / 120.0).min(1.0) * std::f32::consts::PI;
        let path = drag(&mut sim, "arm", tip, on_circle(goal), 200.0, 1);
        let turned = path[0][1].atan2(path[0][0]);
        assert!(
            turned > angle - 0.01,
            "turned back from {angle} to {turned}"
        );
        assert!((goal - turned).abs() < 0.2, "at {turned} instead of {goal}");
        assert!((path[0][0].hypot(path[0][1]) - 100.0).abs() < 0.5);
        angle = turned;
        if goal > 3.0 {
            break;
        }
    }
    let path = drag(&mut sim, "arm", tip, on_circle(3.0), 200.0, 60);
    assert!(distance(path[59], on_circle(3.0)) < 0.5, "{:?}", path[59]);
}

#[test]
fn hinged_arm_turns_towards_a_target_out_of_reach() {
    let mut sim = LiveSim::new(&hinged_arm(), mechanism_test()).unwrap();
    let path = drag(
        &mut sim,
        "arm",
        [100.0, 0.0, 2.5],
        [0.0, 400.0, 80.0],
        300.0,
        120,
    );
    assert!(
        distance(path[119], [0.0, 100.0, 2.5]) < 1.0,
        "{:?}",
        path[119]
    );
}

#[test]
fn dragged_gear_turns_its_partner() {
    let mut scene = gear_pair(0.2);
    scene.joints[0].motor_velocity = None;
    let mut sim = LiveSim::new(&scene, mechanism_test()).unwrap();
    let angle = 0.8_f32;
    let target = [16.0 * angle.cos(), 16.0 * angle.sin(), 4.0];
    let path = drag(&mut sim, "drive", [16.0, 0.0, 4.0], target, 300.0, 120);
    assert!(distance(path[119], target) < 0.5, "{:?}", path[119]);
    let on_partner = sim.local_to_world("driven", [10.0, 0.0, 4.0]).unwrap();
    let turned = on_partner[1].atan2(on_partner[0] - 40.0);
    let expected = -angle * 16.0 / 24.0;
    assert!((turned - expected).abs() < 0.03, "{turned} {expected}");
}

#[test]
fn unusable_drags_are_refused() {
    let mut table = part("table", box_mesh([-30.0, -30.0, -5.0], [30.0, 30.0, 0.0]));
    table.fixed = true;
    let scene = assembly(vec![table, cube(5.0, [0.0, 0.0, 10.0])], vec![]);
    let mut sim = LiveSim::new(&scene, SimTestDef::default()).unwrap();
    let nan = [0.0, f32::NAN, 0.0];
    let up = [0.0, 0.0, 50.0];
    assert!(!sim.apply_spring_drag("nope", [0.0; 3], up, 100.0, 1.0));
    assert!(!sim.apply_spring_drag("table", [0.0; 3], up, 100.0, 1.0));
    assert!(!sim.apply_spring_drag("cube", nan, up, 100.0, 1.0));
    assert!(!sim.apply_spring_drag("cube", [0.0; 3], nan, 100.0, 1.0));
    assert!(!sim.apply_spring_drag("cube", [0.0; 3], up, f32::INFINITY, 1.0));
    assert!(!sim.apply_spring_drag("cube", [0.0; 3], up, 100.0, f32::NAN));
    assert!(!sim.apply_spring_drag("cube", [0.0; 3], up, -1.0, 1.0));
    assert!(sim.drags.is_empty() && !sim.poked);

    // The largest finite inputs only ever pull with the limited force.
    assert!(sim.apply_spring_drag("cube", [0.0; 3], [0.0, 0.0, f32::MAX], f32::MAX, 1.0));
    sim.step(FRAME_S);
    assert!(!sim.has_diverged());
    let speed = sim.world.bodies[sim.bodies[1]].linvel().length();
    assert!(speed < 1000.0 * FRAME_S + 1.0, "{speed}");
}

#[test]
fn light_detented_hinge_opens_with_short_drag_and_live_pin_holds_housing() {
    let mut housing = part("housing", box_mesh([-40.0, -80.0, 0.0], [40.0, 80.0, 12.0]));
    housing.stats.mass_g = 260.0;
    let mut flap = part("flap", box_mesh([-30.0, -78.0, -4.0], [30.0, 0.0, 0.0]));
    flap.stats.mass_g = 4.16;

    let mut hinge = joint("hinge", JointKind::Revolute, "housing", "flap");
    hinge.anchor = [0.0, 0.0, -2.0];
    hinge.axis = [1.0, 0.0, 0.0];
    hinge.limits = Some([0.0, 48.0_f32.to_radians()]);
    // Passive friction detent: 0.15 N*m (~1.92 N at the 78 mm foot).
    hinge.motor_velocity = Some(0.0);
    hinge.motor_max_force = Some(0.15);

    let scene = assembly(vec![housing, flap], vec![hinge]);
    let mut sim = LiveSim::new(
        &scene,
        SimTestDef {
            gravity: false,
            ground_plane: false,
            ..SimTestDef::default()
        },
    )
    .unwrap();

    // Anchor the housing in space, then drag the flap tip just 30 mm along -Z at 140 N/m.
    assert!(sim.set_pinned("housing", true));
    assert!(sim.is_user_pinned("housing"));
    assert!(!sim.apply_spring_drag("housing", [0.0; 3], [0.0, 0.0, 50.0], 140.0, 1.0));

    let foot = [0.0, -78.0, -2.0];
    let target = [0.0, -78.0, -32.0];
    drag(&mut sim, "flap", foot, target, 140.0, 40);

    let summaries = sim.motion_summaries();
    let housing_s = summaries.iter().find(|s| s.name == "housing").unwrap();
    let flap_s = summaries.iter().find(|s| s.name == "flap").unwrap();
    assert!(housing_s.max_displacement_mm < 0.01, "{housing_s:?}");
    assert!(
        flap_s.max_tilt_deg > 15.0,
        "4 g detented flap should open smoothly on a 30 mm drag, got {flap_s:?}"
    );

    // Releasing the anchor lets the housing move again.
    sim.unpin_all();
    assert!(!sim.is_user_pinned("housing"));
    assert!(sim.apply_spring_drag("housing", [0.0; 3], [0.0, 0.0, 50.0], 140.0, 1.0));
}

#[test]
fn pinning_a_coupled_gear_holds_the_gear_train_in_hybrid_and_kinematic_modes() {
    for mode in [ContactMode::Hybrid, ContactMode::KinematicCoupled] {
        let scene = gear_pair(0.2);
        let test = SimTestDef {
            contact_mode: mode,
            ..mechanism_test()
        };
        let mut sim = LiveSim::new(&scene, test).unwrap();
        assert!(sim.set_pinned("driven", true));
        for _ in 0..60 {
            sim.step(FRAME_S);
        }
        let summaries = sim.motion_summaries();
        let driven = summaries.iter().find(|s| s.name == "driven").unwrap();
        let drive = summaries.iter().find(|s| s.name == "drive").unwrap();
        assert!(
            driven.total_rotation_deg < 0.05,
            "{mode:?}: pinned gear should stay still, got {driven:?}"
        );
        assert!(
            drive.total_rotation_deg < 0.5,
            "{mode:?}: coupled driver should be held by pinned gear, got {drive:?}"
        );

        // Releasing the pin lets the motorized train spin again.
        assert!(sim.set_pinned("driven", false));
        for _ in 0..60 {
            sim.step(FRAME_S);
        }
        let summaries = sim.motion_summaries();
        let driven = summaries.iter().find(|s| s.name == "driven").unwrap();
        assert!(
            driven.total_rotation_deg > 30.0,
            "{mode:?}: unpinned gear should resume spinning, got {driven:?}"
        );
    }
}
