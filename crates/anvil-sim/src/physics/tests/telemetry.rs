//! Neutral measurements of how a part moved, in world space and in its own starting frame.

use super::*;

fn assert_close(actual: [f32; 3], expected: [f32; 3], tolerance: f32) {
    let error = (vector(actual) - vector(expected)).length();
    assert!(error < tolerance, "{actual:?} instead of {expected:?}");
}

/// Turns a part about an axis through its own origin in equal steps and summarizes its motion.
fn turned(start: Rotation, axis: Vector, angle_deg: f32, steps: usize) -> PartMotionSummary {
    let start = RPose::from_parts(Vector::new(0.01, 0.02, 0.03), start);
    let mut tracker = MotionTracker::new(&start, Vector::ZERO);
    let mut pose = start;
    for step in 1..=steps {
        let angle = angle_deg.to_radians() * step as f32 / steps as f32;
        pose.rotation = start.rotation * Rotation::from_axis_angle(axis, angle);
        tracker.update(&pose);
    }
    tracker.summarize("part", &pose, Vector::ZERO, Vector::ZERO)
}

/// Whether any component is a zero with a minus sign.
fn has_negative_zero(values: &[f32]) -> bool {
    values.iter().any(|v| *v == 0.0 && v.is_sign_negative())
}

#[test]
fn tilted_cylinder_turning_about_its_own_axis_is_told_apart_from_world_axes() {
    // The cylinder leans by 35° and turns by 30° within a second about a line 10 mm beside its own
    // axis, so that its center moves along an arc.
    let mut cylinder = part("brush", cylinder_mesh(8.0, -20.0, 20.0, 48));
    cylinder.initial_pose = Pose::from_pos_euler_deg([5.0, -10.0, 40.0], [35.0, 0.0, 0.0]);
    let (sin, cos) = 35.0_f32.to_radians().sin_cos();
    let axis = [0.0, -sin, cos];
    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "brush");
    hinge.anchor = [15.0, -10.0, 40.0];
    hinge.axis = axis;
    hinge.motor_velocity = Some(30.0_f32.to_radians());
    let test = SimTestDef {
        duration_s: 1.0,
        ..mechanism_test()
    };
    let scene = assembly(vec![cylinder], vec![hinge]);
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    let brush = motion(&result, "brush");

    assert_close(brush.delta_rotation_local_deg, [0.0, 0.0, 30.0], 0.2);
    assert_close(brush.net_rotation_axis_local, [0.0, 0.0, 1.0], 5e-3);
    assert_close(brush.net_rotation_axis_world, axis, 5e-3);
    assert!((brush.net_rotation_deg - 30.0).abs() < 0.2, "{brush:?}");
    assert!((brush.total_rotation_deg - 30.0).abs() < 0.2, "{brush:?}");
    let [x, y, z] = brush.delta_rotation_world_deg;
    assert!(
        x.abs() > 1.0 && y.abs() > 10.0 && z.abs() > 20.0,
        "world angles couple all axes: {brush:?}"
    );

    // The arm from the hinge to the center turns from -X towards the lower side of the lean.
    let across = 10.0 * (1.0 - 30.0_f32.to_radians().cos());
    let along = -10.0 * 30.0_f32.to_radians().sin();
    assert_close(brush.start_com_mm, [5.0, -10.0, 40.0], 1e-2);
    assert_close(brush.delta_position_local_mm, [across, along, 0.0], 0.05);
    let world = [across, along * cos, along * sin];
    assert_close(brush.delta_position_world_mm, world, 0.05);
    let end = vector(brush.start_com_mm) + vector(brush.delta_position_world_mm);
    assert_close(brush.final_com_mm, end.to_array(), 1e-3);
    let drop = brush.start_com_mm[2] - brush.min_com_z_mm;
    assert!((drop + along * sin).abs() < 0.05, "{drop} mm: {brush:?}");
    assert_eq!(brush.max_com_z_mm, brush.start_com_mm[2]);

    assert_eq!(
        brush.start_pose.position,
        scene.parts[0].initial_pose.position
    );
    assert_close(brush.final_angvel_deg_s, axis.map(|c| 30.0 * c), 0.2);
    let speed = vector(brush.final_linvel_mm_s).length();
    assert!(
        (speed - 10.0 * 30.0_f32.to_radians()).abs() < 0.05,
        "{speed}"
    );
}

#[test]
fn center_of_mass_is_tracked_rather_than_the_part_origin() {
    // Modeled in place, 50 mm above its origin, and dropped by gravity for a tenth of a second.
    let block = part("block", box_mesh([-5.0, -5.0, 45.0], [5.0, 5.0, 55.0]));
    let test = SimTestDef {
        gravity: true,
        duration_s: 0.1,
        ..mechanism_test()
    };
    let result = run_simulation(&assembly(vec![block], vec![]), None, Some(test)).unwrap();
    let block = motion(&result, "block");
    assert_eq!(block.start_pose.position, [0.0; 3]);
    assert_close(block.start_com_mm, [0.0, 0.0, 50.0], 1e-3);
    // Half of 9.81 m/s² times 0.01 s², and the speed reached by then.
    assert_close(block.delta_position_world_mm, [0.0, 0.0, -49.05], 1.5);
    assert_close(block.final_linvel_mm_s, [0.0, 0.0, -981.0], 5.0);
    assert_eq!(block.min_com_z_mm, block.final_com_mm[2]);
    assert_eq!(block.max_com_z_mm, block.start_com_mm[2]);
    assert_eq!(block.delta_rotation_world_deg, [0.0; 3]);
    assert_eq!(block.net_rotation_axis_world, [0.0; 3]);
}

#[test]
fn net_rotation_is_the_shortest_arc_with_a_matching_axis() {
    let start = Rotation::from_rotation_x(0.6);
    // (turned by, net angle, sign of the axis)
    for (angle, net, sign) in [
        (30.0, 30.0, 1.0),
        (-30.0, 30.0, -1.0),
        (170.0, 170.0, 1.0),
        (270.0, 90.0, -1.0),
        (450.0, 90.0, 1.0),
    ] {
        let part = turned(start, Vector::Z, angle, 90);
        assert!((part.net_rotation_deg - net).abs() < 0.01, "{part:?}");
        let axis = Vector::new(0.0, 0.0, sign);
        assert_close(part.net_rotation_axis_local, axis.to_array(), 1e-3);
        assert_close(
            part.net_rotation_axis_world,
            (start * axis).to_array(),
            1e-3,
        );
        let total = part.total_rotation_deg;
        assert!((total - f32::abs(angle)).abs() < 0.1, "{angle}: {total}");
    }
}

#[test]
fn part_that_does_not_turn_has_no_rotation_axis() {
    for start in [Rotation::IDENTITY, Rotation::from_rotation_x(0.6)] {
        for (angle, steps) in [(0.0, 1), (-360.0, 90)] {
            let part = turned(start, Vector::Y, angle, steps);
            assert!(part.net_rotation_deg < 1e-2, "{part:?}");
            if angle == 0.0 {
                assert_eq!(part.net_rotation_axis_world, [0.0; 3]);
                assert_eq!(part.net_rotation_axis_local, [0.0; 3]);
            }
        }
    }
}

#[test]
fn euler_angles_follow_the_convention_of_poses() {
    let euler = [20.0, 30.0, 40.0];
    let pose = pose_to_meters(&Pose::from_pos_euler_deg([0.0; 3], euler));
    let tracker = MotionTracker::new(&RPose::IDENTITY, Vector::ZERO);
    let part = tracker.summarize("part", &pose, Vector::ZERO, Vector::ZERO);
    assert_close(part.delta_rotation_world_deg, euler, 1e-3);
    assert_close(part.delta_rotation_local_deg, euler, 1e-3);
}

#[test]
fn telemetry_has_neither_negative_zeros_nor_infinities() {
    let tracker = MotionTracker::new(&RPose::IDENTITY, Vector::ZERO);
    let pose = RPose::from_parts(Vector::splat(-0.0), Rotation::from_rotation_z(-0.5));
    let part = tracker.summarize("part", &pose, Vector::splat(-0.0), Vector::splat(f32::MAX));
    for values in [
        part.delta_position_world_mm,
        part.delta_position_local_mm,
        part.delta_rotation_world_deg,
        part.delta_rotation_local_deg,
        part.net_rotation_axis_world,
        part.net_rotation_axis_local,
        part.final_linvel_mm_s,
    ] {
        assert!(!has_negative_zero(&values), "{part:?}");
    }
    assert_eq!(part.final_angvel_deg_s, [f32::MAX; 3]);
}
