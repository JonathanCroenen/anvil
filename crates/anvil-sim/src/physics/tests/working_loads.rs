//! Teeth that pass on working loads through contact alone.

use super::*;
use crate::geometry::{Solid, signed_distance};
use crate::test_meshes::rack;

/// Pitch radius of the 16-tooth pinions and drive gears, which turn at 1 rad/s.
const RADIUS_MM: f32 = 16.0;
const MOTOR_TORQUE_NM: f32 = 0.5;
/// Where the front of the rack starts.
const RACK_END_MM: f32 = 7.0 * std::f32::consts::PI * 2.0;
/// Gap that the vise closes before it meets the block.
const APPROACH_MM: f32 = 5.0;

/// A 16-tooth pinion that moves a 4 g rack along X.
fn rack_drive() -> Assembly {
    let mut shaft = joint("shaft", JointKind::Revolute, "ground", "pinion");
    shaft.motor_velocity = Some(1.0);
    shaft.motor_max_force = Some(MOTOR_TORQUE_NM);
    let mut rail = joint("rail", JointKind::Prismatic, "ground", "rack");
    rail.axis = [1.0, 0.0, 0.0];
    let mut mesh = joint("mesh", JointKind::RackAndPinion, "pinion", "rack");
    mesh.gear_ratio = Some(RADIUS_MM);
    let mut pinion = gear("pinion", 16, 2.0, 8.0, 0.0, 0.1);
    pinion.stats.mass_g = 5.0;
    let mut rack = rack("rack", 14, 2.0, 8.0, [0.0, -RADIUS_MM, 0.0], 0.1);
    rack.stats.mass_g = 4.0;
    assembly(vec![pinion, rack], vec![shaft, rail, mesh])
}

/// A block of 20 mm in front of the rack, at a distance of `gap_mm`.
pub(super) fn vise(gap_mm: f32) -> Assembly {
    let mut scene = rack_drive();
    let front = RACK_END_MM + gap_mm;
    let corners = ([front, -30.0, 0.0], [front + 20.0, -10.0, 20.0]);
    let mut block = part("block", box_mesh(corners.0, corners.1));
    block.stats.mass_g = 21.6;
    block.fixed = true;
    scene.parts.push(block);
    scene
}

pub(super) fn full_contact_test() -> SimTestDef {
    SimTestDef {
        contact_mode: ContactMode::FullContact,
        duration_s: 1.5,
        ..mechanism_test()
    }
}

/// Full contact, with a push of `force_n` against the travel of the rack from start to end.
pub(super) fn loaded_test(force_n: f32) -> SimTestDef {
    let load = PushDef {
        start_s: 0.0,
        duration_s: 10.0,
        ..push("rack", [-1.0, 0.0, 0.0], force_n)
    };
    SimTestDef {
        pushes: vec![load],
        ..full_contact_test()
    }
}

/// Runs a test and returns its final state with the deepest overlap of each of the pairs.
fn run<const N: usize>(
    scene: &Assembly,
    test: SimTestDef,
    pairs: [(usize, usize); N],
) -> (LiveSim, [f32; N]) {
    let solids: Vec<Solid> = scene
        .parts
        .iter()
        .map(|p| Solid::new(&p.mesh).unwrap())
        .collect();
    let steps = (test.duration_s * 240.0) as usize;
    let mut sim = LiveSim::new(scene, test).unwrap();
    let mut deepest = [f32::NEG_INFINITY; N];
    for step in 1..=steps {
        sim.step(1.0 / 240.0);
        // About four times per tooth, at a different phase of every tooth.
        if step % 25 == 0 {
            let poses: Vec<RPose> = sim.part_poses().iter().map(pose_mm).collect();
            for (depth, (a, b)) in deepest.iter_mut().zip(pairs) {
                let distance = signed_distance(&solids[a], &poses[a], &solids[b], &poses[b]);
                *depth = depth.max(-distance);
            }
        }
    }
    (sim, deepest)
}

/// Net turn about Z, which unlike the total does not grow with chatter.
fn net_turn_deg(sim: &LiveSim, part: usize) -> f32 {
    let [_, _, z, w] = sim.part_poses()[part].rotation;
    2.0 * z.atan2(w).to_degrees()
}

#[test]
fn rack_advances_against_a_working_load() {
    for force_n in [1.0, 10.0, 20.0] {
        let test = loaded_test(force_n);
        let (sim, [teeth]) = run(&rack_drive(), test, [(0, 1)]);
        let turn = net_turn_deg(&sim, 0);
        let travel = sim.part_poses()[1].position[0];
        assert!((turn - 85.9).abs() < 1.0, "{force_n} N: {turn}");
        // One skipped tooth would cost 6.3 mm.
        assert!((travel - 24.0).abs() < 0.4, "{force_n} N: {travel}");
        assert!(teeth < 0.2, "{force_n} N: {teeth}");
    }
}

#[test]
fn rack_stalls_when_the_load_exceeds_its_motor() {
    let force_n = 1.3 * MOTOR_TORQUE_NM / (RADIUS_MM * SCALE);
    let (sim, _) = run(&rack_drive(), loaded_test(force_n), []);
    let travel = sim.part_poses()[1].position[0];
    assert!(travel < 5.0, "{travel}");
}

#[test]
fn vise_clamps_a_fixed_block_without_sinking_in() {
    for force_n in [0.0, 10.0] {
        let test = loaded_test(force_n);
        let (mut sim, [teeth, block]) = run(&vise(APPROACH_MM), test, [(0, 1), (1, 2)]);
        let position = |sim: &LiveSim| sim.part_poses()[1].position[0];
        let clamped = position(&sim);
        assert!((clamped - APPROACH_MM).abs() < 0.1, "{clamped}");
        assert!(teeth < 0.2, "{teeth}");
        assert!((0.0..0.1).contains(&block), "{block}");
        for _ in 0..120 {
            sim.step(1.0 / 240.0);
        }
        assert!((position(&sim) - clamped).abs() < 0.02, "{clamped}");
    }
}

#[test]
fn vise_clamps_a_loose_block_against_its_jaw() {
    let mut scene = vise(APPROACH_MM);
    scene.parts[2].fixed = false;
    let front = RACK_END_MM + APPROACH_MM + 20.5;
    let corners = ([front, -30.0, 0.0], [front + 10.0, -10.0, 20.0]);
    let mut jaw = part("jaw", box_mesh(corners.0, corners.1));
    jaw.fixed = true;
    scene.parts.push(jaw);
    let pairs = [(0, 1), (1, 2), (2, 3)];
    let (sim, [teeth, front, back]) = run(&scene, full_contact_test(), pairs);
    let travel = sim.part_poses()[1].position[0];
    assert!((travel - APPROACH_MM - 0.5).abs() < 0.15, "{travel}");
    assert!(teeth < 0.2, "{teeth}");
    assert!(front.max(back) < 0.1, "{front} {back}");
}

#[test]
fn gears_turn_against_a_brake() {
    let braked = |brake_nm: f32| {
        let mut scene = gear_pair(0.1);
        scene.joints[0].motor_velocity = Some(1.0);
        scene.joints[0].motor_max_force = Some(MOTOR_TORQUE_NM);
        scene.joints[1].motor_velocity = Some(0.0);
        scene.joints[1].motor_max_force = Some(brake_nm);
        scene
    };
    for brake_nm in [0.15, 0.5] {
        let (sim, [teeth]) = run(&braked(brake_nm), full_contact_test(), [(0, 1)]);
        let (drive, driven) = (net_turn_deg(&sim, 0), net_turn_deg(&sim, 1));
        assert!((drive - 85.9).abs() < 1.0, "{brake_nm} N·m: {drive}");
        // One skipped tooth would cost 15°.
        assert!((driven + 57.3).abs() < 1.0, "{brake_nm} N·m: {driven}");
        assert!(teeth < 0.2, "{brake_nm} N·m: {teeth}");
    }
    // The 16:24 pair multiplies the torque of the motor by 1.5.
    let overload_nm = 1.3 * 1.5 * MOTOR_TORQUE_NM;
    let (sim, []) = run(&braked(overload_nm), full_contact_test(), []);
    let driven = net_turn_deg(&sim, 1);
    assert!(driven.abs() < 5.0, "{driven}");
}
