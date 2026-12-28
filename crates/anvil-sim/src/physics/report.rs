//! Evaluates declarative motion expectations and formats human-readable simulation summaries.

use super::interference::{ClearanceMonitor, Closest};
use super::motion::MotorTracker;
use super::{LiveSim, Plan};
use crate::convert::SCALE;
use crate::measure::{TOUCHING_MM, is_tight};
use anvil_core::{
    ContactMode, ForceSweepEntry, JointDef, JointKind, MotionExpectation, PartMotionSummary,
    SimResult, SimStatus,
};
use std::collections::HashSet;

/// Turn and travel below which a part is considered to have stayed where it was.
const STILL_DEG: f32 = 0.5;
const STILL_MM: f32 = 0.1;

/// Describes every pair of parts that jammed.
pub(super) fn jam_failures(monitor: &ClearanceMonitor) -> Vec<String> {
    let names = &monitor.names;
    let jams = monitor.jams.iter();
    jams.map(|(&(a, b), jam)| {
        format!(
            "interference jam between '{}' and '{}' ({:.2} mm overlap at {:.2} s)",
            names[a], names[b], jam.depth_mm, jam.time_s
        )
    })
    .collect()
}

/// Describes every limit that a part's motion missed.
pub(super) fn expectation_failures(
    expectations: &[MotionExpectation],
    parts: &[PartMotionSummary],
) -> Vec<String> {
    /// Far below what matters to a mechanism, and what the two printed decimals can show.
    const TOLERANCE: f32 = 0.01;
    let mut failures = Vec::new();
    for expected in expectations {
        let Some(part) = parts.iter().find(|p| p.name == expected.part) else {
            continue;
        };
        let (travel, turn) = (part.max_displacement_mm, part.total_rotation_deg);
        let tilt = part.max_tilt_deg;
        for (verb, actual, unit, min, max) in [
            (
                "moved",
                travel,
                " mm",
                expected.min_travel_mm,
                expected.max_travel_mm,
            ),
            (
                "turned",
                turn,
                "°",
                expected.min_rotation_deg,
                expected.max_rotation_deg,
            ),
            ("tilted", tilt, "°", None, expected.max_tilt_deg),
        ] {
            let mut fail = |bound: &str, limit: f32| {
                failures.push(format!(
                    "'{}' {verb} {actual:.2}{unit}, expected {bound} {limit:.2}{unit}",
                    part.name
                ));
            };
            if let Some(min) = min.filter(|min| actual < min - TOLERANCE) {
                fail("at least", min);
            }
            if let Some(max) = max.filter(|max| actual > max + TOLERANCE) {
                fail("at most", max);
            }
        }
    }
    failures
}

/// Describes every motor that is switched on but has no strength or hardly moved its joint.
pub(super) fn motor_warnings(sim: &LiveSim) -> Vec<String> {
    let time_s = sim.time_s();
    let motors = sim.motors.iter();
    motors
        .filter_map(|motor| motor_warning(&sim.plan.joints[motor.joint], motor, time_s))
        .collect()
}

fn motor_warning(joint: &JointDef, motor: &MotorTracker, time_s: f32) -> Option<String> {
    let velocity = joint.motor_velocity.filter(|v| v.abs() > 1.0e-4)?;
    let commanded = velocity.abs() * time_s;
    // A motor that is meant to creep has moved enough after half of its way.
    let is_still = if joint.kind == JointKind::Revolute {
        motor.farthest.to_degrees() < STILL_DEG.min(0.5 * commanded.to_degrees())
    } else {
        motor.farthest / SCALE < STILL_MM.min(0.5 * commanded)
    };
    let name = format!("motor on joint '{}' ('{}')", joint.name, joint.child);
    let powerless = joint.motor_max_force == Some(0.0);
    match (is_still, powerless) {
        (true, true) => Some(format!(
            "{name} produced almost no motion: its motor_max_force is 0"
        )),
        (true, false) => Some(format!(
            "{name} produced almost no motion (stalled or blocked)"
        )),
        (false, true) => Some(format!(
            "{name} cannot drive anything: its motor_max_force is 0"
        )),
        (false, false) => None,
    }
}

/// One line that tells how the test went. The events of `result` are not needed for it.
pub(super) fn summarize(plan: &Plan, result: &SimResult, monitor: &ClearanceMonitor) -> String {
    let test = &plan.test;
    let mode = match test.contact_mode {
        ContactMode::Hybrid => "hybrid",
        ContactMode::KinematicCoupled => "kinematic_coupled",
        ContactMode::FullContact => "full_contact",
    };
    let mut lines = vec![format!(
        "{} '{}' ({:.2} s, {mode})",
        result.status.label(),
        test.name,
        test.duration_s
    )];
    lines.extend(result.failures.iter().cloned());
    lines.extend(describe_motion(plan, &result.part_summaries));
    lines.extend(describe_mechanism(plan, &result.part_summaries));
    if result.diverged {
        // The failures of a diverged run name the divergence alone.
        lines.extend(jam_failures(monitor));
    }
    lines.extend(describe_clearances(test.min_clearance_mm, monitor));
    lines.extend(describe_sweep(&result.force_sweep));
    lines.extend(result.warnings.iter().map(|w| format!("warning: {w}")));
    lines.join("; ")
}

/// The largest tilt and displacement among the parts that can move, if there are any.
fn describe_motion(plan: &Plan, parts: &[PartMotionSummary]) -> Option<String> {
    let largest = |value: fn(&PartMotionSummary) -> f32| {
        movable(plan, parts).max_by(|a, b| value(a).total_cmp(&value(b)))
    };
    let tilted = largest(|p| p.max_tilt_deg)?;
    let moved = largest(|p| p.max_displacement_mm)?;
    Some(format!(
        "largest tilt {:.1}° ({}), largest displacement {:.1} mm ({})",
        tilted.max_tilt_deg, tilted.name, moved.max_displacement_mm, moved.name
    ))
}

/// The parts that are not fixed in place.
pub(super) fn movable<'a>(
    plan: &'a Plan,
    parts: &'a [PartMotionSummary],
) -> impl Iterator<Item = &'a PartMotionSummary> {
    std::iter::zip(&plan.parts, parts)
        .filter(|(part, _)| !part.fixed)
        .map(|(_, summary)| summary)
}

/// Forces grouped by outcome, or the range of motion when nothing was asserted about it.
fn describe_sweep(sweep: &[ForceSweepEntry]) -> Option<String> {
    if sweep.is_empty() {
        return None;
    }
    if sweep.iter().all(|e| e.status == SimStatus::Completed) {
        let range = |value: fn(&ForceSweepEntry) -> f32| {
            let values = sweep.iter().map(value);
            values.fold((f32::INFINITY, f32::NEG_INFINITY), |(low, high), v| {
                (low.min(v), high.max(v))
            })
        };
        let (weakest, strongest) = range(|e| e.force_n);
        let (least_tilt, most_tilt) = range(|e| e.max_tilt_deg);
        let (least_travel, most_travel) = range(|e| e.max_displacement_mm);
        return Some(format!(
            "force sweep: {weakest} to {strongest} N gave tilts of {least_tilt:.1} to \
             {most_tilt:.1}° and displacements of {least_travel:.1} to {most_travel:.1} mm"
        ));
    }
    let outcomes = [
        (SimStatus::Passed, "passed"),
        (SimStatus::Completed, "completed"),
        (SimStatus::Failed, "failed"),
    ];
    let groups = outcomes.iter().filter_map(|&(status, verb)| {
        let forces: Vec<String> = sweep
            .iter()
            .filter(|e| e.status == status)
            .map(|e| e.force_n.to_string())
            .collect();
        (!forces.is_empty()).then(|| format!("{verb} at {} N", forces.join(", ")))
    });
    Some(format!(
        "force sweep: {}",
        groups.collect::<Vec<_>>().join("; ")
    ))
}

/// How far the parts moved that are guided by joints, one for every rigid group.
fn describe_mechanism(plan: &Plan, parts: &[PartMotionSummary]) -> Option<String> {
    const MAX_LISTED: usize = 8;
    let topology = &plan.topology;
    let mut groups = HashSet::from([topology.world_group]);
    let mut motions: Vec<String> = parts
        .iter()
        .enumerate()
        .filter(|&(i, _)| {
            topology.jointed[i]
                && !plan.parts[i].is_free_standing
                && groups.insert(topology.group_of[i])
        })
        .map(|(_, p)| {
            if p.total_rotation_deg >= STILL_DEG {
                format!("{} turned {:.1}°", p.name, p.total_rotation_deg)
            } else if p.max_displacement_mm >= STILL_MM {
                format!("{} moved {:.1} mm", p.name, p.max_displacement_mm)
            } else {
                format!("{} stayed in place", p.name)
            }
        })
        .collect();
    if motions.len() > MAX_LISTED {
        let more = motions.len() - MAX_LISTED;
        motions.truncate(MAX_LISTED);
        motions.push(format!("and {more} more"));
    }
    (!motions.is_empty()).then(|| motions.join(", "))
}

fn describe_clearances(min_clearance_mm: f32, monitor: &ClearanceMonitor) -> Vec<String> {
    let between = |c: &Closest| format!("{} and {}", monitor.names[c.a], monitor.names[c.b]);
    let mut lines = Vec::new();
    if let Some(teeth) = &monitor.closest_teeth {
        lines.push(if teeth.distance < -TOUCHING_MM {
            let depth = -teeth.distance;
            format!(
                "deepest tooth overlap {depth:.3} mm between {}",
                between(teeth)
            )
        } else {
            format!("no tooth overlap observed in {} samples", monitor.sample_count)
        });
    }
    if let Some(closest) = &monitor.closest {
        let verdict = if is_tight(closest.distance, min_clearance_mm) {
            format!(", below the {min_clearance_mm:.2} mm target")
        } else {
            String::new()
        };
        lines.push(format!(
            "smallest clearance {:.2} mm between {}{verdict}",
            closest.distance,
            between(closest)
        ));
    }
    lines
}
