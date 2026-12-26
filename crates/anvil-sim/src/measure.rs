//! Static clearance measurement between parts at their initial poses.

use crate::convert::pose_mm;
use crate::geometry::{Solid, signed_distance};
use anvil_core::{Assembly, ClearancePair, Part, SimTestDef};
use anyhow::{Context, Result, bail};

/// Overlap below this depth is treated as surfaces touching.
pub(crate) const TOUCHING_MM: f32 = 1.0e-3;
/// Shortfall that single-precision geometry may cause in a gap designed to be just wide enough.
const GAP_TOLERANCE_MM: f32 = 1.0e-3;

/// Whether a signed distance falls short of the target clearance.
pub(crate) fn is_tight(distance_mm: f32, min_clearance_mm: f32) -> bool {
    distance_mm < min_clearance_mm - GAP_TOLERANCE_MM
}

/// Signed distance between every pair of parts.
///
/// Distances are exact mesh-to-mesh gaps in mm; overlapping parts report minus the depth to which
/// one reaches into the other. `status` is `"intersecting"`, `"tight"` (closer than
/// `min_clearance_mm`, including touching) or `"ok"`. A gap within a micrometer of
/// `min_clearance_mm` counts as wide enough. Parts without geometry are skipped.
pub fn check_clearances(assembly: &Assembly, min_clearance_mm: f32) -> Vec<ClearancePair> {
    clearances_between(assembly.parts.iter(), min_clearance_mm)
}

/// Signed distance between two named parts, classified against the default test clearance.
pub fn measure_between_parts(
    assembly: &Assembly,
    part_a: &str,
    part_b: &str,
) -> Result<ClearancePair> {
    if part_a == part_b {
        bail!("cannot measure the distance from '{part_a}' to itself");
    }
    let find = |name: &str| -> Result<(&Part, Solid)> {
        let part = assembly.part_by_name(name).with_context(|| {
            let known: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
            format!("unknown part '{name}' (parts: {known:?})")
        })?;
        let solid =
            Solid::new(&part.mesh).with_context(|| format!("part '{name}' has no geometry"))?;
        Ok((part, solid))
    };
    let (a, b) = (find(part_a)?, find(part_b)?);
    Ok(measure(&a, &b, SimTestDef::default().min_clearance_mm))
}

pub(crate) fn clearances_between<'a>(
    parts: impl Iterator<Item = &'a Part>,
    min_clearance_mm: f32,
) -> Vec<ClearancePair> {
    let solids: Vec<(&Part, Solid)> = parts
        .filter_map(|part| Some((part, Solid::new(&part.mesh)?)))
        .collect();
    let mut pairs = Vec::new();
    for (i, a) in solids.iter().enumerate() {
        for b in &solids[i + 1..] {
            pairs.push(measure(a, b, min_clearance_mm));
        }
    }
    pairs
}

fn measure(a: &(&Part, Solid), b: &(&Part, Solid), min_clearance_mm: f32) -> ClearancePair {
    let distance = signed_distance(
        &a.1,
        &pose_mm(&a.0.initial_pose),
        &b.1,
        &pose_mm(&b.0.initial_pose),
    );
    let status = if distance < -TOUCHING_MM {
        "intersecting"
    } else if is_tight(distance, min_clearance_mm) {
        "tight"
    } else {
        "ok"
    };
    ClearancePair {
        part_a: a.0.name.clone(),
        part_b: b.0.name.clone(),
        signed_distance_mm: distance,
        status: status.into(),
        closest_point_a_mm: None,
        closest_point_b_mm: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{assembly, box_mesh, gear, part, part_at};
    use anvil_core::Pose;

    fn cube(name: &str, x: f32) -> Part {
        part_at(name, box_mesh([0.0; 3], [10.0; 3]), [x, 0.0, 0.0])
    }

    #[test]
    fn distinguishes_overlap_tight_gap_and_safe_gap() {
        let scene = assembly(
            vec![
                cube("base", 0.0),
                cube("overlap", -9.0),
                cube("tight", 10.1),
                cube("safe", 22.1),
            ],
            vec![],
        );
        let pairs = check_clearances(&scene, 0.2);
        assert_eq!(pairs.len(), 6);
        for (a, b, distance, status) in [
            ("base", "overlap", -1.0, "intersecting"),
            ("base", "tight", 0.1, "tight"),
            ("tight", "safe", 2.0, "ok"),
        ] {
            let pair = pairs
                .iter()
                .find(|p| p.part_a == a && p.part_b == b)
                .unwrap();
            assert!(
                (pair.signed_distance_mm - distance).abs() < 2e-3,
                "{pair:?}"
            );
            assert_eq!(pair.status, status, "{pair:?}");
        }
    }

    #[test]
    fn touching_parts_are_tight_not_intersecting() {
        let scene = assembly(vec![cube("a", 0.0), cube("b", 10.0)], vec![]);
        let pair = measure_between_parts(&scene, "a", "b").unwrap();
        assert!(pair.signed_distance_mm.abs() < 1e-3, "{pair:?}");
        assert_eq!(pair.status, "tight");
    }

    #[test]
    fn gap_at_the_target_is_ok_despite_rounding() {
        for (gap, status) in [
            (0.2 - 5.0e-5, "ok"),
            (0.2, "ok"),
            (0.198, "tight"),
            (0.0, "tight"),
        ] {
            let scene = assembly(vec![cube("a", 0.0), cube("b", 10.0 + gap)], vec![]);
            let [pair] = &check_clearances(&scene, 0.2)[..] else {
                panic!("two parts form one pair");
            };
            assert!((pair.signed_distance_mm - gap).abs() < 2e-5, "{pair:?}");
            assert_eq!(pair.status, status, "{pair:?}");
            let measured = measure_between_parts(&scene, "a", "b").unwrap();
            assert_eq!(measured.status, status, "{measured:?}");
        }
    }

    #[test]
    fn rotation_of_the_initial_pose_is_respected() {
        let mut turned = cube("b", 0.0);
        turned.initial_pose = Pose::from_pos_euler_deg([20.0, -2.0, 0.0], [0.0, 0.0, 45.0]);
        let scene = assembly(vec![cube("a", 0.0), turned], vec![]);
        let pair = measure_between_parts(&scene, "a", "b").unwrap();
        // The nearest corner of the turned cube sits half a diagonal left of its center.
        let expected = 20.0 - 50.0_f32.sqrt() - 10.0;
        assert!(
            (pair.signed_distance_mm - expected).abs() < 1e-3,
            "{pair:?}"
        );
    }

    #[test]
    fn meshing_gears_report_their_backlash() {
        let mut driven = gear("b", 24, 2.0, 8.0, 180.0 / 24.0 + 180.0, 0.2);
        driven.initial_pose.position = [40.0, 0.0, 0.0];
        let scene = assembly(vec![gear("a", 16, 2.0, 8.0, 0.0, 0.2), driven], vec![]);
        let pair = measure_between_parts(&scene, "a", "b").unwrap();
        assert!((0.05..0.4).contains(&pair.signed_distance_mm), "{pair:?}");
    }

    #[test]
    fn unknown_or_identical_parts_are_errors() {
        let scene = assembly(vec![part("a", box_mesh([0.0; 3], [1.0; 3]))], vec![]);
        let error = measure_between_parts(&scene, "a", "nope").unwrap_err();
        assert!(error.to_string().contains("nope"), "{error}");
        assert!(measure_between_parts(&scene, "a", "a").is_err());
    }
}
