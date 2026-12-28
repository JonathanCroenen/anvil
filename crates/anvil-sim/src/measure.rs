//! Static clearance measurement between parts at their initial poses.

use crate::convert::pose_mm;
use crate::geometry::{DisjointSets, Solid, separation};
use anvil_core::{Assembly, ClearancePair, JointKind, Part, SimTestDef};
use anyhow::{Context, Result, bail};
use rapier3d::math::Vector;
use std::collections::HashMap;

/// Overlap below this depth is treated as surfaces touching.
pub(crate) const TOUCHING_MM: f32 = 1.0e-3;
/// Shortfall that single-precision geometry may cause in a gap designed to be just wide enough.
const GAP_TOLERANCE_MM: f32 = 1.0e-3;

/// Whether a signed distance falls short of the target clearance.
pub(crate) fn is_tight(distance_mm: f32, min_clearance_mm: f32) -> bool {
    distance_mm < min_clearance_mm - GAP_TOLERANCE_MM
}

/// Topological relationship classifier between part pairs in an assembly.
///
/// Precedence: `"fixed"` (transitively welded by `Fixed` joints) > `"coupled"` (directly linked
/// by `Gear` or `RackAndPinion`) > `"jointed"` (directly linked by `Revolute`, `Prismatic`, or
/// `Spherical`) > `"unrelated"`.
pub(crate) struct PairRelations {
    indices: HashMap<String, usize>,
    welded: DisjointSets,
    direct: HashMap<(usize, usize), &'static str>,
}

impl PairRelations {
    pub(crate) fn new(assembly: &Assembly) -> Self {
        let indices: HashMap<String, usize> = assembly
            .parts
            .iter()
            .enumerate()
            .map(|(i, p)| (p.name.clone(), i))
            .collect();
        let mut welded = DisjointSets::new(assembly.parts.len());
        let mut direct: HashMap<(usize, usize), &'static str> = HashMap::new();
        for joint in &assembly.joints {
            let (Some(&a), Some(&b)) = (indices.get(&joint.parent), indices.get(&joint.child))
            else {
                continue;
            };
            let key = (a.min(b), a.max(b));
            match joint.kind {
                JointKind::Fixed => {
                    welded.union(a, b);
                }
                JointKind::Gear | JointKind::RackAndPinion => {
                    direct.insert(key, "coupled");
                }
                JointKind::Revolute | JointKind::Prismatic | JointKind::Spherical => {
                    direct.entry(key).or_insert("jointed");
                }
            }
        }
        Self {
            indices,
            welded,
            direct,
        }
    }

    pub(crate) fn classify(&mut self, a: &str, b: &str) -> &'static str {
        let (Some(&ia), Some(&ib)) = (self.indices.get(a), self.indices.get(b)) else {
            return "unrelated";
        };
        if self.welded.find(ia) == self.welded.find(ib) {
            return "fixed";
        }
        self.direct
            .get(&(ia.min(ib), ia.max(ib)))
            .copied()
            .unwrap_or("unrelated")
    }
}

/// Signed distance between every pair of parts.
///
/// Distances are exact mesh-to-mesh gaps in mm; overlapping parts report minus the depth to which
/// one reaches into the other. `status` is `"intersecting"`, `"tight"` (closer than
/// `min_clearance_mm`, including touching) or `"ok"`. A gap within a micrometer of
/// `min_clearance_mm` counts as wide enough. Parts without geometry are skipped.
///
/// The closest points are where that distance was measured, one on the surface of each part. Where
/// parts overlap, they are the deepest point of one inside the other and the nearest point of the
/// surface it went through; where they only touch, they are the same.
pub fn check_clearances(assembly: &Assembly, min_clearance_mm: f32) -> Vec<ClearancePair> {
    clearances_between(assembly, assembly.parts.iter(), min_clearance_mm)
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
    let mut relations = PairRelations::new(assembly);
    let relation = relations.classify(part_a, part_b);
    Ok(measure(&a, &b, SimTestDef::default().min_clearance_mm, relation))
}

pub(crate) fn clearances_between<'a>(
    assembly: &Assembly,
    parts: impl Iterator<Item = &'a Part>,
    min_clearance_mm: f32,
) -> Vec<ClearancePair> {
    let solids: Vec<(&Part, Solid)> = parts
        .filter_map(|part| Some((part, Solid::new(&part.mesh)?)))
        .collect();
    let mut relations = PairRelations::new(assembly);
    let mut pairs = Vec::new();
    for (i, a) in solids.iter().enumerate() {
        for b in &solids[i + 1..] {
            let relation = relations.classify(&a.0.name, &b.0.name);
            pairs.push(measure(a, b, min_clearance_mm, relation));
        }
    }
    pairs
}

fn finite(point: Vector) -> Option<[f32; 3]> {
    point.is_finite().then(|| point.to_array())
}

fn measure(
    a: &(&Part, Solid),
    b: &(&Part, Solid),
    min_clearance_mm: f32,
    relation: &'static str,
) -> ClearancePair {
    let separation = separation(
        &a.1,
        &pose_mm(&a.0.initial_pose),
        &b.1,
        &pose_mm(&b.0.initial_pose),
    );
    let distance = separation.distance;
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
        relation: Some(relation.into()),
        closest_point_a_mm: finite(separation.on_a),
        closest_point_b_mm: finite(separation.on_b),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{assembly, box_mesh, gear, part, part_at};
    use anvil_core::Pose;
    use rapier3d::parry::query::PointQuery;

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

    #[test]
    fn clearances_and_measurements_tag_pair_relations_by_precedence() {
        use crate::test_meshes::joint;
        let scene = assembly(
            vec![
                cube("a", 0.0),
                cube("b", 12.0),
                cube("c", 24.0),
                cube("d", 36.0),
                cube("e", 48.0),
            ],
            vec![
                joint("w1", JointKind::Fixed, "a", "b"),
                joint("w2", JointKind::Fixed, "b", "c"),
                joint("g", JointKind::Gear, "c", "d"),
                joint("h", JointKind::Revolute, "d", "e"),
            ],
        );
        let pairs = check_clearances(&scene, 0.2);
        let rel = |x: &str, y: &str| {
            pairs
                .iter()
                .find(|p| p.part_a == x && p.part_b == y)
                .and_then(|p| p.relation.as_deref())
        };
        assert_eq!(rel("a", "b"), Some("fixed"));
        assert_eq!(rel("a", "c"), Some("fixed")); // transitive fixed weld
        assert_eq!(rel("c", "d"), Some("coupled"));
        assert_eq!(rel("d", "e"), Some("jointed"));
        assert_eq!(rel("a", "e"), Some("unrelated"));
        assert_eq!(
            measure_between_parts(&scene, "c", "d")
                .unwrap()
                .relation
                .as_deref(),
            Some("coupled")
        );
    }

    /// The closest points of two parts after checking that they are on their surfaces, at the
    /// reported distance from each other.
    fn witnesses(scene: &Assembly, a: &str, b: &str) -> ([f32; 3], [f32; 3]) {
        let pair = measure_between_parts(scene, a, b).unwrap();
        let points = [pair.closest_point_a_mm, pair.closest_point_b_mm].map(Option::unwrap);
        for (name, point) in [a, b].into_iter().zip(points) {
            let part = scene.part_by_name(name).unwrap();
            let solid = Solid::new(&part.mesh).unwrap();
            let local = pose_mm(&part.initial_pose).inverse_transform_point(Vector::from(point));
            let off = solid.mesh.distance_to_local_point(local, false);
            assert!(off < 1e-3, "{point:?} is {off} mm off the surface of {name}");
        }
        let apart = (Vector::from(points[0]) - Vector::from(points[1])).length();
        assert!(
            (apart - pair.signed_distance_mm.abs()).abs() < 1e-3,
            "{pair:?}"
        );
        (points[0], points[1])
    }

    #[test]
    fn closest_points_span_the_gap_in_world_space() {
        let mut turned = cube("b", 0.0);
        turned.initial_pose = Pose::from_pos_euler_deg([20.0, -2.0, 0.0], [0.0, 0.0, 45.0]);
        let mut raised = cube("a", 0.0);
        raised.initial_pose.position = [0.0, 0.0, 3.0];
        let scene = assembly(vec![raised, turned], vec![]);
        let (on_a, on_b) = witnesses(&scene, "a", "b");
        // The left corner of the turned cube faces the right side of the other one.
        let y = -2.0 + 50.0_f32.sqrt();
        assert!((on_a[0] - 10.0).abs() < 1e-3 && (on_a[1] - y).abs() < 1e-3);
        assert!((on_b[0] - (20.0 - 50.0_f32.sqrt())).abs() < 1e-3 && (on_b[1] - y).abs() < 1e-3);
        assert!((3.0..=10.0).contains(&on_a[2]), "{on_a:?}");

        let (swapped_b, swapped_a) = witnesses(&scene, "b", "a");
        assert!((swapped_a[0] - on_a[0]).abs() < 1e-3 && (swapped_b[0] - on_b[0]).abs() < 1e-3);
    }

    #[test]
    fn closest_points_between_skew_edges_are_on_the_edges() {
        let mut upper = part("b", box_mesh([-20.0, -1.0, -1.0], [20.0, 1.0, 1.0]));
        upper.initial_pose = Pose::from_pos_euler_deg([0.0, 0.0, 10.0], [45.0, 0.0, 0.0]);
        let mut lower = part("a", box_mesh([-1.0, -20.0, -1.0], [1.0, 20.0, 1.0]));
        lower.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [0.0, 45.0, 0.0]);
        let scene = assembly(vec![lower, upper], vec![]);
        let (on_a, on_b) = witnesses(&scene, "a", "b");
        let r = 2.0_f32.sqrt();
        for (point, expected) in [(on_a, [0.0, 0.0, r]), (on_b, [0.0, 0.0, 10.0 - r])] {
            let off = (Vector::from(point) - Vector::from(expected)).length();
            assert!(off < 1e-3, "{point:?} instead of {expected:?}");
        }
    }

    #[test]
    fn closest_points_locate_contact_and_overlap() {
        let scene = assembly(vec![cube("a", 0.0), cube("b", 10.0)], vec![]);
        let (on_a, on_b) = witnesses(&scene, "a", "b");
        assert!((on_a[0] - 10.0).abs() < 1e-3 && (on_b[0] - 10.0).abs() < 1e-3);

        // Neither bar has a corner inside the other.
        let bar = |name: &str, half: [f32; 3], z: f32| {
            part_at(name, box_mesh(half.map(|h| -h), half), [100.0, 50.0, z])
        };
        let scene = assembly(
            vec![
                bar("a", [20.0, 2.0, 2.0], 0.0),
                bar("b", [2.0, 20.0, 2.0], 3.0),
            ],
            vec![],
        );
        for (first, second) in [("a", "b"), ("b", "a")] {
            let (one, other) = witnesses(&scene, first, second);
            for point in [one, other] {
                assert!((point[0] - 100.0).abs() < 2.01, "{point:?}");
                assert!((point[1] - 50.0).abs() < 2.01, "{point:?}");
                assert!((0.99..=2.01).contains(&point[2]), "{point:?}");
            }
        }

        // A part swallowed whole.
        let scene = assembly(
            vec![
                part("a", box_mesh([-10.0; 3], [10.0; 3])),
                part("b", box_mesh([4.0, -1.0, -1.0], [6.0, 1.0, 1.0])),
            ],
            vec![],
        );
        let (on_a, on_b) = witnesses(&scene, "a", "b");
        assert!((on_a[0] - 10.0).abs() < 1e-3 && (on_b[0] - 4.0).abs() < 1e-3);
    }
}
