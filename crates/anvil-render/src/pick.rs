//! Ray casting against the assembly for measuring and annotating.

use crate::camera::{RenderOptions, SectionPlane};
use crate::frame::part_transforms;
use crate::geometry::triangles;
use anvil_core::{Aabb3, Assembly, Part, Pose};
use glam::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A point on the surface of a part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PickHit {
    pub part_name: String,
    /// World position in mm, as drawn (including pose overrides and explosion).
    pub point_mm: [f32; 3],
    /// Outward unit normal of the face, or of the cut for a hit on a section surface.
    pub normal: [f32; 3],
    /// Distance from the ray origin in mm.
    pub distance: f32,
}

/// Nearest surface hit by a world-space ray, over all parts.
///
/// `ray_dir` does not have to be normalized. [`OrbitCamera::ray_from_ndc`] and [`pointer_ray`]
/// produce suitable rays.
///
/// [`OrbitCamera::ray_from_ndc`]: crate::OrbitCamera::ray_from_ndc
/// [`pointer_ray`]: crate::pointer_ray
pub fn pick_surface(
    assembly: &Assembly,
    poses: Option<&BTreeMap<String, Pose>>,
    explode_factor: f32,
    ray_origin: Vec3,
    ray_dir: Vec3,
) -> Option<PickHit> {
    let transforms = part_transforms(assembly, poses, explode_factor);
    cast(assembly, &transforms, |_| true, None, ray_origin, ray_dir)
}

/// Like [`pick_surface`], limited to what `opts` makes visible: hidden payloads are skipped, and
/// a section plane removes surfaces and adds the cut itself.
pub fn pick_visible_surface(
    assembly: &Assembly,
    opts: &RenderOptions,
    ray_origin: Vec3,
    ray_dir: Vec3,
) -> Option<PickHit> {
    let transforms = part_transforms(assembly, opts.pose_overrides.as_ref(), opts.explode_factor);
    cast(
        assembly,
        &transforms,
        |part| opts.show_payloads || !part.is_payload,
        opts.section_plane
            .as_ref()
            .and_then(SectionPlane::normalized),
        ray_origin,
        ray_dir,
    )
}

fn cast(
    assembly: &Assembly,
    transforms: &[glam::Mat4],
    visible: impl Fn(&Part) -> bool,
    section: Option<(Vec3, f32)>,
    origin: Vec3,
    dir: Vec3,
) -> Option<PickHit> {
    let dir = dir.try_normalize()?;
    let height = |p: Vec3| section.map_or(-1.0, |(axis, offset)| p.dot(axis) - offset);

    let mut best: Option<(f32, Vec3, &Part)> = None;
    for (part, transform) in assembly.parts.iter().zip(transforms) {
        if !visible(part) {
            continue;
        }
        // Poses are rigid, so distances along the ray are the same in part-local space.
        let to_local = transform.inverse();
        let local_origin = to_local.transform_point3(origin);
        let local_dir = to_local.transform_vector3(dir);
        let limit = best.map_or(f32::INFINITY, |(t, ..)| t);
        if !hits_bounds(&part.mesh.bounds(), local_origin, local_dir, limit) {
            continue;
        }
        for tri in triangles(&part.mesh) {
            let Some(t) = ray_triangle(local_origin, local_dir, &tri) else {
                continue;
            };
            if best.is_none_or(|(nearest, ..)| t < nearest) && height(origin + dir * t) <= 0.0 {
                let normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
                best = Some((t, transform.transform_vector3(normal).normalize(), part));
            }
        }
    }

    let (mut distance, mut normal, part) = best?;
    // Arriving at the inside of a face through the plane means that the cut surface is in front.
    if let Some((axis, _)) = section
        && normal.dot(dir) > 0.0
        && height(origin) > 0.0
        && dir.dot(axis) < 0.0
    {
        distance = height(origin) / -dir.dot(axis);
        normal = axis;
    }
    Some(PickHit {
        part_name: part.name.clone(),
        point_mm: (origin + dir * distance).to_array(),
        normal: normal.to_array(),
        distance,
    })
}

/// Slab test against `bounds`, for a ray no longer than `limit`.
fn hits_bounds(bounds: &Aabb3, origin: Vec3, dir: Vec3, limit: f32) -> bool {
    if !bounds.is_valid() {
        return false;
    }
    let (mut near, mut far) = (0.0_f32, limit);
    for axis in 0..3 {
        // Slack for rays that graze a face of the box.
        let slack = 1e-4 * (1.0 + bounds.max[axis].abs().max(bounds.min[axis].abs()));
        let (min, max) = (bounds.min[axis] - slack, bounds.max[axis] + slack);
        if dir[axis].abs() < 1e-9 {
            if origin[axis] < min || origin[axis] > max {
                return false;
            }
            continue;
        }
        let a = (min - origin[axis]) / dir[axis];
        let b = (max - origin[axis]) / dir[axis];
        near = near.max(a.min(b));
        far = far.min(a.max(b));
    }
    near <= far
}

/// Two-sided Möller–Trumbore intersection. Returns the distance along the ray.
fn ray_triangle(origin: Vec3, dir: Vec3, [a, b, c]: &[Vec3; 3]) -> Option<f32> {
    let (edge1, edge2) = (*b - *a, *c - *a);
    let p = dir.cross(edge2);
    let det = edge1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    // Slightly generous, so that rays through a shared edge do not slip between two triangles.
    const SLACK: f32 = 1e-6;
    let s = origin - *a;
    let u = s.dot(p) / det;
    if !(-SLACK..=1.0 + SLACK).contains(&u) {
        return None;
    }
    let q = s.cross(edge1);
    let v = dir.dot(q) / det;
    if v < -SLACK || u + v > 1.0 + SLACK {
        return None;
    }
    let t = edge2.dot(q) / det;
    (t > 1e-5).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{OrbitCamera, ViewPreset};
    use crate::geometry::test_support::*;

    fn unit_cube() -> Assembly {
        assembly(vec![part("cube", box_mesh([0.0; 3], [1.0; 3]), [1.0; 4])])
    }

    fn near(a: [f32; 3], b: [f32; 3]) -> bool {
        Vec3::from(a).distance(Vec3::from(b)) < 1e-4
    }

    #[test]
    fn hits_a_unit_cube_from_every_side() {
        let cube = unit_cube();
        let center = Vec3::splat(0.5);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            for side in [axis, -axis] {
                let hit = pick_surface(&cube, None, 0.0, center + side * 10.0, side * -3.0)
                    .expect("aimed at the center");
                assert_eq!(hit.part_name, "cube");
                assert!((hit.distance - 9.5).abs() < 1e-4, "{hit:?}");
                assert!(near(hit.point_mm, (center + side * 0.5).to_array()));
                assert!(near(hit.normal, side.to_array()));
            }
        }
        let past = pick_surface(&cube, None, 0.0, Vec3::new(1.2, 0.5, 5.0), -Vec3::Z);
        assert_eq!(past, None);
        let behind = pick_surface(&cube, None, 0.0, Vec3::new(0.5, 0.5, 5.0), Vec3::Z);
        assert_eq!(behind, None);
        assert_eq!(pick_surface(&cube, None, 0.0, center, Vec3::ZERO), None);
    }

    #[test]
    fn camera_rays_hit_where_the_point_is_drawn() {
        let cube = unit_cube();
        let camera = OrbitCamera::from_preset(&ViewPreset::Iso, &cube.parts[0].mesh.bounds(), 1.5);
        let corner_on_top = Vec3::new(0.8, 0.3, 1.0);
        let ndc = camera.view_proj(1.5).project_point3(corner_on_top);
        let (origin, dir) = camera.ray_from_ndc(ndc.x, ndc.y, 1.5);
        let hit = pick_surface(&cube, None, 0.0, origin, dir).unwrap();
        assert!(near(hit.point_mm, corner_on_top.to_array()), "{hit:?}");
        assert!(near(hit.normal, [0.0, 0.0, 1.0]));
    }

    #[test]
    fn nearest_part_wins_and_moves_with_poses_and_explosion() {
        let mut asm = unit_cube();
        asm.parts.push(part(
            "lid",
            box_mesh([0.0, 0.0, 1.0], [1.0, 1.0, 2.0]),
            [1.0; 4],
        ));
        let down = |poses: Option<&BTreeMap<String, Pose>>, explode| {
            pick_surface(&asm, poses, explode, Vec3::new(0.5, 0.5, 100.0), -Vec3::Z).unwrap()
        };
        assert_eq!(down(None, 0.0).part_name, "lid");
        assert!((down(None, 0.0).point_mm[2] - 2.0).abs() < 1e-4);
        assert!((down(None, 1.0).point_mm[2] - 2.5).abs() < 1e-4);

        let poses = BTreeMap::from([(
            "lid".to_owned(),
            Pose::from_pos_euler_deg([0.0, 50.0, 0.0], [0.0; 3]),
        )]);
        assert_eq!(down(Some(&poses), 0.0).part_name, "cube");
    }

    #[test]
    fn rotated_part_reports_a_world_normal() {
        let mut asm = unit_cube();
        asm.parts[0].initial_pose = Pose::from_pos_euler_deg([0.0; 3], [0.0, 0.0, 45.0]);
        let hit = pick_surface(&asm, None, 0.0, Vec3::new(0.2, -10.0, 0.5), Vec3::Y).unwrap();
        let expected = Vec3::new(1.0, -1.0, 0.0).normalize();
        assert!(near(hit.normal, expected.to_array()), "{hit:?}");
        assert!((hit.distance - 10.2).abs() < 1e-3);
    }

    #[test]
    fn visible_pick_respects_section_and_payloads() {
        let mut asm = unit_cube();
        let mut payload = part("load", box_mesh([0.0, 0.0, 3.0], [1.0, 1.0, 4.0]), [1.0; 4]);
        payload.is_payload = true;
        asm.parts.push(payload);
        let mut opts = RenderOptions::default();
        let down = |opts: &RenderOptions| {
            pick_visible_surface(&asm, opts, Vec3::new(0.3, 0.4, 10.0), -Vec3::Z)
        };
        assert_eq!(down(&opts).unwrap().part_name, "load");

        opts.show_payloads = false;
        assert!((down(&opts).unwrap().point_mm[2] - 1.0).abs() < 1e-4);

        opts.section_plane = Some(SectionPlane::new([0.0, 0.0, 2.0], 0.25));
        let cut = down(&opts).unwrap();
        assert!(near(cut.point_mm, [0.3, 0.4, 0.25]), "{cut:?}");
        assert!(near(cut.normal, [0.0, 0.0, 1.0]));
        assert!((cut.distance - 9.75).abs() < 1e-4);

        opts.section_plane = Some(SectionPlane::new([0.0, 0.0, 1.0], -1.0));
        assert_eq!(down(&opts), None);
    }
}
