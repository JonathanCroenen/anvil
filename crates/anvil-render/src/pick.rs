//! Ray casting against the assembly for measuring and annotating.

use crate::camera::{RenderOptions, SectionPlane};
use crate::frame::{initial_bounds, is_drawn, part_transforms, section_tolerance, visible_bounds};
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
    /// Distance from the ray origin in mm. Negative for a surface behind it, which a pick in an
    /// orthographic viewport can find.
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

/// Like [`pick_surface`], limited to what `opts` makes visible: hidden parts and payloads and parts
/// with an opacity of 0 are skipped, and a section plane removes surfaces and adds the cut itself.
/// Translucent parts are picked like solid ones.
pub fn pick_visible_surface(
    assembly: &Assembly,
    opts: &RenderOptions,
    ray_origin: Vec3,
    ray_dir: Vec3,
) -> Option<PickHit> {
    let transforms = part_transforms(assembly, opts.pose_overrides.as_ref(), opts.explode_factor);
    let cut = opts
        .section_plane
        .as_ref()
        .and_then(SectionPlane::normalized)
        .map(|(axis, offset)| Cut {
            axis,
            offset,
            tolerance: section_tolerance(&initial_bounds(assembly)),
        });
    cast(
        assembly,
        &transforms,
        |part| is_drawn(part, opts),
        cut,
        ray_origin,
        ray_dir,
    )
}

/// Like [`pick_visible_surface`], for a line of sight that also extends backward from
/// `ray_origin`, as in an orthographic view. The distance of a hit behind the origin is negative.
pub(crate) fn pick_visible_on_line(
    assembly: &Assembly,
    opts: &RenderOptions,
    ray_origin: Vec3,
    ray_dir: Vec3,
) -> Option<PickHit> {
    let dir = ray_dir.try_normalize()?;
    let bounds = visible_bounds(assembly, opts);
    if !bounds.is_valid() {
        return None;
    }
    // Starting just before everything visible also keeps the coordinates small and exact.
    let start = (Vec3::from(bounds.center()) - ray_origin).dot(dir) - 0.5 * bounds.diagonal() - 1.0;
    let mut hit = pick_visible_surface(assembly, opts, ray_origin + dir * start, dir)?;
    hit.distance += start;
    Some(hit)
}

/// A section plane, by the same rules as in `shader.wgsl`.
struct Cut {
    axis: Vec3,
    offset: f32,
    tolerance: f32,
}

impl Cut {
    /// Signed distance from the plane, positive on the removed side.
    fn height(&self, p: Vec3) -> f32 {
        p.dot(self.axis) - self.offset
    }

    /// Whether the plane removes a surface point. A face that lies in the plane belongs to the
    /// solid behind it, so it stays when the ray meets its front and goes when it meets its back.
    fn removes(&self, p: Vec3, is_back: bool) -> bool {
        let limit = if is_back {
            -self.tolerance
        } else {
            self.tolerance
        };
        self.height(p) > limit
    }

    /// Distance along a ray that enters the plane from the removed side.
    fn entry(&self, origin: Vec3, dir: Vec3) -> Option<f32> {
        let (height, approach) = (self.height(origin), -dir.dot(self.axis));
        (height > 0.0 && approach > 0.0).then(|| height / approach)
    }
}

fn cast(
    assembly: &Assembly,
    transforms: &[glam::Mat4],
    visible: impl Fn(&Part) -> bool,
    cut: Option<Cut>,
    origin: Vec3,
    dir: Vec3,
) -> Option<PickHit> {
    let dir = dir.try_normalize()?;
    let cut_entry = cut
        .as_ref()
        .and_then(|cut| Some((cut.entry(origin, dir)?, cut.axis)));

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
        let mut nearest: Option<(f32, Vec3)> = None;
        for tri in triangles(&part.mesh) {
            let Some(t) = ray_triangle(local_origin, local_dir, &tri) else {
                continue;
            };
            if nearest.is_some_and(|(nearest, _)| t >= nearest) {
                continue;
            }
            let normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
            let normal = transform.transform_vector3(normal).normalize();
            let is_back = normal.dot(dir) > 0.0;
            if cut
                .as_ref()
                .is_none_or(|cut| !cut.removes(origin + dir * t, is_back))
            {
                nearest = Some((t, normal));
            }
        }
        // Meeting a part from the inside means that the ray entered it through the cut surface.
        // This only holds for the nearest surface of a part: every solid has back faces further on.
        let hit = match (nearest, cut_entry) {
            (Some((_, normal)), Some(entry)) if normal.dot(dir) > 0.0 => Some(entry),
            _ => nearest,
        };
        // Of overlapping cut surfaces, which are equally far away, the last one is drawn on top.
        if let Some((t, normal)) = hit
            && best.is_none_or(|(nearest, ..)| t <= nearest)
        {
            best = Some((t, normal, part));
        }
    }

    let (distance, normal, part) = best?;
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

    /// Picks what an orthographic `view` of `asm`, 1.5 times as wide as high, shows where `point` is
    /// drawn.
    fn pick_ortho(
        asm: &Assembly,
        view: ViewPreset,
        section_plane: Option<SectionPlane>,
        point: [f32; 3],
    ) -> Option<PickHit> {
        let opts = RenderOptions {
            section_plane,
            orthographic: true,
            ..RenderOptions::default()
        };
        let camera = OrbitCamera::from_preset_ortho(&view, &visible_bounds(asm, &opts), 1.5, true);
        let ndc = camera.view_proj(1.5).project_point3(Vec3::from(point));
        let (origin, dir) = camera.ray_from_ndc(ndc.x, ndc.y, 1.5);
        pick_visible_surface(asm, &opts, origin, dir)
    }

    /// Two 20 mm cubes that are 60 mm apart along every axis.
    fn two_cubes() -> Assembly {
        assembly(vec![
            part("low", box_mesh([0.0; 3], [20.0; 3]), [1.0; 4]),
            part("high", box_mesh([80.0; 3], [100.0; 3]), [1.0; 4]),
        ])
    }

    #[test]
    fn orthographic_picks_are_exact_in_every_view() {
        // Points on the faces toward the viewer, near the corners of the image and off-center.
        for (view, normal, points) in [
            (
                ViewPreset::Front,
                [0.0, -1.0, 0.0],
                [("low", [3.0, 0.0, 1.0]), ("high", [99.0, 80.0, 97.0])],
            ),
            (
                ViewPreset::Right,
                [1.0, 0.0, 0.0],
                [("low", [20.0, 1.0, 13.0]), ("high", [100.0, 98.0, 81.0])],
            ),
            (
                ViewPreset::Top,
                [0.0, 0.0, 1.0],
                [("low", [1.0, 17.0, 20.0]), ("high", [82.0, 99.0, 100.0])],
            ),
        ] {
            for (name, point) in points {
                let hit = pick_ortho(&two_cubes(), view, None, point).unwrap();
                assert_eq!(hit.part_name, name, "{view:?}");
                assert!(near(hit.point_mm, point), "{view:?} {hit:?}");
                assert!(near(hit.normal, normal), "{view:?} {hit:?}");
            }
            // Between the cubes, there is only the background.
            assert_eq!(pick_ortho(&two_cubes(), view, None, [50.0; 3]), None);
        }
    }

    #[test]
    fn orthographic_picks_hit_cut_surfaces_exactly() {
        for (view, axis, offset, points) in [
            // Removes everything in front of y = 5.
            (
                ViewPreset::Front,
                [0.0, -1.0, 0.0],
                -5.0,
                [[1.0, 5.0, 2.0], [19.0, 5.0, 18.0]],
            ),
            (
                ViewPreset::Right,
                [1.0, 0.0, 0.0],
                7.5,
                [[7.5, 1.0, 19.0], [7.5, 16.0, 3.0]],
            ),
            (
                ViewPreset::Top,
                [0.0, 0.0, 1.0],
                12.0,
                [[2.0, 1.0, 12.0], [18.0, 19.0, 12.0]],
            ),
            (
                ViewPreset::Iso,
                [0.0, 0.0, 1.0],
                0.5,
                [[1.0, 19.0, 0.5], [19.0, 1.0, 0.5]],
            ),
        ] {
            let mut asm = two_cubes();
            asm.parts.truncate(1);
            for point in points {
                let plane = Some(SectionPlane::new(axis, offset));
                let hit = pick_ortho(&asm, view, plane, point).unwrap();
                assert!(near(hit.point_mm, point), "{view:?} {hit:?}");
                assert!(near(hit.normal, axis), "{view:?} {hit:?}");
            }
        }
    }

    #[test]
    fn lines_of_sight_reach_behind_their_origin() {
        let cube = assembly(vec![part("cube", box_mesh([0.0; 3], [20.0; 3]), [1.0; 4])]);
        let mut opts = RenderOptions::default();
        let down = |opts: &RenderOptions, z| {
            pick_visible_on_line(&cube, opts, Vec3::new(3.0, 4.0, z), -Vec3::Z * 2.0)
        };
        for z in [-500.0, 5.0, 19.0, 700.0] {
            let hit = down(&opts, z).unwrap();
            assert!(near(hit.point_mm, [3.0, 4.0, 20.0]), "{hit:?}");
            assert!((hit.distance - (z - 20.0)).abs() < 1e-3, "{hit:?}");
        }
        opts.section_plane = Some(SectionPlane::new([0.0, 0.0, 1.0], 10.0));
        for z in [5.0, 15.0] {
            let hit = down(&opts, z).unwrap();
            assert!(near(hit.point_mm, [3.0, 4.0, 10.0]), "{hit:?}");
        }
        let beside = pick_visible_on_line(&cube, &opts, Vec3::new(30.0, 4.0, 5.0), -Vec3::Z);
        assert_eq!(beside, None);
        let nothing = pick_visible_on_line(&Assembly::default(), &opts, Vec3::ZERO, -Vec3::Z);
        assert_eq!(nothing, None);
    }

    /// Picks straight down through a horizontal section plane at `offset`.
    fn pick_down(asm: &Assembly, offset: f32) -> PickHit {
        let opts = RenderOptions {
            section_plane: Some(SectionPlane::new([0.0, 0.0, 1.0], offset)),
            ..RenderOptions::default()
        };
        pick_visible_surface(asm, &opts, Vec3::new(3.0, 4.0, 100.0), -Vec3::Z).unwrap()
    }

    #[test]
    fn part_removed_at_its_own_boundary_is_not_picked() {
        let base = part("base", box_mesh([0.0; 3], [10.0; 3]), [1.0; 4]);
        let lid = box_mesh([0.0, 0.0, 10.0], [10.0, 10.0, 20.0]);
        let lid = part("lid", lid, [1.0; 4]);
        for parts in [vec![base.clone(), lid.clone()], vec![lid, base]] {
            let hit = pick_down(&assembly(parts), 10.0);
            assert_eq!(hit.part_name, "base");
            assert!(near(hit.point_mm, [3.0, 4.0, 10.0]), "{hit:?}");
            assert!(near(hit.normal, [0.0, 0.0, 1.0]), "{hit:?}");
        }
    }

    #[test]
    fn cut_surface_wins_over_a_part_behind_it() {
        let housing = part("housing", box_mesh([0.0; 3], [20.0; 3]), [1.0; 4]);
        // Nearer to the plane than any remaining face of the housing.
        let insert = part("insert", box_mesh([1.0; 3], [8.0; 3]), [1.0; 4]);
        for parts in [vec![housing.clone(), insert.clone()], vec![insert, housing]] {
            let hit = pick_down(&assembly(parts), 10.0);
            assert_eq!(hit.part_name, "housing");
            assert!(near(hit.point_mm, [3.0, 4.0, 10.0]), "{hit:?}");
            assert!(near(hit.normal, [0.0, 0.0, 1.0]), "{hit:?}");
            assert!((hit.distance - 90.0).abs() < 1e-3);
        }
    }

    #[test]
    fn part_below_the_plane_has_no_cut_surface() {
        let low = part("low", box_mesh([0.0; 3], [20.0; 3]), [1.0; 4]);
        let hit = pick_down(&assembly(vec![low]), 30.0);
        assert!(near(hit.point_mm, [3.0, 4.0, 20.0]), "{hit:?}");
    }

    #[test]
    fn last_of_two_overlapping_cuts_is_picked() {
        let first = part("first", box_mesh([0.0; 3], [20.0; 3]), [1.0; 4]);
        let last = part("last", box_mesh([1.0; 3], [15.0; 3]), [1.0; 4]);
        let hit = pick_down(&assembly(vec![first, last]), 10.0);
        assert_eq!(hit.part_name, "last");
        assert!(near(hit.point_mm, [3.0, 4.0, 10.0]), "{hit:?}");
    }

    #[test]
    fn hidden_and_invisible_parts_are_not_picked() {
        let asm = assembly(vec![
            part("front", box_mesh([0.0; 3], [20.0; 3]), [1.0; 4]),
            part(
                "back",
                box_mesh([0.0, 40.0, 0.0], [20.0, 60.0, 20.0]),
                [1.0; 4],
            ),
        ]);
        let origin = Vec3::new(3.0, -50.0, 4.0);
        let pick = |opts: &RenderOptions| {
            let hit = pick_visible_surface(&asm, opts, origin, Vec3::Y);
            let on_line = pick_visible_on_line(&asm, opts, origin, Vec3::Y);
            assert_eq!(
                hit.as_ref().map(|hit| &hit.part_name),
                on_line.as_ref().map(|hit| &hit.part_name)
            );
            hit.map(|hit| (hit.part_name, hit.point_mm[1]))
        };
        let mut opts = RenderOptions::default();
        assert_eq!(pick(&opts), Some(("front".to_owned(), 0.0)));

        opts.hidden_parts.insert("front".to_owned());
        assert_eq!(pick(&opts), Some(("back".to_owned(), 40.0)));
        opts.hidden_parts.insert("back".to_owned());
        assert_eq!(pick(&opts), None);

        opts.hidden_parts.clear();
        for (opacity, expected) in [(0.0, "back"), (0.25, "front"), (1.0, "front")] {
            opts.part_opacity_overrides = Some([("front".to_owned(), opacity)].into());
            assert_eq!(pick(&opts).unwrap().0, expected, "at {opacity}");
        }
    }
}
