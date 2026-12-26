//! Exact triangle-mesh queries in millimeters: signed distance between solids, point containment,
//! shell decomposition and volume integrals.

mod depth;

use self::depth::{crossing_point, deepest_overlap};
use crate::convert::dvec;
use anvil_core::MeshData;
use glam::{DMat3, DVec3};
use rapier3d::math::{Pose as RPose, Vector};
use rapier3d::parry::bounding_volume::Aabb;
use rapier3d::parry::query::details::closest_points_segment_segment_with_locations;
use rapier3d::parry::query::{self, PointQuery, PointQueryWithLocation, Ray, RayCast};
use rapier3d::parry::shape::{TriMesh, TriMeshFlags, Triangle};
use std::cell::Cell;
use std::collections::HashMap;

/// Vertices closer than this (per axis) are treated as one when rebuilding connectivity.
const WELD_MM: f64 = 1.0e-4;
/// Triangles lower than this have no usable normal: their corners are collinear up to the precision
/// of the coordinates.
const MIN_TRIANGLE_HEIGHT_MM: f64 = 1.0e-5;
/// Surfaces closer than this are considered touching; also the smallest depth reported as overlap.
const TOUCH_MM: f32 = 1.0e-4;

/// Indexed triangles with coincident vertices merged and unusable triangles removed.
#[derive(Clone, Default)]
pub(crate) struct WeldedMesh {
    pub positions: Vec<Vector>,
    pub indices: Vec<[u32; 3]>,
}

impl WeldedMesh {
    /// Welds `mesh`, orienting triangles so that the enclosed volume is positive.
    pub fn new(mesh: &MeshData) -> Self {
        let mut welded = Self::as_wound(mesh);
        if welded.is_inside_out() {
            for tri in &mut welded.indices {
                tri.swap(1, 2);
            }
        }
        welded
    }

    /// Welds `mesh`, keeping the orientation of its triangles.
    pub fn as_wound(mesh: &MeshData) -> Self {
        let (positions, remap) = weld(&mesh.positions);
        let mut out = Self {
            positions,
            indices: Vec::with_capacity(mesh.indices.len()),
        };
        let vertex = |i: u32| remap.get(i as usize).copied().flatten();
        for &[a, b, c] in &mesh.indices {
            if let (Some(a), Some(b), Some(c)) = (vertex(a), vertex(b), vertex(c))
                && !is_degenerate([a, b, c].map(|v| out.positions[v as usize]))
            {
                out.indices.push([a, b, c]);
            }
        }
        out
    }

    /// Whether the triangles face the enclosed volume.
    pub fn is_inside_out(&self) -> bool {
        self.volume_moments().volume < 0.0
    }

    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    pub fn triangle(&self, i: usize) -> Triangle {
        let [a, b, c] = self.indices[i].map(|v| self.positions[v as usize]);
        Triangle::new(a, b, c)
    }

    /// Groups triangle indices into connected shells (triangles sharing a vertex are connected).
    pub fn shells(&self) -> Vec<Vec<usize>> {
        let mut sets = DisjointSets::new(self.positions.len());
        for &[a, b, c] in &self.indices {
            sets.union(a as usize, b as usize);
            sets.union(b as usize, c as usize);
        }
        let mut shell_of_root: HashMap<usize, usize> = HashMap::new();
        let mut shells: Vec<Vec<usize>> = Vec::new();
        for (t, tri) in self.indices.iter().enumerate() {
            let root = sets.find(tri[0] as usize);
            let shell = *shell_of_root.entry(root).or_insert_with(|| {
                shells.push(Vec::new());
                shells.len() - 1
            });
            shells[shell].push(t);
        }
        shells
    }

    /// The sub-mesh made of the given triangles.
    pub fn subset(&self, triangles: &[usize]) -> Self {
        let mut remap: HashMap<u32, u32> = HashMap::new();
        let mut out = Self::default();
        for &t in triangles {
            out.indices.push(self.indices[t].map(|v| {
                *remap.entry(v).or_insert_with(|| {
                    out.positions.push(self.positions[v as usize]);
                    out.positions.len() as u32 - 1
                })
            }));
        }
        out
    }

    pub fn volume_moments(&self) -> VolumeMoments {
        VolumeMoments::of(
            self.indices
                .iter()
                .map(|tri| tri.map(|v| dvec(self.positions[v as usize]))),
        )
    }

    pub fn bounds(&self) -> Aabb {
        Aabb::from_points(self.positions.iter().copied())
    }
}

/// Merges coincident vertices. Returns the distinct ones and, for every given position, the index of
/// the one it became, or `None` when it is not finite.
pub(crate) fn weld(positions: &[[f32; 3]]) -> (Vec<Vector>, Vec<Option<u32>>) {
    let mut ids: HashMap<[i64; 3], u32> = HashMap::with_capacity(positions.len());
    let mut distinct = Vec::new();
    let remap = positions
        .iter()
        .map(|p| {
            if !p.iter().all(|c| c.is_finite()) {
                return None;
            }
            let key = p.map(|c| (c as f64 / WELD_MM).round() as i64);
            Some(*ids.entry(key).or_insert_with(|| {
                distinct.push(Vector::from_array(*p));
                distinct.len() as u32 - 1
            }))
        })
        .collect();
    (distinct, remap)
}

/// Whether a triangle encloses no area.
fn is_degenerate(corners: [Vector; 3]) -> bool {
    let [a, b, c] = corners.map(dvec);
    let longest = (b - a).length().max((c - b).length()).max((a - c).length());
    (b - a).cross(c - a).length() <= MIN_TRIANGLE_HEIGHT_MM * longest
}

/// Signed volume, centroid and unit-density inertia tensor (about the centroid) of a closed surface.
#[derive(Clone, Copy, Debug)]
pub(crate) struct VolumeMoments {
    pub volume: f64,
    pub centroid: DVec3,
    pub inertia: DMat3,
}

impl VolumeMoments {
    pub fn of(triangles: impl Iterator<Item = [DVec3; 3]>) -> Self {
        // Integrating relative to a point of the mesh keeps cancellation error small for meshes
        // that sit far from the origin.
        let mut origin = None;
        let mut volume = 0.0;
        let mut first = DVec3::ZERO;
        let mut second = DMat3::ZERO;
        for tri in triangles {
            let o = *origin.get_or_insert(tri[0]);
            let [a, b, c] = tri.map(|p| p - o);
            let det = a.dot(b.cross(c));
            let sum = a + b + c;
            volume += det / 6.0;
            first += sum * (det / 24.0);
            second += (outer(a) + outer(b) + outer(c) + outer(sum)) * (det / 120.0);
        }
        if volume.abs() < 1e-12 {
            return Self {
                volume: 0.0,
                centroid: origin.unwrap_or(DVec3::ZERO),
                inertia: DMat3::ZERO,
            };
        }
        let centroid = first / volume;
        let covariance = second - outer(centroid) * volume;
        let trace = covariance.x_axis.x + covariance.y_axis.y + covariance.z_axis.z;
        Self {
            volume,
            centroid: centroid + origin.unwrap_or(DVec3::ZERO),
            inertia: DMat3::IDENTITY * trace - covariance,
        }
    }
}

fn outer(v: DVec3) -> DMat3 {
    DMat3::from_cols(v * v.x, v * v.y, v * v.z)
}

/// Union-find with path halving.
pub(crate) struct DisjointSets(Vec<usize>);

impl DisjointSets {
    pub fn new(len: usize) -> Self {
        Self((0..len).collect())
    }

    pub fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }

    pub fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[b] = a;
        }
    }
}

/// A part's surface prepared for distance, containment and ray queries in its local frame (mm).
pub(crate) struct Solid {
    pub mesh: TriMesh,
    /// One surface point per connected shell, used to detect full containment.
    shell_points: Vec<Vector>,
}

impl Solid {
    /// Returns `None` when the mesh has no usable triangles.
    pub fn new(mesh: &MeshData) -> Option<Self> {
        Self::from_welded(&WeldedMesh::new(mesh))
    }

    pub fn from_welded(welded: &WeldedMesh) -> Option<Self> {
        let shell_points = welded
            .shells()
            .iter()
            .map(|shell| welded.positions[welded.indices[shell[0]][0] as usize])
            .collect();
        let mesh = TriMesh::with_flags(
            welded.positions.clone(),
            welded.indices.clone(),
            TriMeshFlags::ORIENTED,
        )
        .ok()?;
        Some(Self { mesh, shell_points })
    }

    /// Ray-parity containment test, voted over three directions so that a ray grazing an edge
    /// cannot flip the result on its own.
    pub fn contains(&self, point: Vector) -> bool {
        self.odd_rays(point) >= 2
    }

    /// Number of rays, out of three, that cross the surface an odd number of times on their way
    /// from `point`. Zero is reported as soon as two of them do not.
    fn odd_rays(&self, point: Vector) -> usize {
        const DIRECTIONS: [Vector; 3] = [
            Vector::new(0.531_7, 0.267_3, 0.803_7),
            Vector::new(-0.713_9, 0.601_1, 0.359_3),
            Vector::new(0.198_7, -0.871_3, -0.448_9),
        ];
        let [first, second, third] = DIRECTIONS.map(|dir| Ray::new(point, dir));
        let odd = |ray: &Ray| {
            let crossings = self
                .mesh
                .bvh()
                .leaves(|node| node.cast_ray(ray, f32::MAX) < f32::MAX)
                .filter(|&i| {
                    self.mesh
                        .triangle(i)
                        .cast_local_ray(ray, f32::MAX, true)
                        .is_some()
                })
                .count();
            usize::from(crossings % 2 == 1)
        };
        match odd(&first) + odd(&second) {
            0 => 0,
            votes => votes + odd(&third),
        }
    }

    /// Closest point of the surface, the triangle it lies on, and the signed distance to it, which
    /// is positive inside the solid.
    fn depth_below_surface(&self, point: Vector) -> (Triangle, f32) {
        let (projection, (triangle, _)) =
            self.mesh.project_local_point_and_get_location(point, false);
        let distance = (projection.point - point).length();
        // The normal at the closest point is misleading next to slivers and T-junctions, and rays
        // are next to holes. Unanimous rays need no confirmation by the normal.
        let inside = self.mesh.local_aabb().contains_local_point(point)
            && match self.odd_rays(point) {
                3 => true,
                2 => projection.is_inside,
                _ => false,
            };
        let depth = if inside { distance } else { -distance };
        (self.mesh.triangle(triangle), depth)
    }

    fn project(&self, point: Vector) -> Vector {
        let (projection, _) = self.mesh.project_local_point_and_get_location(point, false);
        projection.point
    }
}

/// Lower bound on the distance between two solids, from their world-space bounding boxes.
pub(crate) fn bounds_gap(a: &Solid, pose_a: &RPose, b: &Solid, pose_b: &RPose) -> f32 {
    aabb_gap(&a.mesh.aabb(pose_a), &b.mesh.aabb(pose_b))
}

fn aabb_gap(a: &Aabb, b: &Aabb) -> f32 {
    (a.mins - b.maxs)
        .max(b.mins - a.maxs)
        .max(Vector::ZERO)
        .length()
}

/// How far two solids are apart, and where.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Separation {
    /// The gap between the surfaces when the solids are apart, zero when they touch, and minus the
    /// depth of the deepest surface point of either solid inside the other when they overlap (mm).
    pub distance: f32,
    /// The point on the surface of each solid where that was measured. For an overlap, one is the
    /// deepest point and the other the closest way out for it.
    pub on_a: Vector,
    pub on_b: Vector,
}

impl Separation {
    fn transformed(self, pose: &RPose) -> Self {
        Self {
            distance: self.distance,
            on_a: pose.transform_point(self.on_a),
            on_b: pose.transform_point(self.on_b),
        }
    }
}

/// Signed distance between two solids in millimeters, see [`Separation::distance`].
pub(crate) fn signed_distance(a: &Solid, pose_a: &RPose, b: &Solid, pose_b: &RPose) -> f32 {
    separation(a, pose_a, b, pose_b).distance
}

/// Signed distance between two solids and the world-space points it was measured at.
pub(crate) fn separation(a: &Solid, pose_a: &RPose, b: &Solid, pose_b: &RPose) -> Separation {
    let b_in_a = pose_a.inv_mul(pose_b);
    local_separation(a, b, &b_in_a).transformed(pose_a)
}

/// Like [`separation`], in the frame of `a`.
fn local_separation(a: &Solid, b: &Solid, b_in_a: &RPose) -> Separation {
    let a_in_b = b_in_a.inverse();
    let approach = closest_approach(a, b, b_in_a);
    if approach.distance > TOUCH_MM {
        let nested = b
            .shell_points
            .iter()
            .any(|&p| a.contains(b_in_a.transform_point(p)))
            || a.shell_points
                .iter()
                .any(|&p| b.contains(a_in_b.transform_point(p)));
        if !nested {
            return approach;
        }
    }
    deepest_overlap(a, &a_in_b, b, b_in_a)
        .filter(|overlap| overlap.distance < -TOUCH_MM)
        .unwrap_or(Separation {
            distance: 0.0,
            ..approach
        })
}

/// Smallest distance between the two surfaces (zero when they cross).
pub(crate) fn surface_distance(a: &Solid, b: &Solid, b_in_a: &RPose) -> f32 {
    closest_approach(a, b, b_in_a).distance
}

/// Where the two surfaces are closest, in the frame of `a`. The distance is zero when they cross.
fn closest_approach(a: &Solid, b: &Solid, b_in_a: &RPose) -> Separation {
    // Alternating projections give a tight upper bound that prunes most of the pair traversal.
    let a_in_b = b_in_a.inverse();
    let mut on_b = b_in_a.transform_point(b.mesh.local_aabb().center());
    let mut bound = Separation {
        distance: f32::MAX,
        on_a: on_b,
        on_b,
    };
    for _ in 0..8 {
        let on_a = a.project(on_b);
        on_b = b_in_a.transform_point(b.project(a_in_b.transform_point(on_a)));
        let distance = (on_a - on_b).length();
        if distance < bound.distance {
            bound = Separation {
                distance,
                on_a,
                on_b,
            };
        }
    }

    let best = Cell::new(bound.distance);
    let mut closest: Option<(Triangle, Triangle)> = None;
    let pairs = a.mesh.bvh().leaf_pairs(b.mesh.bvh(), |na, nb| {
        aabb_gap(&na.aabb(), &nb.aabb().transform_by(b_in_a)) < best.get()
    });
    for (ia, ib) in pairs {
        let ta = a.mesh.triangle(ia);
        let tb = b.mesh.triangle(ib).transformed(b_in_a);
        let bounds_a = Aabb::from_points(ta.vertices().iter().copied());
        let bounds_b = Aabb::from_points(tb.vertices().iter().copied());
        if aabb_gap(&bounds_a, &bounds_b) >= best.get() {
            continue;
        }
        if let Ok(hit) = query::distance(&RPose::IDENTITY, &ta, &RPose::IDENTITY, &tb)
            && hit.distance < best.get()
        {
            best.set(hit.distance);
            closest = Some((ta, tb));
            if hit.distance <= 0.0 {
                break;
            }
        }
    }
    closest.map_or(bound, |(ta, tb)| {
        let (on_a, on_b) = closest_points(&ta, &tb);
        Separation {
            distance: best.get().max(0.0),
            on_a,
            on_b,
        }
    })
}

/// The points of two triangles that are closest to each other; a common one when they meet.
fn closest_points(a: &Triangle, b: &Triangle) -> (Vector, Vector) {
    if let Some(common) = crossing_point(a, b) {
        return (common, common);
    }
    // Triangles that do not cross are closest at a corner of one of them or between two edges.
    let onto = |triangle: &Triangle, point: Vector| triangle.project_local_point(point, true).point;
    let corners_of_a = a.vertices().iter().map(|&v| (v, onto(b, v)));
    let corners_of_b = b.vertices().iter().map(|&v| (onto(a, v), v));
    let edges = a.edges().into_iter().flat_map(|ea| {
        b.edges().map(|eb| {
            let (on_a, on_b) =
                closest_points_segment_segment_with_locations(&RPose::IDENTITY, &ea, &eb);
            (ea.point_at(&on_a), eb.point_at(&on_b))
        })
    });
    corners_of_a
        .chain(corners_of_b)
        .chain(edges)
        .min_by(|p, q| (p.0 - p.1).length().total_cmp(&(q.0 - q.1).length()))
        .unwrap_or((a.a, b.a))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{box_mesh, cylinder_mesh, hollow_box_mesh, sphere_mesh};
    use rapier3d::math::Rotation;

    fn solid(mesh: &MeshData) -> Solid {
        Solid::new(mesh).expect("test mesh has triangles")
    }

    fn at(x: f32, y: f32, z: f32) -> RPose {
        RPose::translation(x, y, z)
    }

    #[test]
    fn signed_distance_covers_gap_touch_and_overlap() {
        let a = solid(&box_mesh([-5.0; 3], [5.0; 3]));
        let b = solid(&box_mesh([-5.0; 3], [5.0; 3]));
        for (offset, expected) in [(12.0, 2.0), (10.1, 0.1), (10.0, 0.0), (9.0, -1.0)] {
            let d = signed_distance(&a, &RPose::IDENTITY, &b, &at(offset, 0.0, 0.0));
            assert!((d - expected).abs() < 1e-3, "offset {offset}: {d}");
        }
    }

    #[test]
    fn crossing_bars_overlap_without_any_vertex_inside() {
        let a = solid(&box_mesh([-20.0, -2.0, -2.0], [20.0, 2.0, 2.0]));
        let b = solid(&box_mesh([-2.0, -20.0, -2.0], [2.0, 20.0, 2.0]));
        let d = signed_distance(&a, &RPose::IDENTITY, &b, &at(0.0, 0.0, 1.0));
        assert!(d < -1.0, "{d}");
    }

    #[test]
    fn nested_solids_overlap_but_a_part_in_a_cavity_does_not() {
        let small = solid(&box_mesh([-1.0; 3], [1.0; 3]));
        let block = solid(&box_mesh([-10.0; 3], [10.0; 3]));
        let hollow = solid(&hollow_box_mesh(10.0, 6.0));
        let origin = RPose::IDENTITY;
        assert!(signed_distance(&small, &origin, &block, &origin) < -8.0);
        assert!(signed_distance(&block, &origin, &small, &origin) < -8.0);
        let d = signed_distance(&small, &origin, &hollow, &origin);
        assert!((d - 5.0).abs() < 1e-3, "{d}");
    }

    #[test]
    fn moments_match_closed_form_box_and_cylinder() {
        let m = WeldedMesh::new(&box_mesh([100.0, 0.0, 0.0], [104.0, 6.0, 8.0])).volume_moments();
        assert!((m.volume - 192.0).abs() < 1e-6);
        assert!((m.centroid - DVec3::new(102.0, 3.0, 4.0)).length() < 1e-6);
        assert!((m.inertia.x_axis.x - 192.0 / 12.0 * (36.0 + 64.0)).abs() < 1e-3);

        let m = WeldedMesh::new(&cylinder_mesh(10.0, 0.0, 5.0, 256)).volume_moments();
        let expected = 0.5 * m.volume * 100.0;
        assert!((m.inertia.z_axis.z / expected - 1.0).abs() < 1e-3);
    }

    #[test]
    fn inverted_winding_is_repaired() {
        let mut mesh = box_mesh([0.0; 3], [1.0; 3]);
        for tri in &mut mesh.indices {
            tri.swap(0, 1);
        }
        assert!(WeldedMesh::new(&mesh).volume_moments().volume > 0.99);
    }

    #[test]
    fn rod_through_a_thin_wall_overlaps_by_its_radius() {
        let shell = solid(&hollow_box_mesh(50.0, 49.7));
        let rod = solid(&box_mesh([-30.0, -1.5, -1.5], [30.0, 1.5, 1.5]));
        let pose = at(50.0, 7.3, -11.1);
        for (a, pose_a, b, pose_b) in [
            (&shell, RPose::IDENTITY, &rod, pose),
            (&rod, pose, &shell, RPose::IDENTITY),
        ] {
            let d = signed_distance(a, &pose_a, b, &pose_b);
            assert!((d + 1.5).abs() < 0.02, "{d}");
        }
    }

    #[test]
    fn crossing_thin_plates_overlap_by_half_their_thickness() {
        let plate = solid(&box_mesh([-50.0, -50.0, -0.15], [50.0, 50.0, 0.15]));
        let upright = RPose::from_parts(
            Vector::new(11.3, -4.7, 3.1),
            Rotation::from_rotation_z(0.4) * Rotation::from_rotation_y(1.4),
        );
        let d = signed_distance(&plate, &RPose::IDENTITY, &plate, &upright);
        assert!((-0.17..-0.14).contains(&d), "{d}");
    }

    #[test]
    fn detailed_ball_reaches_into_the_walls_of_a_box_around_it() {
        let ball_mesh = sphere_mesh(20.0, 200);
        assert!(ball_mesh.indices.len() > 30_000);
        let ball = solid(&ball_mesh);
        let shell = solid(&hollow_box_mesh(25.0, 19.8));
        for tilt in [0.0, 0.3] {
            let pose = RPose::from_parts(Vector::ZERO, Rotation::from_rotation_y(tilt));
            let d = signed_distance(&shell, &RPose::IDENTITY, &ball, &pose);
            assert!((d + 0.2).abs() < 0.02, "tilted by {tilt}: {d}");
        }
    }

    #[test]
    fn detailed_ball_presses_into_one_side_of_its_socket() {
        // The surfaces run close to each other everywhere, but overlap on one side only.
        let ball = solid(&sphere_mesh(20.0, 100));
        let mut socket = sphere_mesh(25.0, 100);
        let cavity = sphere_mesh(20.5, 100);
        let first = socket.positions.len() as u32;
        socket.positions.extend(cavity.positions);
        let inward = cavity.indices.iter().map(|&[a, b, c]| [b, a, c]);
        socket.indices.extend(inward.map(|t| t.map(|v| v + first)));
        let socket = solid(&socket);
        for offset in [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.6, -0.5, 0.62]] {
            let expected = 0.5 - Vector::from_array(offset).length();
            let pose = RPose::from_translation(Vector::from_array(offset));
            let d = signed_distance(&socket, &RPose::IDENTITY, &ball, &pose);
            assert!((d - expected).abs() < 0.02, "moved by {offset:?}: {d}");
        }
    }

    #[test]
    fn overlap_is_found_among_triangles_without_area() {
        // Every edge of the box is split by a vertex that only a collinear triangle uses.
        let mut mesh = box_mesh([-5.0; 3], [5.0; 3]);
        let sound = mesh.indices.clone();
        for &[a, b, _] in &sound {
            let [p, q] = [a, b].map(|i| Vector::from_array(mesh.positions[i as usize]));
            mesh.positions.push(p.lerp(q, 0.3).to_array());
            mesh.indices.push([a, b, mesh.positions.len() as u32 - 1]);
        }
        let welded = WeldedMesh::new(&mesh);
        assert_eq!(welded.indices.len(), sound.len());
        let (a, b) = (solid(&mesh), solid(&box_mesh([-5.0; 3], [5.0; 3])));
        for (offset, expected) in [(9.0, -1.0), (10.5, 0.5)] {
            let d = signed_distance(&a, &RPose::IDENTITY, &b, &at(offset, 0.4, 0.7));
            assert!((d - expected).abs() < 1e-3, "offset {offset}: {d}");
        }
    }
}
