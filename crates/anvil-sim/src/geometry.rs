//! Exact triangle-mesh queries in millimeters: signed distance between solids, point containment,
//! shell decomposition and volume integrals.

use anvil_core::MeshData;
use glam::{DMat3, DVec3};
use rapier3d::math::{Pose as RPose, Vector};
use rapier3d::parry::bounding_volume::{Aabb, BoundingVolume};
use rapier3d::parry::query::{self, PointQueryWithLocation, Ray, RayCast};
use rapier3d::parry::shape::{TriMesh, TriMeshFlags, Triangle};
use std::cell::Cell;
use std::collections::HashMap;

/// Vertices closer than this (per axis) are treated as one when rebuilding connectivity.
const WELD_MM: f64 = 1.0e-4;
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
        let mut ids: HashMap<[i64; 3], u32> = HashMap::with_capacity(mesh.positions.len());
        let mut out = Self::default();
        let remap: Vec<Option<u32>> = mesh
            .positions
            .iter()
            .map(|p| {
                if !p.iter().all(|c| c.is_finite()) {
                    return None;
                }
                let key = p.map(|c| (c as f64 / WELD_MM).round() as i64);
                Some(*ids.entry(key).or_insert_with(|| {
                    out.positions.push(Vector::from_array(*p));
                    out.positions.len() as u32 - 1
                }))
            })
            .collect();
        let vertex = |i: u32| remap.get(i as usize).copied().flatten();
        for &[a, b, c] in &mesh.indices {
            if let (Some(a), Some(b), Some(c)) = (vertex(a), vertex(b), vertex(c))
                && a != b
                && b != c
                && c != a
            {
                out.indices.push([a, b, c]);
            }
        }
        if out.volume_moments().volume < 0.0 {
            for tri in &mut out.indices {
                tri.swap(1, 2);
            }
        }
        out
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
        VolumeMoments::of(self.indices.iter().map(|tri| {
            tri.map(|v| {
                let p = self.positions[v as usize];
                DVec3::new(p.x as f64, p.y as f64, p.z as f64)
            })
        }))
    }

    pub fn bounds(&self) -> Aabb {
        Aabb::from_points(self.positions.iter().copied())
    }
}

/// Signed volume, centroid and unit-density inertia tensor (about the centroid) of a closed surface.
#[derive(Clone, Copy, Debug)]
pub(crate) struct VolumeMoments {
    pub volume: f64,
    pub centroid: DVec3,
    pub inertia: DMat3,
}

impl VolumeMoments {
    fn of(triangles: impl Iterator<Item = [DVec3; 3]>) -> Self {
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
    fn contains(&self, point: Vector) -> bool {
        const DIRECTIONS: [Vector; 3] = [
            Vector::new(0.531_7, 0.267_3, 0.803_7),
            Vector::new(-0.713_9, 0.601_1, 0.359_3),
            Vector::new(0.198_7, -0.871_3, -0.448_9),
        ];
        let odd = DIRECTIONS
            .iter()
            .filter(|&&dir| {
                let ray = Ray::new(point, dir);
                let crossings = self
                    .mesh
                    .bvh()
                    .leaves(|node| node.cast_ray(&ray, f32::MAX) < f32::MAX)
                    .filter(|&i| {
                        self.mesh
                            .triangle(i)
                            .cast_local_ray(&ray, f32::MAX, true)
                            .is_some()
                    })
                    .count();
                crossings % 2 == 1
            })
            .count();
        odd >= 2
    }

    fn project(&self, point: Vector) -> (Vector, bool) {
        let (projection, _) = self.mesh.project_local_point_and_get_location(point, false);
        (projection.point, projection.is_inside)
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

/// Signed distance in millimeters: the gap between the surfaces when the solids are apart, zero
/// when they touch, and minus the depth of the deepest surface point of either solid inside the
/// other when they overlap.
pub(crate) fn signed_distance(a: &Solid, pose_a: &RPose, b: &Solid, pose_b: &RPose) -> f32 {
    let b_in_a = pose_a.inv_mul(pose_b);
    let a_in_b = b_in_a.inverse();
    let gap = surface_distance(a, b, &b_in_a);
    if gap > TOUCH_MM {
        let nested = b
            .shell_points
            .iter()
            .any(|&p| a.contains(b_in_a.transform_point(p)))
            || a.shell_points
                .iter()
                .any(|&p| b.contains(a_in_b.transform_point(p)));
        if !nested {
            return gap;
        }
    }
    let depth = deepest_point_inside(a, b, &a_in_b).max(deepest_point_inside(b, a, &b_in_a));
    if depth > TOUCH_MM { -depth } else { 0.0 }
}

/// Smallest distance between the two surfaces (zero when they cross).
pub(crate) fn surface_distance(a: &Solid, b: &Solid, b_in_a: &RPose) -> f32 {
    // Alternating projections give a tight upper bound that prunes most of the pair traversal.
    let a_in_b = b_in_a.inverse();
    let mut on_b = b_in_a.transform_point(b.mesh.local_aabb().center());
    let mut bound = f32::MAX;
    for _ in 0..8 {
        let (on_a, _) = a.project(on_b);
        let (local, _) = b.project(a_in_b.transform_point(on_a));
        on_b = b_in_a.transform_point(local);
        bound = bound.min((on_a - on_b).length());
    }

    let best = Cell::new(bound);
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
            if hit.distance <= 0.0 {
                return 0.0;
            }
        }
    }
    best.get()
}

/// Depth below `outer`'s surface of the deepest sampled point of `inner`'s surface.
fn deepest_point_inside(inner: &Solid, outer: &Solid, inner_to_outer: &RPose) -> f32 {
    /// Sample spacing as a fraction of the overlap region's largest side.
    const SPACING_DIVISIONS: f32 = 12.0;
    const MAX_SAMPLES: usize = 20_000;

    let inner_bounds = inner.mesh.local_aabb().transform_by(inner_to_outer);
    let Some(region) = outer
        .mesh
        .local_aabb()
        .loosened(TOUCH_MM)
        .intersection(&inner_bounds.loosened(TOUCH_MM))
    else {
        return 0.0;
    };
    let region_in_inner = region.transform_by(&inner_to_outer.inverse());
    let spacing = (region.extents().max_element() / SPACING_DIVISIONS).max(0.05);

    let mut deepest = 0.0_f32;
    let mut samples = 0;
    let mut polygon = Vec::new();
    let mut workspace = Vec::new();
    for i in inner.mesh.bvh().intersect_aabb(&region_in_inner) {
        let tri = inner.mesh.triangle(i).transformed(inner_to_outer);
        polygon.clear();
        polygon.extend_from_slice(tri.vertices());
        region.clip_polygon_with_workspace(&mut polygon, &mut workspace);
        for_each_polygon_sample(&polygon, spacing, |point| {
            samples += 1;
            let (surface, inside) = outer.project(point);
            let depth = (surface - point).length();
            // The parity test only runs for a new maximum, so it stays cheap while guarding
            // against a misleading pseudo-normal next to sliver triangles.
            if inside && depth > deepest + 1e-6 && outer.contains(point) {
                deepest = depth;
            }
        });
        if samples > MAX_SAMPLES {
            break;
        }
    }
    deepest
}

/// Visits a grid of points covering a convex polygon, including its corners and centroid.
fn for_each_polygon_sample(polygon: &[Vector], spacing: f32, mut visit: impl FnMut(Vector)) {
    if polygon.len() < 3 {
        return;
    }
    let center = polygon.iter().copied().sum::<Vector>() / polygon.len() as f32;
    visit(center);
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        let longest = (b - a)
            .length()
            .max((a - center).length())
            .max((b - center).length());
        let n = (longest / spacing).ceil().clamp(1.0, 24.0) as usize;
        for ring in 1..=n {
            // The endpoint shared with the next fan triangle is left to that triangle.
            for step in 0..ring {
                let outward = ring as f32 / n as f32;
                let along = step as f32 / ring as f32;
                visit(center + (a.lerp(b, along) - center) * outward);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{box_mesh, cylinder_mesh, hollow_box_mesh};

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
}
