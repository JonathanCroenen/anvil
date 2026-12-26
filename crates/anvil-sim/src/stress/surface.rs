//! The surface of a part in world space, and the regions of it where forces enter and leave.

use crate::convert::dvec;
use crate::geometry::{DisjointSets, Solid, VolumeMoments, weld};
use anvil_core::{BED_CONTACT_TOLERANCE_MM, MeshData};
use glam::DVec3;
use rapier3d::math::Vector;
use rapier3d::parry::query::PointQuery;
use rapier3d::parry::shape::Triangle;

/// Bands next to an extreme of the part in which its faces are looked for, narrowest first.
const FACE_BANDS_MM: [f64; 2] = [BED_CONTACT_TOLERANCE_MM as f64, 1.0];

/// Closed surface with coincident vertices merged, wound to face outward.
pub(super) struct Surface {
    pub vertices: Vec<DVec3>,
    /// Corners of every triangle of the mesh, in mesh order; `None` for triangles with corners that
    /// are missing, not finite or the same.
    pub triangles: Vec<Option<[usize; 3]>>,
    pub min: DVec3,
    pub max: DVec3,
}

impl Surface {
    /// Returns `None` when the mesh has no usable triangle.
    pub fn new(mesh: &MeshData) -> Option<Self> {
        let (positions, remap) = weld(&mesh.positions);
        let vertices: Vec<DVec3> = positions.into_iter().map(dvec).collect();
        let vertex = |i: u32| remap.get(i as usize).copied().flatten().map(|v| v as usize);
        let mut triangles: Vec<Option<[usize; 3]>> = mesh
            .indices
            .iter()
            .map(|&[a, b, c]| Some([vertex(a)?, vertex(b)?, vertex(c)?]))
            .map(|tri| tri.filter(|[a, b, c]| a != b && b != c && c != a))
            .collect();
        let corners = |tri: &[usize; 3]| tri.map(|v| vertices[v]);
        let mut min = DVec3::INFINITY;
        let mut max = DVec3::NEG_INFINITY;
        for corner in triangles.iter().flatten().flat_map(corners) {
            min = min.min(corner);
            max = max.max(corner);
        }
        if !min.is_finite() {
            return None;
        }
        if VolumeMoments::of(triangles.iter().flatten().map(corners)).volume < 0.0 {
            for tri in triangles.iter_mut().flatten() {
                tri.swap(1, 2);
            }
        }
        Some(Self {
            vertices,
            triangles,
            min,
            max,
        })
    }

    pub fn corners(&self, tri: [usize; 3]) -> [DVec3; 3] {
        tri.map(|v| self.vertices[v])
    }

    pub fn center(&self) -> DVec3 {
        0.5 * (self.min + self.max)
    }

    pub fn size(&self) -> DVec3 {
        self.max - self.min
    }

    /// Whether some shell of the surface has both regions on it.
    pub fn connects(&self, a: &Region, b: &Region) -> bool {
        let mut sets = DisjointSets::new(self.vertices.len());
        for &[a, b, c] in self.triangles.iter().flatten() {
            sets.union(a, b);
            sets.union(b, c);
        }
        let mut shells = |region: &Region| -> Vec<usize> {
            region
                .grips
                .iter()
                .map(|g| sets.find(g.corners[0]))
                .collect()
        };
        let of_a = shells(a);
        shells(b).iter().any(|shell| of_a.contains(shell))
    }
}

/// A point where a region holds on to the surface, and the corners of the surface around it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Grip {
    pub at: DVec3,
    pub corners: [usize; 3],
}

/// Where a force enters or leaves the part.
#[derive(Clone, Debug)]
pub(super) struct Region {
    pub center: DVec3,
    pub grips: Vec<Grip>,
}

impl Region {
    /// The faces at the lowest or highest extent of the part along a world axis, or its outermost
    /// vertices when it ends in an edge or a tip.
    pub fn face(surface: &Surface, axis: usize, highest: bool) -> Self {
        let depth = |v: usize| {
            let coordinate = surface.vertices[v][axis];
            if highest {
                surface.max[axis] - coordinate
            } else {
                coordinate - surface.min[axis]
            }
        };
        let on_vertices = |mut vertices: Vec<usize>, center: Option<DVec3>| {
            vertices.sort_unstable();
            vertices.dedup();
            let points = || vertices.iter().map(|&v| surface.vertices[v]);
            Self {
                center: center
                    .unwrap_or_else(|| points().sum::<DVec3>() / vertices.len().max(1) as f64),
                grips: std::iter::zip(points(), &vertices)
                    .map(|(at, &v)| Grip {
                        at,
                        corners: [v; 3],
                    })
                    .collect(),
            }
        };
        let triangles = || surface.triangles.iter().flatten();
        for band in FACE_BANDS_MM {
            let mut area = 0.0;
            let mut moment = DVec3::ZERO;
            let mut vertices = Vec::new();
            for tri in triangles().filter(|tri| tri.iter().all(|&v| depth(v) <= band)) {
                let [a, b, c] = surface.corners(*tri);
                let twice_area = (b - a).cross(c - a).length();
                area += twice_area;
                moment += (a + b + c) / 3.0 * twice_area;
                vertices.extend(tri);
            }
            if area > 1.0e-6 {
                return on_vertices(vertices, Some(moment / area));
            }
        }
        let outermost = triangles()
            .flatten()
            .copied()
            .filter(|&v| depth(v) <= FACE_BANDS_MM[1])
            .collect();
        on_vertices(outermost, None)
    }

    /// The surface nearest to a point, and the distance to the part when the point is off it.
    ///
    /// The region is centered on the point itself when that lies inside the part or in the middle
    /// of a hole, and on the closest point of the surface otherwise.
    pub fn around(surface: &Surface, mesh: &MeshData, point: DVec3) -> (Self, f64) {
        let single = |p: DVec3| Vector::new(p.x as f32, p.y as f32, p.z as f32);
        let query = single(point);
        let closest: Vec<(DVec3, f64, [usize; 3])> = surface
            .triangles
            .iter()
            .flatten()
            .filter_map(|&tri| {
                let [a, b, c] = surface.corners(tri).map(single);
                let on_triangle = Triangle::new(a, b, c)
                    .project_local_point(query, false)
                    .point;
                let on_triangle = dvec(on_triangle);
                let distance = on_triangle.distance(point);
                distance.is_finite().then_some((on_triangle, distance, tri))
            })
            .collect();
        let nearest = closest.iter().map(|c| c.1).fold(f64::INFINITY, f64::min);
        let near: Vec<_> = closest
            .iter()
            .filter(|c| c.1 <= nearest * 1.01 + 1.0e-3)
            .collect();
        let middle = near.iter().map(|c| c.0).sum::<DVec3>() / near.len().max(1) as f64;
        let in_hole = middle.distance(point) < 0.5 * nearest;
        let inside = in_hole || Solid::new(mesh).is_some_and(|solid| solid.contains(query));
        let center = if inside {
            point
        } else {
            near.iter()
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map_or(point, |c| c.0)
        };
        let grips = near
            .iter()
            .map(|&&(on_surface, _, corners)| Grip {
                at: if in_hole { point } else { on_surface },
                corners,
            })
            .collect();
        (Self { center, grips }, if inside { 0.0 } else { nearest })
    }
}
