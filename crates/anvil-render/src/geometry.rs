//! CPU-side conversion of part meshes into render vertices, feature edges and section contours.

use anvil_core::{Aabb3, BED_CONTACT_TOLERANCE_MM, MeshData, Part};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use std::collections::HashMap;

/// Faces meeting at a larger angle than this get a hard shading edge and a drawn feature line.
const CREASE_ANGLE_DEG: f32 = 35.0;
/// Edges flatter than this are triangulation artifacts and can never form a visible outline.
const COPLANAR_ANGLE_DEG: f32 = 0.5;
/// Vertices closer than this grid step are treated as one when looking for neighboring faces.
const WELD_MM: f64 = 1e-4;

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub(crate) struct MeshVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// Geometric flat face normal in part-local space (used for exact overhang classification).
    pub face_normal: [f32; 3],
    /// Tilt of the face away from vertical in degrees, or -1 where no support is ever needed.
    pub overhang_deg: f32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub(crate) struct EdgeInstance {
    pub p0: [f32; 3],
    pub p1: [f32; 3],
    /// Normals of the two adjacent faces, used to detect silhouettes of smooth edges.
    pub n0: [f32; 3],
    pub n1: [f32; 3],
    pub kind: f32,
}

impl EdgeInstance {
    /// Drawn only while one adjacent face points toward the eye and the other away.
    pub const SMOOTH: f32 = 0.0;
    /// Always drawn.
    pub const SHARP: f32 = 1.0;
    /// Outline of the cut surface, which lies on the section plane.
    pub const CONTOUR: f32 = 2.0;
}

pub(crate) struct PartGeometry {
    /// Three unshared vertices per triangle.
    pub vertices: Vec<MeshVertex>,
    /// Index in [`MeshData::indices`] of each triangle in `vertices`, which has no invalid or
    /// degenerate ones.
    pub sources: Vec<u32>,
    pub edges: Vec<EdgeInstance>,
}

struct Face {
    /// Index in [`MeshData::indices`].
    source: u32,
    points: [Vec3; 3],
    welded: [u32; 3],
    /// Zero for degenerate triangles.
    normal: Vec3,
    /// Contribution to the normal at each corner: corner angle times face area. Large flat faces
    /// dominate, which keeps them evenly shaded next to fillets.
    weights: [f32; 3],
}

impl Face {
    fn is_degenerate(&self) -> bool {
        self.normal == Vec3::ZERO
    }
}

/// World bounds of a mesh under `transform`, exact for rotated parts.
pub(crate) fn transformed_bounds(mesh: &MeshData, transform: &Mat4) -> Aabb3 {
    let mut bounds = Aabb3::empty();
    for &p in &mesh.positions {
        bounds.expand_point(transform.transform_point3(Vec3::from(p)).to_array());
    }
    bounds
}

pub(crate) fn build_part_geometry(part: &Part) -> PartGeometry {
    let (faces, welded_count) = collect_faces(&part.mesh);
    let initial_pose = part.initial_pose.to_mat4();
    let min_z = transformed_bounds(&part.mesh, &initial_pose).min[2];
    PartGeometry {
        sources: drawn(&faces).map(|face| face.source).collect(),
        vertices: build_vertices(&faces, welded_count, &initial_pose, min_z),
        edges: build_edges(&faces),
    }
}

/// Corner positions of every triangle whose indices are in range.
pub(crate) fn triangles(mesh: &MeshData) -> impl Iterator<Item = [Vec3; 3]> + '_ {
    indexed_triangles(mesh).map(|(_, points)| points)
}

/// Like [`triangles`], with the index of each triangle in [`MeshData::indices`].
fn indexed_triangles(mesh: &MeshData) -> impl Iterator<Item = (u32, [Vec3; 3])> + '_ {
    mesh.indices.iter().zip(0..).filter_map(|(tri, index)| {
        let [a, b, c] = tri.map(|i| mesh.positions.get(i as usize).copied().map(Vec3::from));
        Some((index, [a?, b?, c?]))
    })
}

/// The faces that become triangles on the GPU.
fn drawn(faces: &[Face]) -> impl Iterator<Item = &Face> {
    faces.iter().filter(|face| !face.is_degenerate())
}

fn collect_faces(mesh: &MeshData) -> (Vec<Face>, usize) {
    let mut ids: HashMap<[i64; 3], u32> = HashMap::with_capacity(mesh.positions.len());
    let mut weld = |p: Vec3| {
        let key = p
            .to_array()
            .map(|v| (f64::from(v) / WELD_MM).round() as i64);
        let next = ids.len() as u32;
        *ids.entry(key).or_insert(next)
    };
    let faces = indexed_triangles(mesh)
        .map(|(source, points)| {
            let [a, b, c] = points;
            let welded = points.map(&mut weld);
            let cross = (b - a).cross(c - a);
            let normal =
                if welded[0] == welded[1] || welded[1] == welded[2] || welded[2] == welded[0] {
                    Vec3::ZERO
                } else {
                    cross.normalize_or_zero()
                };
            let area = 0.5 * cross.length();
            let angle = |p: Vec3, q: Vec3, r: Vec3| {
                let (u, v) = ((q - p).normalize_or_zero(), (r - p).normalize_or_zero());
                u.dot(v).clamp(-1.0, 1.0).acos()
            };
            Face {
                source,
                points,
                welded,
                normal,
                weights: [angle(a, b, c), angle(b, c, a), angle(c, a, b)].map(|w| w * area),
            }
        })
        .collect();
    (faces, ids.len())
}

fn build_vertices(
    faces: &[Face],
    welded_count: usize,
    initial_pose: &Mat4,
    part_min_z: f32,
) -> Vec<MeshVertex> {
    // Corners grouped by welded vertex: `corners[starts[v]..starts[v + 1]]`.
    let mut starts = vec![0_u32; welded_count + 1];
    for face in faces {
        for id in face.welded {
            starts[id as usize + 1] += 1;
        }
    }
    for i in 1..starts.len() {
        starts[i] += starts[i - 1];
    }
    let mut cursor = starts.clone();
    let mut corners = vec![(0_u32, 0_u8); faces.len() * 3];
    for (f, face) in faces.iter().enumerate() {
        for (k, id) in face.welded.into_iter().enumerate() {
            let slot = &mut cursor[id as usize];
            corners[*slot as usize] = (f as u32, k as u8);
            *slot += 1;
        }
    }

    let crease_cos = CREASE_ANGLE_DEG.to_radians().cos();

    let mut vertices = Vec::with_capacity(faces.len() * 3);
    for face in drawn(faces) {
        let overhang_deg = overhang_deg(face, initial_pose, part_min_z);
        for (point, id) in face.points.into_iter().zip(face.welded) {
            let incident = starts[id as usize] as usize..starts[id as usize + 1] as usize;
            let sum: Vec3 = corners[incident]
                .iter()
                .map(|&(f, k)| (&faces[f as usize], k as usize))
                .filter(|(other, _)| other.normal.dot(face.normal) > crease_cos)
                .map(|(other, k)| other.normal * other.weights[k])
                .sum();
            vertices.push(MeshVertex {
                position: point.to_array(),
                normal: sum.try_normalize().unwrap_or(face.normal).to_array(),
                face_normal: face.normal.to_array(),
                overhang_deg,
            });
        }
    }
    vertices
}

/// Follows the rules of the printability analysis in `anvil-sim`: a face prints without support
/// when it does not point down, or lies within the contact tolerance of the bed at any tilt.
fn overhang_deg(face: &Face, initial_pose: &Mat4, part_min_z: f32) -> f32 {
    let down = -initial_pose.transform_vector3(face.normal).z;
    let on_bed = || {
        let limit = part_min_z + BED_CONTACT_TOLERANCE_MM;
        face.points
            .iter()
            .all(|&p| initial_pose.transform_point3(p).z <= limit)
    };
    if down <= 0.0 || on_bed() {
        -1.0
    } else {
        down.min(1.0).asin().to_degrees()
    }
}

fn build_edges(faces: &[Face]) -> Vec<EdgeInstance> {
    struct Edge {
        p0: Vec3,
        p1: Vec3,
        normals: [Vec3; 2],
        /// Adjacent faces that have a normal.
        solid: u32,
        total: u32,
    }

    let mut index: HashMap<(u32, u32), usize> = HashMap::with_capacity(faces.len() * 3 / 2);
    let mut edges: Vec<Edge> = Vec::with_capacity(faces.len() * 3 / 2);
    for face in faces {
        for k in 0..3 {
            let next = (k + 1) % 3;
            let (a, b) = (face.welded[k], face.welded[next]);
            if a == b {
                continue;
            }
            let slot = *index.entry((a.min(b), a.max(b))).or_insert_with(|| {
                edges.push(Edge {
                    p0: face.points[k],
                    p1: face.points[next],
                    normals: [Vec3::ZERO; 2],
                    solid: 0,
                    total: 0,
                });
                edges.len() - 1
            });
            let edge = &mut edges[slot];
            edge.total += 1;
            if !face.is_degenerate() {
                if let Some(normal) = edge.normals.get_mut(edge.solid as usize) {
                    *normal = face.normal;
                }
                edge.solid += 1;
            }
        }
    }

    let crease_cos = CREASE_ANGLE_DEG.to_radians().cos();
    let coplanar_cos = COPLANAR_ANGLE_DEG.to_radians().cos();
    edges
        .into_iter()
        .filter_map(|edge| {
            let kind = match (edge.solid, edge.total) {
                (2, _) => {
                    let cos = edge.normals[0].dot(edge.normals[1]);
                    if cos < crease_cos {
                        EdgeInstance::SHARP
                    } else if cos < coplanar_cos {
                        EdgeInstance::SMOOTH
                    } else {
                        return None;
                    }
                }
                // An open boundary, or more than two faces meeting in one edge.
                (1, 1) | (3.., _) => EdgeInstance::SHARP,
                // Next to a zero-area triangle, so there is no reliable neighbor to compare with.
                _ => return None,
            };
            Some(EdgeInstance {
                p0: edge.p0.to_array(),
                p1: edge.p1.to_array(),
                n0: edge.normals[0].to_array(),
                n1: edge.normals[1].to_array(),
                kind,
            })
        })
        .collect()
}

/// Appends the intersection of a mesh with the world plane `dot(p, axis) = offset`, as line
/// segments in part-local coordinates.
pub(crate) fn section_contour(
    mesh: &MeshData,
    transform: &Mat4,
    axis: Vec3,
    offset: f32,
    out: &mut Vec<EdgeInstance>,
) {
    let height = |p: Vec3| transform.transform_point3(p).dot(axis) - offset;
    for tri in triangles(mesh) {
        let heights = tri.map(height);
        let mut hits = [Vec3::ZERO; 2];
        let mut count = 0;
        for k in 0..3 {
            let next = (k + 1) % 3;
            let (h0, h1) = (heights[k], heights[next]);
            if (h0 > 0.0) != (h1 > 0.0) && count < 2 {
                hits[count] = tri[k].lerp(tri[next], h0 / (h0 - h1));
                count += 1;
            }
        }
        if count == 2 && hits[0].distance_squared(hits[1]) > 1e-12 {
            out.push(EdgeInstance {
                p0: hits[0].to_array(),
                p1: hits[1].to_array(),
                n0: [0.0; 3],
                n1: [0.0; 3],
                kind: EdgeInstance::CONTOUR,
            });
        }
    }
}

#[cfg(test)]
pub(crate) mod test_support {
    use anvil_core::{Assembly, ColliderHint, Material, MeshData, Part, PartStats, Pose};

    pub fn box_mesh(min: [f32; 3], max: [f32; 3]) -> MeshData {
        let positions = (0..8)
            .map(|i| {
                [0, 1, 2].map(|axis| {
                    if i & (1 << axis) == 0 {
                        min[axis]
                    } else {
                        max[axis]
                    }
                })
            })
            .collect();
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let indices = quads
            .iter()
            .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
            .collect();
        MeshData::new(positions, indices)
    }

    /// Closed cylinder along Z with `segments` side faces.
    pub fn cylinder_mesh(radius: f32, height: f32, segments: u32) -> MeshData {
        let mut positions = vec![[0.0, 0.0, 0.0], [0.0, 0.0, height]];
        for i in 0..segments {
            let (s, c) = (i as f32 / segments as f32 * std::f32::consts::TAU).sin_cos();
            positions.push([radius * c, radius * s, 0.0]);
            positions.push([radius * c, radius * s, height]);
        }
        let mut indices = Vec::new();
        for i in 0..segments {
            let (a, b) = (2 + 2 * i, 2 + 2 * ((i + 1) % segments));
            indices.extend([
                [0, b, a],
                [1, a + 1, b + 1],
                [a, b, b + 1],
                [a, b + 1, a + 1],
            ]);
        }
        MeshData::new(positions, indices)
    }

    pub fn part(name: &str, mesh: MeshData, color: [f32; 4]) -> Part {
        let mut part = Part {
            name: name.into(),
            mesh,
            color,
            material: Material::default(),
            infill: 0.2,
            mass_override_g: None,
            is_payload: false,
            fixed: false,
            initial_pose: Pose::default(),
            collider_hint: ColliderHint::default(),
            explode_dir: None,
            print_up: None,
            stats: PartStats::default(),
        };
        part.recompute_stats();
        part
    }

    /// Stress of 1 in all triangles of `mesh` whose center is beyond `x`, and 0 in the others.
    ///
    /// Each face of a [`box_mesh`] that spans the X axis has one triangle in either half.
    pub fn stress_beyond(mesh: &MeshData, x: f32) -> Vec<f32> {
        let center = |tri: &[u32; 3]| tri.map(|i| mesh.positions[i as usize][0] / 3.0);
        mesh.indices
            .iter()
            .map(|tri| f32::from(center(tri).iter().sum::<f32>() > x))
            .collect()
    }

    pub fn assembly(parts: Vec<Part>) -> Assembly {
        Assembly {
            name: "test".into(),
            parts,
            ..Assembly::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::*;
    use super::*;
    use anvil_core::Pose;

    const GRAY: [f32; 4] = [0.6, 0.6, 0.6, 1.0];

    fn count(edges: &[EdgeInstance], kind: f32) -> usize {
        edges.iter().filter(|e| e.kind == kind).count()
    }

    #[test]
    fn test_meshes_are_closed_and_wind_outward() {
        for mesh in [
            box_mesh([0.0; 3], [2.0, 3.0, 4.0]),
            cylinder_mesh(5.0, 8.0, 32),
        ] {
            assert!(mesh.is_watertight_manifold());
            let center = Vec3::from(mesh.bounds().center());
            for [a, b, c] in triangles(&mesh) {
                assert!((b - a).cross(c - a).dot(a - center) > 0.0);
            }
        }
    }

    #[test]
    fn cube_keeps_flat_normals_and_twelve_edges() {
        let geometry = build_part_geometry(&part("cube", box_mesh([0.0; 3], [10.0; 3]), GRAY));
        assert_eq!(geometry.vertices.len(), 36);
        for v in &geometry.vertices {
            let n = Vec3::from(v.normal).abs();
            assert!((n.max_element() - 1.0).abs() < 1e-5, "blended normal {n}");
        }
        assert_eq!(geometry.edges.len(), 12);
        assert_eq!(count(&geometry.edges, EdgeInstance::SHARP), 12);
    }

    #[test]
    fn cylinder_is_smooth_around_and_sharp_at_the_rims() {
        let geometry = build_part_geometry(&part("cylinder", cylinder_mesh(10.0, 20.0, 32), GRAY));
        for v in &geometry.vertices {
            let n = Vec3::from(v.normal);
            if n.z.abs() < 0.5 {
                let radial = Vec3::from(v.position).with_z(0.0).normalize();
                assert!(n.dot(radial) > 0.999, "side normal {n} at {radial}");
            } else {
                assert!((n.z.abs() - 1.0).abs() < 1e-5, "cap normal {n}");
            }
        }
        assert_eq!(count(&geometry.edges, EdgeInstance::SHARP), 64);
        assert_eq!(count(&geometry.edges, EdgeInstance::SMOOTH), 32);
    }

    #[test]
    fn unshared_vertices_find_their_neighbors() {
        let shared = box_mesh([0.0; 3], [10.0; 3]);
        let soup: Vec<[f32; 3]> = triangles(&shared).flatten().map(|p| p.to_array()).collect();
        let indices = (0..soup.len() as u32 / 3)
            .map(|i| [3 * i, 3 * i + 1, 3 * i + 2])
            .collect();
        let geometry = build_part_geometry(&part("soup", MeshData::new(soup, indices), GRAY));
        assert_eq!(geometry.edges.len(), 12);
    }

    #[test]
    fn invalid_and_degenerate_triangles_are_skipped() {
        let mut broken = part("broken", box_mesh([0.0; 3], [10.0; 3]), GRAY);
        broken.mesh.indices.insert(0, [0, 0, 1]);
        broken.mesh.indices.insert(4, [0, 1, 999]);
        let geometry = build_part_geometry(&broken);
        assert_eq!(geometry.vertices.len(), 36);
        assert_eq!(geometry.sources, [1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13]);
        assert_eq!(count(&geometry.edges, EdgeInstance::SHARP), 12);
    }

    #[test]
    fn overhang_ignores_bed_contact_and_follows_the_pose() {
        let mut cube = part("cube", box_mesh([0.0; 3], [10.0; 3]), GRAY);
        cube.initial_pose = Pose::from_pos_euler_deg([0.0, 0.0, 30.0], [0.0; 3]);
        let flat = build_part_geometry(&cube);
        assert!(flat.vertices.iter().all(|v| v.overhang_deg < 0.0));

        cube.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [45.0, 0.0, 0.0]);
        let tilted = build_part_geometry(&cube);
        let steepest = tilted
            .vertices
            .iter()
            .map(|v| v.overhang_deg)
            .fold(-1.0, f32::max);
        assert!((steepest - 45.0).abs() < 0.1, "{steepest}");
    }

    #[test]
    fn faces_within_the_contact_tolerance_rest_on_the_bed() {
        // Overhang of a block that hangs `gap` above the lowest point of a foot next to it.
        let steepest = |gap: f32| {
            let mut mesh = box_mesh([0.0; 3], [5.0; 3]);
            let block = box_mesh([10.0, 0.0, gap], [15.0, 5.0, 5.0]);
            let base = mesh.positions.len() as u32;
            mesh.positions.extend(&block.positions);
            mesh.indices
                .extend(block.indices.iter().map(|tri| tri.map(|i| i + base)));
            build_part_geometry(&part("feet", mesh, GRAY))
                .vertices
                .iter()
                .map(|v| v.overhang_deg)
                .fold(-1.0, f32::max)
        };
        assert_eq!(steepest(0.9 * BED_CONTACT_TOLERANCE_MM), -1.0);
        assert!((steepest(1.1 * BED_CONTACT_TOLERANCE_MM) - 90.0).abs() < 0.1);

        // A chamfer that ends within the tolerance counts as contact as well, at any tilt.
        let mut chamfered = box_mesh([0.0; 3], [5.0; 3]);
        for p in chamfered.positions.iter_mut().filter(|p| p[0] > 0.0) {
            p[2] += 0.1;
        }
        let geometry = build_part_geometry(&part("tilted", chamfered, GRAY));
        assert!(geometry.vertices.iter().all(|v| v.overhang_deg < 0.0));
    }

    #[test]
    fn contour_traces_the_cut_outline() {
        let mesh = box_mesh([0.0; 3], [10.0; 3]);
        let length = |transform: &Mat4, axis: Vec3, offset: f32| -> f32 {
            let mut out = Vec::new();
            section_contour(&mesh, transform, axis, offset, &mut out);
            out.iter()
                .map(|e| Vec3::from(e.p0).distance(Vec3::from(e.p1)))
                .sum()
        };
        assert!((length(&Mat4::IDENTITY, Vec3::Z, 4.0) - 40.0).abs() < 1e-3);
        let lifted = Mat4::from_translation(Vec3::new(0.0, 0.0, 100.0));
        assert_eq!(length(&lifted, Vec3::Z, 4.0), 0.0);
        assert!((length(&lifted, Vec3::Z, 104.0) - 40.0).abs() < 1e-3);
    }
}
