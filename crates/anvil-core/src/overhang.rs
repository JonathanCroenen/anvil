//! FDM overhang classification with mid-air floating-start detection.
//!
//! Computes an effective overhang angle (degrees from vertical, or `-1.0` when not downward-facing
//! or resting on the print bed) for every triangle of a mesh in a given print pose.
//!
//! Beyond the local surface slope `asin(-n.z)`, this module checks whether each slanted downward
//! planar patch actually has solid material beneath its lower boundary on the previous print layer.
//! Slanted undersides of cantilevered ledges, hanging wedges, or inverted tips that start in
//! mid-air with empty space below them cannot be built gradually from lower layers and are
//! promoted to `90.0°` (full unsupported overhang).

use crate::{BED_CONTACT_TOLERANCE_MM, MeshData};
use glam::{Mat4, Vec3};
use std::collections::HashMap;

/// Angle from vertical at or above which a downward face is already treated as a horizontal
/// ceiling (so mid-air slanted-start detection only needs to inspect slopes below this).
const CEILING_DEG: f32 = 80.0;
/// Minimum slope angle from vertical considered for slanted downward patch grouping.
const MIN_SLANT_DEG: f32 = 1.0;
/// Coplanarity cosine threshold (~5.7°) for merging adjacent downward triangles into one patch.
const COPLANAR_COS: f32 = 0.995;
/// Quantization grid for welding coincident triangle vertices (mm).
const WELD_MM: f64 = 1e-4;
/// Vertical step below the lower boundary to test previous-layer support (one FDM layer height).
const LAYER_STEP_MM: f32 = 0.15;
/// Small horizontal inward step along `-n_xy` so thin vertical walls are reliably hit.
const MIN_INWARD_MM: f32 = 0.12;
/// Maximum horizontal inward probe distance along `-n_xy` (covers supported arches up to ~80°).
const MAX_INWARD_MM: f32 = 1.2;
/// Distance above a patch's minimum Z within which a boundary edge counts as part of its bottom
/// starting edge.
const BOTTOM_EDGE_TOL_MM: f32 = 0.35;
/// Target sample spacing along bottom boundary edges (mm).
const EDGE_SAMPLE_STEP_MM: f32 = 1.5;
/// Maximum span that can bridge between two supported ends without flagging a floating start.
const MAX_EDGE_BRIDGE_MM: f32 = 15.0;
/// Minimum unsupported cantilever edge length (mm) needed to flag a floating mid-air start.
const MIN_CANTILEVER_MM: f32 = 1.0;

/// Per-triangle effective overhang angles and mid-air floating-start diagnostics for one part.
#[derive(Debug, Clone)]
pub struct MeshOverhangAnalysis {
    /// Effective overhang angle in degrees from vertical for each triangle in `mesh.indices`,
    /// or `-1.0` when the triangle is not downward-facing, is degenerate, or rests on the bed.
    /// Slanted patches whose lower boundary starts in mid-air are promoted to `90.0°`.
    pub effective_angles_deg: Vec<f32>,
    /// True for each triangle in `mesh.indices` that belongs to a slanted downward patch starting
    /// in mid-air with no solid material beneath its lower boundary.
    pub floating_start_triangles: Vec<bool>,
    /// Total surface area (mm²) of slanted downward triangles starting in mid-air.
    pub floating_start_area_mm2: f64,
    /// Lowest Z coordinate (mm, in the evaluated pose) of any slanted floating-start patch.
    pub lowest_floating_start_z_mm: Option<f32>,
}

struct WorldTri {
    index: usize,
    verts: [Vec3; 3],
    welded: [u32; 3],
    normal: Vec3,
    area: f32,
    xy_min: [f32; 2],
    xy_max: [f32; 2],
    max_z: f32,
}

/// Analyzes overhangs of `mesh` after transforming it by `pose`, with the build plate at `min_z`.
pub fn analyze_mesh_overhangs(
    mesh: &MeshData,
    pose: &Mat4,
    min_z: f32,
) -> MeshOverhangAnalysis {
    let n_tris = mesh.indices.len();
    let mut effective_angles_deg = vec![-1.0_f32; n_tris];
    let mut floating_start_triangles = vec![false; n_tris];

    if n_tris == 0 || mesh.positions.is_empty() {
        return MeshOverhangAnalysis {
            effective_angles_deg,
            floating_start_triangles,
            floating_start_area_mm2: 0.0,
            lowest_floating_start_z_mm: None,
        };
    }

    // Transform positions once into the evaluated print pose.
    let positions: Vec<Vec3> = mesh
        .positions
        .iter()
        .map(|&p| pose.transform_point3(Vec3::from(p)))
        .collect();

    // Weld vertices and check whether the mesh is closed before deciding winding orientation.
    let mut weld_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(positions.len());
    let mut weld = |p: Vec3| -> u32 {
        let key = p
            .to_array()
            .map(|v| (f64::from(v) / WELD_MM).round() as i64);
        let next = weld_map.len() as u32;
        *weld_map.entry(key).or_insert(next)
    };

    let ref_pt = positions[0].as_dvec3();
    let mut signed_vol6 = 0.0_f64;
    let mut edge_use_count: HashMap<(u32, u32), u32> = HashMap::with_capacity(n_tris * 3 / 2);
    let mut raw_tris: Vec<(usize, [Vec3; 3], [u32; 3])> = Vec::with_capacity(n_tris);

    for (index, &tri) in mesh.indices.iter().enumerate() {
        let (Some(&a), Some(&b), Some(&c)) = (
            positions.get(tri[0] as usize),
            positions.get(tri[1] as usize),
            positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        let verts = [a, b, c];
        let welded = verts.map(&mut weld);
        if welded[0] == welded[1] || welded[1] == welded[2] || welded[2] == welded[0] {
            continue;
        }
        let ra = a.as_dvec3() - ref_pt;
        let rb = b.as_dvec3() - ref_pt;
        let rc = c.as_dvec3() - ref_pt;
        signed_vol6 += ra.dot(rb.cross(rc));

        for k in 0..3 {
            let u = welded[k];
            let v = welded[(k + 1) % 3];
            let key = if u < v { (u, v) } else { (v, u) };
            *edge_use_count.entry(key).or_insert(0) += 1;
        }
        raw_tris.push((index, verts, welded));
    }

    // Point-in-solid parity raycasting and inside-out detection both require a closed shell.
    let is_closed = !raw_tris.is_empty() && edge_use_count.values().all(|&count| count % 2 == 0);
    let flip = is_closed && signed_vol6 < 0.0;

    let mut tris = Vec::with_capacity(raw_tris.len());
    for (index, raw_verts, raw_welded) in raw_tris {
        let verts = if flip {
            [raw_verts[0], raw_verts[2], raw_verts[1]]
        } else {
            raw_verts
        };
        let welded = if flip {
            [raw_welded[0], raw_welded[2], raw_welded[1]]
        } else {
            raw_welded
        };
        let cross = (verts[1] - verts[0]).cross(verts[2] - verts[0]);
        let mag = cross.length();
        if mag <= 1e-9 || !mag.is_finite() {
            continue;
        }
        let normal = cross / mag;
        let area = 0.5 * mag;

        // Baseline geometric overhang angle (matching bed-contact exclusion).
        let down = -normal.z;
        let on_bed = verts
            .iter()
            .all(|v| v.z <= min_z + BED_CONTACT_TOLERANCE_MM);
        if down > 0.0 && !on_bed {
            effective_angles_deg[index] = down.min(1.0).asin().to_degrees();
        }

        let xy_min = [
            verts[0].x.min(verts[1].x).min(verts[2].x),
            verts[0].y.min(verts[1].y).min(verts[2].y),
        ];
        let xy_max = [
            verts[0].x.max(verts[1].x).max(verts[2].x),
            verts[0].y.max(verts[1].y).max(verts[2].y),
        ];
        let max_z = verts[0].z.max(verts[1].z).max(verts[2].z);

        tris.push(WorldTri {
            index,
            verts,
            welded,
            normal,
            area,
            xy_min,
            xy_max,
            max_z,
        });
    }

    if !is_closed {
        return MeshOverhangAnalysis {
            effective_angles_deg,
            floating_start_triangles,
            floating_start_area_mm2: 0.0,
            lowest_floating_start_z_mm: None,
        };
    }

    // Build adjacency among slanted downward-facing triangles (1°..80°, not resting on bed).
    let mut slanted_ids = Vec::new();
    let mut edge_to_slanted: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, tri) in tris.iter().enumerate() {
        let angle = effective_angles_deg[tri.index];
        if (MIN_SLANT_DEG..CEILING_DEG).contains(&angle) {
            slanted_ids.push(ti);
            for k in 0..3 {
                let u = tri.welded[k];
                let v = tri.welded[(k + 1) % 3];
                let key = if u < v { (u, v) } else { (v, u) };
                edge_to_slanted.entry(key).or_default().push(ti);
            }
        }
    }

    if slanted_ids.is_empty() {
        return MeshOverhangAnalysis {
            effective_angles_deg,
            floating_start_triangles,
            floating_start_area_mm2: 0.0,
            lowest_floating_start_z_mm: None,
        };
    }

    // Group adjacent coplanar slanted downward triangles into planar patches.
    let mut visited = vec![false; tris.len()];
    let mut patches: Vec<Vec<usize>> = Vec::new();
    let mut stack = Vec::new();

    for &start in &slanted_ids {
        if visited[start] {
            continue;
        }
        let n0 = tris[start].normal;
        let mut patch = Vec::new();
        stack.push(start);
        visited[start] = true;
        while let Some(cur) = stack.pop() {
            patch.push(cur);
            let w = tris[cur].welded;
            for k in 0..3 {
                let u = w[k];
                let v = w[(k + 1) % 3];
                let key = if u < v { (u, v) } else { (v, u) };
                if let Some(neighbors) = edge_to_slanted.get(&key) {
                    for &nb in neighbors {
                        if !visited[nb] && tris[nb].normal.dot(n0) >= COPLANAR_COS {
                            visited[nb] = true;
                            stack.push(nb);
                        }
                    }
                }
            }
        }
        patches.push(patch);
    }

    // Build a lightweight 2D XY grid over all triangles for fast vertical-ray point-in-solid tests.
    let grid = XyTriGrid::new(&tris);

    let mut floating_start_area_mm2 = 0.0_f64;
    let mut lowest_floating_start_z_mm: Option<f32> = None;

    for patch in patches {
        let mut patch_min_z = f32::INFINITY;
        let mut lowest_vertex = Vec3::ZERO;
        let mut normal_sum = Vec3::ZERO;
        let mut edge_counts: HashMap<(u32, u32), (u32, Vec3, Vec3)> = HashMap::new();

        for &ti in &patch {
            let tri = &tris[ti];
            normal_sum += tri.normal * tri.area;
            for &v in &tri.verts {
                if v.z < patch_min_z {
                    patch_min_z = v.z;
                    lowest_vertex = v;
                }
            }
            for k in 0..3 {
                let u = tri.welded[k];
                let v = tri.welded[(k + 1) % 3];
                let key = if u < v { (u, v) } else { (v, u) };
                edge_counts
                    .entry(key)
                    .and_modify(|e| e.0 += 1)
                    .or_insert((1, tri.verts[k], tri.verts[(k + 1) % 3]));
            }
        }

        // Patches that start on the print bed are supported directly by the bed.
        if patch_min_z <= min_z + BED_CONTACT_TOLERANCE_MM {
            continue;
        }

        let Some(patch_normal) = normal_sum.try_normalize() else {
            continue;
        };
        let angle_deg = (-patch_normal.z).clamp(0.0, 1.0).asin().to_degrees();
        let n_xy = Vec3::new(patch_normal.x, patch_normal.y, 0.0);
        let inward_xy = (-n_xy).normalize_or_zero();
        let d_slope = (LAYER_STEP_MM * angle_deg.to_radians().tan() + 0.06)
            .clamp(MIN_INWARD_MM, MAX_INWARD_MM);

        let is_supported_point = |p: Vec3| -> bool {
            let z = p.z - LAYER_STEP_MM;
            if z <= min_z - 1e-3 {
                return true;
            }
            // Check straight down, a small inward step (for thin walls), and the slope-projected
            // inward step (for steep supported arches/cones).
            let p0 = Vec3::new(p.x, p.y, z);
            if grid.is_inside(&tris, p0) {
                return true;
            }
            if inward_xy.length_squared() > 0.5 {
                let p1 = Vec3::new(
                    p.x + inward_xy.x * MIN_INWARD_MM,
                    p.y + inward_xy.y * MIN_INWARD_MM,
                    z,
                );
                if grid.is_inside(&tris, p1) {
                    return true;
                }
                if (d_slope - MIN_INWARD_MM).abs() > 0.02 {
                    let p2 = Vec3::new(
                        p.x + inward_xy.x * d_slope,
                        p.y + inward_xy.y * d_slope,
                        z,
                    );
                    if grid.is_inside(&tris, p2) {
                        return true;
                    }
                }
            }
            false
        };

        // Collect boundary edges lying along the bottom starting rim of the patch.
        let mut bottom_edges: Vec<(Vec3, Vec3, f32)> = Vec::new();
        for &(count, a, b) in edge_counts.values() {
            if count == 1
                && a.z <= patch_min_z + BOTTOM_EDGE_TOL_MM
                && b.z <= patch_min_z + BOTTOM_EDGE_TOL_MM
            {
                let len = a.distance(b);
                if len > 1e-4 {
                    bottom_edges.push((a, b, len));
                }
            }
        }

        let is_floating_start = if bottom_edges.is_empty() {
            // Sharp downward tip (e.g. inverted cone/pyramid): unsupported if nothing lies beneath
            // the lowest vertex.
            !is_supported_point(lowest_vertex)
        } else {
            let mut total_len = 0.0_f32;
            let mut unbridged_unsupported_len = 0.0_f32;
            let mut has_cantilever = false;

            for &(a, b, len) in &bottom_edges {
                total_len += len;
                let samples = ((len / EDGE_SAMPLE_STEP_MM).ceil() as usize).clamp(3, 24);
                let mut unsupported = 0usize;
                for s in 0..samples {
                    let t = (s as f32 + 0.5) / samples as f32;
                    let pt = a.lerp(b, t);
                    if !is_supported_point(pt) {
                        unsupported += 1;
                    }
                }
                let unsup_frac = unsupported as f32 / samples as f32;
                if unsup_frac <= 0.0 {
                    continue;
                }
                // A short edge whose both ends sit on solid walls is bridged, not a floating
                // cantilever. Probe just outside each endpoint along the edge's own tangent so
                // corners meeting a side wall register as anchored.
                let dir = (b - a) / len;
                let end_a_anchored =
                    is_supported_point(a) || is_supported_point(a - dir * MIN_INWARD_MM);
                let end_b_anchored =
                    is_supported_point(b) || is_supported_point(b + dir * MIN_INWARD_MM);
                let bridged = len <= MAX_EDGE_BRIDGE_MM && end_a_anchored && end_b_anchored;
                if !bridged {
                    let unsup_len = len * unsup_frac;
                    unbridged_unsupported_len += unsup_len;
                    if unsup_len >= MIN_CANTILEVER_MM && (!end_a_anchored || !end_b_anchored) {
                        has_cantilever = true;
                    }
                }
            }

            let majority_unsupported =
                total_len > 1e-4 && (unbridged_unsupported_len / total_len) >= 0.5;
            majority_unsupported || has_cantilever
        };

        if is_floating_start {
            for &ti in &patch {
                let tri = &tris[ti];
                effective_angles_deg[tri.index] = 90.0;
                floating_start_triangles[tri.index] = true;
                floating_start_area_mm2 += f64::from(tri.area);
            }
            lowest_floating_start_z_mm = Some(
                lowest_floating_start_z_mm.map_or(patch_min_z, |prev| prev.min(patch_min_z)),
            );
        }
    }

    MeshOverhangAnalysis {
        effective_angles_deg,
        floating_start_triangles,
        floating_start_area_mm2,
        lowest_floating_start_z_mm,
    }
}

/// Uniform 2D XY grid indexing triangles for fast vertical point-in-solid raycasts.
struct XyTriGrid {
    origin: [f32; 2],
    inv_cell: [f32; 2],
    dims: [usize; 2],
    cells: Vec<Vec<usize>>,
}

impl XyTriGrid {
    fn new(tris: &[WorldTri]) -> Self {
        let mut min_xy = [f32::INFINITY; 2];
        let mut max_xy = [f32::NEG_INFINITY; 2];
        for t in tris {
            for axis in 0..2 {
                min_xy[axis] = min_xy[axis].min(t.xy_min[axis]);
                max_xy[axis] = max_xy[axis].max(t.xy_max[axis]);
            }
        }
        let target = ((tris.len() as f32).sqrt() * 0.5).clamp(4.0, 64.0) as usize;
        let mut dims = [target, target];
        let mut inv_cell = [1.0_f32; 2];
        for axis in 0..2 {
            let span = (max_xy[axis] - min_xy[axis]).max(1e-3);
            dims[axis] = target.max(1);
            inv_cell[axis] = dims[axis] as f32 / span;
        }
        let mut cells = vec![Vec::new(); dims[0] * dims[1]];
        for (ti, t) in tris.iter().enumerate() {
            let x0 = (((t.xy_min[0] - min_xy[0]) * inv_cell[0]).floor() as isize)
                .clamp(0, dims[0] as isize - 1) as usize;
            let x1 = (((t.xy_max[0] - min_xy[0]) * inv_cell[0]).floor() as isize)
                .clamp(0, dims[0] as isize - 1) as usize;
            let y0 = (((t.xy_min[1] - min_xy[1]) * inv_cell[1]).floor() as isize)
                .clamp(0, dims[1] as isize - 1) as usize;
            let y1 = (((t.xy_max[1] - min_xy[1]) * inv_cell[1]).floor() as isize)
                .clamp(0, dims[1] as isize - 1) as usize;
            for y in y0..=y1 {
                for x in x0..=x1 {
                    cells[y * dims[0] + x].push(ti);
                }
            }
        }
        Self {
            origin: min_xy,
            inv_cell,
            dims,
            cells,
        }
    }

    /// Tests whether `point` lies inside the closed mesh by casting slightly tilted `+Z` rays
    /// through the triangle column containing `point`'s XY cell.
    fn is_inside(&self, tris: &[WorldTri], point: Vec3) -> bool {
        let cx = ((point.x - self.origin[0]) * self.inv_cell[0]).floor() as isize;
        let cy = ((point.y - self.origin[1]) * self.inv_cell[1]).floor() as isize;
        if cx < 0 || cy < 0 || cx >= self.dims[0] as isize || cy >= self.dims[1] as isize {
            return false;
        }
        let candidates = &self.cells[cy as usize * self.dims[0] + cx as usize];
        if candidates.is_empty() {
            return false;
        }

        // Fast path: one slightly irrational-tilted +Z ray; if any hit grazes an edge, take the
        // majority vote across 3 jittered rays so axis-aligned boxes never miscount.
        let primary = Vec3::new(1.37e-4, 1.91e-4, 1.0);
        match parity_ray(tris, candidates, point, primary) {
            RayParity::Clean(inside) => inside,
            RayParity::Grazing => {
                let rays = [
                    Vec3::new(3.11e-4, -2.27e-4, 1.0),
                    Vec3::new(-2.71e-4, 3.53e-4, 1.0),
                    Vec3::new(-1.83e-4, -3.17e-4, 1.0),
                ];
                let mut inside_votes = 0u8;
                for dir in rays {
                    if parity_ray_strict(tris, candidates, point, dir) {
                        inside_votes += 1;
                    }
                }
                inside_votes >= 2
            }
        }
    }
}

enum RayParity {
    Clean(bool),
    Grazing,
}

fn parity_ray(tris: &[WorldTri], candidates: &[usize], origin: Vec3, dir: Vec3) -> RayParity {
    const EDGE_EPS: f32 = 1e-4;
    let mut hits = 0u32;
    for &ti in candidates {
        let t = &tris[ti];
        if t.max_z < origin.z {
            continue;
        }
        if let Some((u, v)) = ray_triangle_uv(origin, dir, t.verts) {
            if u < EDGE_EPS || v < EDGE_EPS || (u + v) > 1.0 - EDGE_EPS {
                return RayParity::Grazing;
            }
            hits += 1;
        }
    }
    RayParity::Clean(hits % 2 == 1)
}

fn parity_ray_strict(tris: &[WorldTri], candidates: &[usize], origin: Vec3, dir: Vec3) -> bool {
    let mut hits = 0u32;
    for &ti in candidates {
        let t = &tris[ti];
        if t.max_z < origin.z {
            continue;
        }
        if ray_triangle_uv(origin, dir, t.verts).is_some() {
            hits += 1;
        }
    }
    hits % 2 == 1
}

/// Möller–Trumbore ray-triangle intersection returning barycentric `(u, v)` for hits with `t > 0`.
fn ray_triangle_uv(origin: Vec3, dir: Vec3, [v0, v1, v2]: [Vec3; 3]) -> Option<(f32, f32)> {
    const EPS: f32 = 1e-7;
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let h = dir.cross(e2);
    let a = e1.dot(h);
    if a.abs() < EPS {
        return None;
    }
    let f = 1.0 / a;
    let s = origin - v0;
    let u = f * s.dot(h);
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = f * dir.dot(q);
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = f * e2.dot(q);
    (t > EPS).then_some((u, v))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed convex/watertight box spanning `[x0..x1] x [y0..y1] x [z0..z1]`.
    fn box_mesh(x0: f32, x1: f32, y0: f32, y1: f32, z0: f32, z1: f32) -> MeshData {
        let positions = vec![
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ];
        let indices = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ];
        MeshData::new(positions, indices)
    }

    /// Extrudes a closed 2D CCW polygon in the Y-Z plane along X from `x0` to `x1`.
    fn extrude_yz(poly: &[[f32; 2]], x0: f32, x1: f32) -> MeshData {
        let n = poly.len() as u32;
        let mut positions = Vec::with_capacity(poly.len() * 2);
        for &[y, z] in poly {
            positions.push([x0, y, z]);
        }
        for &[y, z] in poly {
            positions.push([x1, y, z]);
        }
        let mut indices = Vec::new();
        // Side quads (outward normal in Y-Z plane)
        for i in 0..n {
            let next = (i + 1) % n;
            indices.push([i, next, n + next]);
            indices.push([i, n + next, n + i]);
        }
        // Caps (fan triangulation for convex/star polygons)
        for i in 1..(n - 1) {
            indices.push([0, i + 1, i]);
            indices.push([n, n + i, n + i + 1]);
        }
        MeshData::new(positions, indices)
    }

    /// Inverted pyramid hanging from a wide top square at `z_top` down to a sharp apex at `z_tip`.
    fn inverted_pyramid(half_w: f32, z_tip: f32, z_top: f32) -> MeshData {
        let positions = vec![
            [0.0, 0.0, z_tip],
            [-half_w, -half_w, z_top],
            [half_w, -half_w, z_top],
            [half_w, half_w, z_top],
            [-half_w, half_w, z_top],
        ];
        let indices = vec![
            [0, 2, 1],
            [0, 3, 2],
            [0, 4, 3],
            [0, 1, 4],
            [1, 2, 3],
            [1, 3, 4],
        ];
        MeshData::new(positions, indices)
    }

    #[test]
    fn floating_slanted_wedge_is_promoted_to_full_overhang() {
        // Floating wedge at z = 11..16 with a 67° slanted underside (no solid beneath z = 11).
        // Even though the slope is 67° (or even 35°), its lower edge starts in mid-air.
        for angle_deg in [35.0_f32, 67.0] {
            let dz = 3.0_f32;
            let dy = dz * angle_deg.to_radians().tan();
            let poly = [[0.0, 11.0], [0.0, 16.0], [-dy, 16.0], [-dy, 11.0 + dz]];
            let wedge = extrude_yz(&poly, 0.0, 5.0);
            let analysis = analyze_mesh_overhangs(&wedge, &Mat4::IDENTITY, 0.0);
            assert!(
                analysis.floating_start_area_mm2 > 10.0,
                "angle {angle_deg}° floating wedge must be flagged: {analysis:?}"
            );
            assert!(
                (analysis.lowest_floating_start_z_mm.unwrap() - 11.0).abs() < 1e-3,
                "{analysis:?}"
            );
            for (&is_float, &eff) in analysis
                .floating_start_triangles
                .iter()
                .zip(&analysis.effective_angles_deg)
            {
                if is_float {
                    assert_eq!(eff, 90.0);
                }
            }
        }
    }

    #[test]
    fn supported_chamfer_on_vertical_wall_keeps_its_true_slope() {
        // Vertical wall from z=0..10 (thickness 0.8 mm — thin wall!), then 45° flare from z=10..14.
        let poly = [
            [0.0, 0.0],
            [0.8, 0.0],
            [0.8, 16.0],
            [-4.0, 16.0],
            [-4.0, 14.0],
            [0.0, 10.0],
        ];
        let mesh = extrude_yz(&poly, 0.0, 20.0);
        let analysis = analyze_mesh_overhangs(&mesh, &Mat4::IDENTITY, 0.0);
        assert_eq!(
            analysis.floating_start_area_mm2, 0.0,
            "supported 45° chamfer on thin 0.8 mm wall must NOT be flagged: {analysis:?}"
        );
        let max_angle = analysis
            .effective_angles_deg
            .iter()
            .copied()
            .fold(-1.0_f32, f32::max);
        assert!((max_angle - 45.0).abs() < 0.2, "got {max_angle}");
    }

    #[test]
    fn bottom_chamfer_resting_on_bed_is_never_a_floating_start() {
        let poly = [
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 10.0],
            [-2.0, 10.0],
            [-2.0, 2.0],
        ];
        let mesh = extrude_yz(&poly, 0.0, 20.0);
        let analysis = analyze_mesh_overhangs(&mesh, &Mat4::IDENTITY, 0.0);
        assert_eq!(analysis.floating_start_area_mm2, 0.0);
    }

    #[test]
    fn hanging_inverted_pyramid_tip_even_at_30_deg_is_promoted_to_90() {
        // 30° from vertical -> half_w = tan(30°) * 10 = 5.77 mm, hanging at z = 10..20.
        let pyramid = inverted_pyramid(10.0 * 30.0_f32.to_radians().tan(), 10.0, 20.0);
        let analysis = analyze_mesh_overhangs(&pyramid, &Mat4::IDENTITY, 0.0);
        assert!(
            analysis.floating_start_area_mm2 > 100.0,
            "hanging 30° pyramid tip must be flagged: {analysis:?}"
        );
        assert!(
            (analysis.lowest_floating_start_z_mm.unwrap() - 10.0).abs() < 1e-3,
            "{analysis:?}"
        );
        let max_angle = analysis
            .effective_angles_deg
            .iter()
            .copied()
            .fold(-1.0_f32, f32::max);
        assert_eq!(max_angle, 90.0);
    }

    #[test]
    fn plain_box_on_bed_has_zero_overhangs() {
        let cube = box_mesh(0.0, 20.0, 0.0, 20.0, 0.0, 20.0);
        let analysis = analyze_mesh_overhangs(&cube, &Mat4::IDENTITY, 0.0);
        assert_eq!(analysis.floating_start_area_mm2, 0.0);
        assert!(analysis.effective_angles_deg.iter().all(|&a| a < 0.0));
    }
}
