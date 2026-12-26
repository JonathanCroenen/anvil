use glam::{DVec3, Mat4, Vec3};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, JsonSchema)]
pub struct Aabb3 {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

impl Aabb3 {
    pub fn empty() -> Self {
        Self {
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
        }
    }

    pub fn is_valid(&self) -> bool {
        self.min[0] <= self.max[0] && self.min[1] <= self.max[1] && self.min[2] <= self.max[2]
    }

    pub fn expand_point(&mut self, p: [f32; 3]) {
        for (i, &coord) in p.iter().enumerate() {
            self.min[i] = self.min[i].min(coord);
            self.max[i] = self.max[i].max(coord);
        }
    }

    pub fn union(&self, other: &Aabb3) -> Aabb3 {
        if !self.is_valid() {
            return *other;
        }
        if !other.is_valid() {
            return *self;
        }
        Aabb3 {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }

    pub fn size(&self) -> [f32; 3] {
        if !self.is_valid() {
            return [0.0; 3];
        }
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    pub fn center(&self) -> [f32; 3] {
        if !self.is_valid() {
            return [0.0; 3];
        }
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }

    pub fn diagonal(&self) -> f32 {
        let s = self.size();
        (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt()
    }
}

/// Triangle mesh in millimeters, Z-up right-handed coordinates.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MeshData {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<[u32; 3]>,
}

impl MeshData {
    pub fn new(positions: Vec<[f32; 3]>, indices: Vec<[u32; 3]>) -> Self {
        let mut mesh = Self {
            positions,
            normals: Vec::new(),
            indices,
        };
        mesh.recompute_normals();
        mesh
    }

    /// Computes area-weighted vertex normals (smooth across shared vertices).
    pub fn recompute_normals(&mut self) {
        let mut acc = vec![DVec3::ZERO; self.positions.len()];
        for &[i0, i1, i2] in &self.indices {
            let (Some(&p0), Some(&p1), Some(&p2)) = (
                self.positions.get(i0 as usize),
                self.positions.get(i1 as usize),
                self.positions.get(i2 as usize),
            ) else {
                continue;
            };
            let v0 = DVec3::new(f64::from(p0[0]), f64::from(p0[1]), f64::from(p0[2]));
            let v1 = DVec3::new(f64::from(p1[0]), f64::from(p1[1]), f64::from(p1[2]));
            let v2 = DVec3::new(f64::from(p2[0]), f64::from(p2[1]), f64::from(p2[2]));
            let n = (v1 - v0).cross(v2 - v0);
            acc[i0 as usize] += n;
            acc[i1 as usize] += n;
            acc[i2 as usize] += n;
        }
        self.normals = acc
            .into_iter()
            .map(|n| {
                let len = n.length();
                if len > 1e-18 {
                    let u = n / len;
                    [u.x as f32, u.y as f32, u.z as f32]
                } else {
                    [0.0, 0.0, 1.0]
                }
            })
            .collect();
    }

    pub fn bounds(&self) -> Aabb3 {
        let mut aabb = Aabb3::empty();
        for &p in &self.positions {
            aabb.expand_point(p);
        }
        aabb
    }

    pub fn transformed(&self, mat: Mat4) -> Self {
        let positions: Vec<[f32; 3]> = self
            .positions
            .iter()
            .map(|&p| mat.transform_point3(Vec3::from(p)).to_array())
            .collect();
        let indices = if mat.determinant() < 0.0 {
            self.indices.iter().map(|&[a, b, c]| [a, c, b]).collect()
        } else {
            self.indices.clone()
        };
        let mut out = Self {
            positions,
            normals: Vec::new(),
            indices,
        };
        out.recompute_normals();
        out
    }

    /// Exact unsigned volume (mm³) and center of mass (mm) via divergence theorem on tetrahedra
    /// anchored at the mesh's first vertex to avoid far-from-origin cancellation.
    pub fn volume_and_com(&self) -> (f64, [f32; 3]) {
        let Some(&origin) = self.positions.first() else {
            return (0.0, [0.0; 3]);
        };
        let ref_p = [
            f64::from(origin[0]),
            f64::from(origin[1]),
            f64::from(origin[2]),
        ];
        let mut vol6 = 0.0_f64;
        let mut com_num = [0.0_f64; 3];
        for &[i0, i1, i2] in &self.indices {
            let (Some(&p0), Some(&p1), Some(&p2)) = (
                self.positions.get(i0 as usize),
                self.positions.get(i1 as usize),
                self.positions.get(i2 as usize),
            ) else {
                continue;
            };
            let a = [
                f64::from(p0[0]) - ref_p[0],
                f64::from(p0[1]) - ref_p[1],
                f64::from(p0[2]) - ref_p[2],
            ];
            let b = [
                f64::from(p1[0]) - ref_p[0],
                f64::from(p1[1]) - ref_p[1],
                f64::from(p1[2]) - ref_p[2],
            ];
            let c = [
                f64::from(p2[0]) - ref_p[0],
                f64::from(p2[1]) - ref_p[1],
                f64::from(p2[2]) - ref_p[2],
            ];
            let cross = [
                b[1] * c[2] - b[2] * c[1],
                b[2] * c[0] - b[0] * c[2],
                b[0] * c[1] - b[1] * c[0],
            ];
            let det = a[0] * cross[0] + a[1] * cross[1] + a[2] * cross[2];
            vol6 += det;
            for k in 0..3 {
                com_num[k] += det * (a[k] + b[k] + c[k]) * 0.25;
            }
        }
        let vol = vol6 / 6.0;
        if vol6.abs() > 1e-12 {
            let com = [
                (com_num[0] / vol6 + ref_p[0]) as f32,
                (com_num[1] / vol6 + ref_p[1]) as f32,
                (com_num[2] / vol6 + ref_p[2]) as f32,
            ];
            (vol.abs(), com)
        } else {
            (0.0, self.bounds().center())
        }
    }

    pub fn surface_area_mm2(&self) -> f64 {
        let mut area = 0.0_f64;
        for &[i0, i1, i2] in &self.indices {
            let (Some(&p0), Some(&p1), Some(&p2)) = (
                self.positions.get(i0 as usize),
                self.positions.get(i1 as usize),
                self.positions.get(i2 as usize),
            ) else {
                continue;
            };
            let v0 = DVec3::new(f64::from(p0[0]), f64::from(p0[1]), f64::from(p0[2]));
            let v1 = DVec3::new(f64::from(p1[0]), f64::from(p1[1]), f64::from(p1[2]));
            let v2 = DVec3::new(f64::from(p2[0]), f64::from(p2[1]), f64::from(p2[2]));
            area += 0.5 * (v1 - v0).cross(v2 - v0).length();
        }
        area
    }

    /// Checks topological 2-manifold watertightness: every triangle is valid and non-degenerate,
    /// every directed half-edge appears once with an opposite half-edge, and every used vertex has
    /// a single closed triangle fan (rejecting pinch/bowtie vertices).
    pub fn is_watertight_manifold(&self) -> bool {
        if self.indices.is_empty() || self.positions.is_empty() {
            return false;
        }
        let n_verts = self.positions.len();
        let mut directed: HashMap<(u32, u32), u32> = HashMap::with_capacity(self.indices.len() * 3);
        // For each vertex v, maps outgoing neighbor u -> next outgoing neighbor w in the same face (v, u, w).
        let mut next_around: HashMap<u32, HashMap<u32, u32>> = HashMap::new();
        for &[a, b, c] in &self.indices {
            if a == b || b == c || c == a {
                return false;
            }
            if a as usize >= n_verts || b as usize >= n_verts || c as usize >= n_verts {
                return false;
            }
            for (u, v, w) in [(a, b, c), (b, c, a), (c, a, b)] {
                let count = directed.entry((u, v)).or_insert(0);
                *count += 1;
                if *count > 1 {
                    return false;
                }
                if next_around.entry(u).or_default().insert(v, w).is_some() {
                    return false;
                }
            }
        }
        if directed.is_empty() {
            return false;
        }
        for &(u, v) in directed.keys() {
            if directed.get(&(v, u)).copied().unwrap_or(0) != 1 {
                return false;
            }
        }
        // Verify each vertex has a single cycle around its incident faces.
        for adj in next_around.values() {
            let Some(&start) = adj.keys().next() else {
                return false;
            };
            let mut visited = HashSet::with_capacity(adj.len());
            let mut cur = start;
            while visited.insert(cur) {
                let Some(&next) = adj.get(&cur) else {
                    return false;
                };
                cur = next;
            }
            if cur != start || visited.len() != adj.len() {
                return false;
            }
        }
        true
    }
}
