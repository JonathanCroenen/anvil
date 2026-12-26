use glam::{Mat4, Vec3};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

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
        let mut acc = vec![Vec3::ZERO; self.positions.len()];
        for &[i0, i1, i2] in &self.indices {
            let (Some(&p0), Some(&p1), Some(&p2)) = (
                self.positions.get(i0 as usize),
                self.positions.get(i1 as usize),
                self.positions.get(i2 as usize),
            ) else {
                continue;
            };
            let v0 = Vec3::from(p0);
            let v1 = Vec3::from(p1);
            let v2 = Vec3::from(p2);
            let n = (v1 - v0).cross(v2 - v0);
            acc[i0 as usize] += n;
            acc[i1 as usize] += n;
            acc[i2 as usize] += n;
        }
        self.normals = acc
            .into_iter()
            .map(|n| {
                let len = n.length();
                if len > 1e-8 {
                    (n / len).to_array()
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
        let mut out = Self {
            positions,
            normals: Vec::new(),
            indices: self.indices.clone(),
        };
        out.recompute_normals();
        out
    }

    /// Exact signed volume (mm³) and center of mass (mm) via divergence theorem on tetrahedra.
    pub fn volume_and_com(&self) -> (f64, [f32; 3]) {
        let mut vol6 = 0.0_f64;
        let mut com_num = [0.0_f64; 3];
        for &[i0, i1, i2] in &self.indices {
            let p0 = self.positions[i0 as usize];
            let p1 = self.positions[i1 as usize];
            let p2 = self.positions[i2 as usize];
            let a = [p0[0] as f64, p0[1] as f64, p0[2] as f64];
            let b = [p1[0] as f64, p1[1] as f64, p1[2] as f64];
            let c = [p2[0] as f64, p2[1] as f64, p2[2] as f64];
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
                (com_num[0] / vol6) as f32,
                (com_num[1] / vol6) as f32,
                (com_num[2] / vol6) as f32,
            ];
            (vol.abs(), com)
        } else {
            (0.0, self.bounds().center())
        }
    }

    pub fn surface_area_mm2(&self) -> f64 {
        let mut area = 0.0_f64;
        for &[i0, i1, i2] in &self.indices {
            let v0 = Vec3::from(self.positions[i0 as usize]);
            let v1 = Vec3::from(self.positions[i1 as usize]);
            let v2 = Vec3::from(self.positions[i2 as usize]);
            area += 0.5 * (v1 - v0).cross(v2 - v0).length() as f64;
        }
        area
    }

    /// Checks topological 2-manifold watertightness: every directed edge has an exact opposite
    /// half-edge and every undirected edge is shared by exactly 2 triangles.
    pub fn is_watertight_manifold(&self) -> bool {
        if self.indices.is_empty() {
            return false;
        }
        let mut directed: HashMap<(u32, u32), u32> = HashMap::with_capacity(self.indices.len() * 3);
        for &[a, b, c] in &self.indices {
            if a == b || b == c || c == a {
                continue;
            }
            for (u, v) in [(a, b), (b, c), (c, a)] {
                *directed.entry((u, v)).or_insert(0) += 1;
            }
        }
        for (&(u, v), &count) in &directed {
            if count != 1 {
                return false;
            }
            if directed.get(&(v, u)).copied().unwrap_or(0) != 1 {
                return false;
            }
        }
        true
    }
}
