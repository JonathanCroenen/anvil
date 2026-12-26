//! Value-semantics wrappers around the `manifold3d` kernel.
//!
//! All lengths are millimeters, all angles are degrees, and Z is up. Every operation returns a
//! new value and leaves its inputs untouched.

use anvil_core::{ColliderHint, GearMeta, MeshData};
use anyhow::{Result, bail, ensure};
use glam::{DAffine3, DMat3, DVec2, DVec3};
use manifold3d::{CrossSection, ExecutionContext, FillRule, JoinType, Manifold};
use std::f64::consts::{PI, TAU};

/// Largest accepted segment count for a full circle.
pub const MAX_SEGMENTS: u32 = 512;
/// Largest accepted number of intermediate slices in an extrusion.
pub const MAX_DIVISIONS: u32 = 1000;
/// Largest triangle count a single solid may reach.
pub const MAX_TRIANGLES: usize = 2_000_000;
/// Largest vertex count a single 2D profile may hold.
pub const MAX_PROFILE_VERTICES: usize = 100_000;
/// Largest contour count a single 2D profile may hold.
pub const MAX_PROFILE_CONTOURS: usize = 10_000;
/// Maximum total convex hulls preserved when unioning a compound collider with other solids.
pub const MAX_COMPOUND_UNION_HULLS: usize = 512;

/// Tolerance (mm) used when checking whether a boolean operand stays clear of gear teeth.
const GEAR_ZONE_EPS: f64 = 1e-4;

/// Chord error targeted by [`default_segments`], well below FDM resolution.
const CHORD_TOLERANCE_MM: f64 = 0.02;
/// Twist per slice used when an extrusion does not specify its divisions.
const AUTO_TWIST_STEP_DEG: f64 = 2.0;

/// Segment count for a full circle of `radius` that keeps the chord error printable.
pub fn default_segments(radius: f64) -> u32 {
    let ratio = (1.0 - CHORD_TOLERANCE_MM / radius).clamp(-1.0, 1.0);
    let n = (PI / ratio.acos()).ceil();
    (n.clamp(24.0, 128.0) as u32).next_multiple_of(4)
}

fn segments_or_default(segs: Option<u32>, radius: f64) -> Result<u32> {
    let n = segs.unwrap_or_else(|| default_segments(radius));
    ensure!(
        (3..=MAX_SEGMENTS).contains(&n),
        "`segs` must be between 3 and {MAX_SEGMENTS}, got {n}"
    );
    Ok(n)
}

fn ensure_positive(values: &[(&str, f64)]) -> Result<()> {
    for (name, v) in values {
        ensure!(
            v.is_finite() && *v > 0.0,
            "`{name}` must be greater than 0, got {v}"
        );
    }
    Ok(())
}

/// Sine and cosine of an angle in degrees, exact at multiples of 90°.
fn sin_cos_deg(deg: f64) -> (f64, f64) {
    match deg.rem_euclid(360.0) {
        0.0 => (0.0, 1.0),
        90.0 => (1.0, 0.0),
        180.0 => (0.0, -1.0),
        270.0 => (-1.0, 0.0),
        r => r.to_radians().sin_cos(),
    }
}

/// Rotation about the fixed world X axis, then Y, then Z (`Rz * Ry * Rx`).
pub fn rotation_xyz_deg(rx: f64, ry: f64, rz: f64) -> DMat3 {
    let (sx, cx) = sin_cos_deg(rx);
    let (sy, cy) = sin_cos_deg(ry);
    let (sz, cz) = sin_cos_deg(rz);
    let x = DMat3::from_cols(DVec3::X, DVec3::new(0.0, cx, sx), DVec3::new(0.0, -sx, cx));
    let y = DMat3::from_cols(DVec3::new(cy, 0.0, -sy), DVec3::Y, DVec3::new(sy, 0.0, cy));
    let z = DMat3::from_cols(DVec3::new(cz, sz, 0.0), DVec3::new(-sz, cz, 0.0), DVec3::Z);
    z * y * x
}

/// The common scale factor of `m` if it maps shapes to similar shapes.
fn similarity_scale(m: &DMat3) -> Option<f64> {
    let (x, y, z) = (m.x_axis, m.y_axis, m.z_axis);
    let s = x.length();
    let tol = 1e-9 * s.max(1e-12);
    let same_length = (y.length() - s).abs() < tol && (z.length() - s).abs() < tol;
    let orthogonal = [x.dot(y), y.dot(z), z.dot(x)]
        .iter()
        .all(|d| d.abs() < tol * s);
    (same_length && orthogonal).then_some(s)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounds {
    pub min: DVec3,
    pub max: DVec3,
}

impl Bounds {
    pub fn size(&self) -> DVec3 {
        self.max - self.min
    }

    pub fn center(&self) -> DVec3 {
        0.5 * (self.min + self.max)
    }

    fn corners(&self) -> [DVec3; 8] {
        let (a, b) = (self.min, self.max);
        [
            DVec3::new(a.x, a.y, a.z),
            DVec3::new(a.x, a.y, b.z),
            DVec3::new(a.x, b.y, a.z),
            DVec3::new(a.x, b.y, b.z),
            DVec3::new(b.x, a.y, a.z),
            DVec3::new(b.x, a.y, b.z),
            DVec3::new(b.x, b.y, a.z),
            DVec3::new(b.x, b.y, b.z),
        ]
    }

    fn overlaps(&self, other: &Bounds) -> bool {
        self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
            && self.min.z <= other.max.z
            && self.max.z >= other.min.z
    }
}

/// Spatial footprint of a `spurGear()` hub and axial thickness in the solid's current coordinates.
#[derive(Debug, Clone, Copy)]
pub(crate) struct GearZone {
    pub center: DVec3,
    pub axis: DVec3,
    pub root_radius: f64,
    pub half_thickness: f64,
}

impl GearZone {
    fn from_gear_meta(solid: &Solid, gear: &GearMeta) -> Option<Self> {
        let bounds = solid.bounds().ok()?;
        let root_radius =
            (f64::from(gear.pitch_radius_mm) - 1.25 * f64::from(gear.module_mm)).max(0.0);
        Some(Self {
            center: bounds.center(),
            axis: DVec3::Z,
            root_radius,
            half_thickness: 0.5 * f64::from(gear.thickness_mm),
        })
    }

    fn radial_dist(&self, p: DVec3) -> f64 {
        let rel = p - self.center;
        let axial = rel.dot(self.axis);
        (rel - axial * self.axis).length()
    }

    fn axial_coord(&self, p: DVec3) -> f64 {
        (p - self.center).dot(self.axis)
    }

    fn is_within_root_radius(&self, solid: &Solid) -> bool {
        let limit = self.root_radius - GEAR_ZONE_EPS;
        if limit <= 0.0 {
            return false;
        }
        let Ok(bounds) = solid.bounds() else {
            return true;
        };
        if bounds
            .corners()
            .iter()
            .all(|&c| self.radial_dist(c) < limit)
        {
            return true;
        }
        solid.all_vertices(|p| self.radial_dist(p) < limit)
    }

    fn is_outside_thickness(&self, solid: &Solid) -> bool {
        let Ok(bounds) = solid.bounds() else {
            return true;
        };
        let corners = bounds.corners();
        let limit = self.half_thickness - GEAR_ZONE_EPS;
        if corners.iter().all(|&c| self.axial_coord(c) >= limit)
            || corners.iter().all(|&c| self.axial_coord(c) <= -limit)
        {
            return true;
        }
        solid.all_vertices(|p| self.axial_coord(p) >= limit)
            || solid.all_vertices(|p| self.axial_coord(p) <= -limit)
    }

    fn is_safe_attachment(&self, solid: &Solid) -> bool {
        solid.is_empty() || self.is_within_root_radius(solid) || self.is_outside_thickness(solid)
    }

    fn transform(&self, m: &DAffine3, scale: f64) -> Self {
        Self {
            center: m.transform_point3(self.center),
            axis: (m.matrix3 * self.axis).normalize(),
            root_radius: self.root_radius * scale,
            half_thickness: self.half_thickness * scale,
        }
    }
}

fn convex_hull_points(solid: &Solid) -> Option<Vec<[f32; 3]>> {
    if solid.is_empty() {
        return None;
    }
    let hint_convex = matches!(
        solid.collider_hint,
        Some(ColliderHint::Box { .. } | ColliderHint::Cylinder { .. } | ColliderHint::ConvexHull)
    );
    let hull = solid.manifold.hull();
    if !hint_convex {
        let hull_volume = hull.volume();
        let volume = solid.volume();
        if !(hull_volume > 0.0 && (hull_volume - volume) <= 1e-6 * hull_volume) {
            return None;
        }
    }
    let mesh = Solid::from(hull).to_mesh().ok()?;
    (mesh.positions.len() >= 4).then_some(mesh.positions)
}

fn union_compound_collider(solids: &[Solid]) -> Option<ColliderHint> {
    let has_compound = solids
        .iter()
        .any(|s| matches!(s.collider_hint, Some(ColliderHint::CompoundConvex(_))));
    if !has_compound {
        return None;
    }
    let mut combined: Vec<Vec<[f32; 3]>> = Vec::new();
    for s in solids {
        if s.is_empty() {
            continue;
        }
        match &s.collider_hint {
            Some(ColliderHint::CompoundConvex(hulls)) => {
                if combined.len().saturating_add(hulls.len()) > MAX_COMPOUND_UNION_HULLS {
                    return None;
                }
                combined.extend(hulls.iter().cloned());
            }
            _ => {
                let pts = convex_hull_points(s)?;
                if combined.len().saturating_add(1) > MAX_COMPOUND_UNION_HULLS {
                    return None;
                }
                combined.push(pts);
            }
        }
    }
    (!combined.is_empty()).then_some(ColliderHint::CompoundConvex(combined))
}

/// A watertight 3D solid plus the metadata that survives CAD operations.
#[derive(Debug, Clone)]
pub struct Solid {
    pub manifold: Manifold,
    /// Exact collision geometry in the same coordinates as `manifold`, when it is known.
    pub collider_hint: Option<ColliderHint>,
    pub gear: Option<GearMeta>,
    pub(crate) gear_zone: Option<GearZone>,
}

impl From<Manifold> for Solid {
    fn from(manifold: Manifold) -> Self {
        Self {
            manifold,
            collider_hint: None,
            gear: None,
            gear_zone: None,
        }
    }
}

impl Solid {
    // ── Primitives ──────────────────────────────────────────────────

    /// Box spanning `[0,0,0]..[x,y,z]`, or centered on the origin.
    pub fn cuboid(x: f64, y: f64, z: f64, centered: bool) -> Result<Self> {
        ensure_positive(&[("x", x), ("y", y), ("z", z)])?;
        Ok(Manifold::cube(x, y, z, centered).into())
    }

    /// Box spanning `[0,0,0]..[x,y,z]` with its vertical edges rounded.
    pub fn rounded_box(x: f64, y: f64, z: f64, r: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("x", x), ("y", y), ("z", z)])?;
        Profile2D::rounded_rect(x, y, r, segs)?.extrude(z, None, 0.0, DVec2::ONE)
    }

    /// Box spanning `[0,0,0]..[x,y,z]` with its top and bottom edges chamfered at 45°.
    pub fn chamfered_box(x: f64, y: f64, z: f64, chamfer: f64) -> Result<Self> {
        ensure_positive(&[("x", x), ("y", y), ("z", z), ("chamfer", chamfer)])?;
        let limit = 0.5 * x.min(y).min(z);
        ensure!(
            chamfer < limit,
            "`chamfer` must be smaller than half the shortest side ({limit}), got {chamfer}"
        );
        let c = chamfer;
        let waist = Manifold::cube(x, y, z - 2.0 * c, false).translate(0.0, 0.0, c);
        let caps = Manifold::cube(x - 2.0 * c, y - 2.0 * c, z, false).translate(c, c, 0.0);
        Ok(Manifold::batch_hull(&[waist, caps]).into())
    }

    /// Truncated cone on `z = 0..h`, centered on the Z axis. Either radius may be zero.
    pub fn cone(r_bottom: f64, r_top: f64, h: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("h", h)])?;
        ensure!(
            r_bottom >= 0.0 && r_top >= 0.0 && r_bottom + r_top > 0.0,
            "radii must be >= 0 with at least one > 0, got {r_bottom} and {r_top}"
        );
        let n = segments_or_default(segs, r_bottom.max(r_top))? as i32;
        let manifold = if r_bottom > 0.0 {
            Manifold::cylinder(h, r_bottom, r_top, n, false)
        } else {
            Manifold::cylinder(h, r_top, 0.0, n, false)
                .mirror([0.0, 0.0, 1.0])
                .translate(0.0, 0.0, h)
        };
        Ok(manifold.into())
    }

    pub fn cylinder(r: f64, h: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("r", r)])?;
        Self::cone(r, r, h, segs)
    }

    /// Sphere centered on the origin.
    pub fn sphere(r: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("r", r)])?;
        let n = segments_or_default(segs, r)? as i32;
        Ok(Manifold::sphere(r, n).into())
    }

    /// Torus around the Z axis, centered on the origin.
    pub fn torus(
        major_r: f64,
        minor_r: f64,
        major_segs: Option<u32>,
        minor_segs: Option<u32>,
    ) -> Result<Self> {
        ensure_positive(&[("majorR", major_r), ("minorR", minor_r)])?;
        ensure!(
            minor_r < major_r,
            "`minorR` ({minor_r}) must be smaller than `majorR` ({major_r})"
        );
        let major = segments_or_default(major_segs, major_r + minor_r)?;
        Profile2D::circle(minor_r, minor_segs)?
            .translate(major_r, 0.0)
            .revolve(Some(major), 360.0)
    }

    /// Hexagonal prism on `z = 0..height` with flats facing ±Y and corners on ±X.
    pub fn hex_nut(flat_to_flat: f64, height: f64) -> Result<Self> {
        ensure_positive(&[("flatToFlat", flat_to_flat), ("height", height)])?;
        Profile2D::regular_polygon(6, flat_to_flat / 3f64.sqrt())?.extrude(
            height,
            None,
            0.0,
            DVec2::ONE,
        )
    }

    /// Cutter for a countersunk screw on `z = 0..total_h`, head opening at the top.
    pub fn countersunk_hole(shaft_r: f64, head_r: f64, head_h: f64, total_h: f64) -> Result<Self> {
        ensure_positive(&[
            ("shaftR", shaft_r),
            ("headR", head_r),
            ("headH", head_h),
            ("totalH", total_h),
        ])?;
        ensure!(
            head_r > shaft_r,
            "`headR` ({head_r}) must be larger than `shaftR` ({shaft_r})"
        );
        ensure!(
            head_h < total_h,
            "`headH` ({head_h}) must be smaller than `totalH` ({total_h})"
        );
        Profile2D::polygon(&[
            [0.0, 0.0],
            [shaft_r, 0.0],
            [shaft_r, total_h - head_h],
            [head_r, total_h],
            [0.0, total_h],
        ])?
        .revolve(Some(default_segments(head_r)), 360.0)
    }

    // ── Booleans ────────────────────────────────────────────────────

    pub fn union_all(solids: &[Solid]) -> Self {
        let manifolds: Vec<Manifold> = solids.iter().map(|s| s.manifold.clone()).collect();
        let manifold = Manifold::batch_union(&manifolds);
        if manifold.is_empty() {
            return manifold.into();
        }
        let collider_hint = union_compound_collider(solids);
        let mut gear_indices = solids
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.gear.is_some().then_some(i));
        // Two gears fused into one part have no single tooth count or pitch radius.
        let single_gear = gear_indices
            .next()
            .filter(|_| gear_indices.next().is_none());
        let (gear, gear_zone) = match single_gear {
            Some(idx) => {
                let gear_solid = &solids[idx];
                let gear_meta = gear_solid.gear.clone();
                let zone = gear_solid.gear_zone.or_else(|| {
                    gear_meta
                        .as_ref()
                        .and_then(|g| GearZone::from_gear_meta(gear_solid, g))
                });
                let safe = zone.is_some_and(|z| {
                    solids
                        .iter()
                        .enumerate()
                        .filter(|&(i, _)| i != idx)
                        .all(|(_, other)| z.is_safe_attachment(other))
                });
                if safe {
                    (gear_meta, zone)
                } else {
                    (None, None)
                }
            }
            None => (None, None),
        };
        Self {
            manifold,
            collider_hint,
            gear,
            gear_zone,
        }
    }

    pub fn subtract_all(&self, cutters: &[Solid]) -> Self {
        let mut operands = vec![self.manifold.clone()];
        operands.extend(cutters.iter().map(|s| s.manifold.clone()));
        let manifold = Manifold::batch_difference(&operands);
        if manifold.is_empty() {
            return manifold.into();
        }
        let zone = self.gear_zone.or_else(|| {
            self.gear
                .as_ref()
                .and_then(|g| GearZone::from_gear_meta(self, g))
        });
        let preserve = zone.is_some_and(|z| {
            let self_bounds = self.bounds().ok();
            cutters.iter().all(|cutter| {
                if cutter.is_empty() {
                    return true;
                }
                if let (Some(sb), Ok(cb)) = (self_bounds, cutter.bounds())
                    && !sb.overlaps(&cb)
                {
                    return true;
                }
                z.is_within_root_radius(cutter)
            })
        });
        let (collider_hint, gear, gear_zone) = if preserve {
            (self.collider_hint.clone(), self.gear.clone(), zone)
        } else {
            (None, None, None)
        };
        Self {
            manifold,
            collider_hint,
            gear,
            gear_zone,
        }
    }

    pub fn intersect(&self, other: &Solid) -> Self {
        Self {
            gear: self.gear.clone(),
            ..self.manifold.intersection(&other.manifold).into()
        }
    }

    pub fn hull_all(solids: &[Solid]) -> Self {
        let manifolds: Vec<Manifold> = solids.iter().map(|s| s.manifold.clone()).collect();
        Manifold::batch_hull(&manifolds).into()
    }

    // ── Transforms ──────────────────────────────────────────────────

    /// Applies an affine map to the geometry and its metadata.
    ///
    /// Gear metadata describes a true gear, so it is dropped by maps that distort the shape.
    pub fn transform(&self, m: &DAffine3) -> Self {
        let collider_hint = match &self.collider_hint {
            Some(ColliderHint::CompoundConvex(hulls)) => {
                let map = |p: &[f32; 3]| {
                    let p = DVec3::from(p.map(f64::from));
                    m.transform_point3(p).as_vec3().to_array()
                };
                let hulls = hulls.iter().map(|h| h.iter().map(map).collect()).collect();
                Some(ColliderHint::CompoundConvex(hulls))
            }
            Some(ColliderHint::Box { .. } | ColliderHint::Cylinder { .. }) | None => None,
            shape_independent => shape_independent.clone(),
        };
        let scale = similarity_scale(&m.matrix3);
        let gear = self.gear.as_ref().zip(scale).map(|(g, s)| {
            let s = s as f32;
            GearMeta {
                module_mm: g.module_mm * s,
                pitch_radius_mm: g.pitch_radius_mm * s,
                thickness_mm: g.thickness_mm * s,
                ..g.clone()
            }
        });
        let gear_zone = self.gear_zone.zip(scale).map(|(z, s)| z.transform(m, s));
        Self {
            manifold: self.manifold.transform(&m.to_cols_array()),
            collider_hint,
            gear,
            gear_zone,
        }
    }

    pub fn translate(&self, offset: DVec3) -> Self {
        self.transform(&DAffine3::from_translation(offset))
    }

    pub fn rotate(&self, rx: f64, ry: f64, rz: f64) -> Self {
        self.transform(&DAffine3::from_mat3(rotation_xyz_deg(rx, ry, rz)))
    }

    pub fn scale(&self, factors: DVec3) -> Result<Self> {
        ensure!(
            factors.is_finite() && factors.min_element() > 0.0,
            "scale factors must be greater than 0, got [{}, {}, {}] (use .mirror() to flip)",
            factors.x,
            factors.y,
            factors.z
        );
        Ok(self.transform(&DAffine3::from_scale(factors)))
    }

    /// Reflects across the plane through the origin with the given normal.
    pub fn mirror(&self, normal: DVec3) -> Result<Self> {
        let Some(n) = normal.try_normalize() else {
            bail!("the mirror normal must not be [0, 0, 0]");
        };
        let reflect = DMat3::IDENTITY - 2.0 * DMat3::from_cols(n * n.x, n * n.y, n * n.z);
        Ok(self.transform(&DAffine3::from_mat3(reflect)))
    }

    pub fn center(&self) -> Result<Self> {
        Ok(self.translate(-self.bounds()?.center()))
    }

    pub fn center_xy(&self) -> Result<Self> {
        let c = self.bounds()?.center();
        Ok(self.translate(DVec3::new(-c.x, -c.y, 0.0)))
    }

    /// Moves the solid vertically so that its lowest point sits at `z`.
    pub fn place_on_z(&self, z: f64) -> Result<Self> {
        let min_z = self.bounds()?.min.z;
        Ok(self.translate(DVec3::new(0.0, 0.0, z - min_z)))
    }

    // ── Queries ─────────────────────────────────────────────────────

    pub fn is_empty(&self) -> bool {
        self.manifold.is_empty()
    }

    pub fn volume(&self) -> f64 {
        self.manifold.volume()
    }

    pub fn bounds(&self) -> Result<Bounds> {
        match self.manifold.bounding_box() {
            Some(b) if !self.is_empty() => Ok(Bounds {
                min: DVec3::from(b.min()),
                max: DVec3::from(b.max()),
            }),
            _ => bail!("the solid is empty, so it has no bounds"),
        }
    }

    /// Whether the solid fills its own convex hull.
    pub fn is_convex(&self) -> bool {
        let hull_volume = self.manifold.hull().volume();
        hull_volume > 0.0 && (hull_volume - self.volume()) <= 1e-6 * hull_volume
    }

    fn all_vertices(&self, mut pred: impl FnMut(DVec3) -> bool) -> bool {
        let gl = self.manifold.to_meshgl64();
        let props = gl.vert_properties();
        let stride = gl.num_prop();
        if gl.num_vert() == 0 || stride < 3 {
            return false;
        }
        for i in 0..gl.num_vert() {
            let p = &props[i * stride..i * stride + 3];
            if !pred(DVec3::new(p[0], p[1], p[2])) {
                return false;
            }
        }
        true
    }

    /// Runs the kernel's pending work under `exec` and rejects invalid or oversized results.
    pub fn evaluate(mut self, exec: &ExecutionContext) -> Result<Self> {
        self.manifold = self.manifold.with_context(exec);
        self.manifold.status()?;
        let triangles = self.manifold.num_tri();
        ensure!(
            triangles <= MAX_TRIANGLES,
            "the result has {triangles} triangles (limit {MAX_TRIANGLES}); lower the segment counts"
        );
        Ok(self)
    }

    /// Indexed triangle mesh with counter-clockwise outward winding and shared vertices.
    pub fn to_mesh(&self) -> Result<MeshData> {
        let gl = self.manifold.to_meshgl64();
        let props = gl.vert_properties();
        let stride = gl.num_prop();

        // Vertices that are split only because their properties differ are one topological vertex.
        let mut canonical: Vec<u64> = (0..gl.num_vert() as u64).collect();
        for (from, to) in gl.merge_from_vert().into_iter().zip(gl.merge_to_vert()) {
            canonical[from as usize] = to;
        }

        let mut positions = Vec::with_capacity(gl.num_vert());
        let mut compact = vec![u32::MAX; gl.num_vert()];
        let mut index_of = |v: u64| -> Result<u32> {
            let v = canonical[v as usize] as usize;
            if compact[v] == u32::MAX {
                compact[v] = positions.len() as u32;
                let p = &props[v * stride..v * stride + 3];
                let pos = [p[0] as f32, p[1] as f32, p[2] as f32];
                ensure!(
                    pos.iter().all(|c| c.is_finite()),
                    "vertex coordinates [{}, {}, {}] cannot be represented as finite 32-bit floats",
                    p[0],
                    p[1],
                    p[2]
                );
                positions.push(pos);
            }
            Ok(compact[v])
        };
        let mut indices = Vec::with_capacity(gl.tri_verts().len() / 3);
        for t in gl.tri_verts().as_chunks::<3>().0 {
            indices.push([index_of(t[0])?, index_of(t[1])?, index_of(t[2])?]);
        }
        Ok(MeshData::new(positions, indices))
    }
}

/// A 2D region in the XY plane, used as the input of extrusions and revolutions.
#[derive(Debug, Clone)]
pub struct Profile2D {
    pub section: CrossSection,
}

impl From<CrossSection> for Profile2D {
    fn from(section: CrossSection) -> Self {
        Self { section }
    }
}

impl Profile2D {
    /// Rectangle spanning `[0,0]..[w,h]`, or centered on the origin.
    pub fn rect(w: f64, h: f64, centered: bool) -> Result<Self> {
        ensure_positive(&[("w", w), ("h", h)])?;
        Ok(CrossSection::square(w, h, centered).into())
    }

    pub fn circle(r: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("r", r)])?;
        let n = segments_or_default(segs, r)? as i32;
        Ok(CrossSection::circle(r, n).into())
    }

    /// Rejects profiles whose vertex or contour count exceeds sandbox limits.
    pub fn validate(self) -> Result<Self> {
        let verts = self.section.num_vert();
        ensure!(
            verts <= MAX_PROFILE_VERTICES,
            "the 2D profile has {verts} vertices (limit {MAX_PROFILE_VERTICES}); lower the segment or point count"
        );
        let contours = self.section.num_contour();
        ensure!(
            contours <= MAX_PROFILE_CONTOURS,
            "the 2D profile has {contours} contours (limit {MAX_PROFILE_CONTOURS}); combine fewer disjoint shapes"
        );
        Ok(self)
    }

    /// Simple polygon from its outline points, in either winding direction.
    pub fn polygon(points: &[[f64; 2]]) -> Result<Self> {
        ensure!(
            points.len() >= 3,
            "a polygon needs at least 3 points, got {}",
            points.len()
        );
        ensure!(
            points.len() <= MAX_PROFILE_VERTICES,
            "a polygon may have at most {MAX_PROFILE_VERTICES} points, got {}",
            points.len()
        );
        let section = CrossSection::from_simple_polygon_with_fill_rule(points, FillRule::NonZero);
        ensure!(
            !section.is_empty(),
            "the polygon encloses no area (are all points on one line?)"
        );
        Self::from(section).validate()
    }

    /// Rectangle spanning `[0,0]..[w,h]` with rounded corners.
    pub fn rounded_rect(w: f64, h: f64, r: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("w", w), ("h", h)])?;
        let limit = 0.5 * w.min(h);
        ensure!(
            (0.0..=limit).contains(&r),
            "corner radius `r` must be between 0 and half the shorter side ({limit}), got {r}"
        );
        if r == 0.0 {
            return Self::rect(w, h, false);
        }
        let per_corner = segments_or_default(segs, r)?.div_ceil(4);
        let corners = [(w - r, h - r), (r, h - r), (r, r), (w - r, r)];
        let mut points = Vec::with_capacity(4 * (per_corner as usize + 1));
        for (quadrant, (cx, cy)) in corners.into_iter().enumerate() {
            for i in 0..=per_corner {
                let deg = 90.0 * (quadrant as f64 + f64::from(i) / f64::from(per_corner));
                let (s, c) = sin_cos_deg(deg);
                points.push([cx + r * c, cy + r * s]);
            }
        }
        Self::polygon(&points)
    }

    /// Regular polygon with circumradius `r` and its first corner on +X.
    pub fn regular_polygon(sides: u32, r: f64) -> Result<Self> {
        ensure_positive(&[("r", r)])?;
        ensure!(
            (3..=MAX_SEGMENTS).contains(&sides),
            "`sides` must be between 3 and {MAX_SEGMENTS}, got {sides}"
        );
        let points: Vec<[f64; 2]> = (0..sides)
            .map(|i| {
                let (s, c) = (TAU * f64::from(i) / f64::from(sides)).sin_cos();
                [r * c, r * s]
            })
            .collect();
        Self::polygon(&points)
    }

    pub fn union_all(profiles: &[Profile2D]) -> Self {
        let sections: Vec<CrossSection> = profiles.iter().map(|p| p.section.clone()).collect();
        CrossSection::batch_union(&sections).into()
    }

    pub fn subtract_all(&self, cutters: &[Profile2D]) -> Self {
        self.section
            .difference(&Self::union_all(cutters).section)
            .into()
    }

    pub fn intersect(&self, other: &Profile2D) -> Self {
        self.section.intersection(&other.section).into()
    }

    /// Grows (`delta > 0`) or shrinks (`delta < 0`) the outline by a constant distance.
    pub fn offset(&self, delta: f64, join: JoinType) -> Self {
        let segs = default_segments(delta.abs().max(CHORD_TOLERANCE_MM)) as i32;
        self.section.offset(delta, join, 2.0, segs).into()
    }

    pub fn translate(&self, x: f64, y: f64) -> Self {
        self.section.translate(x, y).into()
    }

    pub fn rotate(&self, deg: f64) -> Self {
        self.section.rotate(deg).into()
    }

    pub fn scale(&self, sx: f64, sy: f64) -> Result<Self> {
        ensure_positive(&[("sx", sx), ("sy", sy)])?;
        Ok(self.section.scale(sx, sy).into())
    }

    pub fn hull(&self) -> Self {
        self.section.hull().into()
    }

    /// Extrudes along +Z from `z = 0`, optionally twisting and scaling towards the top.
    pub fn extrude(
        &self,
        height: f64,
        divisions: Option<u32>,
        twist_deg: f64,
        scale_top: DVec2,
    ) -> Result<Solid> {
        ensure_positive(&[("height", height)])?;
        ensure!(!self.section.is_empty(), "cannot extrude an empty profile");
        ensure!(
            scale_top.is_finite() && scale_top.min_element() >= 0.0,
            "`scaleTop` must be >= 0, got [{}, {}]",
            scale_top.x,
            scale_top.y
        );
        let divisions =
            divisions.unwrap_or_else(|| (twist_deg.abs() / AUTO_TWIST_STEP_DEG).ceil() as u32);
        ensure!(
            divisions <= MAX_DIVISIONS,
            "`nDivisions` must be at most {MAX_DIVISIONS}, got {divisions}"
        );
        let estimated_triangles = self
            .section
            .num_vert()
            .saturating_mul(divisions.max(1) as usize)
            .saturating_mul(2);
        ensure!(
            estimated_triangles <= MAX_TRIANGLES,
            "extrusion would produce about {estimated_triangles} triangles (limit {MAX_TRIANGLES}); lower the profile vertex count or `nDivisions`"
        );
        Ok(Manifold::extrude_with_options(
            &self.section,
            height,
            divisions as i32,
            twist_deg,
            scale_top.x,
            scale_top.y,
        )
        .into())
    }

    /// Revolves the `x > 0` part of the profile around Z, with profile Y becoming Z.
    pub fn revolve(&self, segs: Option<u32>, degrees: f64) -> Result<Solid> {
        ensure!(
            degrees > 0.0 && degrees <= 360.0,
            "`degrees` must be greater than 0 and at most 360, got {degrees}"
        );
        let max_x = self.section.bounds().max()[0];
        ensure!(
            !self.section.is_empty() && max_x > 0.0,
            "the profile must have area at x > 0 (x is the distance from the revolve axis)"
        );
        let n = segments_or_default(segs, max_x)?;
        let steps = (f64::from(n) * (degrees / 360.0)).ceil().max(1.0) as usize;
        let estimated_triangles = self
            .section
            .num_vert()
            .saturating_mul(steps)
            .saturating_mul(2);
        ensure!(
            estimated_triangles <= MAX_TRIANGLES,
            "revolution would produce about {estimated_triangles} triangles (limit {MAX_TRIANGLES}); lower the profile vertex count or `segs`"
        );
        Ok(Manifold::revolve(&self.section, n as i32, degrees).into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} != {b} (tolerance {tol})");
    }

    fn assert_bounds(s: &Solid, min: [f64; 3], max: [f64; 3]) {
        let b = s.bounds().unwrap();
        assert!(
            b.min.abs_diff_eq(DVec3::from(min), 1e-6) && b.max.abs_diff_eq(DVec3::from(max), 1e-6),
            "bounds {b:?}, expected {min:?}..{max:?}"
        );
    }

    /// Signed volume, positive only when triangles wind counter-clockwise seen from outside.
    fn signed_volume(m: &MeshData) -> f64 {
        m.indices
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| DVec3::from(m.positions[i as usize].map(f64::from)));
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    fn assert_printable(name: &str, s: &Solid) {
        let mesh = s.to_mesh().unwrap();
        assert!(mesh.is_watertight_manifold(), "{name} is not watertight");
        assert_eq!(mesh.normals.len(), mesh.positions.len());
        let v = signed_volume(&mesh);
        assert!(v > 0.0, "{name} has inward winding");
        assert_close(v, s.volume(), 1e-4 * v);
    }

    #[test]
    fn primitives_are_watertight_and_placed_as_documented() {
        let cases = [
            (
                "cuboid",
                Solid::cuboid(10.0, 20.0, 30.0, false),
                [0.0; 3],
                [10.0, 20.0, 30.0],
            ),
            (
                "cuboid centered",
                Solid::cuboid(2.0, 4.0, 6.0, true),
                [-1.0, -2.0, -3.0],
                [1.0, 2.0, 3.0],
            ),
            (
                "rounded",
                Solid::rounded_box(20.0, 10.0, 5.0, 3.0, None),
                [0.0; 3],
                [20.0, 10.0, 5.0],
            ),
            (
                "stadium",
                Solid::rounded_box(20.0, 10.0, 5.0, 5.0, Some(30)),
                [0.0; 3],
                [20.0, 10.0, 5.0],
            ),
            (
                "chamfered",
                Solid::chamfered_box(20.0, 10.0, 5.0, 1.0),
                [0.0; 3],
                [20.0, 10.0, 5.0],
            ),
            (
                "cylinder",
                Solid::cylinder(5.0, 8.0, None),
                [-5.0, -5.0, 0.0],
                [5.0, 5.0, 8.0],
            ),
            (
                "cone",
                Solid::cone(5.0, 0.0, 8.0, Some(32)),
                [-5.0, -5.0, 0.0],
                [5.0, 5.0, 8.0],
            ),
            (
                "cone up",
                Solid::cone(0.0, 5.0, 8.0, Some(32)),
                [-5.0, -5.0, 0.0],
                [5.0, 5.0, 8.0],
            ),
            ("sphere", Solid::sphere(5.0, None), [-5.0; 3], [5.0; 3]),
            (
                "torus",
                Solid::torus(10.0, 2.0, None, None),
                [-12.0, -12.0, -2.0],
                [12.0, 12.0, 2.0],
            ),
            (
                "countersunk",
                Solid::countersunk_hole(1.5, 3.0, 1.5, 10.0),
                [-3.0, -3.0, 0.0],
                [3.0, 3.0, 10.0],
            ),
        ];
        for (name, solid, min, max) in cases {
            let solid = solid.unwrap();
            assert_printable(name, &solid);
            assert_bounds(&solid, min, max);
        }
    }

    #[test]
    fn cone_tapers_in_the_requested_direction() {
        let up = Solid::cone(0.0, 5.0, 8.0, Some(32)).unwrap();
        let low = up.intersect(&Solid::cuboid(20.0, 20.0, 2.0, true).unwrap());
        assert_close(low.bounds().unwrap().size().x, 10.0 / 8.0, 1e-6);
    }

    #[test]
    fn hex_nut_measures_flat_to_flat_along_y() {
        let nut = Solid::hex_nut(5.5, 2.4).unwrap();
        let size = nut.bounds().unwrap().size();
        assert_close(size.y, 5.5, 1e-6);
        assert_close(size.x, 5.5 * 2.0 / 3f64.sqrt(), 1e-6);
    }

    #[test]
    fn rotation_applies_x_then_y_then_z_about_world_axes() {
        let m = rotation_xyz_deg(90.0, 0.0, 90.0);
        assert!((m * DVec3::X).abs_diff_eq(DVec3::Y, 1e-12));
        assert!((m * DVec3::Y).abs_diff_eq(DVec3::Z, 1e-12));
        assert!((m * DVec3::Z).abs_diff_eq(DVec3::X, 1e-12));

        let ours = Solid::cuboid(1.0, 2.0, 3.0, false)
            .unwrap()
            .rotate(20.0, 30.0, 40.0);
        let kernel = Manifold::cube(1.0, 2.0, 3.0, false).rotate(20.0, 30.0, 40.0);
        let b = ours.bounds().unwrap();
        let k = kernel.bounding_box().unwrap();
        assert!(b.min.abs_diff_eq(DVec3::from(k.min()), 1e-9));
        assert!(b.max.abs_diff_eq(DVec3::from(k.max()), 1e-9));
    }

    #[test]
    fn mirror_keeps_outward_winding() {
        let s = Solid::cuboid(1.0, 2.0, 3.0, false).unwrap();
        let m = s.mirror(DVec3::new(2.0, 0.0, 0.0)).unwrap();
        assert_bounds(&m, [-1.0, 0.0, 0.0], [0.0, 2.0, 3.0]);
        assert_printable("mirrored", &m);
        assert!(s.mirror(DVec3::ZERO).is_err());
    }

    #[test]
    fn placement_helpers_move_the_bounding_box() {
        let s = Solid::cuboid(2.0, 4.0, 6.0, false).unwrap();
        assert_bounds(&s.center().unwrap(), [-1.0, -2.0, -3.0], [1.0, 2.0, 3.0]);
        assert_bounds(&s.center_xy().unwrap(), [-1.0, -2.0, 0.0], [1.0, 2.0, 6.0]);
        assert_bounds(
            &s.place_on_z(5.0).unwrap(),
            [0.0, 0.0, 5.0],
            [2.0, 4.0, 11.0],
        );
    }

    #[test]
    fn booleans_have_the_expected_volume_and_collider_behavior() {
        let hint = ColliderHint::CompoundConvex(vec![vec![[0.0; 3]]]);
        let mut a = Solid::cuboid(10.0, 10.0, 10.0, false).unwrap();
        a.collider_hint = Some(hint);
        let b = a.translate(DVec3::new(5.0, 0.0, 0.0));
        assert!(b.collider_hint.is_some());

        let union = Solid::union_all(&[a.clone(), b.clone()]);
        let diff = a.subtract_all(std::slice::from_ref(&b));
        let common = a.intersect(&b);
        assert_close(union.volume(), 1500.0, 1e-6);
        assert!(matches!(
            union.collider_hint,
            Some(ColliderHint::CompoundConvex(ref hulls)) if hulls.len() == 2
        ));
        assert_printable("boolean", &union);

        for (solid, volume) in [(&diff, 500.0), (&common, 500.0)] {
            assert_close(solid.volume(), volume, 1e-6);
            assert!(solid.collider_hint.is_none());
            assert_printable("boolean", solid);
        }
        assert!(a.subtract_all(std::slice::from_ref(&a)).bounds().is_err());

        // Exceeding MAX_COMPOUND_UNION_HULLS drops CompoundConvex cleanly.
        let mut big = Solid::cuboid(10.0, 10.0, 10.0, false).unwrap();
        big.collider_hint = Some(ColliderHint::CompoundConvex(vec![
            vec![[0.0; 3]];
            MAX_COMPOUND_UNION_HULLS
        ]));
        let overflow = Solid::union_all(&[big, Solid::cuboid(2.0, 2.0, 2.0, false).unwrap()]);
        assert!(overflow.collider_hint.is_none());
    }

    #[test]
    fn convexity_is_detected_from_geometry() {
        let block = Solid::cuboid(10.0, 10.0, 10.0, false).unwrap();
        assert!(block.is_convex());
        assert!(Solid::sphere(5.0, None).unwrap().is_convex());
        let notched = block.subtract_all(&[Solid::cuboid(2.0, 2.0, 2.0, true).unwrap()]);
        assert!(!notched.is_convex());
    }

    #[test]
    fn polygon_accepts_both_windings_and_rejects_degenerate_input() {
        let ccw = [[0.0, 0.0], [4.0, 0.0], [0.0, 3.0]];
        let cw = [[0.0, 3.0], [4.0, 0.0], [0.0, 0.0]];
        for points in [ccw, cw] {
            let p = Profile2D::polygon(&points).unwrap();
            assert_close(p.section.area(), 6.0, 1e-9);
        }
        assert!(Profile2D::polygon(&ccw[..2]).is_err());
        assert!(Profile2D::polygon(&[[0.0, 0.0], [1.0, 1.0], [2.0, 2.0]]).is_err());
    }

    #[test]
    fn offset_and_hull_change_area_as_expected() {
        let sq = Profile2D::rect(10.0, 10.0, true).unwrap();
        assert_close(sq.offset(1.0, JoinType::Miter).section.area(), 144.0, 1e-6);
        let round = sq.offset(1.0, JoinType::Round).section.area();
        assert_close(round, 140.0 + PI, 0.05);
        assert_close(sq.offset(-1.0, JoinType::Round).section.area(), 64.0, 1e-6);
        let pair = Profile2D::union_all(&[sq.clone(), sq.translate(20.0, 0.0)]);
        assert_close(pair.hull().section.area(), 300.0, 1e-6);
    }

    #[test]
    fn extrude_and_revolve_options() {
        let sq = Profile2D::rect(10.0, 10.0, true).unwrap();
        let pyramid = sq.extrude(9.0, None, 0.0, DVec2::ZERO).unwrap();
        assert_close(pyramid.volume(), 300.0, 1e-6);
        assert_printable("pyramid", &pyramid);

        let twisted = sq.extrude(20.0, None, 90.0, DVec2::ONE).unwrap();
        assert_close(twisted.volume(), 2000.0, 30.0);
        assert_printable("twisted", &twisted);

        let half = Profile2D::rect(5.0, 2.0, false)
            .unwrap()
            .revolve(Some(64), 180.0)
            .unwrap();
        assert_bounds(&half, [-5.0, 0.0, 0.0], [5.0, 5.0, 2.0]);
        assert_printable("half disc", &half);
        assert!(sq.translate(-20.0, 0.0).revolve(None, 360.0).is_err());
    }

    #[test]
    fn invalid_dimensions_are_rejected_with_the_parameter_name() {
        let message = |r: Result<Solid>| r.unwrap_err().to_string();
        assert!(message(Solid::cuboid(10.0, -1.0, 3.0, false)).contains("`y`"));
        assert!(message(Solid::sphere(5.0, Some(100_000))).contains("`segs`"));
        assert!(message(Solid::rounded_box(10.0, 4.0, 2.0, 3.0, None)).contains("(2)"));
        assert!(message(Solid::torus(2.0, 3.0, None, None)).contains("minorR"));
    }

    #[test]
    fn to_mesh_rejects_non_finite_f32_coordinates() {
        let far = Solid::cuboid(1.0, 1.0, 1.0, false)
            .unwrap()
            .translate(DVec3::new(1e100, 0.0, 0.0));
        let err = far.to_mesh().unwrap_err().to_string();
        assert!(err.contains("32-bit float"), "{err}");
    }

    #[test]
    fn polygon_and_extrude_enforce_vertex_and_triangle_limits() {
        let huge: Vec<[f64; 2]> = (0..=MAX_PROFILE_VERTICES)
            .map(|i| [i as f64, 0.0])
            .collect();
        assert!(
            Profile2D::polygon(&huge)
                .unwrap_err()
                .to_string()
                .contains("at most")
        );

        let mut profile = Profile2D::circle(1.0, Some(512)).unwrap();
        for i in 1..6 {
            profile = Profile2D::union_all(&[
                profile,
                Profile2D::circle(1.0, Some(512))
                    .unwrap()
                    .translate(f64::from(i) * 3.0, 0.0),
            ]);
        }
        let err = profile
            .extrude(10.0, Some(1000), 0.0, DVec2::ONE)
            .unwrap_err()
            .to_string();
        assert!(err.contains("extrusion would produce"), "{err}");
    }
}
