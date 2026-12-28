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
/// Maximum total convex hulls preserved in a compound collider (gears, racks, unions, custom colliders).
pub const MAX_COLLIDER_HULLS: usize = 4096;

/// Tolerance (mm) used when checking whether a boolean operand stays clear of gear teeth.
const GEAR_ZONE_EPS: f64 = 1e-4;

/// Chord error targeted by [`default_segments`], well below FDM resolution.
const CHORD_TOLERANCE_MM: f64 = 0.02;
/// Twist per slice used when an extrusion does not specify its divisions.
const AUTO_TWIST_STEP_DEG: f64 = 2.0;

/// Distance below which consecutive profile points count as one.
const COINCIDENT_MM: f64 = 1e-9;
/// Cosine of the turn (about 1°) below which 2D corner operations treat an outline as smooth.
const SMOOTH_TURN_COS: f64 = 0.99985;
/// Largest share of an edge that a 2D corner may use up, so the corners at both ends fit.
const MAX_EDGE_SHARE: f64 = 0.49;
/// How far bevel cutters stick out of the solid, so that no thin skin is left.
const BEVEL_CLEARANCE_MM: f64 = 0.05;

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

/// Spatial footprint of a `rack()` base bar and axial thickness in the solid's current coordinates.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RackZone {
    pub origin: DVec3,
    pub y_axis: DVec3,
    pub z_axis: DVec3,
    pub root_y: f64,
    pub half_thickness: f64,
}

impl RackZone {
    fn is_below_roots(&self, solid: &Solid) -> bool {
        let limit = self.root_y - GEAR_ZONE_EPS;
        let Ok(bounds) = solid.bounds() else {
            return true;
        };
        if bounds
            .corners()
            .iter()
            .all(|&c| (c - self.origin).dot(self.y_axis) < limit)
        {
            return true;
        }
        solid.all_vertices(|p| (p - self.origin).dot(self.y_axis) < limit)
    }

    fn is_outside_thickness(&self, solid: &Solid) -> bool {
        let Ok(bounds) = solid.bounds() else {
            return true;
        };
        let corners = bounds.corners();
        let limit = self.half_thickness - GEAR_ZONE_EPS;
        if corners
            .iter()
            .all(|&c| (c - self.origin).dot(self.z_axis) >= limit)
            || corners
                .iter()
                .all(|&c| (c - self.origin).dot(self.z_axis) <= -limit)
        {
            return true;
        }
        solid.all_vertices(|p| (p - self.origin).dot(self.z_axis) >= limit)
            || solid.all_vertices(|p| (p - self.origin).dot(self.z_axis) <= -limit)
    }

    fn is_safe_operand(&self, solid: &Solid) -> bool {
        solid.is_empty() || self.is_below_roots(solid) || self.is_outside_thickness(solid)
    }

    fn transform(&self, m: &DAffine3, scale: f64) -> Self {
        Self {
            origin: m.transform_point3(self.origin),
            y_axis: (m.matrix3 * self.y_axis).normalize(),
            z_axis: (m.matrix3 * self.z_axis).normalize(),
            root_y: self.root_y * scale,
            half_thickness: self.half_thickness * scale,
        }
    }
}

/// Tooth-bearing keepout zone that protects exact compound tooth colliders across safe booleans.
#[derive(Debug, Clone, Copy)]
pub(crate) enum ToothKeepout {
    Radial(GearZone),
    Linear(RackZone),
}

impl ToothKeepout {
    fn is_safe_attachment(&self, solid: &Solid) -> bool {
        match self {
            Self::Radial(z) => z.is_safe_attachment(solid),
            Self::Linear(z) => z.is_safe_operand(solid),
        }
    }

    fn is_safe_cutter(&self, solid: &Solid) -> bool {
        match self {
            Self::Radial(z) => z.is_within_root_radius(solid),
            Self::Linear(z) => z.is_safe_operand(solid),
        }
    }

    fn transform(&self, m: &DAffine3, scale: f64) -> Self {
        match self {
            Self::Radial(z) => Self::Radial(z.transform(m, scale)),
            Self::Linear(z) => Self::Linear(z.transform(m, scale)),
        }
    }
}

pub fn convex_hull_points(solid: &Solid) -> Option<Vec<[f32; 3]>> {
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
    let mut non_empty = solids.iter().filter(|s| !s.is_empty());
    let first = non_empty.next()?;
    let Some(second) = non_empty.next() else {
        return first.collider_hint.clone();
    };
    let mut combined: Vec<Vec<[f32; 3]>> = Vec::new();
    for s in [first, second].into_iter().chain(non_empty) {
        match &s.collider_hint {
            Some(ColliderHint::CompoundConvex(hulls)) => {
                if combined.len().saturating_add(hulls.len()) > MAX_COLLIDER_HULLS {
                    return None;
                }
                combined.extend(hulls.iter().cloned());
            }
            _ => {
                let pts = convex_hull_points(s)?;
                if combined.len().saturating_add(1) > MAX_COLLIDER_HULLS {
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
    pub(crate) keepout: Option<ToothKeepout>,
}

impl From<Manifold> for Solid {
    fn from(manifold: Manifold) -> Self {
        Self {
            manifold,
            collider_hint: None,
            gear: None,
            keepout: None,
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
        let mut tooth_indices = solids
            .iter()
            .enumerate()
            .filter_map(|(i, s)| (s.keepout.is_some() || s.gear.is_some()).then_some(i));
        // Two gears or racks fused into one part have no single tooth keepout or pitch radius.
        let single_toothed = tooth_indices
            .next()
            .filter(|_| tooth_indices.next().is_none());
        let (gear, keepout) = match single_toothed {
            Some(idx) => {
                let toothed = &solids[idx];
                let gear_meta = toothed.gear.clone();
                let zone = toothed.keepout.or_else(|| {
                    gear_meta
                        .as_ref()
                        .and_then(|g| GearZone::from_gear_meta(toothed, g))
                        .map(ToothKeepout::Radial)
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
            keepout,
        }
    }

    pub fn subtract_all(&self, cutters: &[Solid]) -> Self {
        let mut operands = vec![self.manifold.clone()];
        operands.extend(cutters.iter().map(|s| s.manifold.clone()));
        let manifold = Manifold::batch_difference(&operands);
        if manifold.is_empty() {
            return manifold.into();
        }
        let self_bounds = self.bounds().ok();
        let active_cutters: Vec<&Solid> = cutters
            .iter()
            .filter(|cutter| {
                if cutter.is_empty() {
                    return false;
                }
                if let (Some(sb), Ok(cb)) = (self_bounds, cutter.bounds())
                    && !sb.overlaps(&cb)
                {
                    return false;
                }
                true
            })
            .collect();
        let zone = self.keepout.or_else(|| {
            self.gear
                .as_ref()
                .and_then(|g| GearZone::from_gear_meta(self, g))
                .map(ToothKeepout::Radial)
        });
        if active_cutters.is_empty() {
            return Self {
                manifold,
                collider_hint: self.collider_hint.clone(),
                gear: self.gear.clone(),
                keepout: zone,
            };
        }
        let preserve_toothed = zone.is_some_and(|z| {
            active_cutters
                .iter()
                .all(|cutter| z.is_safe_cutter(cutter))
        });
        if preserve_toothed {
            return Self {
                manifold,
                collider_hint: self.collider_hint.clone(),
                gear: self.gear.clone(),
                keepout: zone,
            };
        }
        let mut out = Self::from(manifold);
        if out.is_convex() {
            out.collider_hint = Some(ColliderHint::ConvexHull);
        }
        out
    }

    pub fn intersect(&self, other: &Solid) -> Self {
        let manifold = self.manifold.intersection(&other.manifold);
        let collider_hint = (!manifold.is_empty() && self.is_convex() && other.is_convex())
            .then_some(ColliderHint::ConvexHull);
        Self {
            manifold,
            collider_hint,
            gear: None,
            keepout: None,
        }
    }

    pub fn hull_all(solids: &[Solid]) -> Self {
        let manifolds: Vec<Manifold> = solids.iter().map(|s| s.manifold.clone()).collect();
        let manifold = Manifold::batch_hull(&manifolds);
        let collider_hint = (!manifold.is_empty()).then_some(ColliderHint::ConvexHull);
        Self {
            manifold,
            collider_hint,
            gear: None,
            keepout: None,
        }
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
        let keepout = self.keepout.zip(scale).map(|(z, s)| z.transform(m, s));
        Self {
            manifold: self.manifold.transform(&m.to_cols_array()),
            collider_hint,
            gear,
            keepout,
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

/// Treatment of the edges around one end face of an extrusion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Bevel {
    /// 45° chamfer with this setback on both the end face and the wall.
    Chamfer(f64),
    /// Quarter-circle rounding with this radius.
    Fillet(f64),
}

impl Bevel {
    fn size(self) -> f64 {
        match self {
            Self::Chamfer(size) | Self::Fillet(size) => size,
        }
    }
}

/// Options of [`Profile2D::extrude_with`]. The default is a plain straight extrusion.
#[derive(Debug, Clone, Copy)]
pub struct ExtrudeOptions {
    pub divisions: Option<u32>,
    pub twist_deg: f64,
    pub scale_top: DVec2,
    pub top: Option<Bevel>,
    pub bottom: Option<Bevel>,
    /// Segments of a full circle for fillet arcs and for bevels around concave corners.
    pub segs: Option<u32>,
}

impl Default for ExtrudeOptions {
    fn default() -> Self {
        Self {
            divisions: None,
            twist_deg: 0.0,
            scale_top: DVec2::ONE,
            top: None,
            bottom: None,
            segs: None,
        }
    }
}

/// Direction change at a contour vertex, from -π to π and positive for left turns.
fn turn_angle(dir_in: DVec2, dir_out: DVec2) -> f64 {
    dir_in.perp_dot(dir_out).atan2(dir_in.dot(dir_out))
}

/// Segments that an arc of `angle` radians takes from a full circle of `full_segs`.
fn arc_segments(angle: f64, full_segs: u32) -> u32 {
    // The margin keeps rounding errors from adding a segment to exact divisions.
    (angle / TAU * f64::from(full_segs) - 1e-9).ceil().max(1.0) as u32
}

/// One corner of a profile contour.
struct Corner {
    point: DVec2,
    dir_in: DVec2,
    dir_out: DVec2,
    /// See [`turn_angle`].
    turn: f64,
    /// Longest setback along both edges that leaves room for the neighboring corners.
    max_setback: f64,
}

impl Corner {
    fn push_chamfer(&self, setback: f64, out: &mut Vec<[f64; 2]>) {
        let cut = setback.min(self.max_setback);
        out.push((self.point - self.dir_in * cut).to_array());
        out.push((self.point + self.dir_out * cut).to_array());
    }

    fn push_fillet(&self, radius: f64, full_segs: u32, out: &mut Vec<[f64; 2]>) {
        let half_tan = (0.5 * self.turn.abs()).tan();
        let setback = (radius * half_tan).min(self.max_setback);
        let start = self.point - self.dir_in * setback;
        let to_center = self.dir_in.perp() * (self.turn.signum() * setback / half_tan);
        let steps = arc_segments(self.turn.abs(), full_segs).max(2);
        out.push(start.to_array());
        for i in 1..steps {
            let angle = self.turn * f64::from(i) / f64::from(steps);
            let spoke = DVec2::from_angle(angle).rotate(-to_center);
            out.push((start + to_center + spoke).to_array());
        }
        out.push((self.point + self.dir_out * setback).to_array());
    }
}

/// Triangle mesh of one bevel cutter.
#[derive(Default)]
struct CutterMesh {
    vertices: Vec<f64>,
    triangles: Vec<[usize; 3]>,
}

impl CutterMesh {
    fn quad(&mut self, [a, b, c, d]: [usize; 4]) {
        self.triangles.extend([[a, b, c], [a, c, d]]);
    }

    /// Builds the solid. `flip` reverses the winding of a mesh that was mirrored.
    fn build(self, flip: bool) -> Result<Manifold> {
        let indices: Vec<u64> = self
            .triangles
            .into_iter()
            .flat_map(|[a, b, c]| if flip { [a, c, b] } else { [a, b, c] })
            .map(|i| i as u64)
            .collect();
        Ok(Manifold::from_mesh_f64(&self.vertices, 3, &indices)?)
    }
}

/// End of an edge cutter at one vertex of the contour.
#[derive(Clone, Copy)]
struct CutterEnd {
    /// Distance the cutter continues past the vertex along the edge.
    overrun: f64,
    /// Tangent of half the turn at a concave vertex, else 0. The part of the cutter outside the
    /// wall is mitered by it, so that it stays clear of the adjacent wall.
    miter: f64,
}

/// Cutters for the bevel around one end face of an extrusion.
///
/// The removed material depends only on the distance to the nearest wall. A prism along every
/// edge covers the points whose nearest wall point lies on that edge, and a revolved cutter at
/// every concave vertex covers those whose nearest wall point is that vertex. Convex vertices
/// need no cutter of their own: the prisms of both edges overlap in a sharp miter.
struct BevelCutter {
    /// Boundary of the removed cross-section as `(inward distance, depth below the end face)`,
    /// from the wall to just above the end face.
    chain: Vec<DVec2>,
    /// Depth gained per mm that the cutter sticks out of the wall.
    outer_slope: f64,
    clearance: f64,
    full_segs: u32,
    face_z: f64,
    top: bool,
}

impl BevelCutter {
    fn new(bevel: Bevel, segs: Option<u32>, face_z: f64, top: bool) -> Result<Self> {
        let size = bevel.size();
        let full_segs = segments_or_default(segs, size)?;
        let clearance = BEVEL_CLEARANCE_MM.min(size);
        let (chain, outer_slope) = match bevel {
            // The cutting plane passes through (0, size) and (size, 0).
            Bevel::Chamfer(c) => (
                vec![DVec2::new(0.0, c), DVec2::new(c + clearance, -clearance)],
                1.0,
            ),
            Bevel::Fillet(r) => {
                let steps = (full_segs / 4).clamp(4, 32);
                let mut chain: Vec<DVec2> = (0..=steps)
                    .map(|i| {
                        let (s, c) = sin_cos_deg(90.0 * f64::from(i) / f64::from(steps));
                        DVec2::new(r * (1.0 - c), r * (1.0 - s))
                    })
                    .collect();
                chain.push(DVec2::new(r, -clearance));
                (chain, 0.0)
            }
        };
        Ok(Self {
            chain,
            outer_slope,
            clearance,
            full_segs,
            face_z,
            top,
        })
    }

    fn position(&self, xy: DVec2, depth: f64) -> [f64; 3] {
        let z = if self.top {
            self.face_z - depth
        } else {
            self.face_z + depth
        };
        [xy.x, xy.y, z]
    }

    fn edge_triangles(&self) -> usize {
        4 * (self.chain.len() + 3) - 4
    }

    fn vertex_triangles(&self, turn: f64) -> usize {
        let spokes = arc_segments(turn, self.full_segs) as usize + 4;
        2 * spokes * (self.chain.len() - 1)
    }

    /// Prism along the edge `a -> b`, whose solid side is on the left.
    fn edge(&self, a: DVec2, b: DVec2, at_a: CutterEnd, at_b: CutterEnd) -> Result<Manifold> {
        let length = a.distance(b);
        let dir = (b - a) / length;
        let inward = dir.perp();
        // Miters at both ends must not meet on short edges.
        let miter = at_a.miter + at_b.miter;
        let outer = if miter > 0.0 {
            self.clearance.min(0.5 * length / miter)
        } else {
            self.clearance
        };

        // The cross-section, counter-clockwise when seen against `dir` at the top end.
        let mut section = vec![DVec2::new(
            -outer,
            self.chain[0].y + outer * self.outer_slope,
        )];
        section.extend(&self.chain);
        section.push(DVec2::new(0.0, -self.clearance));
        section.push(DVec2::new(-outer, -self.clearance));

        let mut mesh = CutterMesh::default();
        for (vertex, side, end) in [(a, -1.0, at_a), (b, 1.0, at_b)] {
            for p in &section {
                let along = end.overrun + p.x.min(0.0) * end.miter;
                let xy = vertex + inward * p.x + dir * (side * along);
                mesh.vertices.extend(self.position(xy, p.y));
            }
        }
        let n = section.len();
        let above_wall = n - 2;
        let mut cap = vec![[0, 1, above_wall], [0, above_wall, n - 1]];
        cap.extend((1..self.chain.len()).map(|i| [above_wall, i, i + 1]));
        for [i, j, k] in cap {
            mesh.triangles.push([i, k, j]);
            mesh.triangles.push([n + i, n + j, n + k]);
        }
        for i in 0..n {
            let j = (i + 1) % n;
            mesh.quad([i, j, n + j, n + i]);
        }
        mesh.build(!self.top)
    }

    /// The cross-section revolved around the concave vertex `v`, between edges with the inward
    /// normals `normal_in` and `normal_out`.
    fn vertex(&self, v: DVec2, normal_in: DVec2, normal_out: DVec2, turn: f64) -> Result<Manifold> {
        // Spokes on both normals make the surface continue the edge cutters exactly. The other
        // side lies within the edge cutters, where a coarse shape is enough.
        let hidden = TAU - turn;
        let mut spokes = Vec::new();
        for (from, angle, steps) in [
            (normal_out, turn, arc_segments(turn, self.full_segs)),
            (normal_in, hidden, arc_segments(hidden, 4)),
        ] {
            spokes.push(from);
            spokes.extend(
                (1..steps).map(|i| {
                    DVec2::from_angle(angle * f64::from(i) / f64::from(steps)).rotate(from)
                }),
            );
        }

        let n = spokes.len();
        let rings = self.chain.len() - 1;
        let mut mesh = CutterMesh::default();
        for p in &self.chain[1..] {
            for spoke in &spokes {
                mesh.vertices.extend(self.position(v + *spoke * p.x, p.y));
            }
        }
        let tip = mesh.vertices.len() / 3;
        mesh.vertices.extend(self.position(v, self.chain[0].y));
        mesh.vertices.extend(self.position(v, -self.clearance));
        for i in 0..n {
            let j = (i + 1) % n;
            mesh.triangles.push([tip, j, i]);
            for ring in (0..rings - 1).map(|r| r * n) {
                mesh.quad([ring + i, ring + j, ring + n + j, ring + n + i]);
            }
            let last = (rings - 1) * n;
            mesh.triangles.push([tip + 1, last + i, last + j]);
        }
        mesh.build(!self.top)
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

    /// Contours with the solid side on the left of every edge: outer ones run counter-clockwise
    /// and holes clockwise. Consecutive points are distinct.
    fn contours(&self) -> Vec<Vec<DVec2>> {
        let mut contours: Vec<Vec<DVec2>> = Vec::new();
        for polygon in self.section.to_polygons() {
            let mut points: Vec<DVec2> = polygon.into_iter().map(DVec2::from).collect();
            points.dedup_by(|a, b| a.distance(*b) <= COINCIDENT_MM);
            while points.len() > 1 && points[0].distance(points[points.len() - 1]) <= COINCIDENT_MM
            {
                points.pop();
            }
            if points.len() >= 3 {
                contours.push(points);
            }
        }
        contours
    }

    /// Replaces every corner by the points that `replace` appends for it.
    fn map_corners(&self, replace: impl Fn(&Corner, &mut Vec<[f64; 2]>)) -> Result<Self> {
        let mut total = 0;
        let mut contours = Vec::new();
        for points in self.contours() {
            let n = points.len();
            let mut out = Vec::with_capacity(2 * n);
            for (i, &point) in points.iter().enumerate() {
                let edge_in = point - points[(i + n - 1) % n];
                let edge_out = points[(i + 1) % n] - point;
                let (len_in, len_out) = (edge_in.length(), edge_out.length());
                let (dir_in, dir_out) = (edge_in / len_in, edge_out / len_out);
                if dir_in.dot(dir_out) > SMOOTH_TURN_COS {
                    out.push(point.to_array());
                } else {
                    let corner = Corner {
                        point,
                        dir_in,
                        dir_out,
                        turn: turn_angle(dir_in, dir_out),
                        max_setback: MAX_EDGE_SHARE * len_in.min(len_out),
                    };
                    replace(&corner, &mut out);
                }
                ensure!(
                    total + out.len() <= MAX_PROFILE_VERTICES,
                    "the 2D profile would exceed {MAX_PROFILE_VERTICES} vertices; lower the segment or point count"
                );
            }
            total += out.len();
            contours.push(out);
        }
        Self::from(CrossSection::from_polygons(&contours)).validate()
    }

    /// Rounds every corner, convex or concave, with radius `r`. The radius shrinks at corners
    /// whose edges are too short for it.
    pub fn fillet(&self, r: f64, segs: Option<u32>) -> Result<Self> {
        ensure_positive(&[("r", r)])?;
        let full_segs = segments_or_default(segs, r)?;
        self.map_corners(|corner, out| corner.push_fillet(r, full_segs, out))
    }

    /// Cuts every corner, convex or concave, `d` away from it along both edges. The distance
    /// shrinks at corners whose edges are too short for it.
    pub fn chamfer(&self, d: f64) -> Result<Self> {
        ensure_positive(&[("d", d)])?;
        self.map_corners(|corner, out| corner.push_chamfer(d, out))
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

    /// Extrudes along +Z from `z = 0`, optionally with beveled edges around the end faces.
    ///
    /// Bevels follow outer edges, concave corners and holes alike.
    pub fn extrude_with(&self, height: f64, options: &ExtrudeOptions) -> Result<Solid> {
        let ExtrudeOptions {
            divisions,
            twist_deg,
            scale_top,
            top,
            bottom,
            segs,
        } = *options;
        let size = |bevel: Option<Bevel>| bevel.map_or(0.0, Bevel::size);
        for (bevel, chamfer, fillet) in [
            (top, "chamferTop", "filletTop"),
            (bottom, "chamferBottom", "filletBottom"),
        ] {
            match bevel {
                Some(Bevel::Chamfer(c)) => ensure_positive(&[(chamfer, c)])?,
                Some(Bevel::Fillet(r)) => ensure_positive(&[(fillet, r)])?,
                None => {}
            }
        }
        let beveled = top.is_some() || bottom.is_some();
        ensure!(
            !beveled || (twist_deg == 0.0 && scale_top == DVec2::ONE),
            "a chamfer or fillet cannot be combined with `twistDeg` or `scaleTop`; remove one of them"
        );
        let base = self.extrude(height, divisions, twist_deg, scale_top)?;
        if !beveled {
            return Ok(base);
        }
        ensure!(
            size(top) + size(bottom) < height,
            "the bottom ({}) and top ({}) chamfer or fillet together must be smaller than `height` ({height})",
            size(bottom),
            size(top)
        );

        let mut ends = Vec::new();
        for (bevel, face_z, is_top) in [(top, height, true), (bottom, 0.0, false)] {
            if let Some(bevel) = bevel {
                ends.push(BevelCutter::new(bevel, segs, face_z, is_top)?);
            }
        }

        let mut operands = vec![base.manifold];
        let mut triangles = 0;
        for points in self.contours() {
            let n = points.len();
            let next = |i: usize| (i + 1) % n;
            let dirs: Vec<DVec2> = (0..n)
                .map(|i| (points[next(i)] - points[i]).normalize())
                .collect();
            // Turn at the start of every edge.
            let turns: Vec<f64> = (0..n)
                .map(|i| turn_angle(dirs[(i + n - 1) % n], dirs[i]))
                .collect();
            let is_concave = |turn: f64| turn < -1e-9;
            for cutter in &ends {
                triangles += n * cutter.edge_triangles();
                for &turn in turns.iter().filter(|&&turn| is_concave(turn)) {
                    triangles += cutter.vertex_triangles(-turn);
                }
                ensure!(
                    triangles <= MAX_TRIANGLES,
                    "the chamfers or fillets need about {triangles} triangles (limit {MAX_TRIANGLES}); lower the profile vertex count or `segs`"
                );
                let end = |i: usize| {
                    if is_concave(turns[i]) {
                        CutterEnd {
                            overrun: 0.0,
                            miter: (-0.5 * turns[i]).tan(),
                        }
                    } else {
                        CutterEnd {
                            overrun: cutter.clearance,
                            miter: 0.0,
                        }
                    }
                };
                for i in 0..n {
                    let j = next(i);
                    operands.push(cutter.edge(points[i], points[j], end(i), end(j))?);
                    if is_concave(turns[i]) {
                        let normal_in = dirs[(i + n - 1) % n].perp();
                        operands.push(cutter.vertex(
                            points[i],
                            normal_in,
                            dirs[i].perp(),
                            -turns[i],
                        )?);
                    }
                }
            }
        }
        Ok(Manifold::batch_difference(&operands).into())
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
            assert!(matches!(solid.collider_hint, Some(ColliderHint::ConvexHull)));
            assert_printable("boolean", solid);
        }
        // Concave cut drops collider_hint to AutoVhacd (None).
        let notch = a.subtract_all(&[Solid::cuboid(4.0, 4.0, 4.0, true).unwrap()]);
        assert!(notch.collider_hint.is_none());
        assert!(a.subtract_all(std::slice::from_ref(&a)).bounds().is_err());

        // Unions above 512 hulls up to MAX_COLLIDER_HULLS keep CompoundConvex; exceeding drops it.
        let mut medium = Solid::cuboid(10.0, 10.0, 10.0, false).unwrap();
        medium.collider_hint = Some(ColliderHint::CompoundConvex(vec![vec![[0.0; 3]]; 600]));
        let kept = Solid::union_all(&[medium, Solid::cuboid(2.0, 2.0, 2.0, false).unwrap()]);
        assert!(matches!(
            kept.collider_hint,
            Some(ColliderHint::CompoundConvex(ref hulls)) if hulls.len() == 601
        ));

        let mut big = Solid::cuboid(10.0, 10.0, 10.0, false).unwrap();
        big.collider_hint = Some(ColliderHint::CompoundConvex(vec![
            vec![[0.0; 3]];
            MAX_COLLIDER_HULLS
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

    fn l_bracket() -> Profile2D {
        Profile2D::polygon(&[
            [0.0, 0.0],
            [30.0, 0.0],
            [30.0, 8.0],
            [8.0, 8.0],
            [8.0, 25.0],
            [0.0, 25.0],
        ])
        .unwrap()
    }

    fn plate_with_hole() -> Profile2D {
        let hole = Profile2D::circle(5.0, Some(48)).unwrap();
        Profile2D::rect(30.0, 20.0, true)
            .unwrap()
            .subtract_all(&[hole])
    }

    /// Area between a corner with the given turn and an inscribed arc of `steps` segments.
    fn corner_area(r: f64, turn: f64, steps: f64) -> f64 {
        r * r * ((0.5 * turn).tan() - 0.5 * steps * (turn / steps).sin())
    }

    #[test]
    fn profile_corners_are_cut_and_rounded_exactly() {
        let quarter = corner_area(2.0, 0.5 * PI, 8.0);
        let rect = Profile2D::rect(20.0, 10.0, false).unwrap();
        // The L has five convex corners, and one concave corner where area is added.
        for (name, profile, corners) in [("rect", rect, 4.0), ("L", l_bracket(), 4.0)] {
            let area = profile.section.area();
            let round = profile.fillet(2.0, Some(32)).unwrap();
            assert_close(round.section.area(), area - corners * quarter, 1e-9);
            let cut = profile.chamfer(2.0).unwrap();
            assert_close(cut.section.area(), area - corners * 2.0, 1e-9);
            for p in [round, cut] {
                assert_eq!(p.section.bounds().max(), profile.section.bounds().max());
                let solid = p.extrude(3.0, None, 0.0, DVec2::ONE).unwrap();
                assert_printable(name, &solid);
            }
        }
    }

    #[test]
    fn profile_corners_inside_holes_are_treated() {
        let pocket = Profile2D::rect(10.0, 6.0, true).unwrap();
        let plate = Profile2D::rect(30.0, 20.0, true)
            .unwrap()
            .subtract_all(&[pocket]);
        let cut = plate.chamfer(1.0).unwrap();
        assert_eq!(cut.section.num_contour(), 2);
        // Outer corners lose what the pocket corners gain.
        assert_close(cut.section.area(), 540.0, 1e-9);
        assert_eq!(cut.section.num_vert(), 16);
        let round = plate.fillet(1.0, Some(16)).unwrap();
        assert_close(round.section.area(), 540.0, 1e-9);
        assert_printable(
            "pocket",
            &round.extrude(3.0, None, 0.0, DVec2::ONE).unwrap(),
        );
    }

    #[test]
    fn oversized_profile_corners_shrink_instead_of_erasing_thin_walls() {
        let strip = Profile2D::rect(20.0, 1.0, false).unwrap();
        let cut = strip.chamfer(5.0).unwrap();
        assert_close(cut.section.area(), 20.0 - 4.0 * 0.5 * 0.49 * 0.49, 1e-9);
        let round = strip.fillet(5.0, Some(32)).unwrap();
        let removed = 4.0 * corner_area(0.49, 0.5 * PI, 8.0);
        assert_close(round.section.area(), 20.0 - removed, 1e-9);
        for p in [cut, round] {
            assert_eq!(p.section.bounds().max(), [20.0, 1.0]);
        }
    }

    #[test]
    fn profile_corners_leave_smooth_outlines_alone_and_check_their_input() {
        let smooth = Profile2D::circle(10.0, Some(400)).unwrap();
        for p in [
            smooth.fillet(2.0, None).unwrap(),
            smooth.chamfer(2.0).unwrap(),
        ] {
            assert_eq!(p.section.num_vert(), 400);
            assert_close(p.section.area(), smooth.section.area(), 1e-9);
        }
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let err = smooth.fillet(bad, None).unwrap_err().to_string();
            assert!(err.contains("`r` must be greater than 0"), "{err}");
            let err = smooth.chamfer(bad).unwrap_err().to_string();
            assert!(err.contains("`d` must be greater than 0"), "{err}");
        }
        let err = smooth.fillet(1.0, Some(2)).unwrap_err().to_string();
        assert!(err.contains("`segs`"), "{err}");
    }

    /// Volume that a bevel removes from one end, for bevels that do not run into each other.
    ///
    /// The section loses `P * x + K * x²` of its area at inset `x`, where every convex corner
    /// lowers `K` by the overlap of its miter and every concave one raises it by its fan.
    fn bevel_volume(profile: &Profile2D, bevel: Bevel, segs: u32) -> f64 {
        let (mut perimeter, mut k) = (0.0, 0.0);
        for points in profile.contours() {
            let n = points.len();
            for i in 0..n {
                let (a, b, c) = (points[i], points[(i + 1) % n], points[(i + 2) % n]);
                perimeter += a.distance(b);
                let turn = turn_angle((b - a).normalize(), (c - b).normalize());
                if turn > 0.0 {
                    k -= (0.5 * turn).tan();
                } else {
                    let steps = f64::from(arc_segments(-turn, segs));
                    k += 0.5 * steps * (-turn / steps).sin();
                }
            }
        }
        let loss = |x: f64| perimeter * x + k * x * x;
        let cutter = BevelCutter::new(bevel, Some(segs), 0.0, true).unwrap();
        let chain = match bevel {
            Bevel::Chamfer(c) => vec![DVec2::new(0.0, c), DVec2::new(c, 0.0)],
            Bevel::Fillet(_) => cutter.chain[..cutter.chain.len() - 1].to_vec(),
        };
        // Simpson's rule is exact here, because the loss is quadratic along every segment.
        chain
            .windows(2)
            .map(|w| {
                let mid = 0.5 * (w[0].x + w[1].x);
                (w[0].y - w[1].y) / 6.0 * (loss(w[0].x) + 4.0 * loss(mid) + loss(w[1].x))
            })
            .sum()
    }

    fn beveled(
        profile: &Profile2D,
        height: f64,
        top: Option<Bevel>,
        bottom: Option<Bevel>,
        segs: u32,
    ) -> Result<Solid> {
        let options = ExtrudeOptions {
            top,
            bottom,
            segs: Some(segs),
            ..ExtrudeOptions::default()
        };
        profile.extrude_with(height, &options)
    }

    #[test]
    fn beveled_extrusions_remove_the_exact_volume() {
        use Bevel::{Chamfer, Fillet};
        let shapes = [
            ("rect", Profile2D::rect(20.0, 10.0, false).unwrap(), 0),
            ("L", l_bracket(), 0),
            ("L rotated", l_bracket().rotate(37.0), 0),
            ("L rounded", l_bracket().fillet(3.0, None).unwrap(), 0),
            ("plate", plate_with_hole(), 1),
            ("plate rotated", plate_with_hole().rotate(11.3), 1),
            ("disc", Profile2D::circle(10.0, None).unwrap(), 0),
            ("triangle", Profile2D::regular_polygon(3, 12.0).unwrap(), 0),
            (
                "acute notch",
                Profile2D::polygon(&[
                    [0.0, 0.0],
                    [30.0, 0.0],
                    [30.0, 20.0],
                    [18.0, 20.0],
                    [15.0, 8.0],
                    [12.0, 20.0],
                    [0.0, 20.0],
                ])
                .unwrap(),
                0,
            ),
        ];
        let bevels = [
            (Some(Chamfer(1.0)), Some(Chamfer(0.5))),
            (Some(Fillet(1.5)), Some(Chamfer(0.5))),
            (Some(Fillet(1.0)), Some(Fillet(1.0))),
            (Some(Chamfer(1.0)), None),
            (None, Some(Fillet(1.5))),
        ];
        for (name, profile, genus) in &shapes {
            for (top, bottom) in bevels {
                let label = format!("{name} {top:?} {bottom:?}");
                let solid = beveled(profile, 6.0, top, bottom, 32).unwrap();
                let removed: f64 = [top, bottom]
                    .into_iter()
                    .flatten()
                    .map(|b| bevel_volume(profile, b, 32))
                    .sum();
                let expected = 6.0 * profile.section.area() - removed;
                assert!(
                    (solid.volume() - expected).abs() < 1e-6,
                    "{label}: volume {}, expected {expected}",
                    solid.volume()
                );
                assert_printable(&label, &solid);
                assert_eq!(solid.manifold.decompose().len(), 1, "{label}");
                assert_eq!(solid.manifold.genus(), *genus, "{label}");
                let (b, r) = (solid.bounds().unwrap(), profile.section.bounds());
                assert!(
                    b.min.abs_diff_eq(DVec2::from(r.min()).extend(0.0), 1e-9)
                        && b.max.abs_diff_eq(DVec2::from(r.max()).extend(6.0), 1e-9),
                    "{label}: {b:?}"
                );
            }
        }
    }

    #[test]
    fn beveled_rect_matches_chamfered_box_and_the_analytic_fillet() {
        let rect = Profile2D::rect(20.0, 12.0, false).unwrap();
        let c = Some(Bevel::Chamfer(1.5));
        let chamfered = beveled(&rect, 8.0, c, c, 32).unwrap();
        let reference = Solid::chamfered_box(20.0, 12.0, 8.0, 1.5).unwrap();
        assert_close(chamfered.volume(), reference.volume(), 1e-6);

        let r = 1.5f64;
        let f = Some(Bevel::Fillet(r));
        let rounded = beveled(&rect, 8.0, f, f, 128).unwrap();
        let corners = 4.0 * r.powi(3) * (5.0 / 3.0 - 0.5 * PI);
        let removed = 2.0 * (64.0 * r * r * (1.0 - PI / 4.0) - corners);
        assert_close(rounded.volume(), 20.0 * 12.0 * 8.0 - removed, 0.1);
        assert!(rounded.volume() > chamfered.volume());
    }

    #[test]
    fn bevels_wider_than_half_a_wall_leave_a_watertight_ridge() {
        let wall = Profile2D::rect(20.0, 2.0, false).unwrap();
        for size in [1.0, 1.5] {
            for bevel in [Bevel::Chamfer(size), Bevel::Fillet(size)] {
                let solid = beveled(&wall, 5.0, Some(bevel), None, 32).unwrap();
                assert_printable("ridge", &solid);
                assert!(solid.bounds().unwrap().max.z <= 5.0);
            }
        }
        // Two walls next to a narrow slot, each beveled from both of its sides only.
        let slot = Profile2D::rect(16.0, 1.0, false)
            .unwrap()
            .translate(2.0, 1.0);
        let slotted = Profile2D::rect(20.0, 3.0, false)
            .unwrap()
            .subtract_all(&[slot]);
        let solid = beveled(&slotted, 5.0, Some(Bevel::Chamfer(1.8)), None, 32).unwrap();
        assert_printable("slotted", &solid);
        let mid = Solid::cuboid(4.0, 3.0, 9.0, false)
            .unwrap()
            .translate(DVec3::new(8.0, 0.0, 0.0));
        let walls = solid.intersect(&mid);
        // Every wall ends in a 45° roof whose eaves are 1.8 mm below the end face.
        assert_close(walls.volume(), 2.0 * 4.0 * (3.2 + 0.25), 1e-6);
    }

    #[test]
    fn invalid_bevels_are_rejected() {
        let rect = Profile2D::rect(20.0, 10.0, false).unwrap();
        let c = |v| Some(Bevel::Chamfer(v));
        let message = |r: Result<Solid>| r.unwrap_err().to_string();
        assert!(message(beveled(&rect, 5.0, c(-1.0), None, 32)).contains("`chamferTop`"));
        assert!(message(beveled(&rect, 5.0, None, c(f64::NAN), 32)).contains("`chamferBottom`"));
        assert!(message(beveled(&rect, 5.0, c(3.0), c(2.0), 32)).contains("smaller than `height`"));
        assert!(message(beveled(&rect, 5.0, c(1.0), None, 2)).contains("`segs`"));
        for options in [
            ExtrudeOptions {
                twist_deg: 10.0,
                top: c(1.0),
                ..ExtrudeOptions::default()
            },
            ExtrudeOptions {
                scale_top: DVec2::splat(0.5),
                bottom: c(1.0),
                ..ExtrudeOptions::default()
            },
        ] {
            assert!(message(rect.extrude_with(5.0, &options)).contains("`twistDeg` or `scaleTop`"));
        }
    }

    #[test]
    fn bevels_enforce_the_triangle_limit() {
        let ring = Profile2D::circle(1.0, Some(512)).unwrap();
        let copies: Vec<Profile2D> = (0..100)
            .map(|i| ring.translate(3.0 * f64::from(i), 0.0))
            .collect();
        let bevel = Some(Bevel::Fillet(0.2));
        let err = beveled(&Profile2D::union_all(&copies), 5.0, bevel, bevel, 512).unwrap_err();
        assert!(err.to_string().contains("(limit 2000000)"), "{err}");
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
