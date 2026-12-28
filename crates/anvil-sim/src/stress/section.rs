//! Beam theory on a single cross-section.

use crate::geometry::DisjointSets;
use glam::{DVec2, DVec3};
use std::collections::HashMap;

/// Cross-sections smaller than this (mm²) are rounding errors of the mesh.
const MIN_AREA_MM2: f64 = 1.0e-6;

/// Coordinate frame of a family of parallel cutting planes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Frame {
    origin: DVec3,
    u: DVec3,
    v: DVec3,
    pub normal: DVec3,
}

impl Frame {
    /// `normal` must have unit length.
    pub fn new(origin: DVec3, normal: DVec3) -> Self {
        let u = normal.any_orthonormal_vector();
        Self {
            origin,
            u,
            v: normal.cross(u),
            normal,
        }
    }

    pub fn height(&self, point: DVec3) -> f64 {
        (point - self.origin).dot(self.normal)
    }

    pub fn in_plane(&self, point: DVec3) -> DVec2 {
        self.across(point - self.origin)
    }

    fn across(&self, vector: DVec3) -> DVec2 {
        DVec2::new(vector.dot(self.u), vector.dot(self.v))
    }

    pub fn to_world(self, point: DVec2, height: f64) -> DVec3 {
        self.origin + self.u * point.x + self.v * point.y + self.normal * height
    }
}

/// Area integrals over the inside of an outline, by Green's theorem. Outlines run counter-clockwise
/// around material and clockwise around holes; their segments may come in any order.
#[derive(Clone, Copy, Debug, Default)]
struct Moments {
    area: f64,
    first: DVec2,
    xx: f64,
    yy: f64,
    xy: f64,
}

/// Boundary of the material in a cutting plane, as directed segments with the material on their
/// left.
#[derive(Clone, Debug, Default)]
pub(super) struct Outline {
    segments: Vec<[DVec2; 2]>,
    moments: Moments,
}

impl Outline {
    pub fn push(&mut self, [a, b]: [DVec2; 2]) {
        let cross = a.perp_dot(b);
        let m = &mut self.moments;
        m.area += cross / 2.0;
        m.first += (a + b) * (cross / 6.0);
        m.xx += (a.x * a.x + a.x * b.x + b.x * b.x) * (cross / 12.0);
        m.yy += (a.y * a.y + a.y * b.y + b.y * b.y) * (cross / 12.0);
        m.xy += (a.x * b.y + 2.0 * (a.x * a.y + b.x * b.y) + b.x * a.y) * (cross / 24.0);
        self.segments.push([a, b]);
    }

    pub fn extend(&mut self, other: &Self) {
        for &segment in &other.segments {
            self.push(segment);
        }
    }

    /// Negative for the outline of a cavity.
    pub fn area(&self) -> f64 {
        self.moments.area
    }

    pub fn start(&self) -> DVec2 {
        self.segments[0][0]
    }

    pub fn contains(&self, point: DVec2) -> bool {
        let crossings = self.segments.iter().filter(|[a, b]| {
            (a.y > point.y) != (b.y > point.y)
                && point.x < a.x + (point.y - a.y) / (b.y - a.y) * (b.x - a.x)
        });
        crossings.count() % 2 == 1
    }

    /// Number of separate solid (positive-area) outer loops in this cross-section.
    ///
    /// Negative-area internal cavities/holes are excluded, and tiny slivers below 1% of the
    /// positive solid area are ignored. A hollow tube has `1`, while a U-frame or two-legged
    /// bracket has `>= 2`.
    pub fn positive_loop_count(&self) -> usize {
        if self.segments.is_empty() {
            return 0;
        }
        const QUANT_SCALE: f64 = 1.0e4;
        let mut vert_ids: HashMap<(i64, i64), usize> = HashMap::with_capacity(self.segments.len());
        let mut next_id = 0usize;
        let mut seg_ids: Vec<(usize, usize, f64)> = Vec::with_capacity(self.segments.len());
        for &[a, b] in &self.segments {
            let mut id_of = |p: DVec2| {
                let key = ((p.x * QUANT_SCALE).round() as i64, (p.y * QUANT_SCALE).round() as i64);
                *vert_ids.entry(key).or_insert_with(|| {
                    let id = next_id;
                    next_id += 1;
                    id
                })
            };
            let ia = id_of(a);
            let ib = id_of(b);
            seg_ids.push((ia, ib, 0.5 * a.perp_dot(b)));
        }
        let mut sets = DisjointSets::new(next_id);
        for &(ia, ib, _) in &seg_ids {
            sets.union(ia, ib);
        }
        let mut areas: HashMap<usize, f64> = HashMap::new();
        for &(ia, _, signed_area) in &seg_ids {
            *areas.entry(sets.find(ia)).or_insert(0.0) += signed_area;
        }
        let total_positive: f64 = areas.values().copied().filter(|&a| a > MIN_AREA_MM2).sum();
        if total_positive <= MIN_AREA_MM2 {
            return 0;
        }
        let min_significant = (0.01 * total_positive).max(MIN_AREA_MM2);
        areas
            .values()
            .filter(|&&a| a >= min_significant)
            .count()
    }
}

/// Stress in one point of a cross-section (MPa).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Stress {
    /// Normal to the section, positive in tension.
    pub normal: f64,
    pub shear: f64,
}

impl Stress {
    pub fn von_mises(&self) -> f64 {
        (self.normal * self.normal + 3.0 * self.shear * self.shear).sqrt()
    }

    pub fn scaled(self, factor: f64) -> Self {
        Self {
            normal: self.normal * factor,
            shear: self.shear * factor,
        }
    }

    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self {
            normal: self.normal + (other.normal - self.normal) * t,
            shear: self.shear + (other.shear - self.shear) * t,
        }
    }
}

/// Stress distribution over a cross-section that passes a force on.
#[derive(Clone, Debug)]
pub(super) struct Section {
    pub height: f64,
    pub area: f64,
    /// The shorter side of the rectangle with the same area and stiffness.
    pub thickness: f64,
    /// Number of separate solid (positive-area) loops in this cross-section.
    pub positive_loops: usize,
    /// Smaller principal second moment of area (mm⁴), used for Euler buckling.
    pub i_min: f64,
    /// Polar moment of area `I_xx + I_yy` (mm⁴), used for torsional stiffness.
    pub polar_moment: f64,
    /// Bending strain-energy integrand `∫ σ_bend² dA = gx² I_xx + gy² I_yy + 2 gx gy I_xy` (N²/mm²).
    pub bend_energy_factor: f64,
    /// Axial force normal to the section (N).
    pub axial_force: f64,
    /// Transverse shear force in the section plane (N).
    pub shear_force: f64,
    /// Twisting torque about the section normal (N·mm).
    pub torque: f64,
    /// Peak shear stress on the section outline (MPa).
    pub max_shear: f64,
    /// Peak same-point combined interlayer stress `sqrt(max(0, σ_n)² + 3 τ²)` on the outline (MPa).
    pub max_tensile_von_mises: f64,
    centroid: DVec2,
    /// Extent of the material.
    min: DVec2,
    max: DVec2,
    /// Normal stress at the centroid and its change per mm.
    direct: f64,
    gradient: DVec2,
    shear: f64,
    /// Shear stress per mm from the centroid.
    twist: f64,
    /// Lowest and highest normal stress on the outline.
    range: [f64; 2],
    /// The most stressed point of the outline. The more tensile one of two equals.
    pub peak: (DVec2, Stress),
}

impl Section {
    /// `force` acts at `load_point` on the side of the section that the frame's normal points to.
    /// Without a point it passes through the centroid, so that it bends nothing. Returns `None`
    /// when the outline encloses no area.
    pub fn new(
        frame: &Frame,
        height: f64,
        outline: &Outline,
        force: DVec3,
        load_point: Option<DVec3>,
    ) -> Option<Self> {
        let m = &outline.moments;
        if m.area <= MIN_AREA_MM2 {
            return None;
        }
        let centroid = m.first / m.area;
        let xx = m.xx - m.area * centroid.x * centroid.x;
        let yy = m.yy - m.area * centroid.y * centroid.y;
        let xy = m.xy - m.area * centroid.x * centroid.y;
        let determinant = xx * yy - xy * xy;
        if xx <= 0.0 || yy <= 0.0 || determinant <= 1.0e-12 * xx * yy {
            return None;
        }
        // Smaller principal moment of area; the difference of the two would lose its precision.
        let largest = 0.5 * (xx + yy) + (0.5 * (xx - yy)).hypot(xy);
        let weakest = determinant / largest;

        let lever = load_point.map_or(DVec3::ZERO, |p| p - frame.to_world(centroid, height));
        let moment = lever.cross(force);
        let bending = frame.across(moment);
        // The stress `direct + gradient · (x, y)` has to add up to the force and to the moments
        // `∫ stress y = bending.x` and `∫ stress x = -bending.y`.
        let gradient = DVec2::new(
            -bending.y * yy - bending.x * xy,
            bending.x * xx + bending.y * xy,
        ) / determinant;
        let axial_force = force.dot(frame.normal);
        let shear_force = frame.across(force).length();
        let torque = moment.dot(frame.normal);
        let polar_moment = xx + yy;
        let bend_energy_factor = (gradient.x * gradient.x * xx
            + gradient.y * gradient.y * yy
            + 2.0 * gradient.x * gradient.y * xy)
            .max(0.0);
        let mut section = Self {
            height,
            area: m.area,
            thickness: (12.0 * weakest / m.area).sqrt(),
            positive_loops: outline.positive_loop_count(),
            i_min: weakest,
            polar_moment,
            bend_energy_factor,
            axial_force,
            shear_force,
            torque,
            max_shear: 0.0,
            max_tensile_von_mises: 0.0,
            centroid,
            min: DVec2::INFINITY,
            max: DVec2::NEG_INFINITY,
            direct: axial_force / m.area,
            gradient,
            shear: 1.5 * shear_force / m.area,
            twist: torque.abs() / polar_moment,
            range: [f64::NEG_INFINITY, f64::INFINITY],
            peak: (centroid, Stress::default()),
        };
        let mut range = [f64::INFINITY, f64::NEG_INFINITY];
        for &point in outline.segments.iter().flatten() {
            section.min = section.min.min(point);
            section.max = section.max.max(point);
            let stress = section.at(point);
            range = [range[0].min(stress.normal), range[1].max(stress.normal)];
            section.max_shear = section.max_shear.max(stress.shear);
            let tensile_vm = stress.normal.max(0.0).hypot(3.0_f64.sqrt() * stress.shear);
            section.max_tensile_von_mises = section.max_tensile_von_mises.max(tensile_vm);
            let (value, highest) = (stress.von_mises(), section.peak.1.von_mises());
            let is_tie = (value - highest).abs() <= 1.0e-6 * highest;
            if value > highest && !is_tie || is_tie && stress.normal > section.peak.1.normal {
                section.peak = (point, stress);
            }
        }
        section.range = range;
        Some(section)
    }

    pub fn highest_tension(&self) -> f64 {
        self.range[1].max(0.0)
    }

    fn at(&self, point: DVec2) -> Stress {
        let offset = point - self.centroid;
        Stress {
            normal: (self.direct + self.gradient.dot(offset)).clamp(self.range[0], self.range[1]),
            shear: self.shear + self.twist * offset.length(),
        }
    }

    /// Stress at a point of the surface next to the section. It fades out over the thickness of
    /// the section for points beyond `reach` (mm) from its material.
    pub fn near(&self, point: DVec2, reach: f64) -> Stress {
        let inside = point.clamp(self.min, self.max);
        let outside = (inside.distance(point) - reach).max(0.0);
        self.at(inside).scaled(self.fade(outside))
    }

    /// Stress at a point of the surface `distance` before the first or after the last section.
    pub fn beyond(&self, point: DVec2, distance: f64) -> Stress {
        let inside = point.clamp(self.min, self.max);
        let away = inside.distance(point).hypot(distance);
        self.at(inside).scaled(self.fade(away))
    }

    fn fade(&self, distance: f64) -> f64 {
        (1.0 - distance / self.thickness).max(0.0)
    }
}
