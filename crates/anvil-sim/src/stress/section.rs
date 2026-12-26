//! Beam theory on a single cross-section.

use glam::{DVec2, DVec3};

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
        let mut section = Self {
            height,
            area: m.area,
            thickness: (12.0 * weakest / m.area).sqrt(),
            centroid,
            min: DVec2::INFINITY,
            max: DVec2::NEG_INFINITY,
            direct: force.dot(frame.normal) / m.area,
            gradient,
            shear: 1.5 * frame.across(force).length() / m.area,
            twist: moment.dot(frame.normal).abs() / (xx + yy),
            range: [f64::NEG_INFINITY, f64::INFINITY],
            peak: (centroid, Stress::default()),
        };
        let mut range = [f64::INFINITY, f64::NEG_INFINITY];
        for &point in outline.segments.iter().flatten() {
            section.min = section.min.min(point);
            section.max = section.max.max(point);
            let stress = section.at(point);
            range = [range[0].min(stress.normal), range[1].max(stress.normal)];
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
