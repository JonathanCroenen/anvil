//! Involute spur/helical gears and racks with exact per-tooth convex colliders.
//!
//! `clearance` is the gap in millimeters left at each tooth flank and behind each tooth tip when
//! two parts made with the same value mesh at their nominal center distance. Each part gives up
//! half of the flank gap.

use crate::geom::{
    GearZone, MAX_COLLIDER_HULLS, MAX_DIVISIONS, MAX_TRIANGLES, Profile2D, RackZone, Solid,
    ToothKeepout,
};
use anvil_core::{ColliderHint, GearMeta};
use anyhow::{Result, ensure};
use glam::{DVec2, DVec3};
use std::f64::consts::{PI, TAU};

/// Tooth height above the pitch line, in modules.
const ADDENDUM: f64 = 1.0;
/// Tooth depth below the pitch line, in modules, before `clearance` is added.
const DEDENDUM: f64 = 1.25;
/// Narrowest half-width of a tooth tip, in modules. Longer teeth are cut off at this width.
const MIN_TIP_HALF_WIDTH: f64 = 0.05;
/// Outline points along the involute part of each flank.
const INVOLUTE_STEPS: usize = 10;
/// Outline points along the part of each flank below the base circle.
const ROOT_STEPS: usize = 8;
/// Twist covered by one mesh slice of a helical gear.
const MESH_TWIST_STEP_DEG: f64 = 2.0;
/// Twist covered by one convex collider slice of a helical tooth.
const COLLIDER_TWIST_STEP_DEG: f64 = 5.0;
/// Maximum axial collider slices per tooth before falling back to VHACD.
const MAX_COLLIDER_SLICES: u32 = 200;
/// Maximum inward concavity (as a fraction of `module`) tolerated in a single tooth collider hull.
const MAX_TOOTH_CONCAVITY_RATIO: f64 = 0.005;
/// Corners of the convex hub collider.
const HUB_CORNERS: u32 = 48;

#[derive(Debug, Clone)]
pub struct SpurGearSpec {
    pub teeth: u32,
    pub module: f64,
    pub thickness: f64,
    /// Shaft hole diameter, 0 for none.
    pub bore: f64,
    pub pressure_angle_deg: f64,
    pub clearance: f64,
    /// Helix angle at the pitch circle, positive for a right-hand helix.
    pub helix_deg: f64,
    /// Extra tooth thinning at the pitch circle, measured along the circle.
    pub backlash: f64,
}

#[derive(Debug, Clone)]
pub struct RackSpec {
    pub teeth: u32,
    pub module: f64,
    pub thickness: f64,
    /// Bar height below the tooth roots.
    pub base_height: f64,
    pub pressure_angle_deg: f64,
    pub clearance: f64,
}

fn ensure_tooth_params(module: f64, thickness: f64, angle_deg: f64, clearance: f64) -> Result<()> {
    let positive_f32 = f64::from(f32::MIN_POSITIVE)..=f64::from(f32::MAX);
    ensure!(
        positive_f32.contains(&module),
        "`module` must be greater than 0 and representable as a 32-bit float, got {module}"
    );
    ensure!(
        positive_f32.contains(&thickness),
        "`thickness` must be greater than 0 and representable as a 32-bit float, got {thickness}"
    );
    ensure!(
        (10.0..=35.0).contains(&angle_deg),
        "`pressure_angle` must be between 10 and 35 degrees, got {angle_deg}"
    );
    ensure!(
        clearance >= 0.0 && clearance.is_finite(),
        "`clearance` must be >= 0, got {clearance}"
    );
    Ok(())
}

/// Shape of one gear tooth, described by its angular half-width at each radius.
struct GearTooth {
    pitch_r: f64,
    base_r: f64,
    root_r: f64,
    tip_r: f64,
    base_half_angle: f64,
    half_pitch_angle: f64,
    /// Radius reached by the tip corners of a mating rack grown by half the flank gap, and the
    /// half-width of that tip.
    cutter_r: f64,
    cutter_half_width: f64,
}

impl GearTooth {
    fn new(spec: &SpurGearSpec) -> Result<Self> {
        let m = spec.module;
        let z = f64::from(spec.teeth);
        let alpha = spec.pressure_angle_deg.to_radians();
        let pitch_r = 0.5 * m * z;
        let base_r = pitch_r * alpha.cos();
        let half_gap = 0.5 * spec.clearance;
        // On a helical gear the 3D surface normal tilts out of the transverse plane by the base
        // helix angle, so achieving `half_gap` normal clearance requires a wider transverse shift.
        let base_helix = (alpha.cos() * spec.helix_deg.to_radians().tan()).atan();
        let transverse_half_gap = half_gap / base_helix.cos();

        // Moving an involute along its transverse normal rotates it about its base circle.
        let base_half_angle = PI / (2.0 * z) + alpha.tan()
            - alpha
            - transverse_half_gap / base_r
            - 0.5 * spec.backlash / pitch_r;

        let cutter_depth = ADDENDUM * m + half_gap;
        let mut tooth = Self {
            pitch_r,
            base_r,
            root_r: pitch_r - DEDENDUM * m - spec.clearance,
            tip_r: pitch_r + ADDENDUM * m,
            base_half_angle,
            half_pitch_angle: PI / z,
            cutter_r: pitch_r - cutter_depth,
            cutter_half_width: 0.25 * PI * m - cutter_depth * alpha.tan()
                + transverse_half_gap / alpha.cos()
                + 0.5 * spec.backlash,
        };
        ensure!(
            tooth.root_r > 0.0,
            "`clearance` {} leaves no gear body; use more teeth or a larger module",
            spec.clearance
        );
        let min_tip = MIN_TIP_HALF_WIDTH * m;
        ensure!(
            tooth.half_angle(pitch_r) * pitch_r > min_tip,
            "`clearance` {} and `backlash` {} leave no tooth at module {m}",
            spec.clearance,
            spec.backlash
        );
        if tooth.half_angle(tooth.tip_r) * tooth.tip_r <= min_tip {
            let (mut low, mut high) = (pitch_r, tooth.tip_r);
            for _ in 0..48 {
                let mid = 0.5 * (low + high);
                if tooth.half_angle(mid) * mid <= min_tip {
                    high = mid;
                } else {
                    low = mid;
                }
            }
            tooth.tip_r = low;
        }
        for r in tooth.flank_radii() {
            ensure!(
                tooth.half_angle(r) * r > min_tip,
                "undercut pinches the tooth neck (teeth={}, pressure_angle={}, clearance={}, backlash={}); use more teeth, a larger `pressure_angle`, or smaller `clearance`/`backlash`",
                spec.teeth,
                spec.pressure_angle_deg,
                spec.clearance,
                spec.backlash
            );
        }
        Ok(tooth)
    }

    /// Half of the angle covered by the tooth at radius `r`.
    fn half_angle(&self, r: f64) -> f64 {
        // Angle whose tangent is the involute roll angle, zero on and below the base circle.
        let pressure = (self.base_r / r).min(1.0).acos();
        let involute = self.base_half_angle - (pressure.tan() - pressure);
        if r < self.pitch_r {
            involute.min(self.undercut_half_angle(r))
        } else {
            involute
        }
    }

    /// Tooth half-angle left after the tip corner of a mating rack sweeps through the gap.
    ///
    /// The corner traces a trochoid. It only cuts into the flank on gears with few teeth.
    fn undercut_half_angle(&self, r: f64) -> f64 {
        let along = (r * r - self.cutter_r * self.cutter_r).max(0.0).sqrt();
        let gap = along.atan2(self.cutter_r) - (along - self.cutter_half_width) / self.pitch_r;
        self.half_pitch_angle - gap
    }

    /// Radii at which the flank is sampled, from root to tip.
    fn flank_radii(&self) -> Vec<f64> {
        let mut radii = vec![self.root_r];
        if self.base_r > self.root_r {
            let start = self.root_r.max(self.cutter_r).min(self.base_r);
            radii.extend(
                (0..ROOT_STEPS)
                    .map(|i| start + (self.base_r - start) * i as f64 / ROOT_STEPS as f64),
            );
        }
        let roll = |r: f64| ((r / self.base_r).powi(2) - 1.0).max(0.0).sqrt();
        let (from, to) = (roll(self.root_r.max(self.base_r)), roll(self.tip_r));
        radii.extend((0..=INVOLUTE_STEPS).map(|i| {
            if i == INVOLUTE_STEPS {
                self.tip_r
            } else {
                let t = from + (to - from) * i as f64 / INVOLUTE_STEPS as f64;
                self.base_r * (1.0 + t * t).sqrt()
            }
        }));
        radii.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        radii
    }

    /// Upper flank points (y > 0) from root to tip.
    fn upper_flank(&self) -> Vec<DVec2> {
        self.flank_radii()
            .into_iter()
            .map(|r| r * DVec2::from_angle(self.half_angle(r)))
            .collect()
    }

    /// Counter-clockwise outline of the tooth centered on +X, from root to tip to root.
    fn outline(&self) -> Vec<DVec2> {
        let upper = self.upper_flank();
        symmetric_outline(&upper, Some(self.tip_r))
    }

    /// One or more symmetric CCW tooth slices whose convex hulls stay within `tol` of the flank.
    ///
    /// Returns `None` if the flank is not monotonic in X.
    fn collider_outlines(&self, tol: f64) -> Option<Vec<Vec<DVec2>>> {
        let upper = self.upper_flank();
        if upper.windows(2).any(|w| w[1].x <= w[0].x) {
            return None;
        }
        let mut pieces = Vec::new();
        split_flank(&upper, tol, &mut pieces);
        let last = pieces.len().saturating_sub(1);
        Some(
            pieces
                .into_iter()
                .enumerate()
                .map(|(i, slice)| symmetric_outline(slice, (i == last).then_some(self.tip_r)))
                .collect(),
        )
    }
}

/// Builds a counter-clockwise tooth outline symmetric about +X from an upper flank slice.
fn symmetric_outline(upper: &[DVec2], tip_r: Option<f64>) -> Vec<DVec2> {
    let mut points = Vec::with_capacity(2 * upper.len() + usize::from(tip_r.is_some()));
    points.extend(upper.iter().map(|p| DVec2::new(p.x, -p.y)));
    if let Some(tip_r) = tip_r {
        points.push(DVec2::new(tip_r, 0.0));
    }
    points.extend(upper.iter().rev().copied());
    points
}

/// Maximum inward distance from any point of an X-monotonic upper flank to its upper convex hull.
fn max_flank_concavity(pts: &[DVec2]) -> (f64, usize) {
    let mut hull: Vec<DVec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        while hull.len() >= 2 {
            let a = hull[hull.len() - 2];
            let b = hull[hull.len() - 1];
            if (b - a).perp_dot(p - b) > 0.0 {
                hull.pop();
            } else {
                break;
            }
        }
        hull.push(p);
    }

    let mut max_d = 0.0;
    let mut max_idx = 0;
    let mut seg = 0;
    for (idx, &p) in pts.iter().enumerate() {
        while seg + 1 < hull.len() && hull[seg + 1].x < p.x - 1e-12 {
            seg += 1;
        }
        if seg + 1 < hull.len() {
            let h0 = hull[seg];
            let h1 = hull[seg + 1];
            let edge = h1 - h0;
            let len = edge.length();
            if len > 0.0 {
                let d = (p - h0).perp_dot(edge) / len;
                if d > max_d {
                    max_d = d;
                    max_idx = idx;
                }
            }
        }
    }
    (max_d, max_idx)
}

/// Splits an undercut flank at its deepest concavity until every piece's hull stays within `tol`.
fn split_flank<'a>(pts: &'a [DVec2], tol: f64, out: &mut Vec<&'a [DVec2]>) {
    if pts.len() <= 2 {
        out.push(pts);
        return;
    }
    let (max_d, midx) = max_flank_concavity(pts);
    if max_d <= tol || midx == 0 || midx + 1 >= pts.len() {
        out.push(pts);
    } else {
        split_flank(&pts[..=midx], tol, out);
        split_flank(&pts[midx..], tol, out);
    }
}

/// Convex prism with the same outline at `z0` and `z1`, turned by `a0` and `a1` radians.
fn prism_points(outline: &[DVec2], (z0, a0): (f64, f64), (z1, a1): (f64, f64)) -> Vec<[f32; 3]> {
    [(z0, a0), (z1, a1)]
        .into_iter()
        .flat_map(|(z, a)| {
            let turn = DVec2::from_angle(a);
            outline
                .iter()
                .map(move |&p| turn.rotate(p).extend(z).as_vec3().to_array())
        })
        .collect()
}

/// Involute gear on `z = 0..thickness`, centered on the Z axis with a tooth pointing along +X.
pub fn spur_gear(spec: &SpurGearSpec) -> Result<Solid> {
    ensure_tooth_params(
        spec.module,
        spec.thickness,
        spec.pressure_angle_deg,
        spec.clearance,
    )?;
    ensure!(
        (6..=400).contains(&spec.teeth),
        "`teeth` must be between 6 and 400, got {}",
        spec.teeth
    );
    ensure!(
        spec.backlash >= 0.0,
        "`backlash` must be >= 0, got {}",
        spec.backlash
    );
    ensure!(
        spec.helix_deg.abs() <= 45.0,
        "`helix_deg` must be between -45 and 45, got {}",
        spec.helix_deg
    );
    let tooth = GearTooth::new(spec)?;
    ensure!(
        (tooth.tip_r as f32).is_finite(),
        "gear outer radius ({}) overflows 32-bit float precision",
        tooth.tip_r
    );
    ensure!(
        spec.bore >= 0.0 && 0.5 * spec.bore < tooth.root_r,
        "`bore` diameter must be between 0 and the root diameter ({:.2}), got {}",
        2.0 * tooth.root_r,
        spec.bore
    );

    let outline = tooth.outline();
    let tooth_angle = |i: u32| TAU * f64::from(i) / f64::from(spec.teeth);
    let mut section = Vec::with_capacity(spec.teeth as usize * (outline.len() + 1));
    for i in 0..spec.teeth {
        let turn = DVec2::from_angle(tooth_angle(i));
        section.extend(outline.iter().map(|&p| turn.rotate(p).to_array()));
        let mid_gap = DVec2::from_angle(tooth_angle(i) + tooth.half_pitch_angle);
        section.push((tooth.root_r * mid_gap).to_array());
    }
    let mut profile = Profile2D::polygon(&section)?;
    if spec.bore > 0.0 {
        profile = profile.subtract_all(&[Profile2D::circle(0.5 * spec.bore, None)?]);
    }

    let twist = spec.thickness * spec.helix_deg.to_radians().tan() / tooth.pitch_r;
    let twist_deg = twist.to_degrees();
    let mesh_slices = (twist_deg.abs() / MESH_TWIST_STEP_DEG).ceil() as u32;
    ensure!(
        mesh_slices <= MAX_DIVISIONS,
        "spurGear helical twist ({twist_deg:.1}°) requires {mesh_slices} slices (limit {MAX_DIVISIONS}); reduce `thickness` or `helix_deg`, or increase `teeth`/`module`"
    );
    let estimated_triangles = profile
        .section
        .num_vert()
        .saturating_mul(mesh_slices.max(1) as usize)
        .saturating_mul(2);
    ensure!(
        estimated_triangles <= MAX_TRIANGLES,
        "spurGear would produce about {estimated_triangles} triangles (limit {MAX_TRIANGLES}); reduce `teeth`, `thickness`, or `helix_deg`"
    );
    let mut solid = profile.extrude(spec.thickness, Some(mesh_slices), twist_deg, DVec2::ONE)?;

    let collider_tol =
        (MAX_TOOTH_CONCAVITY_RATIO * spec.module).min(0.25 * spec.clearance.max(0.01));
    let slices = (twist_deg.abs() / COLLIDER_TWIST_STEP_DEG).ceil().max(1.0) as u32;
    solid.collider_hint = Some(match tooth.collider_outlines(collider_tol) {
        Some(pieces)
            if slices <= MAX_COLLIDER_SLICES
                && 1usize.saturating_add(
                    (spec.teeth as usize)
                        .saturating_mul(pieces.len())
                        .saturating_mul(slices as usize),
                ) <= MAX_COLLIDER_HULLS =>
        {
            let hub: Vec<DVec2> = (0..HUB_CORNERS)
                .map(|i| {
                    tooth.root_r * DVec2::from_angle(TAU * f64::from(i) / f64::from(HUB_CORNERS))
                })
                .collect();
            let mut hulls =
                Vec::with_capacity(1 + spec.teeth as usize * pieces.len() * slices as usize);
            hulls.push(prism_points(&hub, (0.0, 0.0), (spec.thickness, 0.0)));
            for i in 0..spec.teeth {
                let level = |s: u32| {
                    let t = f64::from(s) / f64::from(slices);
                    (t * spec.thickness, tooth_angle(i) + t * twist)
                };
                for piece in &pieces {
                    hulls.extend((0..slices).map(|s| prism_points(piece, level(s), level(s + 1))));
                }
            }
            ColliderHint::CompoundConvex(hulls)
        }
        _ => ColliderHint::AutoVhacd,
    });
    solid.gear = Some(GearMeta {
        teeth: spec.teeth,
        module_mm: spec.module as f32,
        pressure_angle_deg: spec.pressure_angle_deg as f32,
        pitch_radius_mm: tooth.pitch_r as f32,
        thickness_mm: spec.thickness as f32,
    });
    solid.keepout = Some(ToothKeepout::Radial(GearZone {
        center: DVec3::new(0.0, 0.0, 0.5 * spec.thickness),
        axis: DVec3::Z,
        root_radius: tooth.root_r,
        half_thickness: 0.5 * spec.thickness,
    }));
    Ok(solid)
}

/// Involute rack along +X on `z = 0..thickness`, with teeth pointing to +Y.
///
/// The pitch line is `y = 0`, the bar spans `x = 0..teeth * PI * module`, and tooth `i` is
/// centered on `x = (i + 0.5) * PI * module`.
pub fn rack(spec: &RackSpec) -> Result<Solid> {
    ensure_tooth_params(
        spec.module,
        spec.thickness,
        spec.pressure_angle_deg,
        spec.clearance,
    )?;
    ensure!(
        (1..=400).contains(&spec.teeth),
        "`teeth` must be between 1 and 400, got {}",
        spec.teeth
    );
    ensure!(
        spec.base_height > 0.0,
        "`base_height` must be greater than 0, got {}",
        spec.base_height
    );
    let m = spec.module;
    let pitch = PI * m;
    let alpha = spec.pressure_angle_deg.to_radians();
    let tip_y = ADDENDUM * m;
    let root_y = -DEDENDUM * m - spec.clearance;
    let half_width = |y: f64| 0.25 * pitch - 0.5 * spec.clearance / alpha.cos() - y * alpha.tan();
    let (tip_w, root_w) = (half_width(tip_y), half_width(root_y));
    ensure!(
        tip_w >= MIN_TIP_HALF_WIDTH * m,
        "`clearance` {} leaves no tooth tip at module {m}",
        spec.clearance
    );
    ensure!(
        root_w < 0.5 * pitch,
        "`clearance` {} is so deep that neighboring teeth merge at module {m}",
        spec.clearance
    );

    let length = pitch * f64::from(spec.teeth);
    let bottom_y = root_y - spec.base_height;
    let bar = [
        DVec2::new(0.0, root_y),
        DVec2::new(0.0, bottom_y),
        DVec2::new(length, bottom_y),
        DVec2::new(length, root_y),
    ];
    let tooth_outline = |i: u32| {
        let x = pitch * (f64::from(i) + 0.5);
        [
            DVec2::new(x + root_w, root_y),
            DVec2::new(x + tip_w, tip_y),
            DVec2::new(x - tip_w, tip_y),
            DVec2::new(x - root_w, root_y),
        ]
    };
    let section: Vec<[f64; 2]> = bar
        .into_iter()
        .chain((0..spec.teeth).rev().flat_map(tooth_outline))
        .map(|p| p.to_array())
        .collect();
    let mut solid = Profile2D::polygon(&section)?.extrude(spec.thickness, None, 0.0, DVec2::ONE)?;

    let prism = |outline: &[DVec2]| prism_points(outline, (0.0, 0.0), (spec.thickness, 0.0));
    let mut hulls = vec![prism(&bar)];
    hulls.extend((0..spec.teeth).map(|i| prism(&tooth_outline(i))));
    solid.collider_hint = Some(ColliderHint::CompoundConvex(hulls));
    solid.keepout = Some(ToothKeepout::Linear(RackZone {
        origin: DVec3::new(0.0, 0.0, 0.5 * spec.thickness),
        y_axis: DVec3::Y,
        z_axis: DVec3::Z,
        root_y,
        half_thickness: 0.5 * spec.thickness,
    }));
    Ok(solid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use manifold3d::Manifold;

    fn gear_spec(teeth: u32) -> SpurGearSpec {
        SpurGearSpec {
            teeth,
            module: 2.0,
            thickness: 8.0,
            bore: 0.0,
            pressure_angle_deg: 20.0,
            clearance: 0.2,
            helix_deg: 0.0,
            backlash: 0.0,
        }
    }

    fn rack_spec(teeth: u32) -> RackSpec {
        RackSpec {
            teeth,
            module: 2.0,
            thickness: 8.0,
            base_height: 4.0,
            pressure_angle_deg: 20.0,
            clearance: 0.2,
        }
    }

    fn hulls(solid: &Solid) -> &Vec<Vec<[f32; 3]>> {
        match solid.collider_hint.as_ref().unwrap() {
            ColliderHint::CompoundConvex(hulls) => hulls,
            other => panic!("expected a compound collider, got {other:?}"),
        }
    }

    /// Union of the convex collider pieces as a solid.
    fn collider_solid(solid: &Solid) -> Manifold {
        let pieces: Vec<Manifold> = hulls(solid)
            .iter()
            .map(|h| {
                let points: Vec<[f64; 3]> = h.iter().map(|p| p.map(f64::from)).collect();
                Manifold::hull_pts(&points)
            })
            .collect();
        Manifold::batch_union(&pieces)
    }

    fn assert_collider_matches(solid: &Solid, tolerance: f64) {
        let collider = collider_solid(solid);
        let extra = collider.difference(&solid.manifold).volume();
        let missing = solid.manifold.difference(&collider).volume();
        let volume = solid.volume();
        assert!(
            extra < tolerance * volume,
            "collider adds {extra} of {volume}"
        );
        assert!(
            missing < tolerance * volume,
            "collider misses {missing} of {volume}"
        );
    }

    /// Turn that puts a gap of the driven gear on -X, where the driver at its left has a tooth.
    fn mesh_phase_deg(driven_teeth: u32) -> f64 {
        if driven_teeth.is_multiple_of(2) {
            180.0 / f64::from(driven_teeth)
        } else {
            0.0
        }
    }

    /// Smallest gap found while rolling two gears through one tooth pitch.
    fn rolling_gap(a: &SpurGearSpec, b: &SpurGearSpec) -> f64 {
        let (driver, driven) = (spur_gear(a).unwrap(), spur_gear(b).unwrap());
        let distance = 0.5 * a.module * f64::from(a.teeth + b.teeth);
        let ratio = f64::from(a.teeth) / f64::from(b.teeth);
        (0..12)
            .map(|step| {
                let angle = 360.0 / f64::from(a.teeth) * f64::from(step) / 12.0;
                let left = driver.rotate(0.0, 0.0, angle);
                let right = driven
                    .rotate(0.0, 0.0, mesh_phase_deg(b.teeth) - angle * ratio)
                    .translate(DVec3::new(distance, 0.0, 0.0));
                assert!(
                    left.intersect(&right).is_empty(),
                    "{} and {} teeth collide at {angle} degrees",
                    a.teeth,
                    b.teeth
                );
                left.manifold.min_gap(&right.manifold, 5.0)
            })
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn gear_has_standard_proportions() {
        let spec = SpurGearSpec {
            bore: 6.0,
            ..gear_spec(16)
        };
        let gear = spur_gear(&spec).unwrap();
        let b = gear.bounds().unwrap();
        assert!((b.max.x - 18.0).abs() < 1e-6, "tip radius {}", b.max.x);
        assert_eq!((b.min.z, b.max.z), (0.0, 8.0));
        assert!(gear.to_mesh().unwrap().is_watertight_manifold());

        let meta = gear.gear.as_ref().unwrap();
        assert_eq!((meta.teeth, meta.pitch_radius_mm), (16, 16.0));

        let solid_gear = spur_gear(&gear_spec(16)).unwrap();
        let bore_volume = solid_gear.volume() - gear.volume();
        assert!(
            (bore_volume - PI * 9.0 * 8.0).abs() < 5.0,
            "bore volume {bore_volume}"
        );
    }

    #[test]
    fn tooth_thickness_at_pitch_circle_matches_theory() {
        let spec = SpurGearSpec {
            clearance: 0.0,
            ..gear_spec(24)
        };
        let tooth = GearTooth::new(&spec).unwrap();
        let thickness = 2.0 * tooth.half_angle(tooth.pitch_r) * tooth.pitch_r;
        assert!((thickness - PI).abs() < 1e-9, "thickness {thickness}");

        let thinned = GearTooth::new(&SpurGearSpec {
            backlash: 0.3,
            ..spec
        })
        .unwrap();
        let thinned = 2.0 * thinned.half_angle(thinned.pitch_r) * thinned.pitch_r;
        assert!((thickness - thinned - 0.3).abs() < 1e-9);
    }

    #[test]
    fn meshing_gears_keep_the_requested_clearance() {
        for (a, b) in [(16, 24), (17, 25), (10, 10), (8, 48), (12, 37)] {
            let gap = rolling_gap(&gear_spec(a), &gear_spec(b));
            assert!(
                (0.19..0.21).contains(&gap),
                "{a}/{b} teeth leave a gap of {gap}"
            );
        }
    }

    #[test]
    fn opposite_helices_mesh() {
        for helix_deg in [20.0, 45.0] {
            let a = SpurGearSpec {
                helix_deg,
                ..gear_spec(16)
            };
            let b = SpurGearSpec {
                helix_deg: -helix_deg,
                ..gear_spec(24)
            };
            let gap = rolling_gap(&a, &b);
            assert!(
                (0.185..0.215).contains(&gap),
                "helix {helix_deg}° leaves 3D normal gap {gap}"
            );
        }
    }

    #[test]
    fn pinion_rolls_along_rack() {
        let spec = gear_spec(12);
        let pitch = PI * spec.module;
        let pitch_r = 0.5 * spec.module * f64::from(spec.teeth);
        let bar = rack(&rack_spec(8)).unwrap();
        // A tooth points down into the gap between rack teeth 3 and 4.
        let pinion = spur_gear(&spec).unwrap();
        for step in 0..12 {
            let travel = pitch * f64::from(step) / 12.0;
            let roll = -travel / pitch_r;
            let placed = pinion
                .rotate(0.0, 0.0, -90.0 + roll.to_degrees())
                .translate(DVec3::new(4.0 * pitch + travel, pitch_r, 0.0));
            assert!(
                bar.intersect(&placed).is_empty(),
                "collision at travel {travel}"
            );
            let gap = bar.manifold.min_gap(&placed.manifold, 5.0);
            assert!((0.19..0.21).contains(&gap), "gap {gap} at travel {travel}");
        }
    }

    #[test]
    fn gear_collider_is_one_hub_plus_one_hull_per_tooth() {
        for teeth in [16, 24, 48] {
            let gear = spur_gear(&gear_spec(teeth)).unwrap();
            assert_eq!(hulls(&gear).len(), teeth as usize + 1);
            assert_collider_matches(&gear, 0.005);
        }
    }

    #[test]
    fn undercut_gear_colliders_split_and_clear_mating_gear() {
        for (a_teeth, b_teeth, clearance) in
            [(6, 6, 0.08), (6, 6, 0.2), (8, 48, 0.2), (10, 10, 0.2)]
        {
            let a = SpurGearSpec {
                clearance,
                ..gear_spec(a_teeth)
            };
            let b = SpurGearSpec {
                clearance,
                ..gear_spec(b_teeth)
            };
            let (driver, driven) = (spur_gear(&a).unwrap(), spur_gear(&b).unwrap());
            assert!(
                hulls(&driver).len() > a_teeth as usize + 1,
                "{a_teeth} teeth should split undercut tooth colliders"
            );
            assert_collider_matches(&driver, 0.005);

            let c_driver = collider_solid(&driver);
            let c_driven = collider_solid(&driven);
            let distance = 0.5 * a.module * f64::from(a.teeth + b.teeth);
            let ratio = f64::from(a.teeth) / f64::from(b.teeth);
            let min_gap = (0..12)
                .map(|step| {
                    let angle = 360.0 / f64::from(a.teeth) * f64::from(step) / 12.0;
                    let left = c_driver.rotate(0.0, 0.0, angle);
                    let right = c_driven
                        .rotate(0.0, 0.0, mesh_phase_deg(b.teeth) - angle * ratio)
                        .translate(distance, 0.0, 0.0);
                    assert!(
                        left.intersection(&right).is_empty(),
                        "colliders of {a_teeth}/{b_teeth} (clearance {clearance}) collide at {angle}°"
                    );
                    left.min_gap(&right, 5.0)
                })
                .fold(f64::INFINITY, f64::min);
            assert!(
                min_gap > 0.7 * clearance,
                "colliders of {a_teeth}/{b_teeth} (clearance {clearance}) narrowed gap to {min_gap}"
            );
        }
    }

    #[test]
    fn helical_and_rack_colliders_match_the_solid() {
        let helical = spur_gear(&SpurGearSpec {
            helix_deg: 25.0,
            ..gear_spec(16)
        })
        .unwrap();
        assert_collider_matches(&helical, 0.01);

        let bar = rack(&rack_spec(7)).unwrap();
        assert_eq!(hulls(&bar).len(), 8);
        assert_collider_matches(&bar, 1e-4);
        assert!((bar.bounds().unwrap().size().x - 7.0 * PI * 2.0).abs() < 1e-6);
        assert!(bar.to_mesh().unwrap().is_watertight_manifold());
    }

    #[test]
    fn collider_and_metadata_follow_transforms() {
        let gear = spur_gear(&gear_spec(16)).unwrap();
        let moved = gear
            .rotate(30.0, 40.0, 50.0)
            .translate(DVec3::new(100.0, -20.0, 7.0))
            .mirror(DVec3::new(1.0, 1.0, 0.0))
            .unwrap()
            .scale(DVec3::splat(1.5))
            .unwrap();
        assert_collider_matches(&moved, 0.005);
        let meta = moved.gear.as_ref().unwrap();
        assert_eq!(
            (meta.teeth, meta.pitch_radius_mm, meta.module_mm),
            (16, 24.0, 3.0)
        );

        let squashed = gear.scale(DVec3::new(1.0, 2.0, 1.0)).unwrap();
        assert!(squashed.gear.is_none());
        assert_collider_matches(&squashed, 0.005);

        let drilled = gear.subtract_all(&[Solid::cylinder(2.0, 50.0, None).unwrap()]);
        assert_eq!(hulls(&drilled).len(), hulls(&gear).len());
        assert!(drilled.gear.is_some());

        let notched = gear.subtract_all(&[Solid::cuboid(40.0, 4.0, 20.0, true).unwrap()]);
        assert!(notched.collider_hint.is_none());
        assert!(notched.gear.is_none());
    }

    #[test]
    fn compound_colliders_survive_convex_unions_and_hub_only_subtractions() {
        let spec = gear_spec(16);
        let gear = spur_gear(&spec).unwrap();
        let base_hulls = hulls(&gear).len();

        // Unioning a convex knob on top of a gear keeps CompoundConvex (+1 hull) and GearMeta.
        let knob = Solid::cylinder(5.0, 10.0, None)
            .unwrap()
            .translate(DVec3::new(0.0, 0.0, spec.thickness));
        let with_knob = Solid::union_all(&[gear.clone(), knob]);
        assert_eq!(hulls(&with_knob).len(), base_hulls + 1);
        assert!(with_knob.gear.is_some());
        assert_collider_matches(&with_knob, 0.01);

        // Unioning a convex backing foot onto a rack keeps CompoundConvex (+1 hull).
        let r = rack(&rack_spec(8)).unwrap();
        let rack_hulls = hulls(&r).len();
        let foot = Solid::cuboid(30.0, 6.0, 8.0, false)
            .unwrap()
            .translate(DVec3::new(0.0, -10.0, 0.0));
        let rack_with_foot = Solid::union_all(&[r, foot]);
        assert_eq!(hulls(&rack_with_foot).len(), rack_hulls + 1);
        assert_collider_matches(&rack_with_foot, 1e-4);

        // Subtracting a centered hub bore keeps CompoundConvex and GearMeta.
        let bore = Solid::cylinder(3.0, 20.0, None).unwrap().center().unwrap();
        let bored = gear.subtract_all(&[bore]);
        assert_eq!(hulls(&bored).len(), base_hulls);
        assert!(bored.gear.is_some());

        // Subtracting a hub bore from a rotated & translated gear with a knob still works.
        let moved_gear = with_knob
            .rotate(90.0, 0.0, 0.0)
            .translate(DVec3::new(25.0, -10.0, 5.0));
        let moved_bore = Solid::cylinder(3.0, 40.0, None)
            .unwrap()
            .center()
            .unwrap()
            .rotate(90.0, 0.0, 0.0)
            .translate(DVec3::new(25.0, -10.0, 5.0));
        let moved_bored = moved_gear.subtract_all(&[moved_bore]);
        assert_eq!(hulls(&moved_bored).len(), base_hulls + 1);
        assert!(moved_bored.gear.is_some());

        // Subtracting a box slicing through the gear teeth drops CompoundConvex and GearMeta.
        let tooth_slice = Solid::cuboid(40.0, 3.0, 20.0, true).unwrap();
        let sliced = gear.subtract_all(&[tooth_slice]);
        assert!(sliced.collider_hint.is_none());
        assert!(sliced.gear.is_none());

        // Unioning a non-convex hollow ring on top drops CompoundConvex (never plugs the ring),
        // while keeping GearMeta because it stays outside the gear's Z thickness span.
        let ring = Solid::cylinder(8.0, 4.0, None)
            .unwrap()
            .subtract_all(&[Solid::cylinder(5.0, 6.0, None).unwrap()])
            .translate(DVec3::new(0.0, 0.0, spec.thickness));
        let with_ring = Solid::union_all(&[gear.clone(), ring]);
        assert!(with_ring.collider_hint.is_none());
        assert!(with_ring.gear.is_some());

        // Unioning a convex bar that cuts across the tooth zone keeps the exact CompoundConvex
        // collider (+1 hull) while dropping GearMeta.
        let bar = Solid::cuboid(40.0, 4.0, spec.thickness, true)
            .unwrap()
            .translate(DVec3::new(0.0, 0.0, 0.5 * spec.thickness));
        let with_bar = Solid::union_all(&[gear.clone(), bar]);
        assert_eq!(hulls(&with_bar).len(), base_hulls + 1);
        assert!(with_bar.gear.is_none());

        // Unioning two coaxial gears combines both CompoundConvex sets and drops GearMeta.
        let upper =
            spur_gear(&gear_spec(12))
                .unwrap()
                .translate(DVec3::new(0.0, 0.0, spec.thickness));
        let compound = Solid::union_all(&[gear, upper.clone()]);
        assert_eq!(hulls(&compound).len(), base_hulls + hulls(&upper).len());
        assert!(compound.gear.is_none());
    }

    #[test]
    fn impossible_gears_are_rejected() {
        let message = |spec: SpurGearSpec| spur_gear(&spec).unwrap_err().to_string();
        assert!(message(gear_spec(3)).contains("`teeth`"));
        assert!(
            message(SpurGearSpec {
                bore: 40.0,
                ..gear_spec(16)
            })
            .contains("root diameter")
        );
        assert!(
            message(SpurGearSpec {
                clearance: 3.0,
                ..gear_spec(16)
            })
            .contains("no tooth")
        );
        // Pitch circle still has plenty of width, while undercut pinches the tooth neck.
        let pinched = SpurGearSpec {
            teeth: 6,
            module: 1.0,
            thickness: 4.0,
            bore: 0.0,
            pressure_angle_deg: 10.0,
            clearance: 0.2,
            helix_deg: 0.0,
            backlash: 0.8,
        };
        assert!(message(pinched).contains("undercut pinches"));

        let over_twisted = SpurGearSpec {
            teeth: 10,
            module: 1.0,
            thickness: 500.0,
            helix_deg: 45.0,
            ..gear_spec(10)
        };
        let twist_err = message(over_twisted);
        assert!(
            twist_err.contains("spurGear") && twist_err.contains("slices"),
            "{twist_err}"
        );
        assert!(!twist_err.contains("nDivisions"), "{twist_err}");
    }

    #[test]
    fn huge_helical_collider_falls_back_to_auto_vhacd() {
        let gear = spur_gear(&SpurGearSpec {
            teeth: 100,
            module: 1.0,
            thickness: 200.0,
            helix_deg: 45.0,
            ..gear_spec(100)
        })
        .unwrap();
        assert!(matches!(gear.collider_hint, Some(ColliderHint::AutoVhacd)));
    }

    #[test]
    fn small_gears_get_blunt_tips_instead_of_crossing_flanks() {
        let spec = SpurGearSpec {
            module: 0.5,
            ..gear_spec(6)
        };
        let gear = spur_gear(&spec).unwrap();
        assert!(gear.to_mesh().unwrap().is_watertight_manifold());
        assert!(gear.bounds().unwrap().max.x < 2.0);
    }
}
