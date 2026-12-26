//! Involute spur/helical gears and racks with exact per-tooth convex colliders.
//!
//! `clearance` is the gap in millimeters left at each tooth flank and behind each tooth tip when
//! two parts made with the same value mesh at their nominal center distance. Each part gives up
//! half of the flank gap.

use crate::geom::{Profile2D, Solid};
use anvil_core::{ColliderHint, GearMeta};
use anyhow::{Result, ensure};
use glam::DVec2;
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
    ensure!(
        module > 0.0,
        "`module` must be greater than 0, got {module}"
    );
    ensure!(
        thickness > 0.0,
        "`thickness` must be greater than 0, got {thickness}"
    );
    ensure!(
        (10.0..=35.0).contains(&angle_deg),
        "`pressure_angle` must be between 10 and 35 degrees, got {angle_deg}"
    );
    ensure!(
        clearance >= 0.0,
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

        // Moving an involute along its normal rotates it about its base circle.
        let base_half_angle = PI / (2.0 * z) + alpha.tan()
            - alpha
            - half_gap / base_r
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
                + half_gap / alpha.cos()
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
        if tooth.half_angle(tooth.tip_r) * tooth.tip_r < min_tip {
            let (mut low, mut high) = (pitch_r, tooth.tip_r);
            for _ in 0..40 {
                let mid = 0.5 * (low + high);
                if tooth.half_angle(mid) * mid < min_tip {
                    high = mid;
                } else {
                    low = mid;
                }
            }
            tooth.tip_r = low;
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
            let t = from + (to - from) * i as f64 / INVOLUTE_STEPS as f64;
            self.base_r * (1.0 + t * t).sqrt()
        }));
        radii.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        radii
    }

    /// Counter-clockwise outline of the tooth centered on +X, from root to tip to root.
    fn outline(&self) -> Vec<DVec2> {
        let radii = self.flank_radii();
        let flank = |side: f64| {
            let point = move |&r: &f64| r * DVec2::from_angle(side * self.half_angle(r));
            radii.iter().map(point).collect::<Vec<_>>()
        };
        let mut points = flank(-1.0);
        points.push(DVec2::new(self.tip_r, 0.0));
        points.extend(flank(1.0).into_iter().rev());
        points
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
    let mut solid = profile.extrude(spec.thickness, Some(mesh_slices), twist_deg, DVec2::ONE)?;

    let hub: Vec<DVec2> = (0..HUB_CORNERS)
        .map(|i| tooth.root_r * DVec2::from_angle(TAU * f64::from(i) / f64::from(HUB_CORNERS)))
        .collect();
    let mut hulls = vec![prism_points(&hub, (0.0, 0.0), (spec.thickness, 0.0))];
    let slices = (twist_deg.abs() / COLLIDER_TWIST_STEP_DEG).ceil().max(1.0) as u32;
    for i in 0..spec.teeth {
        let level = |s: u32| {
            let t = f64::from(s) / f64::from(slices);
            (t * spec.thickness, tooth_angle(i) + t * twist)
        };
        hulls.extend((0..slices).map(|s| prism_points(&outline, level(s), level(s + 1))));
    }
    solid.collider_hint = Some(ColliderHint::CompoundConvex(hulls));
    solid.gear = Some(GearMeta {
        teeth: spec.teeth,
        module_mm: spec.module as f32,
        pressure_angle_deg: spec.pressure_angle_deg as f32,
        pitch_radius_mm: tooth.pitch_r as f32,
        thickness_mm: spec.thickness as f32,
    });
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
        assert!(gear.to_mesh().is_watertight_manifold());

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
        let a = SpurGearSpec {
            helix_deg: 20.0,
            ..gear_spec(16)
        };
        let b = SpurGearSpec {
            helix_deg: -20.0,
            ..gear_spec(24)
        };
        assert!(rolling_gap(&a, &b) > 0.1);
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
        for teeth in [10, 16, 48] {
            let gear = spur_gear(&gear_spec(teeth)).unwrap();
            assert_eq!(hulls(&gear).len(), teeth as usize + 1);
            assert_collider_matches(&gear, 0.005);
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
        assert!(bar.to_mesh().is_watertight_manifold());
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
        assert!(drilled.collider_hint.is_none());
        assert!(drilled.gear.is_some());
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
    }

    #[test]
    fn small_gears_get_blunt_tips_instead_of_crossing_flanks() {
        let spec = SpurGearSpec {
            module: 0.5,
            ..gear_spec(6)
        };
        let gear = spur_gear(&spec).unwrap();
        assert!(gear.to_mesh().is_watertight_manifold());
        assert!(gear.bounds().unwrap().max.x < 2.0);
    }
}
