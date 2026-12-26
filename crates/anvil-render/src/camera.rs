//! Orbit camera, view presets and render options.

use anvil_core::{Aabb3, Pose, StressField};
use glam::{Mat4, Vec3};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::str::FromStr;

/// Elevation of a true isometric view, `atan(1 / sqrt(2))`.
const ISO_PITCH: f32 = 0.615_479_7;
/// Radians of orbit per point of pointer travel.
const ORBIT_RAD_PER_POINT: f32 = 0.008;
/// Viewport height assumed by [`OrbitCamera::pan`].
const NOMINAL_VIEWPORT_HEIGHT: f32 = 800.0;
const MIN_DISTANCE_MM: f32 = 0.1;
const MAX_DISTANCE_MM: f32 = 1.0e6;
/// Depth that an orthographic view covers on both sides of the target at any zoom.
const ORTHO_REACH_MM: f32 = 20_000.0;

/// Camera orbiting `target` in a Z-up right-handed world, with a perspective or an orthographic
/// projection.
///
/// `yaw` is the azimuth of the eye around +Z measured from +X, and `pitch` its elevation above
/// the XY plane, both in radians. The up vector stays well defined at `pitch = ±π/2`, so exact
/// top and bottom views work.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OrbitCamera {
    pub target: Vec3,
    /// Distance from the eye to `target` in mm.
    pub distance: f32,
    pub yaw: f32,
    pub pitch: f32,
    /// Vertical field of view. Together with `distance` it also sets the height that an
    /// orthographic view shows, which is what the perspective view shows at the target.
    pub fov_y_deg: f32,
    /// Parallel projection without foreshortening. The eye then only marks a plane: whatever is
    /// behind it stays visible, so zooming in never cuts into the model.
    #[serde(default)]
    pub orthographic: bool,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::ZERO,
            distance: 250.0,
            yaw: -PI / 4.0,
            pitch: ISO_PITCH,
            fov_y_deg: 40.0,
            orthographic: false,
        }
    }
}

impl OrbitCamera {
    /// Perspective camera looking from `eye` toward `target`.
    pub fn from_eye_target(eye: Vec3, target: Vec3) -> Self {
        let offset = eye - target;
        let distance = offset.length();
        if !distance.is_finite() || distance < 1e-6 {
            return Self {
                target,
                ..Self::default()
            };
        }
        let dir = offset / distance;
        let yaw = if dir.truncate().length() < 1e-5 {
            -FRAC_PI_2
        } else {
            dir.y.atan2(dir.x)
        };
        Self {
            target,
            distance,
            yaw,
            pitch: dir.z.clamp(-1.0, 1.0).asin(),
            ..Self::default()
        }
    }

    /// Perspective camera for `preset`, framed tightly around `bounds`. A [`ViewPreset::Custom`]
    /// eye and target are used as given.
    pub fn from_preset(preset: &ViewPreset, bounds: &Aabb3, aspect: f32) -> Self {
        Self::from_preset_ortho(preset, bounds, aspect, false)
    }

    /// Like [`Self::from_preset`], with an orthographic projection if `orthographic` is set.
    pub fn from_preset_ortho(
        preset: &ViewPreset,
        bounds: &Aabb3,
        aspect: f32,
        orthographic: bool,
    ) -> Self {
        let mut camera = Self {
            orthographic,
            ..Self::default()
        };
        camera.set_view(preset);
        if !matches!(preset, ViewPreset::Custom { .. }) {
            camera.fit_bounds_to_aspect(bounds, aspect);
        }
        camera
    }

    /// Turns the camera to `preset`, keeping the projection, and target and distance for the named
    /// views.
    pub fn set_view(&mut self, preset: &ViewPreset) {
        let (yaw, pitch) = match preset {
            ViewPreset::Iso => (-PI / 4.0, ISO_PITCH),
            ViewPreset::Front => (-FRAC_PI_2, 0.0),
            ViewPreset::Back => (FRAC_PI_2, 0.0),
            ViewPreset::Left => (PI, 0.0),
            ViewPreset::Right => (0.0, 0.0),
            ViewPreset::Top => (-FRAC_PI_2, FRAC_PI_2),
            ViewPreset::Bottom => (-FRAC_PI_2, -FRAC_PI_2),
            ViewPreset::Custom { eye, target } => {
                *self = Self {
                    fov_y_deg: self.fov_y_deg,
                    orthographic: self.orthographic,
                    ..Self::from_eye_target(Vec3::from(*eye), Vec3::from(*target))
                };
                return;
            }
        };
        self.yaw = yaw;
        self.pitch = pitch;
    }

    /// Orthonormal camera basis `(right, up, back)`, where `back` points from target to eye.
    pub fn basis(&self) -> (Vec3, Vec3, Vec3) {
        let (sin_yaw, cos_yaw) = self.yaw.sin_cos();
        let (sin_pitch, cos_pitch) = self.pitch.sin_cos();
        let back = Vec3::new(cos_pitch * cos_yaw, cos_pitch * sin_yaw, sin_pitch);
        let up = Vec3::new(-sin_pitch * cos_yaw, -sin_pitch * sin_yaw, cos_pitch);
        (up.cross(back), up, back)
    }

    pub fn eye_position(&self) -> Vec3 {
        self.target + self.basis().2 * self.distance
    }

    pub fn view_matrix(&self) -> Mat4 {
        let (_, up, back) = self.basis();
        Mat4::look_to_rh(self.eye_position(), -back, up)
    }

    /// Projection with a `0..1` depth range.
    pub fn proj_matrix(&self, aspect: f32) -> Mat4 {
        let (near, far) = self.depth_range();
        if self.orthographic {
            let (half_w, half_h) = self.half_extents(aspect);
            Mat4::orthographic_rh(-half_w, half_w, -half_h, half_h, near, far)
        } else {
            Mat4::perspective_rh(self.fov_y_deg.to_radians(), sane_aspect(aspect), near, far)
        }
    }

    /// Distances of the near and far plane in front of the eye. The near plane of an orthographic
    /// view lies behind the eye.
    pub(crate) fn depth_range(&self) -> (f32, f32) {
        if self.orthographic {
            let reach = self.distance * 4.0 + ORTHO_REACH_MM;
            (self.distance - reach, self.distance + reach)
        } else {
            let near = (self.distance * 0.01).max(1e-3);
            (near, self.distance * 50.0 + 20_000.0)
        }
    }

    /// Tangents of half the horizontal and vertical field of view.
    fn half_tangents(&self, aspect: f32) -> (f32, f32) {
        let tan_y = (0.5 * self.fov_y_deg.to_radians()).tan();
        (tan_y * sane_aspect(aspect), tan_y)
    }

    /// Half the width and height in mm that are visible at the target.
    fn half_extents(&self, aspect: f32) -> (f32, f32) {
        let (tan_x, tan_y) = self.half_tangents(aspect);
        (self.distance * tan_x, self.distance * tan_y)
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        self.proj_matrix(aspect) * self.view_matrix()
    }

    /// Centers on `bounds` and backs off until its bounding sphere fits the vertical field of
    /// view. The orientation is kept, and the framing stays valid while orbiting.
    pub fn fit_bounds(&mut self, bounds: &Aabb3) {
        if !bounds.is_valid() {
            return;
        }
        let radius = (0.5 * bounds.diagonal()).max(0.5);
        self.target = Vec3::from(bounds.center());
        self.set_distance(radius * 1.08 / (0.5 * self.fov_y_deg.to_radians()).sin());
    }

    /// Centers on `bounds` and picks the closest distance at which all eight corners stay
    /// visible from the current orientation, with a small margin, and in front of the eye.
    ///
    /// The distance also sets the scale of an orthographic view, so bounds that are several times
    /// deeper than they are wide and high do not fill it.
    pub fn fit_bounds_to_aspect(&mut self, bounds: &Aabb3, aspect: f32) {
        if !bounds.is_valid() {
            return;
        }
        const MARGIN: f32 = 1.14;
        // The nearest corner stays this share of its depth in front of the eye, which is more than
        // the 1% of the distance at which `proj_matrix` puts the near plane.
        const CLEARANCE: f32 = 1.02;
        let (right, up, back) = self.basis();
        let (tan_x, tan_y) = self.half_tangents(aspect);
        self.target = Vec3::from(bounds.center());
        let half = 0.5 * Vec3::from(bounds.size());
        let mut distance = 0.0_f32;
        for corner in 0..8 {
            let sign = |bit: u32| if corner & (1 << bit) == 0 { -1.0 } else { 1.0 };
            let p = half * Vec3::new(sign(0), sign(1), sign(2));
            let needed_x = p.dot(right).abs() * MARGIN / tan_x;
            let needed_y = p.dot(up).abs() * MARGIN / tan_y;
            let depth = p.dot(back);
            // Perspective enlarges what is nearer than the target.
            let nearer = if self.orthographic { 0.0 } else { depth };
            distance = distance
                .max(nearer + needed_x.max(needed_y))
                .max(depth * CLEARANCE);
        }
        self.set_distance(distance.max(1.0));
    }

    /// Orbits by a pointer movement in points (+x right, +y down); the scene follows the pointer.
    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw = (self.yaw - dx * ORBIT_RAD_PER_POINT + PI).rem_euclid(TAU) - PI;
        self.pitch = (self.pitch + dy * ORBIT_RAD_PER_POINT).clamp(-FRAC_PI_2, FRAC_PI_2);
    }

    /// Pans by a pointer movement in points (+x right, +y down), scaled for a viewport 800 points
    /// high. [`Self::pan_in_viewport`] tracks the pointer exactly for any height.
    pub fn pan(&mut self, dx: f32, dy: f32) {
        self.pan_in_viewport(dx, dy, NOMINAL_VIEWPORT_HEIGHT);
    }

    /// Pans so that a point at the target depth stays under the pointer.
    pub fn pan_in_viewport(&mut self, dx: f32, dy: f32, viewport_height: f32) {
        let (right, up, _) = self.basis();
        let (_, half_h) = self.half_extents(1.0);
        let mm_per_point = 2.0 * half_h / viewport_height.max(1.0);
        self.target += (up * dy - right * dx) * mm_per_point;
    }

    /// Zooms by `factor`: above 1 moves the eye closer, below 1 moves it away. This also scales an
    /// orthographic view.
    pub fn zoom(&mut self, factor: f32) {
        if factor.is_finite() && factor > 0.0 {
            self.set_distance(self.distance / factor);
        }
    }

    /// World-space ray `(origin, unit direction)` through a point in normalized device
    /// coordinates (`-1..1`, +y up).
    ///
    /// Rays of an orthographic camera are parallel and start in the plane of the eye. After zooming
    /// in, that plane can be inside the model, with visible surfaces behind it.
    /// [`ViewportResponse::pick`] finds those too.
    ///
    /// [`ViewportResponse::pick`]: crate::ViewportResponse::pick
    pub fn ray_from_ndc(&self, ndc_x: f32, ndc_y: f32, aspect: f32) -> (Vec3, Vec3) {
        let (right, up, back) = self.basis();
        if self.orthographic {
            let (half_w, half_h) = self.half_extents(aspect);
            let offset = right * (ndc_x * half_w) + up * (ndc_y * half_h);
            return (self.eye_position() + offset, -back);
        }
        let (tan_x, tan_y) = self.half_tangents(aspect);
        let dir = right * (ndc_x * tan_x) + up * (ndc_y * tan_y) - back;
        (self.eye_position(), dir.normalize())
    }

    fn set_distance(&mut self, distance: f32) {
        self.distance = distance.clamp(MIN_DISTANCE_MM, MAX_DISTANCE_MM);
    }
}

fn sane_aspect(aspect: f32) -> f32 {
    if aspect.is_finite() && aspect > 0.0 {
        aspect
    } else {
        1.0
    }
}

/// Camera direction. `Front` looks along +Y, `Right` along -X and `Top` along -Z.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ViewPreset {
    /// From the front-right, above.
    #[default]
    #[serde(alias = "isometric")]
    Iso,
    Front,
    Back,
    Left,
    #[serde(alias = "side")]
    Right,
    Top,
    Bottom,
    /// Explicit eye and target in world mm.
    Custom {
        eye: [f32; 3],
        target: [f32; 3],
    },
}

impl ViewPreset {
    /// The four views of a standard contact sheet: iso, front, right side and top.
    pub const CONTACT_SHEET: [Self; 4] = [Self::Iso, Self::Front, Self::Right, Self::Top];

    pub fn name(&self) -> &'static str {
        match self {
            Self::Iso => "iso",
            Self::Front => "front",
            Self::Back => "back",
            Self::Left => "left",
            Self::Right => "right",
            Self::Top => "top",
            Self::Bottom => "bottom",
            Self::Custom { .. } => "custom",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("unknown view `{0}`, expected iso, front, back, left, right (side), top or bottom")]
pub struct ParseViewPresetError(String);

impl FromStr for ViewPreset {
    type Err = ParseViewPresetError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Ok(match s.trim().to_ascii_lowercase().as_str() {
            "iso" | "isometric" => Self::Iso,
            "front" => Self::Front,
            "back" | "rear" => Self::Back,
            "left" => Self::Left,
            "right" | "side" => Self::Right,
            "top" => Self::Top,
            "bottom" => Self::Bottom,
            _ => return Err(ParseViewPresetError(s.to_owned())),
        })
    }
}

/// Cutting plane. Everything on the side `axis` points to, beyond `offset_mm`, is removed, so
/// the cut is visible from that side.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SectionPlane {
    /// Plane normal in world space; normalized before use.
    pub axis: [f32; 3],
    /// Distance of the plane from the origin along `axis`.
    pub offset_mm: f32,
}

impl SectionPlane {
    pub fn new(axis: [f32; 3], offset_mm: f32) -> Self {
        Self { axis, offset_mm }
    }

    /// Unit normal and offset, or `None` for a zero or non-finite plane.
    pub fn normalized(&self) -> Option<(Vec3, f32)> {
        let axis = Vec3::from(self.axis).try_normalize()?;
        self.offset_mm.is_finite().then_some((axis, self.offset_mm))
    }
}

/// Visual stage / backdrop environment behind the assembly.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SceneStage {
    /// Clean light studio backdrop with infinite 10 mm / 50 mm CAD grid (default).
    #[default]
    StudioGrid,
    /// Real 3D printer PEI build plate of `size_mm` ([width_x, depth_y]) centered at (0, 0, 0)
    /// against a dark workshop backdrop.
    PrintBed { size_mm: [f32; 2] },
    /// Grounded matte workbench / desk tabletop at `z_mm` for interactive live physics.
    Tabletop { z_mm: f32 },
}

/// What to draw and from where.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(default)]
pub struct RenderOptions {
    pub view: ViewPreset,
    /// Width of the final image in pixels.
    pub width: u32,
    /// Height of the final image in pixels.
    pub height: u32,
    /// Parallel projection, in which equal lengths look equal at any depth. A live viewport uses
    /// the projection of its camera instead.
    pub orthographic: bool,
    pub section_plane: Option<SectionPlane>,
    /// 0 is assembled. Parts move along their `explode_dir` by this factor times half the
    /// assembly diagonal, or away from the assembly center when they have none.
    pub explode_factor: f32,
    /// Build-plate grid (10 mm minor, 50 mm major) and origin axes. The grid lies at Z = 0, or
    /// under the assembly when that reaches below zero.
    pub show_grid: bool,
    /// Whether to draw the bottom-left XYZ orientation triad in the renderer overlay.
    pub show_gizmo: bool,
    /// Dedicated stage backdrop & ground plate (CAD grid, 3D print bed, or physics tabletop).
    pub stage: SceneStage,
    pub show_payloads: bool,
    /// Colors faces that overhang by more than `overhang_angle_deg`, yellow at the threshold to
    /// red for horizontal ceilings. Judged in the designed pose, with faces resting on a part's
    /// lowest plane treated as bed contact. These faces point down, so view them from below.
    pub overhang_heatmap: bool,
    /// Largest printable overhang, measured from vertical.
    pub overhang_angle_deg: f32,
    /// World poses by part name, replacing each part's `initial_pose`.
    pub pose_overrides: Option<BTreeMap<String, Pose>>,
    pub highlight_part: Option<String>,
    /// Stress severity by part name, with one value per triangle in the order of the part's
    /// `mesh.indices`. Colors these parts from blue at 0 over cyan, green and orange to red at 1,
    /// in place of their own color and any overhang colors; values beyond that range are clamped.
    /// Other parts look as usual, and so do cut surfaces.
    ///
    /// Rendering to a file fails when an entry does not fit the assembly or has values that are not
    /// numbers. A live viewport shows the usual colors there, as the stress may belong to an older
    /// version of the design.
    pub stress_heatmap: Option<BTreeMap<String, Vec<f32>>>,
    /// Optional subdivided display mesh with per-vertex stress severity by part name. When present
    /// for a part, takes precedence over `stress_heatmap` to draw smooth gradients across coarse
    /// flat CAD faces while keeping the original CAD feature edges.
    pub stress_fields: Option<BTreeMap<String, StressField>>,
    /// Names of parts that are not drawn, picked or framed. The other parts stay where they are,
    /// also in an exploded view.
    pub hidden_parts: BTreeSet<String>,
    /// Opacity by part name, from 0 for invisible to 1 for solid, in place of the alpha of the
    /// part's color and the translucency of payloads. A part at 0 is not drawn or picked, but it
    /// still counts for the framing, unlike one in `hidden_parts`.
    pub part_opacity_overrides: Option<BTreeMap<String, f32>>,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            view: ViewPreset::Iso,
            width: 800,
            height: 600,
            orthographic: false,
            section_plane: None,
            explode_factor: 0.0,
            show_grid: true,
            show_gizmo: true,
            stage: SceneStage::StudioGrid,
            show_payloads: true,
            overhang_heatmap: false,
            overhang_angle_deg: 45.0,
            pose_overrides: None,
            highlight_part: None,
            stress_heatmap: None,
            stress_fields: None,
            hidden_parts: BTreeSet::new(),
            part_opacity_overrides: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bounds(min: [f32; 3], max: [f32; 3]) -> Aabb3 {
        Aabb3 { min, max }
    }

    fn corners(b: &Aabb3) -> impl Iterator<Item = Vec3> + '_ {
        (0..8).map(|i| {
            let pick = |axis: usize| {
                if i & (1 << axis) == 0 {
                    b.min[axis]
                } else {
                    b.max[axis]
                }
            };
            Vec3::new(pick(0), pick(1), pick(2))
        })
    }

    const NAMED: [ViewPreset; 7] = [
        ViewPreset::Iso,
        ViewPreset::Front,
        ViewPreset::Back,
        ViewPreset::Left,
        ViewPreset::Right,
        ViewPreset::Top,
        ViewPreset::Bottom,
    ];

    #[test]
    fn presets_look_along_the_expected_axes() {
        let b = bounds([-10.0; 3], [10.0; 3]);
        let expect = [
            (ViewPreset::Front, -Vec3::Y, Vec3::X, Vec3::Z),
            (ViewPreset::Back, Vec3::Y, -Vec3::X, Vec3::Z),
            (ViewPreset::Right, Vec3::X, Vec3::Y, Vec3::Z),
            (ViewPreset::Left, -Vec3::X, -Vec3::Y, Vec3::Z),
            (ViewPreset::Top, Vec3::Z, Vec3::X, Vec3::Y),
            (ViewPreset::Bottom, -Vec3::Z, Vec3::X, -Vec3::Y),
        ];
        for (preset, back, right, up) in expect {
            let (r, u, b) = OrbitCamera::from_preset(&preset, &b, 1.0).basis();
            assert!(r.distance(right) < 1e-5, "{preset:?} right {r}");
            assert!(u.distance(up) < 1e-5, "{preset:?} up {u}");
            assert!(b.distance(back) < 1e-5, "{preset:?} back {b}");
        }
    }

    #[test]
    fn framing_keeps_all_corners_visible() {
        let b = bounds([-60.0, -5.0, 0.0], [20.0, 15.0, 130.0]);
        for orthographic in [false, true] {
            for (aspect, preset) in [0.5, 1.0, 1.78]
                .into_iter()
                .flat_map(|aspect| NAMED.map(|preset| (aspect, preset)))
            {
                let camera = OrbitCamera::from_preset_ortho(&preset, &b, aspect, orthographic);
                assert_eq!(camera.orthographic, orthographic);
                let vp = camera.view_proj(aspect);
                let mut reach = 0.0_f32;
                for corner in corners(&b) {
                    let ndc = vp.project_point3(corner);
                    assert!(ndc.x.abs() < 1.0 && ndc.y.abs() < 1.0, "{preset:?} {ndc}");
                    assert!((0.0..1.0).contains(&ndc.z), "{preset:?} depth {}", ndc.z);
                    reach = reach.max(ndc.x.abs()).max(ndc.y.abs());
                }
                assert!(reach > 0.8, "{preset:?} wastes space, reach {reach}");
                if orthographic {
                    // Exactly the margin, as depth has no influence on the size.
                    assert!(
                        (reach - 1.0 / 1.14).abs() < 1e-3,
                        "{preset:?} reach {reach}"
                    );
                }
            }

            let mut camera = OrbitCamera {
                orthographic,
                ..OrbitCamera::default()
            };
            camera.fit_bounds(&b);
            for step in 0..24 {
                camera.yaw = step as f32 * TAU / 24.0;
                camera.pitch = (step as f32 / 23.0 - 0.5) * PI;
                let vp = camera.view_proj(1.0);
                for corner in corners(&b) {
                    let ndc = vp.project_point3(corner);
                    assert!(ndc.x.abs() <= 1.0 && ndc.y.abs() <= 1.0, "{ndc}");
                    assert!((0.0..1.0).contains(&ndc.z), "depth {}", ndc.z);
                }
            }
        }
    }

    #[test]
    fn slender_parts_stay_clear_of_the_near_plane() {
        for (size, along) in [
            ([1.0, 1.0, 400.0], [ViewPreset::Top, ViewPreset::Bottom]),
            ([1.0, 400.0, 1.0], [ViewPreset::Front, ViewPreset::Back]),
            ([400.0, 1.0, 1.0], [ViewPreset::Left, ViewPreset::Right]),
        ] {
            let rod = bounds([0.0; 3], size);
            for (preset, orthographic) in along.into_iter().flat_map(|p| [(p, false), (p, true)]) {
                let camera = OrbitCamera::from_preset_ortho(&preset, &rod, 1.0, orthographic);
                let vp = camera.view_proj(1.0);
                for corner in corners(&rod) {
                    let depth = vp.project_point3(corner).z;
                    assert!((0.0..1.0).contains(&depth), "{preset:?} depth {depth}");
                    let ahead = (camera.eye_position() - corner).dot(camera.basis().2);
                    assert!(ahead > 0.0, "{preset:?} has a corner behind the eye");
                }
            }
        }
    }

    fn tilted(orthographic: bool) -> OrbitCamera {
        OrbitCamera {
            target: Vec3::new(3.0, -4.0, 12.0),
            distance: 90.0,
            yaw: 0.7,
            pitch: -0.4,
            fov_y_deg: 40.0,
            orthographic,
        }
    }

    const NDC_POINTS: [(f32, f32); 5] = [
        (0.0, 0.0),
        (0.9, -0.8),
        (-0.35, 0.6),
        (1.0, 1.0),
        (-1.0, -1.0),
    ];

    #[test]
    fn rays_agree_with_the_projection() {
        let aspect = 1.6;
        for camera in [tilted(false), tilted(true)] {
            let vp = camera.view_proj(aspect);
            for (x, y) in NDC_POINTS {
                let (origin, dir) = camera.ray_from_ndc(x, y, aspect);
                assert!((dir.length() - 1.0).abs() < 1e-5);
                let from_eye = origin - camera.eye_position();
                if camera.orthographic {
                    assert!(from_eye.dot(camera.basis().2).abs() < 1e-4);
                } else {
                    assert!(from_eye.length() < 1e-4);
                }
                for along in [10.0, 75.0, 300.0] {
                    let ndc = vp.project_point3(origin + dir * along);
                    assert!((ndc.x - x).abs() < 1e-3 && (ndc.y - y).abs() < 1e-3);
                    assert!((0.0..1.0).contains(&ndc.z));
                }
            }
        }
    }

    #[test]
    fn orthographic_rays_are_parallel() {
        let camera = tilted(true);
        let (right, up, back) = camera.basis();
        let half_h = 90.0 * 20.0_f32.to_radians().tan();
        for (x, y) in NDC_POINTS {
            let (origin, dir) = camera.ray_from_ndc(x, y, 1.6);
            assert_eq!(dir, -back);
            let offset = right * (x * 1.6 * half_h) + up * (y * half_h);
            assert!(origin.distance(camera.eye_position() + offset) < 1e-4);
        }
    }

    #[test]
    fn both_projections_show_the_same_at_the_target() {
        let (perspective, orthographic) = (tilted(false), tilted(true));
        let (right, up, back) = perspective.basis();
        for (x, y) in [(0.0, 0.0), (20.0, -11.0), (-35.0, 30.0)] {
            let point = perspective.target + right * x + up * y;
            let a = perspective.view_proj(1.6).project_point3(point);
            let b = orthographic.view_proj(1.6).project_point3(point);
            assert!(a.truncate().distance(b.truncate()) < 1e-4, "{a} {b}");

            // Only the perspective view depends on the depth.
            let nearer = point + back * 40.0;
            let c = orthographic.view_proj(1.6).project_point3(nearer);
            assert!(b.truncate().distance(c.truncate()) < 1e-4, "{b} {c}");
            assert!(c.z < b.z);
        }
    }

    #[test]
    fn zooming_in_does_not_clip_an_orthographic_view() {
        let mut camera = tilted(true);
        camera.zoom(1.0e9);
        let back = camera.basis().2;
        let vp = camera.view_proj(1.0);
        for depth in [-5000.0, -100.0, 0.0, 100.0, 5000.0] {
            let ndc = vp.project_point3(camera.target - back * depth);
            assert!((0.0..1.0).contains(&ndc.z), "{depth} mm is at {}", ndc.z);
        }
    }

    #[test]
    fn changing_the_view_keeps_the_projection() {
        let custom = ViewPreset::Custom {
            eye: [0.0, -50.0, 5.0],
            target: [0.0, 0.0, 5.0],
        };
        for orthographic in [false, true] {
            for preset in NAMED.into_iter().chain([custom]) {
                let mut camera = tilted(orthographic);
                camera.fov_y_deg = 25.0;
                camera.set_view(&preset);
                assert_eq!(camera.orthographic, orthographic, "{preset:?}");
                assert_eq!(camera.fov_y_deg, 25.0, "{preset:?}");
            }
        }
        let b = bounds([-1.0; 3], [1.0; 3]);
        let camera = OrbitCamera::from_preset_ortho(&custom, &b, 1.0, true);
        assert!(camera.orthographic);
        assert!(camera.eye_position().distance(Vec3::new(0.0, -50.0, 5.0)) < 1e-4);
        assert!(!OrbitCamera::from_preset(&custom, &b, 1.0).orthographic);
    }

    #[test]
    fn orbit_pan_and_zoom() {
        let mut camera = OrbitCamera::default();
        camera.orbit(0.0, 1.0e5);
        assert_eq!(camera.pitch, FRAC_PI_2);
        camera.orbit(1.0e4, 0.0);
        assert!((-PI..=PI).contains(&camera.yaw));

        let mut camera = OrbitCamera::from_eye_target(Vec3::new(0.0, -100.0, 0.0), Vec3::ZERO);
        let grabbed = camera.view_proj(1.0).project_point3(Vec3::ZERO);
        camera.pan_in_viewport(50.0, 20.0, 400.0);
        let moved = camera.view_proj(1.0).project_point3(Vec3::ZERO);
        assert!((moved.x - grabbed.x - 50.0 / 200.0).abs() < 1e-3);
        assert!((moved.y - grabbed.y + 20.0 / 200.0).abs() < 1e-3);

        // Without perspective, points at any depth stay under the pointer.
        camera.orthographic = true;
        let point = Vec3::new(4.0, 70.0, -9.0);
        let grabbed = camera.view_proj(1.0).project_point3(point);
        camera.pan_in_viewport(50.0, 20.0, 400.0);
        let moved = camera.view_proj(1.0).project_point3(point);
        assert!((moved.x - grabbed.x - 50.0 / 200.0).abs() < 1e-3);
        assert!((moved.y - grabbed.y + 20.0 / 200.0).abs() < 1e-3);

        let before = camera.distance;
        camera.zoom(2.0);
        assert!((camera.distance - before / 2.0).abs() < 1e-3);
        camera.zoom(0.0);
        assert!((camera.distance - before / 2.0).abs() < 1e-3);
    }

    #[test]
    fn eye_target_round_trips() {
        let eye = Vec3::new(40.0, 25.0, -30.0);
        let target = Vec3::new(1.0, 2.0, 3.0);
        let camera = OrbitCamera::from_eye_target(eye, target);
        assert!(camera.eye_position().distance(eye) < 1e-3);
        let above = OrbitCamera::from_eye_target(Vec3::new(0.0, 0.0, 50.0), Vec3::ZERO);
        assert!(above.view_matrix().is_finite());
        assert!(above.basis().1.distance(Vec3::Y) < 1e-4);
    }

    #[test]
    fn cameras_saved_without_a_projection_are_perspective() {
        let mut saved = serde_json::to_value(tilted(true)).unwrap();
        assert_eq!(
            serde_json::from_value::<OrbitCamera>(saved.clone()).unwrap(),
            tilted(true)
        );
        saved.as_object_mut().unwrap().remove("orthographic");
        assert_eq!(
            serde_json::from_value::<OrbitCamera>(saved).unwrap(),
            tilted(false)
        );
    }

    #[test]
    fn options_deserialize_from_partial_json() {
        let opts: RenderOptions = serde_json::from_str(
            r#"{"view": "side", "section_plane": {"axis": [0, 1, 0], "offset_mm": 2.5}}"#,
        )
        .unwrap();
        assert_eq!(opts.view, ViewPreset::Right);
        assert_eq!((opts.width, opts.height), (800, 600));
        assert_eq!(opts.section_plane.unwrap().offset_mm, 2.5);
        assert!(opts.show_grid && opts.show_payloads && !opts.orthographic);
        let opts: RenderOptions = serde_json::from_str(r#"{"orthographic": true}"#).unwrap();
        assert!(opts.orthographic);

        assert!(opts.stress_heatmap.is_none() && opts.part_opacity_overrides.is_none());
        assert!(opts.hidden_parts.is_empty());
        let opts: RenderOptions = serde_json::from_str(
            r#"{
                "stress_heatmap": {"arm": [0, 0.5, 1]},
                "hidden_parts": ["lid"],
                "part_opacity_overrides": {"base": 0.25}
            }"#,
        )
        .unwrap();
        assert_eq!(opts.stress_heatmap.unwrap()["arm"], [0.0, 0.5, 1.0]);
        assert!(opts.hidden_parts.contains("lid"));
        assert_eq!(opts.part_opacity_overrides.unwrap()["base"], 0.25);

        let misspelled = r#"{"section_plane": {"axis": [0, 1, 0], "offset_mm": 1, "offest": 2}}"#;
        let error = serde_json::from_str::<RenderOptions>(misspelled).unwrap_err();
        assert!(error.to_string().contains("offest"), "{error}");

        let custom: ViewPreset =
            serde_json::from_str(r#"{"custom": {"eye": [1, 2, 3], "target": [0, 0, 0]}}"#).unwrap();
        assert_eq!(custom.name(), "custom");
        assert_eq!("TOP".parse(), Ok(ViewPreset::Top));
        assert!("diagonal".parse::<ViewPreset>().is_err());
    }
}
