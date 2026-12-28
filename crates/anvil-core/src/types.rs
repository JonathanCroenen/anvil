use crate::mesh::{Aabb3, MeshData};
use glam::{Mat4, Quat, Vec3};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Map of parameter name -> override value.
pub type ParamOverrides = BTreeMap<String, f64>;

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct ParamDef {
    pub name: String,
    pub default: f64,
    pub value: f64,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    #[serde(default)]
    pub step: Option<f64>,
    #[serde(default)]
    pub unit: Option<String>,
    #[serde(default)]
    pub description: Option<String>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, JsonSchema)]
pub struct Pose {
    /// Position in millimeters (Z-up).
    pub position: [f32; 3],
    /// Unit quaternion `[x, y, z, w]`.
    pub rotation: [f32; 4],
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            position: [0.0, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }
    }
}

impl Pose {
    /// Builds a pose from position (mm) and extrinsic XYZ Euler angles in degrees
    /// (rotation about world X, then world Y, then world Z — matching `anvil-cad`).
    pub fn from_pos_euler_deg(pos: [f32; 3], euler_deg: [f32; 3]) -> Self {
        let q = Quat::from_euler(
            glam::EulerRot::XYZEx,
            euler_deg[0].to_radians(),
            euler_deg[1].to_radians(),
            euler_deg[2].to_radians(),
        );
        Self {
            position: pos,
            rotation: q.to_array(),
        }
    }

    pub fn to_mat4(&self) -> Mat4 {
        let raw = Quat::from_array(self.rotation);
        let len = raw.length();
        let q = if len.is_finite() && len > 1e-6 {
            raw / len
        } else {
            Quat::IDENTITY
        };
        Mat4::from_rotation_translation(q, Vec3::from(self.position))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct Material {
    pub name: String,
    /// Solid bulk density in g/cm³.
    pub density_g_cm3: f32,
    pub friction: f32,
    pub restitution: f32,
    pub youngs_modulus_mpa: f32,
    /// Optional tensile yield strength override in MPa (defaults to preset lookup by name).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yield_strength_mpa: Option<f32>,
    /// Optional FDM Z-layer yield strength ratio in `(0, 1]` (defaults to preset lookup by name).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer_yield_ratio: Option<f32>,
}

impl Material {
    /// Recognized material preset names for error messages.
    pub const KNOWN_PRESETS: &'static [&'static str] = &[
        "PLA", "PETG", "ABS", "ASA", "TPU", "rubber", "silicone", "aluminum", "steel",
    ];

    /// Looks up a named material preset, returning `None` for unknown material names.
    pub fn try_preset(name: &str) -> Option<Self> {
        let preset = match name.trim().to_ascii_lowercase().as_str() {
            "pla" => Self {
                name: "PLA".into(),
                density_g_cm3: 1.24,
                friction: 0.45,
                restitution: 0.15,
                youngs_modulus_mpa: 3500.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            "petg" => Self {
                name: "PETG".into(),
                density_g_cm3: 1.27,
                friction: 0.42,
                restitution: 0.18,
                youngs_modulus_mpa: 2100.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            "abs" | "asa" => Self {
                name: name.trim().to_ascii_uppercase(),
                density_g_cm3: 1.05,
                friction: 0.48,
                restitution: 0.18,
                youngs_modulus_mpa: 2300.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            "tpu" => Self {
                name: "TPU".into(),
                density_g_cm3: 1.21,
                friction: 0.85,
                restitution: 0.35,
                youngs_modulus_mpa: 60.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            "rubber" | "silicone" => Self {
                name: name.trim().into(),
                density_g_cm3: 1.15,
                friction: 0.95,
                restitution: 0.30,
                youngs_modulus_mpa: 10.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            "aluminum" | "aluminium" => Self {
                name: "Aluminum".into(),
                density_g_cm3: 2.70,
                friction: 0.35,
                restitution: 0.25,
                youngs_modulus_mpa: 69000.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            "steel" => Self {
                name: "Steel".into(),
                density_g_cm3: 7.85,
                friction: 0.30,
                restitution: 0.30,
                youngs_modulus_mpa: 200000.0,
                yield_strength_mpa: None,
                layer_yield_ratio: None,
            },
            _ => return None,
        };
        Some(preset)
    }

    pub fn preset(name: &str) -> Self {
        Self::try_preset(name).unwrap_or_else(|| Self {
            name: name.into(),
            density_g_cm3: 1.24,
            friction: 0.45,
            restitution: 0.15,
            youngs_modulus_mpa: 3000.0,
            yield_strength_mpa: None,
            layer_yield_ratio: None,
        })
    }

    fn preset_yield_mpa(name: &str) -> f32 {
        match name.trim().to_ascii_lowercase().as_str() {
            "pla" => 50.0,
            "petg" => 45.0,
            "abs" | "asa" => 40.0,
            "tpu" => 26.0,
            "rubber" | "silicone" => 10.0,
            "aluminum" | "aluminium" => 270.0,
            "steel" => 250.0,
            _ => 40.0,
        }
    }

    fn preset_layer_yield_ratio(name: &str) -> f32 {
        match name.trim().to_ascii_lowercase().as_str() {
            "aluminum" | "aluminium" | "steel" | "rubber" | "silicone" => 1.0,
            "tpu" => 0.70,
            "petg" => 0.55,
            _ => 0.45,
        }
    }

    /// Approximate tensile yield strength (MPa) in the XY print plane (or isotropic bulk for metals).
    pub fn yield_strength_mpa(&self) -> f32 {
        self.yield_strength_mpa
            .unwrap_or_else(|| Self::preset_yield_mpa(&self.name))
    }

    /// Effective FDM Z-layer yield strength ratio (`layer_yield / xy_yield`).
    pub fn effective_layer_yield_ratio(&self) -> f32 {
        self.layer_yield_ratio
            .unwrap_or_else(|| Self::preset_layer_yield_ratio(&self.name))
    }

    /// Approximate tensile yield strength (MPa) across FDM Z layer lines (~45% of XY for printed
    /// thermoplastics, equal to XY for isotropic metals/elastomers).
    pub fn layer_yield_strength_mpa(&self) -> f32 {
        self.yield_strength_mpa() * self.effective_layer_yield_ratio()
    }

    /// Effective FDM print density factoring in perimeters + top/bottom shells + infill.
    pub fn effective_density_g_cm3(&self, infill: f32, is_payload: bool) -> f32 {
        if is_payload {
            return self.density_g_cm3;
        }
        let inf = if infill.is_finite() {
            infill.clamp(0.0, 1.0)
        } else {
            0.0
        };
        // Typical 3-wall / 4-layer shell occupies ~35% of part volume, remaining 65% uses infill.
        self.density_g_cm3 * (0.35 + 0.65 * inf)
    }
}

impl Default for Material {
    fn default() -> Self {
        Self::preset("PLA")
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub enum ColliderHint {
    #[default]
    AutoVhacd,
    ConvexHull,
    /// Exact convex sub-hulls in part-local coordinates (mm), e.g., gear hub + each tooth.
    CompoundConvex(Vec<Vec<[f32; 3]>>),
    Box {
        half_extents: [f32; 3],
    },
    Cylinder {
        half_height: f32,
        radius: f32,
    },
    TriMesh,
}

impl ColliderHint {
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::AutoVhacd => "auto_vhacd",
            Self::ConvexHull => "convex_hull",
            Self::CompoundConvex(_) => "compound_convex",
            Self::Box { .. } => "box",
            Self::Cylinder { .. } => "cylinder",
            Self::TriMesh => "trimesh",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct GearMeta {
    pub teeth: u32,
    pub module_mm: f32,
    pub pressure_angle_deg: f32,
    pub pitch_radius_mm: f32,
    pub thickness_mm: f32,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
pub struct PartStats {
    pub bounds_mm: Aabb3,
    pub size_mm: [f32; 3],
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub mass_g: f32,
    pub center_of_mass_mm: [f32; 3],
    pub triangle_count: usize,
    pub watertight: bool,
    #[serde(default)]
    pub collider_kind: String,
    #[serde(default)]
    pub gear: Option<GearMeta>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Part {
    pub name: String,
    pub mesh: MeshData,
    pub color: [f32; 4],
    pub material: Material,
    pub infill: f32,
    pub mass_override_g: Option<f32>,
    pub is_payload: bool,
    pub fixed: bool,
    pub initial_pose: Pose,
    pub collider_hint: ColliderHint,
    pub explode_dir: Option<[f32; 3]>,
    /// Optional FDM print-bed up vector `[x, y, z]` in the part's local frame (transformed into
    /// world space by `initial_pose.rotation`, defaulting to world `[0, 0, 1]` when omitted).
    /// Honored by print auto-orientation and stress layer-delamination analysis so parts staged
    /// off their print orientation keep consistent layer normals across printing and FEA.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub print_up: Option<[f32; 3]>,
    pub stats: PartStats,
}

impl Part {
    pub fn recompute_stats(&mut self) {
        let world_mesh = self.mesh.transformed(self.initial_pose.to_mat4());
        let bounds = world_mesh.bounds();
        let (vol_mm3, com_mm) = world_mesh.volume_and_com();
        let area_mm2 = world_mesh.surface_area_mm2();
        let mass_g = if let Some(m) = self.mass_override_g {
            m
        } else {
            let eff_density = self
                .material
                .effective_density_g_cm3(self.infill, self.is_payload);
            // 1 cm³ = 1000 mm³
            ((vol_mm3 / 1000.0) as f32) * eff_density
        };
        let gear = self.stats.gear.clone();
        self.stats = PartStats {
            bounds_mm: bounds,
            size_mm: bounds.size(),
            volume_mm3: vol_mm3,
            surface_area_mm2: area_mm2,
            mass_g,
            center_of_mass_mm: com_mm,
            triangle_count: self.mesh.indices.len(),
            watertight: self.mesh.is_watertight_manifold(),
            collider_kind: self.collider_hint.kind_name().to_string(),
            gear,
        };
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    Fixed,
    Revolute,
    Prismatic,
    Spherical,
    Gear,
    RackAndPinion,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct JointDef {
    pub name: String,
    pub kind: JointKind,
    /// Parent part name, or `"ground"`.
    pub parent: String,
    /// Child part name.
    pub child: String,
    /// World-space anchor in mm at initial pose.
    pub anchor: [f32; 3],
    /// World-space unit axis.
    pub axis: [f32; 3],
    /// Optional motion limits (radians for revolute, mm for prismatic).
    #[serde(default)]
    pub limits: Option<[f32; 2]>,
    /// Target angular velocity (rad/s) or linear velocity (mm/s).
    #[serde(default)]
    pub motor_velocity: Option<f32>,
    /// Maximum motor torque (N·m) or force (N).
    #[serde(default)]
    pub motor_max_force: Option<f32>,
    /// Ratio for Gear (`omega_child = ratio * omega_parent`, negative for external mesh)
    /// or RackAndPinion (`v_rack_mm_s = ratio * omega_pinion_rad_s`).
    #[serde(default)]
    pub gear_ratio: Option<f32>,
    /// Whether Rapier contact forces stay enabled between `parent` and `child` (only for
    /// mechanical joints: `revolute`, `prismatic`, `spherical`). Defaults to `false`.
    #[serde(default)]
    pub contacts: bool,
    /// Optional passive spring stiffness (`N·m/rad` for `revolute`, `N/mm` for `prismatic`, `>= 0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stiffness: Option<f32>,
    /// Optional passive viscous damping (`N·m·s/rad` for `revolute`, `N·s/mm` for `prismatic`, `>= 0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damping: Option<f32>,
    /// Optional spring rest coordinate relative to initial pose (`rad` for `revolute`, `mm` for `prismatic`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_pos: Option<f32>,
    /// Optional passive Coulomb dry friction (`N·m` for `revolute`, `N` for `prismatic`, `>= 0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub friction: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ContactMode {
    /// Kinematic joint/gear couplings + geometric clearance/interference sweep + full rigid-body contact for free bodies.
    #[default]
    Hybrid,
    /// Driven by joint/gear couplings with inter-part contact impulses disabled among jointed and
    /// fixed-vs-jointed mechanism parts (free bodies and payloads still collide normally).
    KinematicCoupled,
    /// Full rigid-body contact on all parts including tooth-to-tooth gear meshing.
    FullContact,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PushDef {
    /// Name of the part to push.
    pub target: String,
    /// Optional point in world mm (defaults to part CoM).
    #[serde(default)]
    pub point: Option<[f32; 3]>,
    /// Direction vector (normalized internally).
    pub dir: [f32; 3],
    /// Force magnitude in Newtons.
    pub force_n: f32,
    /// Start time in seconds.
    #[serde(default)]
    pub start_s: f32,
    /// Push duration in seconds.
    #[serde(default = "default_push_duration")]
    pub duration_s: f32,
}

fn default_push_duration() -> f32 {
    0.5
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MotionExpectation {
    /// Name of the part whose motion is checked.
    pub part: String,
    /// Minimum linear displacement (mm) required during the test.
    #[serde(default)]
    pub min_travel_mm: Option<f32>,
    /// Maximum linear displacement (mm) allowed during the test.
    #[serde(default)]
    pub max_travel_mm: Option<f32>,
    /// Minimum cumulative rotation (deg) required during the test.
    #[serde(default)]
    pub min_rotation_deg: Option<f32>,
    /// Maximum cumulative rotation (deg) allowed during the test.
    #[serde(default)]
    pub max_rotation_deg: Option<f32>,
    /// Maximum peak tilt from starting orientation (deg) allowed during the test.
    #[serde(default)]
    pub max_tilt_deg: Option<f32>,
}

/// Per-pair overlap tolerance overriding the default jamming threshold in a simulation test.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct OverlapAllowance {
    pub a: String,
    pub b: String,
    /// Maximum overlap depth (mm) tolerated between `a` and `b` before flagging a jam.
    pub max_mm: f32,
}

/// Per-pair closest-approach summary observed during a simulation test.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PairClearanceSummary {
    pub part_a: String,
    pub part_b: String,
    /// Signed distance at t = 0 (mm; negative means overlap).
    pub start_distance_mm: f32,
    /// Smallest signed distance observed across samples (mm).
    pub min_distance_mm: f32,
    /// Additional overlap depth beyond any starting overlap (mm; `>= 0.0`).
    pub max_overlap_growth_mm: f32,
    /// Simulation time (s) at which `min_distance_mm` was observed.
    pub min_time_s: f32,
    /// Whether Rapier contact impulses were enabled between `part_a` and `part_b`.
    pub contact_enabled: bool,
}

/// Resolved physics setup reported alongside every simulation result for transparency.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct SimResolvedInfo {
    /// Actual collider shape built for each part (`"trimesh"`, `"convex_hull"`,
    /// `"compound_convex"`, `"box"`, `"cylinder"`, `"vhacd"`, or `"none"`).
    #[serde(default)]
    pub colliders: BTreeMap<String, String>,
    /// Sorted part pairs whose contact impulses were disabled in the solver.
    #[serde(default)]
    pub ignored_contact_pairs: Vec<[String; 2]>,
    /// Joint names that received default motor force/torque limits because `motor_max_force` was omitted.
    #[serde(default)]
    pub default_motor_limits: Vec<String>,
    /// Resolved push definition used by `force_sweep` (when `sweep_forces_n` is non-empty).
    #[serde(default)]
    pub sweep_push: Option<PushDef>,
    /// Resolved world Z height (mm) of the ground plane when `ground_plane` is enabled.
    #[serde(default)]
    pub ground_z_mm: Option<f32>,
    /// Resolved world gravity vector `[gx, gy, gz]` in m/s² active in the simulation.
    #[serde(default = "default_gravity_mps2")]
    pub gravity_mps2: [f32; 3],
}

fn default_gravity_mps2() -> [f32; 3] {
    [0.0, 0.0, -9.81]
}

impl Default for SimResolvedInfo {
    fn default() -> Self {
        Self {
            colliders: BTreeMap::new(),
            ignored_contact_pairs: Vec::new(),
            default_motor_limits: Vec::new(),
            sweep_push: None,
            ground_z_mm: None,
            gravity_mps2: default_gravity_mps2(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SimTestDef {
    /// Name of the simulation test.
    pub name: String,
    /// Simulation duration in seconds.
    #[serde(default = "default_sim_duration")]
    pub duration_s: f32,
    /// Physics step size in seconds.
    #[serde(default = "default_sim_dt")]
    pub dt_s: f32,
    /// Whether gravity (-9.81 m/s^2 along Z, or `gravity_mps2` when given) is enabled.
    #[serde(default = "default_true")]
    pub gravity: bool,
    /// Optional custom gravity vector `[gx, gy, gz]` in m/s² (used when `gravity` is true).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gravity_mps2: Option<[f32; 3]>,
    /// Whether a horizontal build/ground plane is present.
    #[serde(default = "default_true")]
    pub ground_plane: bool,
    /// Ground plane Z height in mm (None => auto min-Z of non-payload parts).
    #[serde(default)]
    pub ground_z_mm: Option<f32>,
    /// Ground friction coefficient.
    #[serde(default = "default_ground_friction")]
    pub ground_friction: f32,
    /// Timed forces applied during the simulation.
    #[serde(default)]
    pub pushes: Vec<PushDef>,
    /// Optional force sweep: applies increasing forces and evaluates each against the test's assertions.
    #[serde(default)]
    pub sweep_forces_n: Option<Vec<f32>>,
    /// Whether to sample part-to-part clearance and interference across motion.
    #[serde(default = "default_true")]
    pub check_interference: bool,
    /// Target minimum clearance in mm between separate parts.
    #[serde(default = "default_min_clearance")]
    pub min_clearance_mm: f32,
    /// Contact resolution mode (`hybrid`, `kinematic_coupled`, or `full_contact`).
    #[serde(default)]
    pub contact_mode: ContactMode,
    /// Optional part names pinned in space strictly for this test (so parts stay free elsewhere).
    #[serde(default)]
    pub fixed_parts: Vec<String>,
    /// Optional motor override for this test (`Some(false)` disables non-zero drive motors while
    /// keeping real revolute/prismatic joints and friction detents active).
    #[serde(default)]
    pub motors: Option<bool>,
    /// Optional parameter overrides applied when running this test (e.g., staging a stand in its
    /// deployed pose without changing the script's default parameters).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub params: ParamOverrides,
    /// Optional motion assertions checked against part summaries; any failure fails the test.
    #[serde(default)]
    pub expect: Vec<MotionExpectation>,
    /// Optional JavaScript predicate evaluated after the simulation, e.g.
    /// `"(res, params) => res.parts.stand.max_tilt_deg < 20"` or `"check(res, params) { ... }"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub check: Option<String>,
    /// Per-pair overlap tolerances overriding the default jamming threshold (e.g. for press-fits).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub allow_overlap: Vec<OverlapAllowance>,
    /// Requested total number of clearance snapshots (`2..=2000`, default 42 including endpoints).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_samples: Option<usize>,
}

fn default_sim_duration() -> f32 {
    2.5
}
fn default_sim_dt() -> f32 {
    1.0 / 240.0
}
fn default_true() -> bool {
    true
}
fn default_ground_friction() -> f32 {
    0.6
}
fn default_min_clearance() -> f32 {
    0.2
}

impl Default for SimTestDef {
    fn default() -> Self {
        Self {
            name: "default".into(),
            duration_s: default_sim_duration(),
            dt_s: default_sim_dt(),
            gravity: true,
            gravity_mps2: None,
            ground_plane: true,
            ground_z_mm: None,
            ground_friction: default_ground_friction(),
            pushes: Vec::new(),
            sweep_forces_n: None,
            check_interference: true,
            min_clearance_mm: default_min_clearance(),
            contact_mode: ContactMode::Hybrid,
            fixed_parts: Vec::new(),
            motors: None,
            params: ParamOverrides::new(),
            expect: Vec::new(),
            check: None,
            allow_overlap: Vec::new(),
            clearance_samples: None,
        }
    }
}

impl SimTestDef {
    /// Whether non-zero gravity is active in this test.
    pub fn has_gravity(&self) -> bool {
        self.gravity && self.gravity_mps2 != Some([0.0; 3])
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct Annotation {
    pub id: u64,
    pub part: Option<String>,
    pub point_mm: [f32; 3],
    pub normal: [f32; 3],
    pub text: String,
}

/// Off-the-shelf hardware item in the assembly's bill of materials (bolts, bearings, inserts).
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct BomItem {
    pub name: String,
    pub qty: u32,
    #[serde(default)]
    pub spec: Option<String>,
    #[serde(default)]
    pub notes: Option<String>,
}

/// Camera framing for an assembly step (preset name, yaw/pitch angles, or explicit eye/target).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StepCameraView {
    Preset { name: String },
    Angles { yaw_deg: f32, pitch_deg: f32 },
    LookAt { eye: [f32; 3], target: [f32; 3] },
}

/// Per-part animated pose & rotation choreography within a single assembly step.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
pub struct StepPartMotion {
    /// Starting world offset (mm) relative to `initial_pose` before easing to `to_offset_mm`.
    #[serde(default)]
    pub from_offset_mm: Option<[f32; 3]>,
    /// Ending world offset (mm) relative to `initial_pose` (default `[0, 0, 0]`).
    #[serde(default)]
    pub to_offset_mm: Option<[f32; 3]>,
    /// Starting local Euler rotation offset in degrees `[rx, ry, rz]` around `pivot_mm` (or part center).
    #[serde(default)]
    pub from_rot_deg: Option<[f32; 3]>,
    /// Ending local Euler rotation offset in degrees `[rx, ry, rz]` (default `[0, 0, 0]`).
    #[serde(default)]
    pub to_rot_deg: Option<[f32; 3]>,
    /// Optional world-space pivot point (mm) for rotation (defaults to part center).
    #[serde(default)]
    pub pivot_mm: Option<[f32; 3]>,
    /// Optional opacity override (`0.0..=1.0`) for this part during this step.
    #[serde(default)]
    pub opacity: Option<f32>,
}

/// One step in the assembly build instructions.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct AssemblyStep {
    pub title: String,
    pub instruction: String,
    #[serde(default)]
    pub parts: Vec<String>,
    #[serde(default)]
    pub hardware: Vec<String>,
    /// Optional slide-in approach direction (in world coordinates) for animated assembly views.
    #[serde(default)]
    pub slide_dir: Option<[f32; 3]>,
    /// Optional slide-in distance (mm); defaults to an assembly-proportional distance.
    #[serde(default)]
    pub slide_mm: Option<f32>,
    /// Optional starting Euler rotation offset (deg) for active parts as they slide & rotate in.
    #[serde(default)]
    pub rot_start_deg: Option<[f32; 3]>,
    /// Optional camera view framing so Assembly mode rotates to the best angle for this step.
    #[serde(default)]
    pub view: Option<StepCameraView>,
    /// Optional per-part choreography (rotate/move active or installed parts relative to each other).
    #[serde(default)]
    pub part_motion: BTreeMap<String, StepPartMotion>,
}

/// Curated structural stress load case authored by a script or agent.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct StressCaseDef {
    pub name: String,
    #[serde(default)]
    pub description: Option<String>,
    pub load: LoadCase,
    /// Optional parts to ghost (`~0.16` opacity) so internal stress regions stay visible.
    #[serde(default)]
    pub ghost_parts: Vec<String>,
    /// Optional parts to hide completely (`0.0` opacity) during this stress view.
    #[serde(default)]
    pub hide_parts: Vec<String>,
    /// Optional parameter overrides applied when evaluating this stress case (e.g., staging a
    /// mechanism in its loaded pose).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub params: ParamOverrides,
}

/// Curated interactive Physics playground scenario authored for the user in Physics mode.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PhysicsSceneDef {
    /// Human-readable scene name shown as a pill in Physics mode.
    pub name: String,
    /// Optional short prompt explaining what to grab, poke, or watch in this scene.
    #[serde(default)]
    pub description: Option<String>,
    /// Whether gravity (-9.81 m/s^2 along Z, or `gravity_mps2` when given) is enabled.
    #[serde(default = "default_true")]
    pub gravity: bool,
    /// Optional custom gravity vector `[gx, gy, gz]` in m/s² (used when `gravity` is true).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gravity_mps2: Option<[f32; 3]>,
    /// Whether a horizontal build/ground plane is present.
    #[serde(default = "default_true")]
    pub ground_plane: bool,
    /// Ground plane Z height in mm (None => auto min-Z of non-payload parts).
    #[serde(default)]
    pub ground_z_mm: Option<f32>,
    /// Ground friction coefficient.
    #[serde(default = "default_ground_friction")]
    pub ground_friction: f32,
    /// Contact resolution mode (`hybrid`, `kinematic_coupled`, or `full_contact`).
    #[serde(default)]
    pub contact_mode: ContactMode,
    /// Optional part names anchored in space for this scene (e.g. holding a housing steady).
    #[serde(default)]
    pub fixed_parts: Vec<String>,
    /// Whether joint drive motors start engaged in this scene (default `false` for freehand play).
    #[serde(default)]
    pub motors: bool,
    /// Optional parameter overrides staged when entering this scene.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub params: ParamOverrides,
    /// Optional camera view framing for this scene.
    #[serde(default)]
    pub view: Option<StepCameraView>,
}

impl Default for PhysicsSceneDef {
    fn default() -> Self {
        Self {
            name: "Free Physics".into(),
            description: None,
            gravity: true,
            gravity_mps2: None,
            ground_plane: true,
            ground_z_mm: None,
            ground_friction: default_ground_friction(),
            contact_mode: ContactMode::Hybrid,
            fixed_parts: Vec::new(),
            motors: false,
            params: ParamOverrides::new(),
            view: None,
        }
    }
}

impl PhysicsSceneDef {
    /// Converts this interactive scene into a [`SimTestDef`] for [`LiveSim`].
    pub fn to_sim_test(&self) -> SimTestDef {
        SimTestDef {
            name: self.name.clone(),
            gravity: self.gravity,
            gravity_mps2: self.gravity_mps2,
            ground_plane: self.ground_plane,
            ground_z_mm: self.ground_z_mm,
            ground_friction: self.ground_friction,
            contact_mode: self.contact_mode,
            fixed_parts: self.fixed_parts.clone(),
            motors: Some(self.motors),
            params: self.params.clone(),
            ..SimTestDef::default()
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Assembly {
    pub name: String,
    pub params: Vec<ParamDef>,
    pub parts: Vec<Part>,
    pub joints: Vec<JointDef>,
    pub tests: Vec<SimTestDef>,
    #[serde(default)]
    pub physics_scenes: Vec<PhysicsSceneDef>,
    pub annotations: Vec<Annotation>,
    #[serde(default)]
    pub bom: Vec<BomItem>,
    #[serde(default)]
    pub build_steps: Vec<AssemblyStep>,
    #[serde(default)]
    pub stress_cases: Vec<StressCaseDef>,
    /// Recent `console.log` lines emitted while evaluating the script (capped at 20 lines).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub console: Vec<String>,
}

impl Assembly {
    pub fn printable_parts(&self) -> impl Iterator<Item = &Part> {
        self.parts.iter().filter(|p| !p.is_payload)
    }

    pub fn bounds(&self) -> Aabb3 {
        let mut aabb = Aabb3::empty();
        for part in &self.parts {
            aabb = aabb.union(&part.stats.bounds_mm);
        }
        aabb
    }

    pub fn printable_bounds(&self) -> Aabb3 {
        let mut aabb = Aabb3::empty();
        for part in self.printable_parts() {
            aabb = aabb.union(&part.stats.bounds_mm);
        }
        aabb
    }

    pub fn part_by_name(&self, name: &str) -> Option<&Part> {
        self.parts.iter().find(|p| p.name == name)
    }

    pub fn test_by_name(&self, name: &str) -> Option<&SimTestDef> {
        self.tests.iter().find(|t| t.name == name)
    }

    pub fn scene_by_name(&self, name: &str) -> Option<&PhysicsSceneDef> {
        self.physics_scenes.iter().find(|s| s.name == name)
    }

    pub fn stress_case_by_name(&self, name: &str) -> Option<&StressCaseDef> {
        self.stress_cases.iter().find(|c| c.name == name)
    }

    /// Whether every parameter in `overrides` exists in this assembly and matches its evaluated
    /// value (after clamping to the parameter's declared bounds).
    pub fn params_match(&self, overrides: &ParamOverrides) -> bool {
        overrides.iter().all(|(name, requested)| {
            let Some(param) = self.params.iter().find(|p| &p.name == name) else {
                return false;
            };
            let clamped = requested
                .max(param.min.unwrap_or(f64::NEG_INFINITY))
                .min(param.max.unwrap_or(f64::INFINITY));
            (clamped - param.value).abs() <= 1e-9 * param.value.abs().max(1.0)
        })
    }

    /// Returns explicit `build_steps` if authored, or auto-generates ordered steps from part
    /// topology (fixed/base parts first, then child parts in joint/Z order).
    pub fn effective_build_steps(&self) -> Vec<AssemblyStep> {
        if !self.build_steps.is_empty() {
            return self.build_steps.clone();
        }
        let printable: Vec<&Part> = self.printable_parts().collect();
        if printable.is_empty() {
            return Vec::new();
        }
        let mut ordered: Vec<&Part> = printable.clone();
        ordered.sort_by(|a, b| {
            b.fixed
                .cmp(&a.fixed)
                .then_with(|| a.stats.bounds_mm.min[2].total_cmp(&b.stats.bounds_mm.min[2]))
                .then_with(|| a.name.cmp(&b.name))
        });

        ordered
            .into_iter()
            .enumerate()
            .map(|(idx, part)| {
                let joint_hint = self
                    .joints
                    .iter()
                    .find(|j| j.child == part.name)
                    .map(|j| {
                        let kind = match j.kind {
                            JointKind::Fixed => "fixed to",
                            JointKind::Revolute => "on revolute axis of",
                            JointKind::Prismatic => "sliding along",
                            JointKind::Spherical => "in spherical socket of",
                            JointKind::Gear => "meshing with",
                            JointKind::RackAndPinion => "meshing with",
                        };
                        format!(" Mount {kind} `{}`.", j.parent)
                    })
                    .unwrap_or_default();
                let title = if idx == 0 && part.fixed {
                    format!("Place base `{}`", part.name)
                } else {
                    format!("Install `{}`", part.name)
                };
                let instruction = format!(
                    "Position `{}` ({:.1} × {:.1} × {:.1} mm, {:.1} g {}).{}",
                    part.name,
                    part.stats.size_mm[0],
                    part.stats.size_mm[1],
                    part.stats.size_mm[2],
                    part.stats.mass_g,
                    part.material.name,
                    joint_hint
                );
                AssemblyStep {
                    title,
                    instruction,
                    parts: vec![part.name.clone()],
                    hardware: Vec::new(),
                    slide_dir: part.explode_dir,
                    slide_mm: None,
                    rot_start_deg: None,
                    view: None,
                    part_motion: BTreeMap::new(),
                }
            })
            .collect()
    }

    /// Formats a clean Markdown build guide containing printed parts, hardware BOM, and steps.
    pub fn build_guide_markdown(&self) -> String {
        use std::fmt::Write as _;
        let mut md = String::new();
        let title = if self.name.is_empty() {
            "Anvil Assembly"
        } else {
            &self.name
        };
        let _ = writeln!(md, "# {title} — Build Guide\n");

        let printable: Vec<&Part> = self.printable_parts().collect();
        let total_mass: f32 = printable.iter().map(|p| p.stats.mass_g).sum();
        let _ = writeln!(
            md,
            "## Printed Parts ({} parts, {:.1} g total)\n",
            printable.len(),
            total_mass
        );
        if printable.is_empty() {
            let _ = writeln!(md, "_No printable parts._\n");
        } else {
            let _ = writeln!(md, "| Part | Material | Infill | Size (mm) | Mass (g) | Watertight |");
            let _ = writeln!(md, "| :--- | :--- | ---: | :--- | ---: | :---: |");
            for p in &printable {
                let _ = writeln!(
                    md,
                    "| `{}` | {} | {:.0}% | {:.1} × {:.1} × {:.1} | {:.1} | {} |",
                    p.name,
                    p.material.name,
                    p.infill * 100.0,
                    p.stats.size_mm[0],
                    p.stats.size_mm[1],
                    p.stats.size_mm[2],
                    p.stats.mass_g,
                    if p.stats.watertight { "Yes" } else { "No" }
                );
            }
            let _ = writeln!(md);
        }

        if !self.bom.is_empty() {
            let _ = writeln!(md, "## Hardware Bill of Materials\n");
            let _ = writeln!(md, "| Qty | Item | Spec | Notes |");
            let _ = writeln!(md, "| ---: | :--- | :--- | :--- |");
            for item in &self.bom {
                let _ = writeln!(
                    md,
                    "| {} | {} | {} | {} |",
                    item.qty,
                    item.name,
                    item.spec.as_deref().unwrap_or("—"),
                    item.notes.as_deref().unwrap_or("—")
                );
            }
            let _ = writeln!(md);
        }

        let steps = self.effective_build_steps();
        if !steps.is_empty() {
            let _ = writeln!(md, "## Assembly Steps\n");
            for (i, step) in steps.iter().enumerate() {
                let _ = writeln!(md, "{}. **{}**", i + 1, step.title);
                let _ = writeln!(md, "   {}", step.instruction);
                if !step.parts.is_empty() {
                    let parts = step
                        .parts
                        .iter()
                        .map(|p| format!("`{p}`"))
                        .collect::<Vec<_>>()
                        .join(", ");
                    let _ = writeln!(md, "   - Parts: {parts}");
                }
                if !step.hardware.is_empty() {
                    let _ = writeln!(md, "   - Hardware: {}", step.hardware.join(", "));
                }
            }
        }
        md
    }
}

/// Outcome of a simulation run or force-sweep entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SimStatus {
    /// No failure occurred and at least one explicit assertion (`expect` or `check`) was evaluated.
    Passed,
    /// Solver diverged, interference jammed, or an explicit assertion (`expect` or `check`) failed.
    Failed,
    /// No failure occurred and no explicit assertions were declared (exploratory run).
    Completed,
}

impl SimStatus {
    pub fn is_failed(self) -> bool {
        matches!(self, Self::Failed)
    }

    pub fn is_passed(self) -> bool {
        matches!(self, Self::Passed)
    }

    /// Consistent uppercase display label used across text summaries, CLI, and GUI.
    pub fn label(self) -> &'static str {
        match self {
            Self::Passed => "PASS",
            Self::Failed => "FAIL",
            Self::Completed => "DONE",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct SimKeyframe {
    pub time_s: f32,
    pub poses: BTreeMap<String, Pose>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct ForceSweepEntry {
    pub force_n: f32,
    pub status: SimStatus,
    pub diverged: bool,
    pub max_tilt_deg: f32,
    pub max_displacement_mm: f32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub failures: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct InterferenceEvent {
    pub time_s: f32,
    pub part_a: String,
    pub part_b: String,
    /// Negative means penetration depth (mm); positive means gap below threshold (mm).
    pub signed_distance_mm: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PartMotionSummary {
    pub name: String,
    /// Starting part-origin world pose (mm + unit quaternion `[x, y, z, w]`).
    pub start_pose: Pose,
    /// Final part-origin world pose at the end of the simulation (mm + unit quaternion).
    pub final_pose: Pose,
    /// Starting world center of mass (mm).
    pub start_com_mm: [f32; 3],
    /// Final world center of mass (mm).
    pub final_com_mm: [f32; 3],
    /// Net center-of-mass displacement in world space: `final_com - start_com` (mm).
    pub delta_position_world_mm: [f32; 3],
    /// Net center-of-mass displacement in the part's starting local frame (mm):
    /// `start_rot.inverse() * (final_com - start_com)`.
    pub delta_position_local_mm: [f32; 3],
    /// Peak Euclidean center-of-mass displacement from `start_com` over the run (mm).
    pub max_displacement_mm: f32,
    /// Net orientation change in world axes as extrinsic XYZ Euler angles (deg, Rz*Ry*Rx),
    /// matching `Pose::from_pos_euler_deg` and `anvil-cad`'s `.rotate()`.
    pub delta_rotation_world_deg: [f32; 3],
    /// Net orientation change in the part's starting local axes as extrinsic XYZ Euler angles (deg).
    pub delta_rotation_local_deg: [f32; 3],
    /// Unit axis of the shortest-arc net rotation in world space (`[0, 0, 0]` when `net_rotation_deg < 1e-4`),
    /// oriented so rotation about this axis is positive (`+net_rotation_deg`).
    pub net_rotation_axis_world: [f32; 3],
    /// Unit axis of the shortest-arc net rotation in the part's starting local frame (`[0, 0, 0]` when `net_rotation_deg < 1e-4`),
    /// oriented so rotation about this axis is positive (`+net_rotation_deg`).
    pub net_rotation_axis_local: [f32; 3],
    /// Net shortest-arc angle between starting and final orientation (deg, in `0..=180`).
    pub net_rotation_deg: f32,
    /// Cumulative path rotation over the run (deg; can exceed 360° for spinning parts).
    pub total_rotation_deg: f32,
    /// Peak angle (deg) the part's initial world-+Z vector tilted away from world +Z.
    pub max_tilt_deg: f32,
    /// Lowest world Z reached by the part's center of mass over the run (mm).
    pub min_com_z_mm: f32,
    /// Highest world Z reached by the part's center of mass over the run (mm).
    pub max_com_z_mm: f32,
    /// Final center-of-mass linear velocity in world space (mm/s).
    pub final_linvel_mm_s: [f32; 3],
    /// Final angular velocity in world space (deg/s).
    pub final_angvel_deg_s: [f32; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct SimResult {
    pub test_name: String,
    pub duration_s: f32,
    pub contact_mode: ContactMode,
    pub status: SimStatus,
    pub diverged: bool,
    pub summary: String,
    pub part_summaries: Vec<PartMotionSummary>,
    pub force_sweep: Vec<ForceSweepEntry>,
    pub interference_events: Vec<InterferenceEvent>,
    pub min_observed_clearance_mm: Option<f32>,
    /// Per-pair clearance summaries observed during the run.
    #[serde(default)]
    pub pair_clearances: Vec<PairClearanceSummary>,
    /// Actual number of clearance snapshots evaluated (`0` when `check_interference` is `false`).
    #[serde(default)]
    pub clearance_snapshots: usize,
    /// Actual collider shapes, ignored contacts, motor limits, sweep push, and ground height used.
    #[serde(default)]
    pub resolved: SimResolvedInfo,
    #[serde(default)]
    pub warnings: Vec<String>,
    #[serde(default)]
    pub failures: Vec<String>,
    pub keyframes: Vec<SimKeyframe>,
}

impl SimResult {
    pub fn is_failed(&self) -> bool {
        self.status.is_failed()
    }

    pub fn is_passed(&self) -> bool {
        self.status.is_passed()
    }
}

/// Telemetry payload handed to a user/agent `check(res, params)` predicate.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimCheckInput {
    pub test_name: String,
    pub duration_s: f32,
    pub contact_mode: ContactMode,
    /// `Some(force_n)` when evaluating a `force_sweep` entry; `None` on the main run.
    pub sweep_force_n: Option<f32>,
    /// Per-part motion summaries keyed by part name for direct lookup (`res.parts.stand`).
    pub parts: BTreeMap<String, PartMotionSummary>,
    pub interference_events: Vec<InterferenceEvent>,
    /// Minimum pairwise clearance observed (mm), or `None` if unchecked / no non-adjacent pair sampled.
    pub min_observed_clearance_mm: Option<f32>,
    /// Per-pair clearance summaries observed during the run.
    #[serde(default)]
    pub pair_clearances: Vec<PairClearanceSummary>,
    /// Actual number of clearance snapshots evaluated (`0` when `check_interference` is `false`).
    #[serde(default)]
    pub clearance_snapshots: usize,
    /// Actual collider shapes, ignored contacts, motor limits, sweep push, and ground height used.
    #[serde(default)]
    pub resolved: SimResolvedInfo,
    pub warnings: Vec<String>,
    /// Evaluated `param()` values of the assembly, passed separately as the second argument
    /// `params` to JavaScript `check(res, params)`.
    #[serde(default, skip_serializing)]
    pub params: ParamOverrides,
}

/// Result returned by evaluating a `check(res, params)` predicate.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimCheckOutcome {
    pub passed: bool,
    pub messages: Vec<String>,
}

/// How printable parts are arranged on the build plate during printability analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PrintMode {
    /// Each printable part is evaluated as resting on its own lowest Z plane.
    #[default]
    Separate,
    /// All printable parts share one global build plate (lowest Z across the assembly).
    InPlace,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct ClearancePair {
    pub part_a: String,
    pub part_b: String,
    /// Negative => overlapping / penetrating (mm). Positive => gap (mm).
    pub signed_distance_mm: f32,
    pub status: String,
    /// Topological relationship between the two parts (`"fixed"`, `"coupled"`, `"jointed"`, or `"unrelated"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relation: Option<String>,
    /// World-space closest point on `part_a` (mm), when available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub closest_point_a_mm: Option<[f32; 3]>,
    /// World-space closest point on `part_b` (mm), when available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub closest_point_b_mm: Option<[f32; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PartPrintReport {
    pub name: String,
    pub watertight: bool,
    pub size_mm: [f32; 3],
    pub mass_g: f32,
    pub overhang_area_mm2: f64,
    pub overhang_percent: f32,
    pub severe_overhang_percent: f32,
    /// Area (mm²) of short horizontal spans anchored on both sides (bridgeable without supports).
    #[serde(default)]
    pub bridge_area_mm2: f64,
    /// Thinnest vertical/sloped perimeter wall thickness (`|normal.z| <= 0.7`), in mm.
    pub min_wall_estimate_mm: Option<f32>,
    /// World-space location (mm) where `min_wall_estimate_mm` was measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall_point_mm: Option<[f32; 3]>,
    /// Thinnest horizontal floor/roof thickness (`|normal.z| > 0.7`), in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_floor_estimate_mm: Option<f32>,
    pub bed_contact_area_mm2: f64,
    pub floating_parts: bool,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PrintabilityReport {
    pub nozzle_mm: f32,
    pub overhang_angle_deg: f32,
    pub bed_size_mm: [f32; 3],
    #[serde(default)]
    pub print_mode: PrintMode,
    pub fits_bed: bool,
    /// Whether the evaluated multi-part layout (assembled or packed) fits `bed_size_mm`.
    #[serde(default = "default_true")]
    pub layout_fits_bed: bool,
    pub total_filament_g: f32,
    pub parts: Vec<PartPrintReport>,
    pub clearances: Vec<ClearancePair>,
    pub warnings: Vec<String>,
}

/// Which face/region of a part is held fixed during approximate structural stress analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SupportMode {
    /// Use the part's fixed/jointed anchor if present, otherwise its lowest Z bed-contact face.
    #[default]
    Auto,
    /// Lowest Z face (resting on the print bed / desk).
    BedContact,
    MinX,
    MaxX,
    MinY,
    MaxY,
    MinZ,
    MaxZ,
}

/// Speed vs. fidelity tradeoff for structural stress analysis (cross-section density & display
/// mesh refinement).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StressResolution {
    /// Quick coarse check (fewer cross-sections and coarser heatmap display mesh).
    Fast,
    /// Balanced accuracy and speed (default).
    #[default]
    Standard,
    /// Dense cross-sections and fine uniform heatmap display mesh for detailed inspection.
    Fine,
}

/// Identifier of the default structural stress solver method.
pub const STRESS_METHOD: &str = "euler_bernoulli_section_sweep";

/// Reliability classification of the beam-theory stress estimate for this geometry and load.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StressConfidence {
    /// Monolithic beam-like load path with valid support/load placement (standard Euler-Bernoulli approximation).
    #[default]
    Approximate,
    /// Reliability caveats apply (non-watertight mesh, disconnected shells, multi-member/frame
    /// cross-sections, detached load, or load at support); treat safety factors with caution.
    Low,
}

/// Single-part static load case for approximate bending/shear + FDM layer-line stress analysis.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoadCase {
    /// Name of the part to analyze.
    pub part: String,
    /// Applied force vector in Newtons (world coordinates).
    pub force_n: [f32; 3],
    /// Optional load application point in world mm (defaults to the extreme face opposite the support).
    #[serde(default)]
    pub point_mm: Option<[f32; 3]>,
    /// Fixed support region (defaults to `auto`: joint anchor or lowest Z face).
    #[serde(default)]
    pub support: SupportMode,
    /// Optional FDM print-bed up vector `[x, y, z]` in world coordinates. Overrides the part's
    /// `print_up` (which defaults to `[0, 0, 1]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer_normal: Option<[f32; 3]>,
    /// Solver & display mesh resolution (`fast`, `standard`, or `fine`).
    #[serde(default)]
    pub resolution: StressResolution,
    /// Optional target safety factor (`> 0.0`) used for advisory warnings and verdict badges
    /// (defaults to `1.5` when omitted).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_safety_factor: Option<f32>,
}

fn default_layer_normal() -> [f32; 3] {
    [0.0, 0.0, 1.0]
}

fn default_stress_method() -> String {
    STRESS_METHOD.to_string()
}

/// Approximate structural and FDM layer-line stress report for a single part under load.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct StressReport {
    pub part: String,
    pub material: String,
    pub infill: f32,
    pub force_n: [f32; 3],
    pub load_point_mm: [f32; 3],
    pub support_point_mm: [f32; 3],
    /// World-space unit vector perpendicular to the FDM print layers used for delamination checks.
    #[serde(default = "default_layer_normal")]
    pub layer_normal: [f32; 3],
    /// Solver method identifier (`"euler_bernoulli_section_sweep"`).
    #[serde(default = "default_stress_method")]
    pub method: String,
    /// Reliability classification of this estimate (`"approximate"` or `"low"`).
    #[serde(default)]
    pub confidence: StressConfidence,
    /// Active modeling assumptions and limitations for this run.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assumptions: Vec<String>,
    /// How `support_point_mm` was resolved (e.g. `"fixed_joint:mount"`, `"joint:hinge"`, `"bed_contact"`, `"face:min_x"`).
    #[serde(default)]
    pub support_source: String,
    /// How `load_point_mm` was resolved (`"explicit_point"`, `"opposite_face"`, or `"longest_lever_face"`).
    #[serde(default)]
    pub load_source: String,
    /// Peak equivalent von Mises stress estimate (MPa).
    pub max_stress_mpa: f32,
    /// Peak tensile stress pulling across FDM print layers (MPa).
    pub max_layer_peel_mpa: f32,
    /// Peak shear stress acting in the FDM print-layer plane (MPa).
    #[serde(default)]
    pub max_layer_shear_mpa: f32,
    /// Effective XY yield strength (MPa) accounting for infill.
    pub effective_yield_mpa: f32,
    /// Effective Z-layer yield strength (MPa) accounting for infill and FDM anisotropy.
    pub effective_layer_yield_mpa: f32,
    /// `effective_yield_mpa / max_stress_mpa` (> 1.0 suggests safe under static load).
    pub safety_factor: f32,
    /// `effective_layer_yield_mpa / max_layer_equiv_mpa` combining layer peel and interlayer shear.
    pub layer_safety_factor: f32,
    /// Estimated load-point deflection along the load direction (mm), using `youngs_modulus_mpa`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_deflection_mm: Option<f32>,
    /// Critical Euler buckling load (N) for compressive axial loads (`None` when not in compression).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub buckling_load_n: Option<f32>,
    /// `buckling_load_n / compressive_force_n` (`None` when not in compression).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub buckling_safety_factor: Option<f32>,
    /// Target safety factor declared on the load case (`None` => default 1.5 used for advisories).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_safety_factor: Option<f32>,
    /// World coordinates (mm) of the highest-stress region.
    pub critical_point_mm: [f32; 3],
    pub warnings: Vec<String>,
    pub summary: String,
}

/// Subdivided display mesh carrying smooth per-vertex stress severity (`0.0..=1.0`) in part-local
/// coordinates (mm) so large flat CAD faces render continuous FEA gradients without altering the
/// watertight CAD/export mesh.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct StressField {
    /// Non-indexed triangle corner positions in part-local coordinates (mm); length is `3 * tris`.
    pub positions: Vec<[f32; 3]>,
    /// Outward unit normals for each corner in part-local coordinates; same length as `positions`.
    pub normals: Vec<[f32; 3]>,
    /// Per-corner normalized stress severity (`0.0..=1.0`); same length as `positions`.
    pub severity: Vec<f32>,
}

/// Combined stress report plus per-triangle severity and an optional subdivided smooth vertex field
/// for high-resolution heatmap rendering on coarse flat CAD faces.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StressAnalysis {
    pub report: StressReport,
    pub severity_per_triangle: Vec<f32>,
    #[serde(default)]
    pub stress_field: Option<StressField>,
}
