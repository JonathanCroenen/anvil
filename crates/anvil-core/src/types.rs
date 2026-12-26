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
            },
            "petg" => Self {
                name: "PETG".into(),
                density_g_cm3: 1.27,
                friction: 0.42,
                restitution: 0.18,
                youngs_modulus_mpa: 2100.0,
            },
            "abs" | "asa" => Self {
                name: name.trim().to_ascii_uppercase(),
                density_g_cm3: 1.05,
                friction: 0.48,
                restitution: 0.18,
                youngs_modulus_mpa: 2300.0,
            },
            "tpu" => Self {
                name: "TPU".into(),
                density_g_cm3: 1.21,
                friction: 0.85,
                restitution: 0.35,
                youngs_modulus_mpa: 60.0,
            },
            "rubber" | "silicone" => Self {
                name: name.trim().into(),
                density_g_cm3: 1.15,
                friction: 0.95,
                restitution: 0.30,
                youngs_modulus_mpa: 10.0,
            },
            "aluminum" | "aluminium" => Self {
                name: "Aluminum".into(),
                density_g_cm3: 2.70,
                friction: 0.35,
                restitution: 0.25,
                youngs_modulus_mpa: 69000.0,
            },
            "steel" => Self {
                name: "Steel".into(),
                density_g_cm3: 7.85,
                friction: 0.30,
                restitution: 0.30,
                youngs_modulus_mpa: 200000.0,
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
        })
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
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ContactMode {
    /// Kinematic joint/gear couplings + geometric clearance/interference sweep + full rigid-body contact for free bodies.
    #[default]
    Hybrid,
    /// Driven purely by joint/gear couplings without inter-part collision impulses on coupled pairs.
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
    /// Whether gravity (-9.81 m/s^2 along Z) is enabled.
    #[serde(default = "default_true")]
    pub gravity: bool,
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
    /// Optional tipping sweep: applies increasing horizontal forces to the first push's target/dir.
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
    /// Optional motion assertions checked against part summaries; any failure fails the test.
    #[serde(default)]
    pub expect: Vec<MotionExpectation>,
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
            ground_plane: true,
            ground_z_mm: None,
            ground_friction: default_ground_friction(),
            pushes: Vec::new(),
            sweep_forces_n: None,
            check_interference: true,
            min_clearance_mm: default_min_clearance(),
            contact_mode: ContactMode::Hybrid,
            expect: Vec::new(),
        }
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

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Assembly {
    pub name: String,
    pub params: Vec<ParamDef>,
    pub parts: Vec<Part>,
    pub joints: Vec<JointDef>,
    pub tests: Vec<SimTestDef>,
    pub annotations: Vec<Annotation>,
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
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct SimKeyframe {
    pub time_s: f32,
    pub poses: BTreeMap<String, Pose>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct TipSweepEntry {
    pub force_n: f32,
    pub tipped: bool,
    pub max_tilt_deg: f32,
    pub max_displacement_mm: f32,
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
    pub max_tilt_deg: f32,
    pub max_displacement_mm: f32,
    pub total_rotation_deg: f32,
    pub final_pose: Pose,
    pub tipped: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct SimResult {
    pub test_name: String,
    pub duration_s: f32,
    pub contact_mode: ContactMode,
    pub passed: bool,
    pub summary: String,
    pub part_summaries: Vec<PartMotionSummary>,
    pub tip_sweep: Vec<TipSweepEntry>,
    pub interference_events: Vec<InterferenceEvent>,
    pub min_observed_clearance_mm: Option<f32>,
    #[serde(default)]
    pub warnings: Vec<String>,
    #[serde(default)]
    pub expectation_failures: Vec<String>,
    pub keyframes: Vec<SimKeyframe>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct ClearancePair {
    pub part_a: String,
    pub part_b: String,
    /// Negative => overlapping / penetrating (mm). Positive => gap (mm).
    pub signed_distance_mm: f32,
    pub status: String,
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
    pub min_wall_estimate_mm: Option<f32>,
    pub bed_contact_area_mm2: f64,
    pub floating_parts: bool,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PrintabilityReport {
    pub nozzle_mm: f32,
    pub overhang_angle_deg: f32,
    pub bed_size_mm: [f32; 3],
    pub fits_bed: bool,
    pub total_filament_g: f32,
    pub parts: Vec<PartPrintReport>,
    pub clearances: Vec<ClearancePair>,
    pub warnings: Vec<String>,
}
