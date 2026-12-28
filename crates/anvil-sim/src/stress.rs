//! Approximate strength of a single part under a static load: bending, shear and twisting of its
//! cross-sections, and the tension that pulls the layers of a print apart.
//!
//! The part is treated as a beam from its support to the load. Exact cross-sections of the mesh
//! give the stress at which each piece of it is in balance with the load. A flat cut that is not
//! square to a member of the part makes the member look too strong, so the part is cut along the
//! line from the support to the load, along the world axes and along the layers of the print, and
//! the highest stress counts. Stress concentrations in sharp corners are left out.

mod cuts;
mod section;
mod surface;
#[cfg(test)]
mod tests;

use self::cuts::{Cuts, Problem, Slicing};
use self::surface::{Region, Surface};
use anvil_core::{
    Assembly, JointDef, JointKind, LoadCase, MeshData, Part, STRESS_METHOD, StressAnalysis,
    StressConfidence, StressField, StressReport, StressResolution, SupportMode,
};
use anyhow::{Context, Result, bail};
use glam::{DVec3, Mat4, Vec3};

/// Safety factor below which a part gets a warning when `min_safety_factor` is not set.
const MIN_SAFETY_FACTOR: f32 = 1.5;
/// Safety factor reported for parts that are hardly loaded, so that it always has a finite value.
const MAX_SAFETY_FACTOR: f32 = 999.0;
/// Lowest share of the material's strength that a print keeps, however sparse its infill.
const MIN_FILL_FACTOR: f32 = 0.20;
/// Distance between a load and the part from which it is worth a warning.
const DETACHED_LOAD_MM: f64 = 1.0;
/// Cosine of the angle within which two directions count as the same.
const SAME_DIRECTION_COS: f64 = 0.999_999;
/// Length up to which a layer normal is too short to give a direction.
const MIN_LAYER_NORMAL_LENGTH: f64 = 1.0e-6;
/// Share of the load-to-support span with `>= 2` solid loops above which beam theory is flagged
/// as low-confidence (frames, rings, handles, multi-leg brackets).
const MULTI_MEMBER_SPAN_THRESHOLD: f64 = 0.20;
/// Assumed Poisson's ratio for transverse shear and torsional deflection estimates.
const POISSON_RATIO: f64 = 0.35;

/// How finely the part is cut and its display mesh is divided.
struct Detail {
    slicing: Slicing,
    /// Triangles that the display mesh may have.
    max_tris: usize,
    /// Edge length below which the display mesh is not divided further (mm).
    min_edge: f32,
}

impl Detail {
    fn of(resolution: StressResolution) -> Self {
        let (even_planes, vertex_levels, max_tris, min_edge) = match resolution {
            StressResolution::Fast => (18, 64, 16_000, 3.0),
            StressResolution::Standard => (48, 256, 48_000, 1.8),
            StressResolution::Fine => (96, 512, 120_000, 1.0),
        };
        Self {
            slicing: Slicing {
                even_planes,
                vertex_levels,
            },
            max_tris,
            min_edge,
        }
    }
}

/// Estimates the stress in one part that is held at its support while a force acts on it.
///
/// The part is analyzed in its world pose. Its layers are stacked along the `layer_normal` of the
/// load, or else along the `print_up` of the part, or else along world Z.
///
/// Strengths in the report are those of the material, reduced for sparse infill, so that the safety
/// factors compare them directly with the stress of a solid cross-section. The severity of every
/// mesh triangle is the share of its strength in use, in the plane of the layers or across them,
/// whichever is worse: 0 is unstressed, 0.5 a safety factor of two and 1 at or beyond failure.
///
/// The resolution of the load sets how many cross-sections are examined and how fine the display
/// mesh of the stress field is.
///
/// Fails when the part is unknown or has no solid geometry, or when the load or the direction of the
/// layers is not usable.
pub fn analyze_stress(assembly: &Assembly, load: &LoadCase) -> Result<StressAnalysis> {
    let part = assembly.part_by_name(&load.part).with_context(|| {
        let known: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
        format!("unknown part '{}' (parts: {known:?})", load.part)
    })?;
    let force = double(load.force_n);
    if !force.is_finite() || force == DVec3::ZERO {
        bail!(
            "the load on '{}' needs a finite force other than zero, got {:?} N",
            part.name,
            load.force_n
        );
    }
    if let Some(point) = load.point_mm.filter(|p| !double(*p).is_finite()) {
        bail!("the load on '{}' has no usable point: {point:?}", part.name);
    }
    if let Some(sf) = load.min_safety_factor
        && !(sf.is_finite() && sf > 0.0)
    {
        bail!(
            "min_safety_factor on '{}' must be a finite number greater than 0, got {sf}",
            part.name
        );
    }
    let layer_normal = resolve_layer_normal(part, load)?;
    let mesh = part.mesh.transformed(part.initial_pose.to_mat4());
    let surface =
        Surface::new(&mesh).with_context(|| format!("part '{}' has no geometry", part.name))?;

    let mut warnings = Vec::new();
    let mut confidence = StressConfidence::Approximate;
    if !part.stats.watertight {
        confidence = StressConfidence::Low;
        warnings.push(format!(
            "the mesh of '{}' is not watertight, so its cross-sections are unreliable",
            part.name
        ));
    }
    let support = find_support(assembly, part, load.support, &surface, &mesh);
    let (loaded, load_source) = match load.point_mm {
        Some(point) => {
            let point = double(point);
            let (region, distance) = Region::around(&surface, &mesh, point);
            if distance > DETACHED_LOAD_MM {
                confidence = StressConfidence::Low;
                warnings.push(format!(
                    "the load acts {distance:.0} mm away from '{}', as if on a rigid lever",
                    part.name
                ));
            }
            (
                Region {
                    center: point,
                    ..region
                },
                "explicit_point".to_string(),
            )
        }
        None => opposite_end(&surface, &support, force),
    };

    let detail = Detail::of(load.resolution);
    let fused = !surface.connects(&loaded, &support.region);
    if fused {
        confidence = StressConfidence::Low;
        warnings.push(format!(
            "load and support on '{}' lie on disconnected mesh shells; stress estimate assumes \
             they are fused and is unreliable",
            part.name
        ));
    }
    let problem = Problem {
        fused,
        surface: &surface,
        force,
        load: &loaded,
        support: &support.region,
        slicing: detail.slicing,
    };
    let axis = main_axis(&surface, support.region.center, loaded.center);
    let layers = Layers {
        normal: layer_normal,
        main_axis: axis,
    };
    let mut cuts: Vec<Cuts> = cutting_directions(axis, layer_normal)
        .into_iter()
        .filter_map(|normal| Cuts::new(&problem, normal))
        .collect();
    let direct_fallback = cuts.is_empty();
    if direct_fallback {
        cuts.extend(Cuts::direct(&problem, axis));
        confidence = StressConfidence::Low;
        warnings.push(format!(
            "the load acts right at the support of '{}' and does not bend it",
            part.name
        ));
    }
    if cuts.is_empty() {
        bail!("part '{}' has no solid cross-section", part.name);
    }

    let main_cuts = (!direct_fallback)
        .then(|| cuts.iter().find(|c| same_direction(c.frame.normal, axis)))
        .flatten();
    if main_cuts.is_some_and(|c| c.multi_member_span_fraction >= MULTI_MEMBER_SPAN_THRESHOLD) {
        confidence = StressConfidence::Low;
        warnings.push(format!(
            "cross-sections along '{}' split into multiple load-bearing members (frame/ring/multi-leg \
             topology); single-beam theory overestimates stiffness and safety factors may be optimistic",
            part.name
        ));
    }

    let strength = Strength::of(part);
    let severity_per_triangle: Vec<f32> = (0..surface.triangles.len())
        .map(|t| {
            let used = cuts.iter().map(|cuts| {
                let stress = cuts.stress(&surface, t);
                let layer_equiv = layers.equivalent_stress(cuts, stress);
                let in_plane = stress.von_mises() / f64::from(strength.in_plane);
                in_plane.max(layer_equiv / f64::from(strength.across_layers))
            });
            used.fold(0.0, f64::max).clamp(0.0, 1.0) as f32
        })
        .collect();
    let stress_field = build_stress_field(part, &cuts, &layers, &strength, &detail);

    let target_sf = load.min_safety_factor.unwrap_or(MIN_SAFETY_FACTOR);
    let warn_sf = target_sf.max(1.0);
    let (max_deflection_mm, buckling_load_n, buckling_safety_factor) = elastic_checks(
        part,
        &strength,
        main_cuts,
        force,
        axis,
        warn_sf,
        &mut warnings,
    );

    let peak = Peak::of(&cuts, &layers);
    let mut assumptions = vec![
        "Euler-Bernoulli beam theory without sharp-corner stress concentration factors".to_string(),
        "fixed-free cantilever boundary conditions at support_point_mm".to_string(),
    ];
    if !part.is_payload {
        assumptions.push(format!(
            "linear elastic FDM material with {:.0}% infill strength/stiffness derating ({:.0}% of solid)",
            infill(part) * 100.0,
            strength.fill_factor * 100.0
        ));
    } else {
        assumptions.push("linear elastic solid bulk material properties".to_string());
    }

    let mut report = StressReport {
        part: part.name.clone(),
        material: part.material.name.clone(),
        infill: infill(part),
        force_n: load.force_n,
        load_point_mm: loaded.center.to_array().map(single),
        support_point_mm: support.region.center.to_array().map(single),
        layer_normal: layer_normal.to_array().map(single),
        method: STRESS_METHOD.to_string(),
        confidence,
        assumptions,
        support_source: support.source,
        load_source,
        max_stress_mpa: single(peak.stress),
        max_layer_peel_mpa: single(peak.layer_peel),
        max_layer_shear_mpa: single(peak.layer_shear),
        effective_yield_mpa: strength.in_plane,
        effective_layer_yield_mpa: strength.across_layers,
        safety_factor: safety_factor(strength.in_plane, peak.stress),
        layer_safety_factor: safety_factor(strength.across_layers, peak.layer_equiv),
        max_deflection_mm,
        buckling_load_n,
        buckling_safety_factor,
        min_safety_factor: load.min_safety_factor,
        critical_point_mm: peak.point.to_array().map(single),
        warnings,
        summary: String::new(),
    };
    add_strength_warnings(&mut report, &strength, warn_sf);
    report.summary = summarize(&report, &strength);
    Ok(StressAnalysis {
        report,
        severity_per_triangle,
        stress_field: Some(stress_field),
    })
}

/// Builds a display mesh in part-local coordinates with exact per-vertex stress severity, divided
/// finely enough that large flat CAD faces show smooth color gradients.
///
/// Every edge longer than one limit for the whole part is halved until its pieces are not. That
/// depends on the edge alone, so the triangles on both sides of it always share their corners.
fn build_stress_field(
    part: &Part,
    cuts: &[Cuts],
    layers: &Layers,
    strength: &Strength,
    detail: &Detail,
) -> StressField {
    let pose = part.initial_pose.to_mat4();
    let mesh = &part.mesh;
    let max_edge = uniform_edge_length(mesh, detail);

    let mut positions = Vec::with_capacity(mesh.indices.len() * 3);
    let mut normals = Vec::with_capacity(mesh.indices.len() * 3);
    let mut severity = Vec::with_capacity(mesh.indices.len() * 3);

    let mut stack: Vec<([Vec3; 3], [Vec3; 3])> = Vec::with_capacity(64);
    let crease_cos = 30.0_f32.to_radians().cos();

    for (t_idx, tri) in mesh.indices.iter().enumerate() {
        let Some(pts) = corners(mesh, tri) else {
            continue;
        };
        let face_n = (pts[1] - pts[0]).cross(pts[2] - pts[0]).normalize_or_zero();
        if face_n == Vec3::ZERO {
            continue;
        }
        let world_outward = {
            let w = pose.transform_vector3(face_n).normalize_or_zero();
            DVec3::new(f64::from(w.x), f64::from(w.y), f64::from(w.z))
        };
        let corner_normal = |idx: u32| -> Vec3 {
            let n = mesh
                .normals
                .get(idx as usize)
                .copied()
                .map(Vec3::from)
                .unwrap_or(face_n)
                .normalize_or_zero();
            if n == Vec3::ZERO || n.dot(face_n) < crease_cos {
                face_n
            } else {
                n
            }
        };

        stack.push((pts, tri.map(corner_normal)));
        while let Some((p, n)) = stack.pop() {
            if let Some([a, b, c]) = edge_to_halve(&p, max_edge) {
                let mid_p = 0.5 * (p[a] + p[b]);
                let mid_n = (n[a] + n[b]).normalize_or_zero();
                let mid_n = if mid_n == Vec3::ZERO { face_n } else { mid_n };
                stack.push(([p[a], mid_p, p[c]], [n[a], mid_n, n[c]]));
                stack.push(([mid_p, p[b], p[c]], [mid_n, n[b], n[c]]));
                continue;
            }
            for k in 0..3 {
                positions.push(p[k].to_array());
                normals.push(n[k].to_array());
                severity.push(eval_vertex_severity(
                    pose,
                    t_idx,
                    p[k],
                    world_outward,
                    cuts,
                    layers,
                    strength,
                ));
            }
        }
    }

    StressField {
        positions,
        normals,
        severity,
    }
}

/// Corners of a triangle; `None` when one is missing or not finite.
fn corners(mesh: &MeshData, tri: &[u32; 3]) -> Option<[Vec3; 3]> {
    let corner = |i: u32| {
        let point = mesh.positions.get(i as usize).copied().map(Vec3::from);
        point.filter(|p| p.is_finite())
    };
    Some([corner(tri[0])?, corner(tri[1])?, corner(tri[2])?])
}

/// The ends of the longest edge of a triangle, followed by the opposite corner, when that edge is
/// longer than `max_edge`.
fn edge_to_halve(p: &[Vec3; 3], max_edge: f32) -> Option<[usize; 3]> {
    let e01 = p[0].distance_squared(p[1]);
    let e12 = p[1].distance_squared(p[2]);
    let e20 = p[2].distance_squared(p[0]);
    if e01.max(e12).max(e20) <= max_edge * max_edge {
        None
    } else if e01 >= e12 && e01 >= e20 {
        Some([0, 1, 2])
    } else if e12 >= e20 {
        Some([1, 2, 0])
    } else {
        Some([2, 0, 1])
    }
}

/// The shortest limit on the edges of the display mesh, but no less than `detail.min_edge`, that
/// keeps it within its triangle budget.
fn uniform_edge_length(mesh: &MeshData, detail: &Detail) -> f32 {
    /// Triangles that a detailed mesh may gain at any resolution, for its large faces.
    const HEADROOM_TRIS: usize = 16_000;
    const SEARCH_STEPS: usize = 14;

    let budget = detail.max_tris.max(mesh.indices.len() + HEADROOM_TRIS);
    if fits_budget(mesh, detail.min_edge, budget) {
        return detail.min_edge;
    }
    let edges = mesh.indices.iter().filter_map(|tri| {
        let [a, b, c] = corners(mesh, tri)?;
        Some(a.distance(b).max(b.distance(c)).max(c.distance(a)))
    });
    // Undivided, the mesh fits.
    let (mut short, mut long) = (detail.min_edge, edges.fold(detail.min_edge, f32::max));
    for _ in 0..SEARCH_STEPS {
        let middle = (short * long).sqrt();
        if fits_budget(mesh, middle, budget) {
            long = middle;
        } else {
            short = middle;
        }
    }
    long
}

/// Whether a mesh divided down to edges of at most `max_edge` has no more than `budget` triangles.
fn fits_budget(mesh: &MeshData, max_edge: f32, budget: usize) -> bool {
    let mut count = 0;
    let mut stack: Vec<[Vec3; 3]> = Vec::with_capacity(64);
    for pts in mesh.indices.iter().filter_map(|tri| corners(mesh, tri)) {
        stack.push(pts);
        while let Some(p) = stack.pop() {
            if let Some([a, b, c]) = edge_to_halve(&p, max_edge) {
                let middle = 0.5 * (p[a] + p[b]);
                stack.push([p[a], middle, p[c]]);
                stack.push([middle, p[b], p[c]]);
            } else {
                count += 1;
            }
            if count + stack.len() > budget {
                return false;
            }
        }
    }
    true
}

fn eval_vertex_severity(
    pose: Mat4,
    triangle: usize,
    local_point: Vec3,
    world_outward: DVec3,
    cuts: &[Cuts],
    layers: &Layers,
    strength: &Strength,
) -> f32 {
    let w = pose.transform_point3(local_point);
    let world_point = DVec3::new(f64::from(w.x), f64::from(w.y), f64::from(w.z));
    let used = cuts.iter().map(|cuts| {
        let stress = cuts.stress_at(triangle, world_point, world_outward);
        let layer_equiv = layers.equivalent_stress(cuts, stress);
        let in_plane = stress.von_mises() / f64::from(strength.in_plane);
        in_plane.max(layer_equiv / f64::from(strength.across_layers))
    });
    used.fold(0.0, f64::max).clamp(0.0, 1.0) as f32
}

/// Unit vector along which the layers of the part are stacked, in world space.
fn resolve_layer_normal(part: &Part, load: &LoadCase) -> Result<DVec3> {
    if let Some(vector) = load.layer_normal {
        let normal = double(vector);
        if !normal.is_finite() || normal.length() <= MIN_LAYER_NORMAL_LENGTH {
            bail!(
                "the layer_normal of the load on '{}' needs a finite direction other than zero, got {vector:?}",
                part.name
            );
        }
        return Ok(normal.normalize());
    }
    if let Some(vector) = part.print_up {
        let local = double(vector);
        if !local.is_finite() || local.length() <= MIN_LAYER_NORMAL_LENGTH {
            bail!(
                "the print_up of '{}' needs a finite direction other than zero, got {vector:?}",
                part.name
            );
        }
        let pose_rot = {
            let r = part.initial_pose.rotation;
            let q = glam::DQuat::from_xyzw(
                f64::from(r[0]),
                f64::from(r[1]),
                f64::from(r[2]),
                f64::from(r[3]),
            );
            if q.is_finite() && q.length() > 1e-6 {
                q.normalize()
            } else {
                glam::DQuat::IDENTITY
            }
        };
        return Ok((pose_rot * local.normalize()).normalize());
    }
    Ok(DVec3::Z)
}

fn double(v: [f32; 3]) -> DVec3 {
    DVec3::from_array(v.map(f64::from))
}

/// Single-precision value that stays finite.
fn single(v: f64) -> f32 {
    v.clamp(f64::from(f32::MIN), f64::from(f32::MAX)) as f32
}

// ---------------------------------------------------------------------------------------------
// Support and load
// ---------------------------------------------------------------------------------------------

struct Support {
    region: Region,
    /// World axis and side (`true` for the highest) of the face that is held; `None` for a joint.
    face: Option<(usize, bool)>,
    source: String,
}

fn find_support(
    assembly: &Assembly,
    part: &Part,
    mode: SupportMode,
    surface: &Surface,
    mesh: &MeshData,
) -> Support {
    let (axis, highest, source) = match mode {
        SupportMode::Auto => {
            if let Some(joint) = holding_joint(assembly, part) {
                let source = if joint.kind == JointKind::Fixed {
                    format!("fixed_joint:{}", joint.name)
                } else {
                    format!("joint:{}", joint.name)
                };
                return Support {
                    region: Region::around(surface, mesh, double(joint.anchor)).0,
                    face: None,
                    source,
                };
            }
            (2, false, "bed_contact".to_string())
        }
        SupportMode::BedContact => (2, false, "bed_contact".to_string()),
        SupportMode::MinZ => (2, false, "face:min_z".to_string()),
        SupportMode::MaxZ => (2, true, "face:max_z".to_string()),
        SupportMode::MinX => (0, false, "face:min_x".to_string()),
        SupportMode::MaxX => (0, true, "face:max_x".to_string()),
        SupportMode::MinY => (1, false, "face:min_y".to_string()),
        SupportMode::MaxY => (1, true, "face:max_y".to_string()),
    };
    Support {
        region: Region::face(surface, axis, highest),
        face: Some((axis, highest)),
        source,
    }
}

/// Joint that holds `part` in `SupportMode::Auto`, preferring rigid (`Fixed`) attachments and
/// skipping couplings (`Gear`, `RackAndPinion`).
///
/// A `fixed: true` part is only anchored to a `Fixed` joint where it is the child; otherwise it
/// supports on its bed/mounting face. A movable part checks joints where it is the child first,
/// then joints where it is the parent attached to a `fixed: true` child.
fn holding_joint<'a>(assembly: &'a Assembly, part: &Part) -> Option<&'a JointDef> {
    let mut best: Option<(u8, &'a JointDef)> = None;
    for joint in &assembly.joints {
        if matches!(joint.kind, JointKind::Gear | JointKind::RackAndPinion)
            || !double(joint.anchor).is_finite()
        {
            continue;
        }
        let is_fixed_joint = joint.kind == JointKind::Fixed;
        let other_is_fixed = |name: &str| {
            name == "ground"
                || assembly
                    .part_by_name(name)
                    .is_some_and(|other| other.fixed)
        };
        let priority = if joint.child == part.name && is_fixed_joint {
            Some(0)
        } else if !part.fixed
            && joint.parent == part.name
            && is_fixed_joint
            && other_is_fixed(&joint.child)
        {
            Some(1)
        } else if !part.fixed && joint.child == part.name {
            Some(2)
        } else if !part.fixed && joint.parent == part.name && other_is_fixed(&joint.child) {
            Some(3)
        } else {
            None
        };
        if let Some(p) = priority
            && best.is_none_or(|(best_p, _)| p < best_p)
        {
            best = Some((p, joint));
        }
    }
    best.map(|(_, joint)| joint)
}

/// Where a load without a point acts: on the end of the part opposite the face that is held. On a
/// jointed part, that is the end where the force has the longest lever.
fn opposite_end(surface: &Surface, support: &Support, force: DVec3) -> (Region, String) {
    if let Some((axis, highest)) = support.face {
        return (
            Region::face(surface, axis, !highest),
            "opposite_face".to_string(),
        );
    }
    let direction = force.normalize();
    let center = support.region.center;
    let mut best = (f64::NEG_INFINITY, 0, true);
    for axis in 0..3 {
        // A pull along the part still acts on its far end rather than on a side of it.
        let leverage = 0.25 + 0.75 * DVec3::AXES[axis].cross(direction).length();
        for highest in [true, false] {
            let reach = if highest {
                surface.max[axis] - center[axis]
            } else {
                center[axis] - surface.min[axis]
            };
            if reach * leverage > best.0 {
                best = (reach * leverage, axis, highest);
            }
        }
    }
    (
        Region::face(surface, best.1, best.2),
        "longest_lever_face".to_string(),
    )
}

/// Direction from the support to the load, or along the part when they coincide.
fn main_axis(surface: &Surface, support: DVec3, load: DVec3) -> DVec3 {
    let span = load - support;
    let size = surface.size();
    if span.length() > 1.0e-3 * size.length() {
        span.normalize()
    } else if size.z >= size.x && size.z >= size.y {
        DVec3::Z
    } else if size.y >= size.x {
        DVec3::Y
    } else {
        DVec3::X
    }
}

/// Whether two unit vectors are the same but for rounding.
fn same_direction(a: DVec3, b: DVec3) -> bool {
    a.dot(b) >= SAME_DIRECTION_COS
}

/// The main axis, followed by both directions of every world axis and of the layer normal, without
/// those that nearly repeat an earlier one.
fn cutting_directions(main: DVec3, layer_normal: DVec3) -> Vec<DVec3> {
    let mut directions = vec![main];
    for axis in DVec3::AXES.into_iter().chain([layer_normal]) {
        for direction in [axis, -axis] {
            if !directions.iter().any(|d| same_direction(*d, direction)) {
                directions.push(direction);
            }
        }
    }
    directions
}

// ---------------------------------------------------------------------------------------------
// Strength
// ---------------------------------------------------------------------------------------------

/// Effective yield strengths of a part (MPa).
struct Strength {
    /// Share of the bulk strength left by the infill.
    fill_factor: f32,
    in_plane: f32,
    across_layers: f32,
}

impl Strength {
    fn of(part: &Part) -> Self {
        let bulk = part.material.yield_strength_mpa();
        if part.is_payload {
            // Payloads are objects placed in the scene, solid and without layers.
            return Self {
                fill_factor: 1.0,
                in_plane: bulk,
                across_layers: bulk,
            };
        }
        // Walls and shells carry load whatever the infill.
        let fill_factor = (0.35 + 0.65 * infill(part)).max(MIN_FILL_FACTOR);
        Self {
            fill_factor,
            in_plane: bulk * fill_factor,
            across_layers: part.material.layer_yield_strength_mpa() * fill_factor,
        }
    }

    fn is_layered(&self) -> bool {
        self.across_layers < self.in_plane
    }
}

fn infill(part: &Part) -> f32 {
    if part.infill.is_finite() {
        part.infill.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

fn safety_factor(strength: f32, stress: f64) -> f32 {
    single(f64::from(strength) / stress.max(f64::MIN_POSITIVE)).min(MAX_SAFETY_FACTOR)
}

/// How the layers of the print lie in the part.
struct Layers {
    /// Unit vector along which the layers are stacked.
    normal: DVec3,
    /// Unit vector from the support to the load.
    main_axis: DVec3,
}

impl Layers {
    /// Share of the tension along a cutting direction that pulls the layers apart.
    ///
    /// Only cuts along the layers and cuts across the line from the support to the load count. The
    /// tension on a cut that is oblique to both the layers and the member it goes through says
    /// nothing about the layers: a member that lies flat in them would seem to peel.
    fn peel_share(&self, cuts: &Cuts) -> f64 {
        let direction = cuts.frame.normal;
        let across = direction.dot(self.normal);
        if same_direction(direction, self.main_axis) || across.abs() >= SAME_DIRECTION_COS {
            across * across
        } else {
            0.0
        }
    }

    /// Share of section shear acting directly along the print-layer plane (1 on layer-parallel
    /// cuts, 0 otherwise).
    fn layer_shear_share(&self, cuts: &Cuts) -> f64 {
        if cuts.frame.normal.dot(self.normal).abs() >= SAME_DIRECTION_COS {
            1.0
        } else {
            0.0
        }
    }

    /// Combined equivalent interlayer stress (MPa) at a point: tension pulling layers apart
    /// combined with interlayer shear via von Mises equivalence.
    fn equivalent_stress(&self, cuts: &Cuts, stress: section::Stress) -> f64 {
        let peel = stress.normal.max(0.0) * self.peel_share(cuts);
        let shear = stress.shear * self.layer_shear_share(cuts);
        peel.hypot(3.0_f64.sqrt() * shear)
    }
}

/// Estimates cantilever deflection along the load direction via Clapeyron's theorem and critical
/// Euler buckling load under axial compression using `Material::youngs_modulus_mpa`.
fn elastic_checks(
    part: &Part,
    strength: &Strength,
    main_cuts: Option<&Cuts>,
    force: DVec3,
    axis: DVec3,
    warn_sf: f32,
    warnings: &mut Vec<String>,
) -> (Option<f32>, Option<f32>, Option<f32>) {
    let e_eff = f64::from(part.material.youngs_modulus_mpa) * f64::from(strength.fill_factor);
    let Some(cuts) = main_cuts.filter(|c| c.sections.len() >= 2 && e_eff.is_finite() && e_eff > 0.0)
    else {
        return (None, None, None);
    };
    let force_mag = force.length();
    if !(force_mag.is_finite() && force_mag > 0.0) {
        return (None, None, None);
    }
    let g_eff = e_eff / (2.0 * (1.0 + POISSON_RATIO));
    let span_mm = (cuts.upper_bound - cuts.lower_bound).max(0.0);

    let energy_rate = |s: &section::Section| -> f64 {
        let bend = s.bend_energy_factor / e_eff;
        let axial = (s.axial_force * s.axial_force) / (e_eff * s.area);
        let shear = 1.2 * (s.shear_force * s.shear_force) / (g_eff * s.area);
        let torsion = if s.polar_moment > 1.0e-12 {
            (s.torque * s.torque) / (g_eff * s.polar_moment)
        } else {
            0.0
        };
        bend + axial + shear + torsion
    };

    let sections = &cuts.sections;
    let mut total_u2 = 0.0;
    for pair in sections.windows(2) {
        let dh = (pair[1].height - pair[0].height).max(0.0);
        total_u2 += 0.5 * (energy_rate(&pair[0]) + energy_rate(&pair[1])) * dh;
    }
    let low_ext = (sections[0].height - cuts.lower_bound).max(0.0);
    let high_ext = (cuts.upper_bound - sections[sections.len() - 1].height).max(0.0);
    total_u2 += low_ext * energy_rate(&sections[0]);
    total_u2 += high_ext * energy_rate(&sections[sections.len() - 1]);

    let delta = total_u2 / force_mag;
    let max_deflection_mm = (delta.is_finite() && delta >= 0.0).then(|| single(delta));
    if let Some(d) = max_deflection_mm
        && span_mm > 1.0
        && f64::from(d) > 0.05 * span_mm
        && d > 0.5
    {
        warnings.push(format!(
            "estimated deflection of '{}' is {d:.2} mm ({:.1}% of the {span_mm:.1} mm span); \
             small-deflection beam theory loses accuracy and the part may flex excessively",
            part.name,
            100.0 * f64::from(d) / span_mm
        ));
    }

    let f_comp = -force.dot(axis);
    let (buckling_load_n, buckling_safety_factor) = if span_mm > 1.0 && f_comp > 1.0e-3 * force_mag
    {
        let i_min = sections
            .iter()
            .map(|s| s.i_min)
            .fold(f64::INFINITY, f64::min);
        let l_eff = 2.0 * span_mm;
        let p_cr = std::f64::consts::PI * std::f64::consts::PI * e_eff * i_min / (l_eff * l_eff);
        if p_cr.is_finite() && p_cr > 0.0 {
            let p_cr_f32 = single(p_cr);
            let b_sf = safety_factor(p_cr_f32, f_comp);
            if b_sf < warn_sf {
                let risk = if b_sf < 1.0 {
                    "is expected to buckle"
                } else {
                    "has low buckling margin"
                };
                warnings.push(format!(
                    "'{}' {risk} under {:.1} N axial compression (cantilever Euler critical load \
                     {p_cr_f32:.1} N, buckling safety factor {b_sf:.2})",
                    part.name, f_comp
                ));
            }
            (Some(p_cr_f32), Some(b_sf))
        } else {
            (None, None)
        }
    } else {
        (None, None)
    };

    (max_deflection_mm, buckling_load_n, buckling_safety_factor)
}

/// Highest stresses found on any cross-section.
struct Peak {
    stress: f64,
    point: DVec3,
    layer_peel: f64,
    layer_shear: f64,
    layer_equiv: f64,
}

impl Peak {
    fn of(cuts: &[Cuts], layers: &Layers) -> Self {
        let mut peak = Self {
            stress: 0.0,
            point: cuts[0].frame.to_world(cuts[0].sections[0].peak.0, 0.0),
            layer_peel: 0.0,
            layer_shear: 0.0,
            layer_equiv: 0.0,
        };
        for cuts in cuts {
            let peel_share = layers.peel_share(cuts);
            let shear_share = layers.layer_shear_share(cuts);
            for section in &cuts.sections {
                let (point, stress) = section.peak;
                if stress.von_mises() > peak.stress {
                    peak.stress = stress.von_mises();
                    peak.point = cuts.frame.to_world(point, section.height);
                }
                let layer_peel = section.highest_tension() * peel_share;
                let layer_shear = section.max_shear * shear_share;
                let layer_equiv = if shear_share > 0.5 {
                    section.max_tensile_von_mises
                } else {
                    layer_peel
                };
                peak.layer_peel = peak.layer_peel.max(layer_peel);
                peak.layer_shear = peak.layer_shear.max(layer_shear);
                peak.layer_equiv = peak.layer_equiv.max(layer_equiv);
            }
        }
        peak
    }
}

fn add_strength_warnings(report: &mut StressReport, strength: &Strength, warn_sf: f32) {
    let [x, y, z] = report.critical_point_mm;
    let place = format!("near ({x:.1}, {y:.1}, {z:.1})");
    let remedy = if strength.fill_factor < 1.0 {
        "thicken it there, add a gusset or raise the infill"
    } else {
        "thicken it there or add a gusset"
    };
    if report.safety_factor < 1.0 {
        report.warnings.push(format!(
            "'{}' is expected to fail {place}: {:.1} MPa exceeds its yield strength of {:.1} MPa \
             (safety factor {:.2}); {remedy}",
            report.part, report.max_stress_mpa, report.effective_yield_mpa, report.safety_factor
        ));
    } else if report.safety_factor < warn_sf {
        report.warnings.push(format!(
            "'{}' has a safety factor of only {:.2} {place} (target {warn_sf:.2}); {remedy}",
            report.part, report.safety_factor
        ));
    }
    if strength.is_layered() && report.layer_safety_factor < warn_sf {
        let risk = if report.layer_safety_factor < 1.0 {
            "is expected to split"
        } else {
            "may split"
        };
        let shear_dominated = report.max_layer_shear_mpa > 0.01
            && 3.0_f32.sqrt() * report.max_layer_shear_mpa > report.max_layer_peel_mpa;
        let driver = if shear_dominated {
            format!(
                "{:.1} MPa interlayer shear (and {:.1} MPa peel) acts across the print layers",
                report.max_layer_shear_mpa, report.max_layer_peel_mpa
            )
        } else {
            format!(
                "{:.1} MPa pulls the print layers apart",
                report.max_layer_peel_mpa
            )
        };
        report.warnings.push(format!(
            "'{}' {risk} between its layers (delamination): {driver}, which hold {:.1} MPa \
             (layer safety factor {:.2}); re-orient the print so that loads run along the print \
             layers rather than across them",
            report.part, report.effective_layer_yield_mpa, report.layer_safety_factor
        ));
    }
}

fn summarize(report: &StressReport, strength: &Strength) -> String {
    let [x, y, z] = report.critical_point_mm;
    let fill = if strength.fill_factor < 1.0 {
        format!(
            ", {:.0}% infill for {:.0}% of the solid strength",
            report.infill * 100.0,
            strength.fill_factor * 100.0
        )
    } else {
        String::new()
    };
    let shear_part = if report.max_layer_shear_mpa > 0.01 {
        format!(", layer shear {:.2} MPa", report.max_layer_shear_mpa)
    } else {
        String::new()
    };
    format!(
        "'{}' ({}{fill}) under {:.1} N: peak stress {:.2} of {:.1} MPa near ({x:.1}, {y:.1}, \
         {z:.1}), safety factor {:.1}; tension across layers {:.2} of {:.1} MPa{shear_part}, \
         safety factor {:.1}",
        report.part,
        report.material,
        double(report.force_n).length(),
        report.max_stress_mpa,
        report.effective_yield_mpa,
        report.safety_factor,
        report.max_layer_peel_mpa,
        report.effective_layer_yield_mpa,
        report.layer_safety_factor,
    )
}
