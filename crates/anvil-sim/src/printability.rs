//! FDM printability analysis: overhangs, bed adhesion, loose shells, wall thickness and bed fit.

use crate::geometry::{Solid, WeldedMesh, surface_distance};
use crate::measure::clearances_between;
use anvil_core::{
    Assembly, BED_CONTACT_TOLERANCE_MM, DEFAULT_PRINT_SPACING_MM, MeshData,
    OVERHANG_ANGLE_TOLERANCE_DEG, Part, PartPrintReport, Pose, PrintMode, PrintabilityReport,
    analyze_mesh_overhangs,
};
use glam::{DQuat, DVec3, Mat4, Quat};
use rapier3d::math::{Pose as RPose, Vector};
use rapier3d::parry::query::{Ray, RayCast};
use rapier3d::parry::shape::Triangle;
use std::cell::LazyCell;
use std::collections::BTreeMap;

const SEVERE_OVERHANG_DEG: f32 = 60.0;
/// Angle from vertical beyond which a downward face counts as a flat ceiling.
const CEILING_DEG: f32 = 80.0;
/// Longest gap that a flat ceiling can span between two walls without support.
const MAX_BRIDGE_MM: f32 = 15.0;
/// Overhanging area too small to be worth a warning.
const NEGLIGIBLE_OVERHANG_MM2: f64 = 1.0;
/// Height of a loose shell above the bed from which it cannot be printed without support.
const FLOATING_HEIGHT_MM: f32 = 0.5;
/// Shells closer than this fuse when sliced.
const FUSED_MM: f32 = 0.02;
/// Height over footprint size (square root of the contact area) that risks poor bed adhesion.
const MAX_SLENDERNESS: f32 = 5.0;
/// Approximate number of rays used to estimate wall thickness.
const WALL_SAMPLES: f32 = 3000.0;
/// Triangles up to which each one gets its own ray, whatever its size.
const MAX_WALL_TRIANGLES: usize = 12_000;
const WALL_TOLERANCE_MM: f32 = 0.01;

/// Checks every printable part of the assembly in its world orientation.
///
/// Each part is assumed to be printed standing on its own lowest point. `overhang_angle_deg` is
/// measured from vertical, so 0° is a wall and 90° a horizontal ceiling. Flat ceilings that span at
/// most 15 mm between two walls are reported as bridges rather than as overhangs. Clearances are reported
/// between printable parts, against `min_clearance_mm`.
pub fn analyze_printability(
    assembly: &Assembly,
    nozzle_mm: f32,
    overhang_angle_deg: f32,
    bed_size_mm: [f32; 3],
    min_clearance_mm: f32,
) -> PrintabilityReport {
    analyze_printability_with_poses(
        assembly,
        None,
        nozzle_mm,
        overhang_angle_deg,
        bed_size_mm,
        min_clearance_mm,
    )
}

/// Checks every printable part in the given print-bed `poses` (or its designed pose when `None`).
pub fn analyze_printability_with_poses(
    assembly: &Assembly,
    poses: Option<&BTreeMap<String, Pose>>,
    nozzle_mm: f32,
    overhang_angle_deg: f32,
    bed_size_mm: [f32; 3],
    min_clearance_mm: f32,
) -> PrintabilityReport {
    analyze_printability_with_mode(
        assembly,
        poses,
        PrintMode::Separate,
        nozzle_mm,
        overhang_angle_deg,
        bed_size_mm,
        min_clearance_mm,
    )
}

/// Checks every printable part in the given print-bed `poses` and `print_mode`.
///
/// In [`PrintMode::Separate`], each part rests on its own lowest Z plane. In
/// [`PrintMode::InPlace`] (with `poses == None`), all printable parts share one global build
/// plate at the assembly's lowest Z, so suspended parts report zero bed contact and floating
/// shells.
pub fn analyze_printability_with_mode(
    assembly: &Assembly,
    poses: Option<&BTreeMap<String, Pose>>,
    print_mode: PrintMode,
    nozzle_mm: f32,
    overhang_angle_deg: f32,
    bed_size_mm: [f32; 3],
    min_clearance_mm: f32,
) -> PrintabilityReport {
    let pose_of = |part: &Part| {
        poses
            .and_then(|map| map.get(&part.name).copied())
            .unwrap_or(part.initial_pose)
    };
    let layout = assembly
        .printable_parts()
        .fold(anvil_core::Aabb3::empty(), |bounds, part| {
            bounds.union(&world_mesh_at(part, pose_of(part)).bounds())
        });
    let global_bed_z = (print_mode == PrintMode::InPlace && poses.is_none() && layout.is_valid())
        .then_some(layout.min[2]);
    let parts: Vec<PartPrintReport> = assembly
        .printable_parts()
        .map(|part| {
            analyze_part_at(
                part,
                pose_of(part),
                global_bed_z,
                nozzle_mm,
                overhang_angle_deg,
                bed_size_mm,
            )
        })
        .collect();
    let clearances = if poses.is_some() {
        Vec::new()
    } else {
        clearances_between(assembly, assembly.printable_parts(), min_clearance_mm)
    };
    let all_parts_fit = parts.iter().all(|p| fits(p.size_mm, bed_size_mm));

    let mut warnings = Vec::new();
    if parts.is_empty() {
        warnings.push("the assembly has no printable parts".to_string());
    }
    for part in parts.iter().filter(|p| !fits(p.size_mm, bed_size_mm)) {
        warnings.push(format!("'{}' does not fit the print bed", part.name));
    }
    let layout_fits = if parts.is_empty() || !layout.is_valid() {
        true
    } else if poses.is_some() {
        layout.size()[0] <= bed_size_mm[0]
            && layout.size()[1] <= bed_size_mm[1]
            && layout.size()[2] <= bed_size_mm[2]
    } else {
        fits(layout.size(), bed_size_mm)
    };
    if all_parts_fit && !layout_fits {
        warnings.push(if poses.is_some() {
            if parts.len() > 1 {
                "the parts fit the bed one by one, but the packed print plate exceeds bed bounds"
                    .to_string()
            } else {
                "the part's current bed orientation exceeds bed bounds (enable Auto-Orient or rotate 90°)"
                    .to_string()
            }
        } else if print_mode == PrintMode::InPlace {
            "the parts fit the bed one by one, but the print-in-place assembly exceeds bed bounds"
                .to_string()
        } else {
            "the parts fit the bed one by one, but not in their assembled layout".to_string()
        });
    }
    for pair in &clearances {
        if pair.status == "ok" || pair.relation.as_deref() == Some("fixed") {
            continue;
        }
        let (a, b, d) = (&pair.part_a, &pair.part_b, pair.signed_distance_mm);
        warnings.push(if pair.status == "intersecting" {
            format!("'{a}' and '{b}' overlap by {:.2} mm", -d)
        } else {
            format!(
                "'{a}' and '{b}' are only {d:.2} mm apart (target {min_clearance_mm:.2} mm) and \
                 may fuse if printed in place"
            )
        });
    }

    PrintabilityReport {
        nozzle_mm,
        overhang_angle_deg,
        bed_size_mm,
        print_mode,
        fits_bed: all_parts_fit
            && ((poses.is_none() && print_mode == PrintMode::Separate) || layout_fits),
        layout_fits_bed: all_parts_fit && layout_fits,
        total_filament_g: parts.iter().map(|p| p.mass_g).sum(),
        parts,
        clearances,
        warnings,
    }
}

/// Computes an optimal FDM print-bed pose for every printable part: orients each part onto the
/// face that minimizes overhangs and maximizes flat bed contact, drops it onto `Z = 0`, and
/// shelf-packs all parts neatly around the bed origin `(0, 0)`.
pub fn compute_optimal_print_layout(
    assembly: &Assembly,
    overhang_angle_deg: f32,
    spacing_mm: f32,
) -> BTreeMap<String, Pose> {
    compute_optimal_print_layout_for_bed(assembly, overhang_angle_deg, spacing_mm, None)
}

/// Bed-aware variant of [`compute_optimal_print_layout`] that tries 90° Z rotations and shelf row
/// widths up to `bed_xy_mm[0]` so parts fit inside the printer's actual build plate whenever
/// possible.
pub fn compute_optimal_print_layout_for_bed(
    assembly: &Assembly,
    overhang_angle_deg: f32,
    spacing_mm: f32,
    bed_xy_mm: Option<[f32; 2]>,
) -> BTreeMap<String, Pose> {
    let spacing = if spacing_mm.is_finite() && spacing_mm >= 0.0 {
        spacing_mm
    } else {
        DEFAULT_PRINT_SPACING_MM
    };
    let oriented: Vec<(&Part, Quat)> = assembly
        .printable_parts()
        .map(|part| (part, best_print_rotation(part, overhang_angle_deg)))
        .collect();

    if oriented.is_empty() {
        return BTreeMap::new();
    }

    let bed_xy = bed_xy_mm.filter(|[bx, by]| bx.is_finite() && by.is_finite() && *bx > 0.0 && *by > 0.0);

    // Try candidate packing strategies (with optional per-part 90° Z rotations and row widths) and
    // pick the best fit for the bed.
    let mut best_pack: Option<(f32, f32, f32, BTreeMap<String, Pose>)> = None;
    let strategies: [(bool, Option<f32>); 4] = match bed_xy {
        Some([bx, by]) => [
            (false, Some(bx)),
            (true, Some(bx)),
            (false, Some(by)),
            (true, Some(by)),
        ],
        None => [(false, None), (true, None), (false, None), (true, None)],
    };
    let strategy_count = if bed_xy.is_some() { 4 } else { 2 };

    for &(rotate_long_y, row_limit) in &strategies[..strategy_count] {
        let mut items: Vec<(&Part, Quat, [f32; 3], [f32; 3])> = oriented
            .iter()
            .map(|&(part, base_rot)| {
                let mut rot = base_rot;
                let mut bounds = part.mesh.transformed(Mat4::from_quat(rot)).bounds();
                let size = bounds.size();
                let mut want_rot90 = if rotate_long_y {
                    size[0] > size[1] + 0.1
                } else {
                    size[1] > size[0] + 0.1
                };
                if let Some([bx, by]) = bed_xy {
                    let fits_cur = size[0] <= bx && size[1] <= by;
                    let fits_rot = size[1] <= bx && size[0] <= by;
                    if !fits_cur && fits_rot {
                        want_rot90 = true;
                    } else if fits_cur && !fits_rot {
                        want_rot90 = false;
                    }
                }
                if want_rot90 {
                    rot = (Quat::from_rotation_z(std::f32::consts::FRAC_PI_2) * rot).normalize();
                    bounds = part.mesh.transformed(Mat4::from_quat(rot)).bounds();
                }
                (part, rot, bounds.min, bounds.size())
            })
            .collect();

        items.sort_by(|a, b| {
            b.3[1]
                .total_cmp(&a.3[1])
                .then_with(|| b.3[0].total_cmp(&a.3[0]))
                .then_with(|| a.0.name.cmp(&b.0.name))
        });

        let total_area: f32 = items
            .iter()
            .map(|(_, _, _, s)| (s[0] + spacing) * (s[1] + spacing))
            .sum();
        let max_width = items.iter().map(|(_, _, _, s)| s[0]).fold(0.0_f32, f32::max);
        let target_row_width = row_limit
            .map(|lim| lim.max(max_width))
            .unwrap_or_else(|| total_area.sqrt().max(max_width));

        let (used_w, used_d, mut poses) = shelf_pack(&items, spacing, target_row_width);

        let (final_w, final_d) = if let Some([bx, by]) = bed_xy
            && !(used_w <= bx && used_d <= by)
            && (used_d <= bx && used_w <= by)
        {
            // Rotate the entire plate 90° around Z so it aligns with the bed axes.
            let q90 = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
            for pose in poses.values_mut() {
                let p = pose.position;
                pose.position = [-p[1], p[0], p[2]];
                let q = Quat::from_array(pose.rotation);
                pose.rotation = (q90 * q).normalize().to_array();
            }
            (used_d, used_w)
        } else {
            (used_w, used_d)
        };

        let overflow = match bed_xy {
            Some([bx, by]) => (final_w - bx).max(0.0) + (final_d - by).max(0.0),
            None => 0.0,
        };
        let area = final_w * final_d;
        let max_dim = final_w.max(final_d);
        let better = match &best_pack {
            None => true,
            Some((best_over, best_area, best_max, _)) => {
                (overflow < *best_over - 1e-3)
                    || ((overflow - *best_over).abs() <= 1e-3
                        && (area < *best_area - 1.0
                            || ((area - *best_area).abs() <= 1.0 && max_dim < *best_max)))
            }
        };
        if better {
            best_pack = Some((overflow, area, max_dim, poses));
        }
    }

    best_pack.map(|(_, _, _, poses)| poses).unwrap_or_default()
}

fn shelf_pack(
    items: &[(&Part, Quat, [f32; 3], [f32; 3])],
    spacing: f32,
    target_row_width: f32,
) -> (f32, f32, BTreeMap<String, Pose>) {
    let mut placements: Vec<(&Part, Quat, [f32; 3])> = Vec::with_capacity(items.len());
    let mut cursor_x = 0.0_f32;
    let mut cursor_y = 0.0_f32;
    let mut row_depth = 0.0_f32;
    let mut used_width = 0.0_f32;

    for &(part, rot, min_pt, size) in items {
        if cursor_x > 0.0 && cursor_x + size[0] > target_row_width + 1e-3 {
            cursor_x = 0.0;
            cursor_y += row_depth + spacing;
            row_depth = 0.0;
        }
        let pos = [cursor_x - min_pt[0], cursor_y - min_pt[1], -min_pt[2]];
        placements.push((part, rot, pos));
        cursor_x += size[0] + spacing;
        used_width = used_width.max(cursor_x - spacing);
        row_depth = row_depth.max(size[1]);
    }
    let used_depth = cursor_y + row_depth;
    let center_x = 0.5 * used_width;
    let center_y = 0.5 * used_depth;

    let mut poses = BTreeMap::new();
    for (part, rot, pos) in placements {
        poses.insert(
            part.name.clone(),
            Pose {
                position: [pos[0] - center_x, pos[1] - center_y, pos[2]],
                rotation: rot.normalize().to_array(),
            },
        );
    }
    (used_width, used_depth, poses)
}

/// Computes the print-export poses for `assembly`, matching GUI, CLI, and MCP export identically.
///
/// When `auto_orient` is `false`, printable parts honour their declared `print_up` and are
/// shelf-packed onto `Z = 0`. When `auto_orient` is `true`, printable parts are oriented onto
/// their best print face for `overhang_angle_deg` and packed onto `bed_xy`; if `include_payloads`
/// is also `true`, printable parts keep their chosen orientations and are packed together with
/// payloads via flat-pack so those rotations are preserved.
pub fn compute_print_export_poses(
    assembly: &Assembly,
    auto_orient: bool,
    include_payloads: bool,
    overhang_angle_deg: f32,
    spacing_mm: f32,
    bed_xy: Option<[f32; 2]>,
) -> BTreeMap<String, Pose> {
    if !auto_orient {
        return anvil_core::compute_print_layout_poses(assembly, include_payloads, spacing_mm);
    }
    let poses = compute_optimal_print_layout_for_bed(assembly, overhang_angle_deg, spacing_mm, bed_xy);
    if !include_payloads {
        return poses;
    }
    let mut copy = assembly.clone();
    for part in &mut copy.parts {
        if !part.is_payload
            && let Some(&pose) = poses.get(&part.name)
        {
            part.initial_pose.rotation = pose.rotation;
            part.print_up = None;
        }
    }
    anvil_core::compute_flat_pack_poses(&copy, true, spacing_mm)
}

fn best_print_rotation(part: &Part, overhang_angle_deg: f32) -> Quat {
    if let Some(up) = part.print_up {
        let local_up = DVec3::new(f64::from(up[0]), f64::from(up[1]), f64::from(up[2]));
        if local_up.is_finite() && local_up.length() > 1e-6 {
            return anvil_core::rotation_aligning_up(up);
        }
    }
    let base_rot = {
        let q = Quat::from_array(part.initial_pose.rotation);
        if q.is_finite() && q.length() > 1e-6 {
            q.normalize()
        } else {
            Quat::IDENTITY
        }
    };
    let world = part.mesh.transformed(Mat4::from_quat(base_rot));
    let welded = WeldedMesh::new(&world);
    if welded.is_empty() {
        return base_rot;
    }

    // Cluster planar faces using tight `f64` direction grouping (~0.08°) so slight authored tilts
    // (0.5°–2.5°) are never merged into the cardinal axes and can be laid dead-flat on Z = 0.
    const CLUSTER_COS: f64 = 0.999_999;
    const DEDUP_COS: f64 = 0.999_999_5;

    let mut clusters: Vec<(DVec3, f64)> = Vec::new();
    for i in 0..welded.indices.len() {
        let tri = welded.triangle(i);
        let Some(normal) = tri.normal() else {
            continue;
        };
        let n = DVec3::new(f64::from(normal.x), f64::from(normal.y), f64::from(normal.z))
            .normalize_or_zero();
        if n.length_squared() < 0.5 {
            continue;
        }
        let area = f64::from(tri.area());
        if let Some((sum_dir, total)) = clusters
            .iter_mut()
            .find(|(sum_dir, _)| sum_dir.normalize_or_zero().dot(n) > CLUSTER_COS)
        {
            *sum_dir += n * area;
            *total += area;
        } else {
            clusters.push((n * area, area));
        }
    }
    clusters.sort_by(|a, b| b.1.total_cmp(&a.1));

    // Prioritize exact largest planar face normals BEFORE cardinal axes so a slightly tilted large
    // face gets an exact candidate instead of being absorbed by `-Z`.
    let mut candidates: Vec<DVec3> = Vec::with_capacity(18);
    let mut push_unique = |dir: DVec3| {
        let unit = dir.normalize_or_zero();
        if unit.length_squared() > 0.5 && !candidates.iter().any(|c| c.dot(unit) > DEDUP_COS) {
            candidates.push(unit);
        }
    };
    for (sum_dir, _) in clusters.into_iter().take(12) {
        push_unique(sum_dir);
    }
    for cardinal in [
        -DVec3::Z,
        DVec3::Z,
        -DVec3::Y,
        DVec3::Y,
        -DVec3::X,
        DVec3::X,
    ] {
        push_unique(cardinal);
    }

    let mut best_q = base_rot;
    let mut best_cost = f64::INFINITY;
    for down_dir in candidates {
        let align = rotation_to_neg_z(down_dir);
        let candidate_rot = (align * base_rot).normalize();
        let mesh = part.mesh.transformed(Mat4::from_quat(candidate_rot));
        let bounds = mesh.bounds();
        let min_z = bounds.min[2];
        let cand_welded = WeldedMesh::new(&mesh);
        let faces = FaceAreas::new(&cand_welded, min_z, overhang_angle_deg);
        let floating = floating_shells(&cand_welded, min_z).len() as f64;
        let height = f64::from(bounds.size()[2]);

        // Heavy penalty for unstable poses with almost no flat bed contact or extreme slenderness.
        let adhesion_penalty = if faces.bed_contact < 1.0 {
            1.0e5
        } else {
            let footprint = faces.bed_contact.sqrt();
            let ratio = height / footprint;
            let limit = f64::from(MAX_SLENDERNESS);
            if ratio > limit {
                5.0e3 * (ratio - limit)
            } else {
                0.0
            }
        };

        // Break near-ties in favor of the authored orientation.
        let authored_bonus = if candidate_rot.angle_between(base_rot) < 0.002 {
            -2.0
        } else {
            0.0
        };
        let cost = floating * 1.0e6
            + adhesion_penalty
            + faces.floating_start * 24.0
            + faces.severe * 12.0
            + faces.overhang * 2.5
            - faces.bed_contact * 0.20
            + height * 0.4
            + authored_bonus;
        if cost < best_cost {
            best_cost = cost;
            best_q = candidate_rot;
        }
    }
    best_q
}

fn rotation_to_neg_z(normal: DVec3) -> Quat {
    let n = normal.normalize_or_zero();
    if n.length_squared() < 0.5 {
        return Quat::IDENTITY;
    }
    let dq = if n.dot(-DVec3::Z) > 0.999_999_9 {
        DQuat::IDENTITY
    } else if n.dot(DVec3::Z) > 0.999_999_9 {
        DQuat::from_rotation_x(std::f64::consts::PI)
    } else {
        DQuat::from_rotation_arc(n, -DVec3::Z)
    };
    Quat::from_xyzw(dq.x as f32, dq.y as f32, dq.z as f32, dq.w as f32).normalize()
}

/// Overhang severity of every triangle, in mesh order, for heatmaps: 0 when the face prints
/// without support, rising to 1 for a horizontal ceiling or a slanted face that starts in mid-air.
///
/// `mesh` must be in print orientation (Z-up) with its lowest point at `min_z`; faces resting on
/// the bed are safe. `threshold_deg` is the steepest printable overhang, measured from vertical.
/// A closed mesh may be wound either way.
pub fn compute_overhang_severity_per_triangle(
    mesh: &MeshData,
    min_z: f32,
    threshold_deg: f32,
) -> Vec<f32> {
    let range = (90.0 - threshold_deg).max(1.0);
    let analysis = analyze_mesh_overhangs(mesh, &Mat4::IDENTITY, min_z);
    analysis
        .effective_angles_deg
        .into_iter()
        .map(|angle| {
            if angle > threshold_deg + OVERHANG_ANGLE_TOLERANCE_DEG {
                ((angle - threshold_deg) / range).clamp(0.0, 1.0)
            } else {
                0.0
            }
        })
        .collect()
}

/// Angle from vertical of a downward-facing triangle in degrees; zero for every other triangle
/// and for faces resting on the bed.
fn overhang_angle(tri: &Triangle, min_z: f32) -> f32 {
    let down = tri.normal().map_or(0.0, |n| -n.z);
    if down <= 0.0 || rests_on_bed(tri, min_z) {
        0.0
    } else {
        down.min(1.0).asin().to_degrees()
    }
}

fn rests_on_bed(tri: &Triangle, min_z: f32) -> bool {
    tri.vertices()
        .iter()
        .all(|v| v.z <= min_z + BED_CONTACT_TOLERANCE_MM)
}

/// Whether a part with bounding-box `size_mm` fits on `bed_size_mm`, rotated 90° about Z if needed.
pub fn part_fits_bed(size_mm: [f32; 3], bed_size_mm: [f32; 3]) -> bool {
    fits(size_mm, bed_size_mm)
}

/// Whether a part fits the bed, turned by 90° about Z if needed.
fn fits(size: [f32; 3], bed: [f32; 3]) -> bool {
    let within = |x: f32, y: f32| x <= bed[0] && y <= bed[1];
    size[2] <= bed[2] && (within(size[0], size[1]) || within(size[1], size[0]))
}

fn world_mesh_at(part: &Part, pose: Pose) -> MeshData {
    part.mesh.transformed(pose.to_mat4())
}

fn analyze_part_at(
    part: &Part,
    pose: Pose,
    bed_z_override: Option<f32>,
    nozzle_mm: f32,
    overhang_angle_deg: f32,
    bed_size_mm: [f32; 3],
) -> PartPrintReport {
    let mesh = world_mesh_at(part, pose);
    let bounds = mesh.bounds();
    let size_mm = bounds.size();
    let min_z = bed_z_override.unwrap_or(bounds.min[2]);
    let watertight = part.stats.watertight;
    let mut warnings = Vec::new();
    if !watertight {
        warnings.push("the mesh is not watertight and may slice incorrectly".to_string());
    }

    let welded = WeldedMesh::new(&mesh);
    if welded.is_empty() {
        warnings.push("the part has no geometry".to_string());
        return PartPrintReport {
            name: part.name.clone(),
            watertight,
            size_mm,
            mass_g: part.stats.mass_g,
            overhang_area_mm2: 0.0,
            overhang_percent: 0.0,
            severe_overhang_percent: 0.0,
            bridge_area_mm2: 0.0,
            min_wall_estimate_mm: None,
            min_wall_point_mm: None,
            min_floor_estimate_mm: None,
            bed_contact_area_mm2: 0.0,
            floating_parts: false,
            warnings,
        };
    }

    let faces = FaceAreas::new(&welded, min_z, overhang_angle_deg);
    if faces.floating_start > NEGLIGIBLE_OVERHANG_MM2
        && let Some(lowest_z) = faces.lowest_floating_start_z
    {
        warnings.push(format!(
            "{:.0} mm² of slanted overhangs start in mid-air (lowest at {:.1} mm) with no \
             material beneath them: add support, extend to the bed, or reorient",
            faces.floating_start,
            lowest_z - min_z
        ));
    }
    if faces.overhang > NEGLIGIBLE_OVERHANG_MM2 {
        let severe = if faces.severe > NEGLIGIBLE_OVERHANG_MM2 {
            format!(
                ", {:.0} mm² of it beyond {SEVERE_OVERHANG_DEG:.0}°",
                faces.severe
            )
        } else {
            String::new()
        };
        warnings.push(format!(
            "{:.0} mm² of overhang beyond {overhang_angle_deg:.0}° from vertical{severe}: add \
             support, chamfer it or reorient the part",
            faces.overhang
        ));
    }

    let height = size_mm[2];
    let footprint = faces.bed_contact.sqrt() as f32;
    if faces.bed_contact < 1.0 {
        warnings.push("almost no flat area touches the bed: add a flat base or a raft".into());
    } else if height > MAX_SLENDERNESS * footprint {
        warnings.push(format!(
            "only {:.0} mm² of bed contact for a height of {height:.0} mm: use a brim or widen \
             the base",
            faces.bed_contact
        ));
    }

    let floating = floating_shells(&welded, min_z);
    if let Some(lowest) = floating.iter().copied().reduce(f32::min) {
        warnings.push(format!(
            "{} disconnected {} above the bed (lowest at {:.1} mm) with nothing underneath",
            floating.len(),
            if floating.len() == 1 {
                "shell floats"
            } else {
                "shells float"
            },
            lowest - min_z
        ));
    }

    let (thinnest_wall, thinnest_floor) = min_wall_and_floor_thickness(&welded);
    if let Some((wall, _)) = thinnest_wall
        && wall < 2.0 * nozzle_mm - WALL_TOLERANCE_MM
    {
        warnings.push(format!(
            "walls as thin as {wall:.2} mm: a {nozzle_mm:.2} mm nozzle needs at least {:.2} mm \
             for two perimeters",
            2.0 * nozzle_mm
        ));
    }

    if !fits(size_mm, bed_size_mm) {
        warnings.push(format!(
            "size {:.0} x {:.0} x {:.0} mm exceeds the {:.0} x {:.0} x {:.0} mm build volume",
            size_mm[0], size_mm[1], size_mm[2], bed_size_mm[0], bed_size_mm[1], bed_size_mm[2]
        ));
    }

    let percent = |area: f64| (100.0 * area / faces.total.max(1e-9)) as f32;
    PartPrintReport {
        name: part.name.clone(),
        watertight,
        size_mm,
        mass_g: part.stats.mass_g,
        overhang_area_mm2: faces.overhang,
        overhang_percent: percent(faces.overhang),
        severe_overhang_percent: percent(faces.severe),
        bridge_area_mm2: faces.bridge,
        min_wall_estimate_mm: thinnest_wall.map(|(wall, _)| wall),
        min_wall_point_mm: thinnest_wall.map(|(_, middle)| middle),
        min_floor_estimate_mm: thinnest_floor,
        bed_contact_area_mm2: faces.bed_contact,
        floating_parts: !floating.is_empty(),
        warnings,
    }
}

/// Surface areas (mm²) by printing role.
#[derive(Default)]
struct FaceAreas {
    total: f64,
    /// Overhangs that need support, which leaves out bridges.
    overhang: f64,
    severe: f64,
    /// Slanted downward faces whose lower boundary starts in mid-air with nothing beneath them.
    floating_start: f64,
    lowest_floating_start_z: Option<f32>,
    /// Flat ceilings short enough to print from one wall to the other.
    bridge: f64,
    bed_contact: f64,
}

impl FaceAreas {
    fn new(mesh: &WeldedMesh, min_z: f32, threshold_deg: f32) -> Self {
        let mut areas = Self::default();
        let solid = LazyCell::new(|| Solid::from_welded(mesh));
        let mesh_data = MeshData {
            positions: mesh.positions.iter().map(|v| [v.x, v.y, v.z]).collect(),
            indices: mesh.indices.clone(),
            normals: Vec::new(),
        };
        let analysis = analyze_mesh_overhangs(&mesh_data, &Mat4::IDENTITY, min_z);
        areas.floating_start = analysis.floating_start_area_mm2;
        areas.lowest_floating_start_z = analysis.lowest_floating_start_z_mm;

        for i in 0..mesh.indices.len() {
            let tri = mesh.triangle(i);
            let area = f64::from(tri.area());
            areas.total += area;
            let raw_angle = overhang_angle(&tri, min_z);
            let is_floating = analysis.floating_start_triangles[i];
            let angle = analysis.effective_angles_deg[i].max(0.0);
            if angle > threshold_deg + OVERHANG_ANGLE_TOLERANCE_DEG {
                let bridge = match &*solid {
                    Some(solid) if !is_floating && raw_angle > CEILING_DEG => {
                        area * bridged_share(solid, &tri)
                    }
                    _ => 0.0,
                };
                areas.bridge += bridge;
                areas.overhang += area - bridge;
                if angle > SEVERE_OVERHANG_DEG + OVERHANG_ANGLE_TOLERANCE_DEG {
                    areas.severe += area - bridge;
                }
            }
            if tri.normal().is_some_and(|n| n.z < -0.7) && rests_on_bed(&tri, min_z) {
                areas.bed_contact += area;
            }
        }
        areas
    }
}

/// Share of a flat ceiling triangle, from 0 to 1, that lies on a bridge.
fn bridged_share(solid: &Solid, ceiling: &Triangle) -> f64 {
    /// Area judged by a single point, so that a large triangle may be a bridge in part.
    const SAMPLE_MM2: f32 = 4.0;
    let Some(normal) = ceiling.normal() else {
        return 0.0;
    };
    let divisions = (ceiling.area() / SAMPLE_MM2).sqrt().ceil().clamp(1.0, 12.0) as usize;
    let bridged = subdivision_centers(ceiling, divisions)
        .filter(|&point| is_bridged(solid, point, normal))
        .count();
    bridged as f64 / (divisions * divisions) as f64
}

/// Whether the ceiling at `point` reaches opposing walls on two opposite sides, along any of 8
/// horizontal directions spaced every 22.5° (cardinal X/Y tested first for fast early-exit),
/// within the length of a bridge. `normal` points out of the ceiling, down into the open.
fn is_bridged(solid: &Solid, point: Vector, normal: Vector) -> bool {
    const TOLERANCE_MM: f32 = 0.01;
    // Cardinal X/Y first, then 45°/135° diagonals, then 22.5° intermediates.
    const ANGLES_DEG: [f32; 8] = [0.0, 90.0, 45.0, 135.0, 22.5, 67.5, 112.5, 157.5];
    ANGLES_DEG.into_iter().any(|deg| {
        let rad = deg.to_radians();
        let axis = Vector::new(rad.cos(), rad.sin(), 0.0);
        let along = (axis - normal * normal.dot(axis)).normalize_or_zero();
        if along.length_squared() < 0.25 {
            return false;
        }
        let reach = |direction| distance_to_wall(solid, point, normal, direction);
        let horiz = |n: Vector| Vector::new(n.x, n.y, 0.0).normalize_or_zero();
        reach(along)
            .zip(reach(-along))
            .is_some_and(|((ahead, n_ahead), (behind, n_behind))| {
                ahead + behind <= MAX_BRIDGE_MM + TOLERANCE_MM
                    && horiz(n_ahead).dot(horiz(n_behind)) < -0.5
            })
    })
}

/// Distance and outward wall normal along a ceiling to the wall that carries it. `None` when
/// there is no wall within the length of a bridge or when the ceiling ends before it.
fn distance_to_wall(
    solid: &Solid,
    point: Vector,
    normal: Vector,
    direction: Vector,
) -> Option<(f32, Vector)> {
    /// Distance from the ceiling of the rays that follow it, one in the open and one in the
    /// material.
    const OFFSET_MM: f32 = 0.1;

    let open = Ray::new(point + normal * OFFSET_MM, direction);
    let hit = solid
        .mesh
        .cast_local_ray_and_get_normal(&open, MAX_BRIDGE_MM, false)?;
    let facing = solid.mesh.triangle(hit.subshape).normal()?;
    // Another ceiling needs support itself, and a face turned away means that the ray started
    // inside the material.
    let is_wall = facing.dot(direction) < 0.0 && -facing.z <= CEILING_DEG.to_radians().sin();
    let inside = Ray::new(point - normal * OFFSET_MM, direction);
    let distance = hit.time_of_impact;
    let is_continuous = solid
        .mesh
        .cast_local_ray(&inside, (distance - OFFSET_MM).max(0.0), false)
        .is_none();
    (is_wall && is_continuous).then_some((distance, facing))
}

/// Lowest height of every shell that starts above the bed without touching a supported shell.
fn floating_shells(mesh: &WeldedMesh, min_z: f32) -> Vec<f32> {
    let shells: Vec<WeldedMesh> = mesh
        .shells()
        .iter()
        .map(|triangles| mesh.subset(triangles))
        // An inward-facing shell is the wall of an internal cavity, not a separate body.
        .filter(|shell| shell.volume_moments().volume >= 0.0)
        .collect();
    let lowest: Vec<f32> = shells.iter().map(|s| s.bounds().mins.z).collect();
    let mut supported: Vec<bool> = lowest
        .iter()
        .map(|&z| z <= min_z + FLOATING_HEIGHT_MM)
        .collect();
    if supported.iter().all(|&s| s) {
        return Vec::new();
    }

    let solids: Vec<Option<Solid>> = shells.iter().map(Solid::from_welded).collect();
    let mut frontier: Vec<usize> = (0..shells.len()).filter(|&i| supported[i]).collect();
    while let Some(i) = frontier.pop() {
        for j in 0..shells.len() {
            if supported[j] {
                continue;
            }
            if let (Some(a), Some(b)) = (&solids[i], &solids[j])
                && crate::geometry::bounds_gap(a, &RPose::IDENTITY, b, &RPose::IDENTITY) <= FUSED_MM
                && surface_distance(a, b, &RPose::IDENTITY) <= FUSED_MM
            {
                supported[j] = true;
                frontier.push(j);
            }
        }
    }
    lowest
        .into_iter()
        .zip(supported)
        .filter_map(|(z, supported)| (!supported).then_some(z))
        .collect()
}

/// Thinnest vertical/sloped perimeter wall (`|normal.z| <= 0.7`, with its midpoint) and thinnest
/// horizontal floor/roof (`|normal.z| > 0.7`), found by casting rays straight into the material.
fn min_wall_and_floor_thickness(mesh: &WeldedMesh) -> (Option<(f32, [f32; 3])>, Option<f32>) {
    /// Distance by which a ray starts below the surface, to skip the face it leaves from.
    const INSET_MM: f32 = 1.0e-3;
    /// Only faces turned at least this much towards each other bound a wall; the converging
    /// sides of an ordinary edge do not.
    const MAX_FACING: f32 = -0.7;
    /// Normal Z magnitude above which a face counts as a horizontal floor/roof rather than a wall.
    const HORIZONTAL_NORMAL_Z: f32 = 0.7;

    let Some(solid) = Solid::from_welded(mesh) else {
        return (None, None);
    };
    let count = mesh.indices.len();
    let total: f32 = (0..count).map(|i| mesh.triangle(i).area()).sum();
    let area_per_sample = (total / WALL_SAMPLES).max(1e-6);
    // Detailed meshes get one ray per this much area, shared by consecutive small triangles.
    // Larger ones always have their own.
    let area_per_triangle = if count > MAX_WALL_TRIANGLES {
        total / MAX_WALL_TRIANGLES as f32
    } else {
        0.0
    };

    let mut thinnest_wall: Option<(f32, [f32; 3])> = None;
    let mut thinnest_floor: Option<f32> = None;
    let mut unseen_area = 0.0;
    for (i, corners) in mesh.indices.iter().enumerate() {
        let tri = mesh.triangle(i);
        unseen_area += tri.area();
        if unseen_area < area_per_triangle {
            continue;
        }
        unseen_area = 0.0;
        let Some(normal) = tri.normal() else {
            continue;
        };
        let is_horizontal = normal.z.abs() > HORIZONTAL_NORMAL_Z;
        let divisions = (tri.area() / area_per_sample)
            .sqrt()
            .ceil()
            .clamp(1.0, 12.0) as usize;
        for point in subdivision_centers(&tri, divisions) {
            let ray = Ray::new(point - normal * INSET_MM, -normal);
            let Some(hit) = solid
                .mesh
                .cast_local_ray_and_get_normal(&ray, f32::MAX, false)
            else {
                continue;
            };
            let thickness = hit.time_of_impact + INSET_MM;
            let best = if is_horizontal {
                thinnest_floor
            } else {
                thinnest_wall.map(|(t, _)| t)
            };
            if best.is_some_and(|t| thickness >= t) {
                continue;
            }
            // The sides of an edge or tip come arbitrarily close where they meet.
            let is_adjacent = mesh.indices[hit.subshape as usize]
                .iter()
                .any(|v| corners.contains(v));
            let faces_back = solid
                .mesh
                .triangle(hit.subshape)
                .normal()
                .is_some_and(|n| n.dot(normal) < MAX_FACING);
            let middle = ray.point_at(0.5 * hit.time_of_impact);
            if !is_adjacent && faces_back && solid.contains(middle) {
                if is_horizontal {
                    thinnest_floor = Some(thickness);
                } else {
                    thinnest_wall = Some((thickness, middle.to_array()));
                }
            }
        }
    }
    (thinnest_wall, thinnest_floor)
}

/// Centroids of the `n * n` congruent triangles that subdivide `tri`.
fn subdivision_centers(tri: &Triangle, n: usize) -> impl Iterator<Item = Vector> {
    let (a, u, v) = (
        tri.a,
        (tri.b - tri.a) / n as f32,
        (tri.c - tri.a) / n as f32,
    );
    (0..n).flat_map(move |i| {
        (0..n - i).flat_map(move |j| {
            let center = |offset: f32| a + u * (i as f32 + offset) + v * (j as f32 + offset);
            let mirrored = (i + j + 1 < n).then(|| center(2.0 / 3.0));
            std::iter::once(center(1.0 / 3.0)).chain(mirrored)
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{
        assembly, box_mesh, grid_solid, hollow_box_mesh, joint, part, part_at, sphere_mesh,
    };
    use anvil_core::JointKind;

    const BED: [f32; 3] = [220.0, 220.0, 250.0];

    fn analyze(parts: Vec<Part>) -> PrintabilityReport {
        analyze_printability(&assembly(parts, vec![]), 0.4, 45.0, BED, 0.2)
    }

    fn single(mesh: MeshData) -> PartPrintReport {
        let mut report = analyze(vec![part("p", mesh)]);
        report.parts.remove(0)
    }

    fn has_warning(report: &PartPrintReport, text: &str) -> bool {
        report.warnings.iter().any(|w| w.contains(text))
    }

    /// 20 mm cube on the bed plus a 10 mm cube starting at `gap` above its top face.
    fn stacked_cubes(gap: f32) -> MeshData {
        merged([
            box_mesh([0.0; 3], [20.0; 3]),
            box_mesh([5.0, 5.0, 20.0 + gap], [15.0, 15.0, 30.0 + gap]),
        ])
    }

    /// 10 mm post with a 20 mm long ledge sticking out at mid height.
    fn ledge() -> MeshData {
        grid_solid(
            &[0.0, 10.0, 30.0],
            &[0.0, 10.0],
            &[0.0, 15.0, 20.0],
            |i, _, k| i == 0 || k == 1,
        )
    }

    #[test]
    fn plain_cube_is_clean() {
        let report = single(box_mesh([0.0; 3], [20.0; 3]));
        assert!(report.warnings.is_empty(), "{:?}", report.warnings);
        assert!(report.watertight && !report.floating_parts);
        assert!((report.bed_contact_area_mm2 - 400.0).abs() < 0.1);
        assert_eq!(report.overhang_area_mm2, 0.0);
        assert!((report.min_wall_estimate_mm.unwrap() - 20.0).abs() < 0.01);
    }

    #[test]
    fn floating_cube_is_flagged_and_touching_cube_is_not() {
        let floating = single(stacked_cubes(5.0));
        assert!(floating.floating_parts);
        assert!(has_warning(&floating, "disconnected"), "{floating:?}");
        assert!(!single(stacked_cubes(0.0)).floating_parts);
    }

    #[test]
    fn internal_cavity_is_not_a_floating_shell() {
        assert!(!single(hollow_box_mesh(10.0, 6.0)).floating_parts);
    }

    #[test]
    fn horizontal_ledge_is_a_severe_overhang() {
        let report = single(ledge());
        assert!((report.overhang_area_mm2 - 200.0).abs() < 0.1, "{report:?}");
        assert!(report.severe_overhang_percent > 0.0);
        assert_eq!(report.overhang_percent, report.severe_overhang_percent);
        assert!(has_warning(&report, "overhang"), "{report:?}");
    }

    #[test]
    fn severity_ranks_ledge_slope_and_wall() {
        let mesh = ledge();
        let severity = compute_overhang_severity_per_triangle(&mesh, 0.0, 45.0);
        assert_eq!(severity.len(), mesh.indices.len());
        assert_eq!(severity.iter().filter(|&&s| s == 1.0).count(), 2);
        assert_eq!(
            severity.iter().filter(|&&s| s == 0.0).count(),
            mesh.indices.len() - 2
        );

        // Downward faces 45°, 60° and 90° from vertical, far above the bed.
        let slope = |deg: f32| {
            let (s, c) = deg.to_radians().sin_cos();
            MeshData::new(
                vec![[0.0, 0.0, 9.0], [0.0, 1.0, 9.0], [s, 0.0, 9.0 + c]],
                vec![[0, 1, 2]],
            )
        };
        let of = |deg| compute_overhang_severity_per_triangle(&slope(deg), 0.0, 45.0)[0];
        assert_eq!(of(45.0), 0.0);
        assert!((of(60.0) - 1.0 / 3.0).abs() < 0.01);
        assert!((of(90.0) - 1.0).abs() < 0.01);
    }

    #[test]
    fn thin_wall_is_flagged() {
        // A 0.4 mm fin standing on a solid base.
        let fin = |thickness: f32| {
            grid_solid(
                &[0.0, 10.0, 10.0 + thickness, 20.0],
                &[0.0, 20.0],
                &[0.0, 5.0, 25.0],
                |i, _, k| k == 0 || i == 1,
            )
        };
        let thin = single(fin(0.4));
        assert!((thin.min_wall_estimate_mm.unwrap() - 0.4).abs() < 0.01);
        assert!(has_warning(&thin, "0.40 mm"), "{thin:?}");
        assert!(!has_warning(&single(fin(0.8)), "walls"));
    }

    #[test]
    fn tall_thin_column_warns_about_adhesion() {
        let report = single(box_mesh([0.0; 3], [5.0, 5.0, 80.0]));
        assert!(has_warning(&report, "bed contact"), "{report:?}");
    }

    #[test]
    fn open_mesh_is_not_watertight() {
        let mut mesh = box_mesh([0.0; 3], [10.0; 3]);
        mesh.indices.pop();
        let report = single(mesh);
        assert!(!report.watertight);
        assert!(has_warning(&report, "watertight"));
    }

    #[test]
    fn bed_fit_allows_turning_the_part() {
        let bed = [100.0, 200.0, 50.0];
        assert!(fits([180.0, 90.0, 40.0], bed));
        assert!(!fits([180.0, 110.0, 40.0], bed));
        assert!(!fits([10.0, 10.0, 60.0], bed));
        let report = analyze(vec![part("beam", box_mesh([0.0; 3], [300.0, 10.0, 10.0]))]);
        assert!(!report.fits_bed);
        assert!(report.warnings.iter().any(|w| w.contains("beam")));
    }

    #[test]
    fn payloads_are_excluded_and_clearances_reported() {
        let cube = |name: &str, x: f32| part_at(name, box_mesh([0.0; 3], [10.0; 3]), [x, 0.0, 0.0]);
        let mut payload = cube("payload", 50.0);
        payload.is_payload = true;
        let parts = vec![cube("a", 0.0), cube("b", 10.1), payload];
        let grams = parts[0].stats.mass_g + parts[1].stats.mass_g;

        let mut scene = assembly(parts, vec![]);
        let report = analyze_printability(&scene, 0.4, 45.0, BED, 0.2);
        assert_eq!(report.parts.len(), 2);
        assert_eq!(report.clearances.len(), 1);
        assert!((report.total_filament_g - grams).abs() < 1e-4);
        assert!(report.warnings.iter().any(|w| w.contains("fuse")));

        scene.joints = vec![joint("glue", JointKind::Fixed, "a", "b")];
        let report = analyze_printability(&scene, 0.4, 45.0, BED, 0.2);
        assert!(report.warnings.is_empty(), "{:?}", report.warnings);
    }

    /// Meshes side by side in one part.
    fn merged(meshes: impl IntoIterator<Item = MeshData>) -> MeshData {
        let mut merged = MeshData::default();
        for mesh in meshes {
            let offset = merged.positions.len() as u32;
            merged.positions.extend(mesh.positions);
            let shifted = mesh.indices.iter().map(|t| t.map(|i| i + offset));
            merged.indices.extend(shifted);
        }
        merged.recompute_normals();
        merged
    }

    #[test]
    fn sharp_edge_is_not_a_thin_wall() {
        // A 40 mm long, 20 mm high ramp that ends in a knife edge.
        let ramp = MeshData::new(
            vec![
                [0.0, 0.0, 0.0],
                [0.0, 30.0, 0.0],
                [40.0, 0.0, 0.0],
                [40.0, 30.0, 0.0],
                [40.0, 0.0, 20.0],
                [40.0, 30.0, 20.0],
            ],
            vec![
                [0, 1, 3],
                [0, 3, 2],
                [0, 4, 5],
                [0, 5, 1],
                [2, 3, 5],
                [2, 5, 4],
                [0, 2, 4],
                [1, 5, 3],
            ],
        );
        let report = single(ramp);
        assert!(report.watertight);
        assert!(!has_warning(&report, "walls"), "{report:?}");
    }

    #[test]
    fn overlapping_shells_do_not_form_a_wall_where_they_overlap() {
        // The upper cube is sunk 0.1 mm into the lower one.
        let report = single(stacked_cubes(-0.1));
        let wall = report.min_wall_estimate_mm.unwrap();
        assert!((wall - 10.0).abs() < 0.01, "{report:?}");
    }

    #[test]
    fn large_thin_plate_is_found_next_to_a_detailed_shape() {
        let ball = sphere_mesh(10.0, 280);
        let plate = box_mesh([20.0, 0.0, -10.0], [40.0, 20.0, -9.7]);
        let report = single(merged([ball.clone(), plate]));
        let floor = report.min_floor_estimate_mm.unwrap();
        assert!((floor - 0.3).abs() < 0.01, "{report:?}");
        // Flat horizontal sheets do not trigger the two-perimeter vertical wall warning.
        assert!(!has_warning(&report, "two perimeters"), "{report:?}");

        // A thin vertical fin next to a detailed sphere is still caught as a thin perimeter wall.
        let fin = box_mesh([20.0, 0.0, -10.0], [20.3, 20.0, 10.0]);
        let fin_report = single(merged([ball, fin]));
        let wall = fin_report.min_wall_estimate_mm.unwrap();
        assert!((wall - 0.3).abs() < 0.01, "{fin_report:?}");
        assert!(has_warning(&fin_report, "two perimeters"), "{fin_report:?}");
    }

    #[test]
    fn parts_welded_through_others_may_touch() {
        let cube = |name: &str, x: f32| part_at(name, box_mesh([0.0; 3], [10.0; 3]), [x, 0.0, 0.0]);
        let mut bridge = part_at("bridge", box_mesh([0.0; 3], [5.0; 3]), [0.0, 40.0, 0.0]);
        bridge.is_payload = true;
        let glue = |child: &str| joint(child, JointKind::Fixed, "bridge", child);
        let parts = vec![cube("a", 0.0), bridge, cube("b", 10.1)];
        let warnings = |joints| {
            let scene = assembly(parts.clone(), joints);
            analyze_printability(&scene, 0.4, 45.0, BED, 0.2).warnings
        };
        assert!(warnings(vec![glue("a")]).iter().any(|w| w.contains("fuse")));
        assert_eq!(warnings(vec![glue("a"), glue("b")]), Vec::<String>::new());
    }

    #[test]
    fn heatmap_agrees_with_the_report_for_inverted_meshes() {
        let mesh = ledge();
        let mut inverted = mesh.clone();
        for tri in &mut inverted.indices {
            tri.swap(1, 2);
        }
        let severity = compute_overhang_severity_per_triangle(&inverted, 0.0, 45.0);
        assert_eq!(
            severity,
            compute_overhang_severity_per_triangle(&mesh, 0.0, 45.0)
        );
        assert!((single(inverted).overhang_area_mm2 - 200.0).abs() < 0.1);
    }

    #[test]
    fn optimal_print_layout_lays_tilted_plate_flat_with_zero_overhang() {
        let mut plate = part_at("plate", box_mesh([0.0; 3], [80.0, 50.0, 4.0]), [0.0; 3]);
        plate.initial_pose = Pose::from_pos_euler_deg([0.0, 0.0, 10.0], [30.0, 0.0, 0.0]);
        let scene = assembly(vec![plate], vec![]);
        let before = analyze_printability(&scene, 0.4, 45.0, BED, 0.2);
        assert!(before.parts[0].overhang_area_mm2 > 1000.0);

        let poses = compute_optimal_print_layout(&scene, 45.0, 6.0);
        let after = analyze_printability_with_poses(&scene, Some(&poses), 0.4, 45.0, BED, 0.2);
        assert!(
            after.parts[0].overhang_area_mm2 < 1.0,
            "expected flat layout without overhang, got {:?}",
            after.parts[0]
        );
        assert!(after.parts[0].bed_contact_area_mm2 > 3900.0);
        assert!((after.parts[0].size_mm[2] - 4.0).abs() < 0.1);
    }

    #[test]
    fn optimal_print_layout_flattens_slightly_tilted_plate() {
        let mut plate = part_at("plate", box_mesh([0.0; 3], [80.0, 50.0, 4.0]), [0.0; 3]);
        plate.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [1.5, 0.0, 0.0]);
        let scene = assembly(vec![plate], vec![]);
        let poses = compute_optimal_print_layout_for_bed(&scene, 45.0, 6.0, Some([220.0, 220.0]));
        let after = analyze_printability_with_poses(&scene, Some(&poses), 0.4, 45.0, BED, 0.2);
        assert!(after.parts[0].overhang_area_mm2 < 0.5, "{:?}", after.parts[0]);
        assert!(after.parts[0].bed_contact_area_mm2 > 3900.0, "{:?}", after.parts[0]);
        assert!((after.parts[0].size_mm[2] - 4.0).abs() < 0.05);
    }

    #[test]
    fn optimal_print_layout_avoids_zero_contact_edge_pose() {
        // A 45°-tilted cube with an overhanging window: balancing on an edge has 0 mm² contact,
        // so auto-orient must choose a flat face with strong bed adhesion.
        let mut cube = part_at("cube", box_mesh([0.0; 3], [40.0; 3]), [0.0; 3]);
        cube.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [45.0, 0.0, 0.0]);
        let scene = assembly(vec![cube], vec![]);
        let poses = compute_optimal_print_layout_for_bed(&scene, 45.0, 6.0, Some([220.0, 220.0]));
        let after = analyze_printability_with_poses(&scene, Some(&poses), 0.4, 45.0, BED, 0.2);
        assert!(after.parts[0].bed_contact_area_mm2 > 1500.0, "{:?}", after.parts[0]);
        assert!(after.parts[0].overhang_area_mm2 < 0.5, "{:?}", after.parts[0]);
    }

    #[test]
    fn bed_aware_packer_fits_plates_and_rotates_long_parts() {
        // Two 105x150 mm plates fit side-by-side on a 220x220 bed with 6 mm spacing (216x150).
        let scene = assembly(
            vec![
                part_at("a", box_mesh([0.0; 3], [105.0, 150.0, 4.0]), [0.0; 3]),
                part_at("b", box_mesh([0.0; 3], [105.0, 150.0, 4.0]), [0.0; 3]),
            ],
            vec![],
        );
        let poses = compute_optimal_print_layout_for_bed(&scene, 45.0, 6.0, Some([220.0, 220.0]));
        let report = analyze_printability_with_poses(&scene, Some(&poses), 0.4, 45.0, BED, 0.2);
        assert!(report.fits_bed, "{report:?}");

        // A single 100x240 mm plate fits a 250x210 mm bed once rotated 90° about Z.
        let long_scene = assembly(
            vec![part_at("long", box_mesh([0.0; 3], [100.0, 240.0, 4.0]), [0.0; 3])],
            vec![],
        );
        let rect_bed = [250.0, 210.0, 200.0];
        let poses = compute_optimal_print_layout_for_bed(&long_scene, 45.0, 6.0, Some([250.0, 210.0]));
        let report = analyze_printability_with_poses(&long_scene, Some(&poses), 0.4, 45.0, rect_bed, 0.2);
        assert!(report.fits_bed, "{report:?}");

        // Without rotation (auto-orient off), an unrotated 100x240 plate reports !fits_bed WITH a warning.
        let unrotated = anvil_core::compute_print_layout_poses(&long_scene, false, 6.0);
        let bad = analyze_printability_with_poses(&long_scene, Some(&unrotated), 0.4, 45.0, rect_bed, 0.2);
        assert!(!bad.fits_bed);
        assert!(!bad.warnings.is_empty(), "expected warning when fits_bed is false");
    }

    /// Two 10 mm wide and 20 mm high blocks along Y with a 5 mm thick slab over the gap between
    /// them.
    fn portal(gap: f32) -> MeshData {
        grid_solid(
            &[0.0, 10.0, 10.0 + gap, 20.0 + gap],
            &[0.0, 40.0],
            &[0.0, 15.0, 20.0],
            |i, _, k| k == 1 || i != 1,
        )
    }

    #[test]
    fn short_span_between_two_walls_is_a_bridge() {
        for gap in [7.0, 14.0, 15.0] {
            let report = single(portal(gap));
            let area = f64::from(gap) * 40.0;
            assert!((report.bridge_area_mm2 - area).abs() < 0.1, "{report:?}");
            assert_eq!(report.overhang_area_mm2, 0.0, "{report:?}");
            assert_eq!(report.severe_overhang_percent, 0.0, "{report:?}");
            assert!(report.warnings.is_empty(), "{report:?}");
        }
        // The other way round, and turned by a quarter.
        let mut turned = part("p", portal(14.0));
        turned.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [0.0, 0.0, 90.0]);
        let report = analyze(vec![turned]).parts.remove(0);
        assert!((report.bridge_area_mm2 - 560.0).abs() < 0.1, "{report:?}");
    }

    #[test]
    fn long_span_and_one_sided_ceiling_are_overhangs() {
        let report = single(portal(16.0));
        assert_eq!(report.bridge_area_mm2, 0.0, "{report:?}");
        assert!((report.overhang_area_mm2 - 640.0).abs() < 0.1, "{report:?}");
        assert!(has_warning(&report, "overhang"), "{report:?}");
        assert_eq!(single(ledge()).bridge_area_mm2, 0.0);

        // A ledge that ends 2 mm before a separate post.
        let gapped = grid_solid(
            &[0.0, 10.0, 16.0, 18.0, 28.0],
            &[0.0, 10.0],
            &[0.0, 15.0, 20.0],
            |i, _, k| i == 0 || i == 3 || (i == 1 && k == 1),
        );
        let report = single(gapped);
        assert_eq!(report.bridge_area_mm2, 0.0, "{report:?}");
        assert!((report.overhang_area_mm2 - 60.0).abs() < 0.1, "{report:?}");
    }

    #[test]
    fn ceiling_is_a_bridge_only_where_it_is_short() {
        // A 40 x 40 mm room with a 10 mm wide and 20 mm long corridor leading into it.
        let room = grid_solid(
            &[0.0, 5.0, 20.0, 30.0, 45.0, 50.0],
            &[0.0, 5.0, 45.0, 65.0],
            &[0.0, 10.0, 15.0],
            |i, j, k| k == 1 || !((1..=3).contains(&i) && j == 1 || i == 2 && j == 2),
        );
        let report = single(room);
        assert!((report.bridge_area_mm2 - 200.0).abs() < 0.1, "{report:?}");
        assert!((report.overhang_area_mm2 - 1600.0).abs() < 0.1, "{report:?}");
    }

    /// 160 x 75 mm backplate, 3 mm thick, inside a 2 mm wide rim that rises another 5 mm, with two
    /// 7 mm wide and 1.5 mm deep channels along its underside.
    fn phone_case() -> MeshData {
        grid_solid(
            &[0.0, 2.0, 10.0, 150.0, 158.0, 160.0],
            &[0.0, 2.0, 20.0, 27.0, 48.0, 55.0, 73.0, 75.0],
            &[0.0, 1.5, 3.0, 8.0],
            |i, j, k| match k {
                0 => i != 2 || (j != 2 && j != 4),
                1 => true,
                _ => i == 0 || i == 4 || j == 0 || j == 6,
            },
        )
    }

    #[test]
    fn phone_case_with_underside_channels_is_laid_flat() {
        for authored in [[0.0; 3], [90.0, 0.0, 0.0], [0.0, 90.0, 0.0], [180.0, 0.0, 0.0]] {
            let mut case = part("case", phone_case());
            case.initial_pose = Pose::from_pos_euler_deg([0.0; 3], authored);
            let scene = assembly(vec![case], vec![]);
            let poses = compute_optimal_print_layout_for_bed(&scene, 45.0, 6.0, Some([220.0; 2]));
            let report = analyze_printability_with_poses(&scene, Some(&poses), 0.4, 45.0, BED, 0.2);
            let case = &report.parts[0];
            assert!((case.size_mm[2] - 8.0).abs() < 0.01, "{authored:?}: {case:?}");
            assert!((case.bed_contact_area_mm2 - 10_040.0).abs() < 1.0, "{case:?}");
            assert!((case.bridge_area_mm2 - 1960.0).abs() < 1.0, "{case:?}");
            assert!(case.overhang_area_mm2 < 0.1, "{case:?}");
            assert!(!has_warning(case, "overhang"), "{case:?}");
        }
    }

    #[test]
    fn thinnest_wall_is_located_in_world_space() {
        // A 0.4 mm fin at x = 10 on a base, in a part that is turned and moved.
        let mesh = grid_solid(
            &[0.0, 10.0, 10.4, 20.0],
            &[0.0, 20.0],
            &[0.0, 5.0, 25.0],
            |i, _, k| k == 0 || i == 1,
        );
        let mut fin = part("fin", mesh);
        fin.initial_pose = Pose::from_pos_euler_deg([100.0, 50.0, 3.0], [0.0, 0.0, 90.0]);
        let report = analyze(vec![fin]).parts.remove(0);
        assert!((report.min_wall_estimate_mm.unwrap() - 0.4).abs() < 0.01);
        let [x, y, z] = report.min_wall_point_mm.unwrap();
        assert!((80.0..=100.0).contains(&x), "{x}");
        assert!((y - 60.2).abs() < 0.01, "{y}");
        assert!((8.0..=28.0).contains(&z), "{z}");

        let mut open = part("open", MeshData::default());
        open.recompute_stats();
        assert_eq!(analyze(vec![open]).parts[0].min_wall_point_mm, None);
    }

    #[test]
    fn auto_orient_honors_explicit_print_up() {
        let mut bar = part("bar", box_mesh([0.0, 0.0, 0.0], [40.0, 10.0, 10.0]));
        bar.print_up = Some([1.0, 0.0, 0.0]);
        let scene = assembly(vec![bar], vec![]);
        let poses = compute_optimal_print_layout_for_bed(&scene, 45.0, 6.0, Some([220.0; 2]));
        let report = analyze_printability_with_poses(&scene, Some(&poses), 0.4, 45.0, BED, 0.2);
        let bar = &report.parts[0];
        // Standing the 40 mm axis along +Z yields height 40 mm and 10 x 10 mm footprint.
        assert!((bar.size_mm[2] - 40.0).abs() < 0.05, "{bar:?}");
        assert!((bar.bed_contact_area_mm2 - 100.0).abs() < 1.0, "{bar:?}");
    }

    #[test]
    fn rotated_short_span_is_detected_as_a_bridge() {
        let mut rotated = part("p", portal(12.0));
        rotated.initial_pose = Pose::from_pos_euler_deg([0.0; 3], [0.0, 0.0, 45.0]);
        let report = analyze(vec![rotated]).parts.remove(0);
        assert!(
            (report.bridge_area_mm2 - 480.0).abs() < 2.0,
            "expected 45°-rotated 12 mm span to be bridged, got {report:?}"
        );
        assert!(report.overhang_area_mm2 < 2.0, "{report:?}");
        assert!(!has_warning(&report, "overhang"), "{report:?}");
    }

    #[test]
    fn in_place_print_mode_flags_suspended_captive_part_and_tags_relations() {
        let base = part_at("base", box_mesh([0.0; 3], [30.0, 30.0, 4.0]), [0.0; 3]);
        let captive = part_at("captive", box_mesh([10.0, 10.0, 10.0], [20.0, 20.0, 16.0]), [0.0; 3]);
        let hinged = part_at("hinged", box_mesh([30.2, 0.0, 0.0], [40.2, 30.0, 4.0]), [0.0; 3]);
        let scene = assembly(
            vec![base, captive, hinged],
            vec![joint("h", JointKind::Revolute, "base", "hinged")],
        );

        // In Separate mode each part is dropped onto its own lowest Z.
        let sep = analyze_printability_with_mode(&scene, None, PrintMode::Separate, 0.4, 45.0, BED, 0.2);
        let sep_captive = sep.parts.iter().find(|p| p.name == "captive").unwrap();
        assert!(!sep_captive.floating_parts);
        assert!(sep_captive.bed_contact_area_mm2 > 99.0);

        // In InPlace mode all parts share the assembly's lowest Z (0 mm), so captive floats at 10 mm.
        let pip = analyze_printability_with_mode(&scene, None, PrintMode::InPlace, 0.4, 45.0, BED, 0.2);
        assert_eq!(pip.print_mode, PrintMode::InPlace);
        let pip_captive = pip.parts.iter().find(|p| p.name == "captive").unwrap();
        assert!(pip_captive.floating_parts, "{pip_captive:?}");
        assert_eq!(pip_captive.bed_contact_area_mm2, 0.0);

        // ClearancePair.relation classifies jointed vs unrelated pairs.
        let bh = pip
            .clearances
            .iter()
            .find(|c| c.part_a == "base" && c.part_b == "hinged")
            .unwrap();
        assert_eq!(bh.relation.as_deref(), Some("jointed"));
        let bc = pip
            .clearances
            .iter()
            .find(|c| c.part_a == "base" && c.part_b == "captive")
            .unwrap();
        assert_eq!(bc.relation.as_deref(), Some("unrelated"));

        // InPlace marks fits_bed false when the assembled layout exceeds the bed even though
        // individual parts fit.
        let wide = assembly(
            vec![
                part_at("left", box_mesh([0.0; 3], [60.0, 20.0, 4.0]), [0.0; 3]),
                part_at("right", box_mesh([180.0, 0.0, 0.0], [240.0, 20.0, 4.0]), [0.0; 3]),
            ],
            vec![],
        );
        let wide_pip =
            analyze_printability_with_mode(&wide, None, PrintMode::InPlace, 0.4, 45.0, BED, 0.2);
        assert!(!wide_pip.fits_bed);
        assert!(!wide_pip.layout_fits_bed);
        assert!(wide_pip.warnings.iter().any(|w| w.contains("print-in-place")));
    }

    #[test]
    fn flat_ceiling_between_opposing_sloped_walls_is_still_a_bridge() {
        // Two 45°-drafted opposing walls (normals (-0.707, 0, +0.707) and (+0.707, 0, +0.707))
        // framing a 10 mm flat ceiling at z = 10..12.
        let wall_l = anvil_core::MeshData::new(
            vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [10.0, 20.0, 0.0],
                [0.0, 20.0, 0.0],
                [0.0, 0.0, 10.0],
                [5.0, 0.0, 10.0],
                [5.0, 20.0, 10.0],
                [0.0, 20.0, 10.0],
            ],
            vec![
                [0, 2, 1], [0, 3, 2],
                [4, 5, 6], [4, 6, 7],
                [0, 1, 5], [0, 5, 4],
                [2, 3, 7], [2, 7, 6],
                [0, 4, 7], [0, 7, 3],
                [1, 2, 6], [1, 6, 5],
            ],
        );
        let wall_r = anvil_core::MeshData::new(
            vec![
                [12.0, 0.0, 0.0],
                [22.0, 0.0, 0.0],
                [22.0, 20.0, 0.0],
                [12.0, 20.0, 0.0],
                [17.0, 0.0, 10.0],
                [22.0, 0.0, 10.0],
                [22.0, 20.0, 10.0],
                [17.0, 20.0, 10.0],
            ],
            vec![
                [0, 2, 1], [0, 3, 2],
                [4, 5, 6], [4, 6, 7],
                [0, 1, 5], [0, 5, 4],
                [2, 3, 7], [2, 7, 6],
                [0, 4, 7], [0, 7, 3],
                [1, 2, 6], [1, 6, 5],
            ],
        );
        let cap = box_mesh([0.0, 0.0, 10.0], [22.0, 20.0, 14.0]);
        let report = single(merged([wall_l, wall_r, cap]));
        assert!(
            report.bridge_area_mm2 > 200.0,
            "expected ceiling between 45° sloped walls to bridge, got {report:?}"
        );
    }

    #[test]
    fn slanted_cantilever_starting_in_mid_air_is_severe_overhang() {
        // Base resting on bed + side wall + floating slanted wedge (67° underside at z=11..14)
        // cantilevered off the side wall with nothing underneath it.
        let base = box_mesh([0.0, 0.0, 0.0], [30.0, 30.0, 2.0]);
        let wall = box_mesh([0.0, 0.0, 2.0], [4.0, 30.0, 16.0]);
        let wedge = anvil_core::MeshData::new(
            vec![
                // x = 4 (attached to wall)
                [4.0, 14.0, 11.0],
                [4.0, 14.0, 16.0],
                [4.0, 8.0, 16.0],
                [4.0, 8.0, 13.55],
                // x = 10 (free hanging end)
                [10.0, 14.0, 11.0],
                [10.0, 14.0, 16.0],
                [10.0, 8.0, 16.0],
                [10.0, 8.0, 13.55],
            ],
            vec![
                [0, 1, 5], [0, 5, 4],
                [1, 2, 6], [1, 6, 5],
                [2, 3, 7], [2, 7, 6],
                [3, 0, 4], [3, 4, 7],
                [0, 2, 1], [0, 3, 2],
                [4, 5, 6], [4, 6, 7],
            ],
        );
        let mesh = merged([base, wall, wedge]);
        let report = single(mesh.clone());
        assert!(
            has_warning(&report, "start in mid-air"),
            "expected floating-start warning, got {report:?}"
        );
        assert!(report.severe_overhang_percent > 0.0, "{report:?}");
        let severity = compute_overhang_severity_per_triangle(&mesh, 0.0, 45.0);
        assert!(
            severity.iter().any(|&s| (s - 1.0).abs() < 1e-4),
            "floating slanted underside must reach full 1.0 severity"
        );
    }
}
