//! Shared step-by-step assembly choreography used by both the interactive GUI preview and
//! headless build-guide rendering.

use crate::{Assembly, AssemblyStep, Part, Pose, StepPartMotion};
use glam::{EulerRot, Quat, Vec3};
use std::collections::BTreeMap;

/// Default opacity of parts installed in earlier build steps.
pub const INSTALLED_STEP_OPACITY: f32 = 0.28;

/// Evaluated scene state for one assembly step at a normalized progress in `0.0..=1.0`.
#[derive(Debug, Clone)]
pub struct BuildStepFrame {
    pub poses: BTreeMap<String, Pose>,
    pub opacities: BTreeMap<String, f32>,
    /// World-space `[current_center_mm, seated_center_mm]` guide segments for moving parts.
    pub guides: Vec<[[f32; 3]; 2]>,
    pub show_payloads: bool,
    pub highlight_part: Option<String>,
}

impl Assembly {
    /// Evaluates per-part poses, opacities, insertion guides, payload visibility, and highlight
    /// for `steps[step_idx]` at `progress` (`0.0` = approach start, `1.0` = seated end).
    pub fn build_step_frame(
        &self,
        steps: &[AssemblyStep],
        step_idx: usize,
        progress: f32,
    ) -> BuildStepFrame {
        if steps.is_empty() {
            return BuildStepFrame {
                poses: BTreeMap::new(),
                opacities: BTreeMap::new(),
                guides: Vec::new(),
                show_payloads: false,
                highlight_part: None,
            };
        }

        let step_idx = step_idx.min(steps.len() - 1);
        let step = &steps[step_idx];
        let t = if progress.is_finite() {
            progress.clamp(0.0, 1.0)
        } else {
            1.0
        };

        let mut opacities: BTreeMap<String, f32> = self
            .parts
            .iter()
            .map(|part| (part.name.clone(), 0.0))
            .collect();
        for (index, s) in steps.iter().enumerate().take(step_idx + 1) {
            let opacity = if index == step_idx {
                1.0
            } else {
                INSTALLED_STEP_OPACITY
            };
            opacities.extend(s.parts.iter().map(|part| (part.clone(), opacity)));
        }

        let default_slide_dist = step
            .slide_mm
            .unwrap_or_else(|| (self.bounds().diagonal() * 0.35).clamp(24.0, 85.0));

        let mut poses = BTreeMap::new();
        let mut guides = Vec::new();
        for part in &self.parts {
            let is_active = step.parts.contains(&part.name);
            if let Some(motion) = step.part_motion.get(&part.name) {
                if let Some(op) = motion.opacity.filter(|v| v.is_finite()) {
                    opacities.insert(part.name.clone(), op.clamp(0.0, 1.0));
                }
                let (pose, guide) = choreographed_pose(part, motion, t);
                poses.insert(part.name.clone(), pose);
                if t < 0.99
                    && let Some(line) = guide
                {
                    guides.push(line);
                }
            } else if is_active {
                let dir = step
                    .slide_dir
                    .or(part.explode_dir)
                    .map(Vec3::from)
                    .and_then(|v| v.try_normalize())
                    .unwrap_or(Vec3::Z);
                let synthesized = StepPartMotion {
                    from_offset_mm: Some((dir * default_slide_dist).to_array()),
                    to_offset_mm: Some([0.0; 3]),
                    from_rot_deg: step.rot_start_deg,
                    to_rot_deg: Some([0.0; 3]),
                    pivot_mm: None,
                    opacity: None,
                };
                let (pose, guide) = choreographed_pose(part, &synthesized, t);
                poses.insert(part.name.clone(), pose);
                if t < 0.99
                    && let Some(line) = guide
                {
                    guides.push(line);
                }
            } else {
                poses.insert(part.name.clone(), part.initial_pose);
            }
        }

        let show_payloads = steps.iter().take(step_idx + 1).any(|s| {
            s.parts
                .iter()
                .chain(s.part_motion.keys())
                .any(|name| self.part_by_name(name).is_some_and(|p| p.is_payload))
        });
        let highlight_part = match step.parts.as_slice() {
            [only] if self.part_by_name(only).is_some() => Some(only.clone()),
            _ => None,
        };

        BuildStepFrame {
            poses,
            opacities,
            guides,
            show_payloads,
            highlight_part,
        }
    }
}

/// Interpolates a part smoothly in both position and rotation around `pivot_mm` (or bounds center).
pub fn choreographed_pose(
    part: &Part,
    motion: &StepPartMotion,
    t: f32,
) -> (Pose, Option<[[f32; 3]; 2]>) {
    let from_off = Vec3::from(motion.from_offset_mm.unwrap_or([0.0; 3]));
    let to_off = Vec3::from(motion.to_offset_mm.unwrap_or([0.0; 3]));
    let cur_off = from_off.lerp(to_off, t);

    let from_q = euler_deg_to_quat(motion.from_rot_deg.unwrap_or([0.0; 3]));
    let to_q = euler_deg_to_quat(motion.to_rot_deg.unwrap_or([0.0; 3]));
    let delta_q = from_q.slerp(to_q, t).normalize();

    let base_pos = Vec3::from(part.initial_pose.position);
    let base_q = {
        let q = Quat::from_array(part.initial_pose.rotation);
        if q.is_finite() && q.length() > 1e-6 {
            q.normalize()
        } else {
            Quat::IDENTITY
        }
    };
    let pivot = Vec3::from(motion.pivot_mm.unwrap_or(part.stats.bounds_mm.center()));

    // Rotate the part around `pivot` by `delta_q`, then translate by `cur_off`.
    let rotated_pos = pivot + delta_q * (base_pos - pivot) + cur_off;
    let final_q = (delta_q * base_q).normalize();

    let center = Vec3::from(part.stats.bounds_mm.center());
    let cur_center = pivot + delta_q * (center - pivot) + cur_off;
    let end_center = pivot + to_q * (center - pivot) + to_off;
    let guide = (cur_center.distance(end_center) > 1.0)
        .then_some([cur_center.to_array(), end_center.to_array()]);

    (
        Pose {
            position: rotated_pos.to_array(),
            rotation: final_q.to_array(),
        },
        guide,
    )
}

fn euler_deg_to_quat(deg: [f32; 3]) -> Quat {
    Quat::from_euler(
        EulerRot::XYZEx,
        deg[0].to_radians(),
        deg[1].to_radians(),
        deg[2].to_radians(),
    )
}
