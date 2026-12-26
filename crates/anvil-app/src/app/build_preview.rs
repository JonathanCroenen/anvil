//! Choreographed step-by-step assembly preview in Assembly mode:
//! - Automatic smooth camera transitions to each step's `view`
//! - Smooth cubic ease-out slide-in + relative rotation (`Quat::slerp`) per part
//! - Multi-part relative `part_motion` (e.g. laying a housing flat while angling a hinge into place)

use super::{AnvilApp, WorkspaceMode};
use crate::viewcube::preset_yaw_pitch;
use anvil_core::{AssemblyStep, Part, Pose, StepCameraView, StepPartMotion};
use anvil_render::{OrbitCamera, ViewPreset};
use eframe::egui;
use glam::{EulerRot, Quat, Vec3};
use std::collections::BTreeMap;
use std::str::FromStr;

/// Opacity of parts that were installed in an earlier step.
const INSTALLED_OPACITY: f32 = 0.28;
/// Duration of one step's slide & rotation animation (seconds).
const SLIDE_ANIM_S: f32 = 0.65;
/// Pause after a step lands before auto-play advances to the next step (seconds).
const AUTOPLAY_DWELL_S: f32 = 1.35;

impl AnvilApp {
    /// Jumps to build step `step`, transitions the camera if the step specifies a `view`, and
    /// starts the step's slide + rotation choreography.
    pub(crate) fn select_build_step(&mut self, step: usize) {
        let steps = self.assembly.effective_build_steps();
        let last = steps.len().saturating_sub(1);
        self.build_step = step.min(last);
        self.assembly_anim_t = 0.0;
        self.assembly_dwell_s = 0.0;

        if self.mode == WorkspaceMode::Assembly
            && let Some(active) = steps.get(self.build_step)
            && let Some(view) = &active.view
        {
            self.apply_step_camera_view(view);
        }

        self.sync_build_preview();
    }

    pub(crate) fn apply_step_camera_view(&mut self, view: &StepCameraView) {
        match view {
            StepCameraView::Preset { name } => {
                if let Ok(preset) = ViewPreset::from_str(name) {
                    let (yaw, pitch) = preset_yaw_pitch(preset);
                    self.snap_camera_to(yaw, pitch, name);
                    self.fit_camera();
                }
            }
            StepCameraView::Angles { yaw_deg, pitch_deg } => {
                self.snap_camera_to(yaw_deg.to_radians(), pitch_deg.to_radians(), "Step View");
            }
            StepCameraView::LookAt { eye, target } => {
                let cam = OrbitCamera::from_eye_target(Vec3::from(*eye), Vec3::from(*target));
                self.camera_transition =
                    Some(crate::viewcube::CameraTransition::to_camera(&self.camera, &cam));
                self.active_view_label = "Step View".to_owned();
            }
        }
    }

    /// Replays the slide & rotation animation of the current step from the beginning.
    pub(crate) fn replay_build_step(&mut self) {
        self.assembly_anim_t = 0.0;
        self.assembly_dwell_s = 0.0;
        self.sync_build_preview();
    }

    /// Toggles automatic playback across all build steps.
    pub(crate) fn toggle_assembly_autoplay(&mut self) {
        let count = self.assembly.effective_build_steps().len();
        if count <= 1 {
            self.replay_build_step();
            return;
        }
        self.assembly_autoplay = !self.assembly_autoplay;
        if self.assembly_autoplay {
            if self.build_step + 1 >= count && self.assembly_anim_t >= 1.0 {
                self.build_step = 0;
            }
            self.select_build_step(self.build_step);
        }
    }

    /// Advances the active slide/rotation animation and auto-play timer when in Assembly mode.
    pub(super) fn step_assembly_animation(&mut self, ctx: &egui::Context, dt: f32) {
        if self.mode != WorkspaceMode::Assembly {
            self.assembly_autoplay = false;
            return;
        }
        let steps = self.assembly.effective_build_steps();
        if steps.is_empty() {
            self.assembly_autoplay = false;
            return;
        }
        if self.assembly_anim_t < 1.0 {
            self.assembly_anim_t = (self.assembly_anim_t + dt / SLIDE_ANIM_S).min(1.0);
            self.sync_build_preview();
            ctx.request_repaint();
        } else if self.assembly_autoplay {
            self.assembly_dwell_s += dt;
            if self.assembly_dwell_s >= AUTOPLAY_DWELL_S {
                if self.build_step + 1 < steps.len() {
                    self.select_build_step(self.build_step + 1);
                } else {
                    self.assembly_autoplay = false;
                }
            }
            ctx.request_repaint();
        }
    }

    /// Makes the viewport match the selected build step (with smooth slide + rotation choreography)
    /// while in Assembly mode. Clears step overrides cleanly in all other modes.
    pub(crate) fn sync_build_preview(&mut self) {
        self.assembly_guides.clear();
        let steps = if self.mode == WorkspaceMode::Assembly {
            self.assembly.effective_build_steps()
        } else {
            Vec::new()
        };
        if steps.is_empty() {
            if self.mode != WorkspaceMode::Stress {
                self.render_options.part_opacity_overrides = None;
            }
            if let Some(part) = self.preview_highlight.take()
                && self.render_options.highlight_part.as_ref() == Some(&part)
            {
                self.render_options.highlight_part = None;
            }
            return;
        }

        let step_idx = self.build_step.min(steps.len() - 1);
        self.build_step = step_idx;
        let step = &steps[step_idx];
        let mut opacities = self.step_opacities(&steps, step_idx);

        // Cubic ease-out 0 -> 1 over SLIDE_ANIM_S
        let t = self.assembly_anim_t.clamp(0.0, 1.0);
        let eased = 1.0 - (1.0 - t).powi(3);
        let default_slide_dist = step
            .slide_mm
            .unwrap_or_else(|| (self.assembly.bounds().diagonal() * 0.35).clamp(24.0, 85.0));

        let mut poses = BTreeMap::new();
        for part in &self.assembly.parts {
            let is_active = step.parts.contains(&part.name);
            let motion = step.part_motion.get(&part.name);

            if let Some(m) = motion {
                if let Some(op) = m.opacity {
                    opacities.insert(part.name.clone(), op.clamp(0.0, 1.0));
                }
                let (pose, guide) = choreographed_pose(part, m, eased);
                poses.insert(part.name.clone(), pose);
                if t < 0.99
                    && let Some(line) = guide
                {
                    self.assembly_guides.push(line);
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
                let (pose, guide) = choreographed_pose(part, &synthesized, eased);
                poses.insert(part.name.clone(), pose);
                if t < 0.99
                    && let Some(line) = guide
                {
                    self.assembly_guides.push(line);
                }
            } else {
                poses.insert(part.name.clone(), part.initial_pose);
            }
        }

        self.render_options.show_payloads = steps.iter().take(step_idx + 1).any(|s| {
            s.parts.iter().chain(s.part_motion.keys()).any(|name| {
                self.assembly
                    .part_by_name(name)
                    .is_some_and(|p| p.is_payload)
            })
        });
        for (name, &user_op) in &self.user_part_opacity {
            if let Some(op) = opacities.get_mut(name)
                && *op > 0.0
            {
                *op = user_op.clamp(0.05, 1.0);
            }
        }
        self.render_options.hidden_parts = self.user_hidden_parts.clone();
        self.render_options.part_opacity_overrides = Some(opacities);
        self.render_options.pose_overrides = Some(poses);

        let highlight = match step.parts.as_slice() {
            [only] => Some(only.clone()),
            _ => None,
        };
        if highlight != self.preview_highlight {
            self.render_options.highlight_part.clone_from(&highlight);
            self.preview_highlight = highlight;
        }
    }

    fn step_opacities(&self, steps: &[AssemblyStep], active: usize) -> BTreeMap<String, f32> {
        let mut opacities: BTreeMap<_, _> = self
            .assembly
            .parts
            .iter()
            .map(|part| (part.name.clone(), 0.0))
            .collect();
        for (index, step) in steps.iter().enumerate().take(active + 1) {
            let opacity = if index == active {
                1.0
            } else {
                INSTALLED_OPACITY
            };
            opacities.extend(step.parts.iter().map(|part| (part.clone(), opacity)));
        }
        opacities
    }
}

/// Interpolates a part smoothly in BOTH position and rotation around `pivot_mm` (or bounds center).
fn choreographed_pose(part: &Part, motion: &StepPartMotion, eased: f32) -> (Pose, Option<[Vec3; 2]>) {
    let from_off = Vec3::from(motion.from_offset_mm.unwrap_or([0.0; 3]));
    let to_off = Vec3::from(motion.to_offset_mm.unwrap_or([0.0; 3]));
    let cur_off = from_off.lerp(to_off, eased);

    let from_q = euler_deg_to_quat(motion.from_rot_deg.unwrap_or([0.0; 3]));
    let to_q = euler_deg_to_quat(motion.to_rot_deg.unwrap_or([0.0; 3]));
    let delta_q = from_q.slerp(to_q, eased).normalize();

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
    let guide = (cur_center.distance(end_center) > 1.0).then_some([cur_center, end_center]);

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
