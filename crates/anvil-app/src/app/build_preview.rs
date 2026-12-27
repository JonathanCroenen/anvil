//! Choreographed step-by-step assembly preview in Assembly mode:
//! - Automatic smooth camera transitions to each step's `view`
//! - Smooth cubic ease-out slide-in + relative rotation (`Quat::slerp`) per part
//! - Multi-part relative `part_motion` (e.g. laying a housing flat while angling a hinge into place)

use super::{AnvilApp, WorkspaceMode};
use crate::viewcube::preset_yaw_pitch;
use anvil_core::StepCameraView;
use anvil_render::{OrbitCamera, ViewPreset};
use eframe::egui;
use glam::Vec3;
use std::str::FromStr;

/// Duration of one step's slide & rotation animation (seconds).
const SLIDE_ANIM_S: f32 = 0.65;
/// Guides to where the parts go disappear at this point of the animation, when they are seated.
const SEATED_ANIM_T: f32 = 0.99;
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

        // Cubic ease-out 0 -> 1 over SLIDE_ANIM_S.
        let t = self.assembly_anim_t.clamp(0.0, 1.0);
        let eased = 1.0 - (1.0 - t).powi(3);
        let mut frame = self.assembly.build_step_frame(&steps, step_idx, eased);

        // Easing brings the parts close long before the animation ends, so its raw progress counts.
        if t < SEATED_ANIM_T {
            self.assembly_guides = frame
                .guides
                .iter()
                .map(|guide| guide.map(Vec3::from))
                .collect();
        }
        self.render_options.show_payloads = frame.show_payloads;
        for (name, &user_op) in &self.user_part_opacity {
            if let Some(op) = frame.opacities.get_mut(name)
                && *op > 0.0
            {
                *op = user_op.clamp(0.05, 1.0);
            }
        }
        self.render_options.hidden_parts = self.user_hidden_parts.clone();
        self.render_options.part_opacity_overrides = Some(frame.opacities);
        self.render_options.pose_overrides = Some(frame.poses);

        if frame.highlight_part != self.preview_highlight {
            self.render_options
                .highlight_part
                .clone_from(&frame.highlight_part);
            self.preview_highlight = frame.highlight_part;
        }
    }
}
