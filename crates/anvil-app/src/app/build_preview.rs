//! Animated step-by-step assembly preview in Assembly mode.

use super::{AnvilApp, WorkspaceMode};
use anvil_core::AssemblyStep;
use eframe::egui;
use glam::Vec3;
use std::collections::BTreeMap;

/// Opacity of parts that were installed in an earlier step.
const INSTALLED_OPACITY: f32 = 0.28;
/// Duration of one part's slide-in animation (seconds).
const SLIDE_ANIM_S: f32 = 0.55;
/// Pause after a step lands before auto-play advances to the next step (seconds).
const AUTOPLAY_DWELL_S: f32 = 1.25;

impl AnvilApp {
    /// Jumps to build step `step` and starts its slide-in animation.
    pub(crate) fn select_build_step(&mut self, step: usize) {
        let last = self
            .assembly
            .effective_build_steps()
            .len()
            .saturating_sub(1);
        self.build_step = step.min(last);
        self.assembly_anim_t = 0.0;
        self.assembly_dwell_s = 0.0;
        self.sync_build_preview();
    }

    /// Replays the slide-in animation of the current step from the beginning.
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
            self.assembly_anim_t = 0.0;
            self.assembly_dwell_s = 0.0;
            self.sync_build_preview();
        }
    }

    /// Advances the active slide-in animation and auto-play timer when in Assembly mode.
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

    /// Makes the viewport match the selected build step (with slide-in offset) while in Assembly
    /// mode. Clears step overrides cleanly in all other modes.
    pub(crate) fn sync_build_preview(&mut self) {
        self.assembly_guides.clear();
        let steps = if self.mode == WorkspaceMode::Assembly {
            self.assembly.effective_build_steps()
        } else {
            Vec::new()
        };
        if steps.is_empty() {
            self.render_options.part_opacity_overrides = None;
            if let Some(part) = self.preview_highlight.take()
                && self.render_options.highlight_part.as_ref() == Some(&part)
            {
                self.render_options.highlight_part = None;
            }
            return;
        }

        let step_idx = self.build_step.min(steps.len() - 1);
        self.build_step = step_idx;
        self.render_options.part_opacity_overrides = Some(self.step_opacities(&steps, step_idx));

        // Compute slide-in pose offsets for the active step's parts!
        let eased = 1.0 - (1.0 - self.assembly_anim_t.clamp(0.0, 1.0)).powi(3);
        let remaining = 1.0 - eased;
        let slide_dist = (self.assembly.bounds().diagonal() * 0.35).clamp(24.0, 85.0);

        let mut poses = BTreeMap::new();
        for part in &self.assembly.parts {
            poses.insert(part.name.clone(), part.initial_pose);
        }

        if remaining > 1e-3
            && let Some(step) = steps.get(step_idx)
        {
            for name in &step.parts {
                let Some(part) = self.assembly.part_by_name(name) else {
                    continue;
                };
                let dir = step
                    .slide_dir
                    .or(part.explode_dir)
                    .map(Vec3::from)
                    .and_then(|v| v.try_normalize())
                    .unwrap_or(Vec3::Z);
                let offset = dir * (slide_dist * remaining);
                let mut pose = part.initial_pose;
                pose.position = [
                    pose.position[0] + offset.x,
                    pose.position[1] + offset.y,
                    pose.position[2] + offset.z,
                ];
                poses.insert(name.clone(), pose);

                let center = Vec3::from(part.stats.bounds_mm.center());
                self.assembly_guides.push([center + offset, center]);
            }
        }
        self.render_options.pose_overrides = Some(poses);

        let highlight = match steps.get(step_idx).map(|step| &step.parts[..]) {
            Some([only]) => Some(only.clone()),
            _ => None,
        };
        if highlight != self.preview_highlight {
            self.render_options.highlight_part.clone_from(&highlight);
            self.preview_highlight = highlight;
        }
    }

    /// Opacity of every part in the selected step. Parts are invisible until a step installs them,
    /// and payloads stay hidden unless a step explicitly names them.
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
