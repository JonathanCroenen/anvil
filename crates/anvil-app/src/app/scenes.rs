//! Curated Physics scenes and parts that the user anchors in space while the simulation runs.

use super::{AnvilApp, LiveSession, PoseSource, WorkspaceMode};
use anvil_core::{Assembly, PhysicsSceneDef, SimTestDef};
use anyhow::Result;
use std::sync::Arc;

impl AnvilApp {
    /// The selected scene as the geometry on screen declares it, since its view and anchored parts
    /// may follow the staged pose. `None` if the script declares no scenes.
    pub(crate) fn physics_scene(&self) -> Option<&PhysicsSceneDef> {
        let scene = self.assembly.physics_scenes.get(self.selected_scene_idx)?;
        let staged = self
            .staged_assembly
            .as_ref()
            .and_then(|(_, staged)| staged.scene_by_name(&scene.name));
        Some(staged.unwrap_or(scene))
    }

    /// What the script declares for live physics: the selected scene, or the selected test if there
    /// are no scenes.
    pub(super) fn declared_live_scenario(&self) -> Option<SimTestDef> {
        match self.physics_scene() {
            Some(scene) => Some(scene.to_sim_test()),
            None => self.declared_sim_test().cloned(),
        }
    }

    /// Stages the design with the `params` of the live scenario and returns the geometry to
    /// simulate.
    pub(super) fn stage_for_live_scenario(&mut self) -> Result<Arc<Assembly>> {
        let Some(scene) = self.assembly.physics_scenes.get(self.selected_scene_idx) else {
            return self.stage_for_selected_test();
        };
        let (name, params) = (scene.name.clone(), scene.params.clone());
        let assembly = self.stage_for_case_params(&params)?;
        if assembly.scene_by_name(&name).is_none() {
            self.set_staged_assembly(None);
            anyhow::bail!("the script does not declare scene `{name}` with the params of that scene");
        }
        Ok(assembly)
    }

    /// Stages the selected scene, if there is one, and engages the motors as it declares. Leaves an
    /// error in the script to [`Self::start_live_sim`], which stages the same geometry.
    pub(super) fn adopt_physics_scene(&mut self) {
        let _ = self.stage_for_live_scenario();
        if let Some(motors) = self.physics_scene().map(|scene| scene.motors)
            && self.live_motors_enabled != motors
        {
            self.live_motors_enabled = motors;
            self.live_sim = None;
        }
    }

    /// Starts scene `idx` from the beginning, exactly as the script declares it.
    pub(crate) fn select_physics_scene(&mut self, idx: usize) {
        if idx >= self.assembly.physics_scenes.len() {
            return;
        }
        self.selected_scene_idx = idx;
        self.clear_solver_overrides();
        self.discard_sim_result();
        self.live_sim = None;
        self.live_playing = false;
        self.live_error = None;
        self.release_parts();
        if self.mode != WorkspaceMode::Physics {
            return;
        }
        self.pose_source = PoseSource::Design;
        self.render_options.pose_overrides = None;
        self.adopt_physics_scene();
        self.live_playing = self.start_live_sim(self.live_session_for_motors());
        self.sync_physics_stage();
        if let Some(err) = &self.live_error {
            self.set_status(format!("Cannot start the scene: {err}"), true);
        }
        if let Some(view) = self.physics_scene().and_then(|scene| scene.view.clone()) {
            self.apply_step_camera_view(&view);
        }
    }

    pub(super) fn live_session_for_motors(&self) -> LiveSession {
        if self.live_motors_enabled {
            LiveSession::Test
        } else {
            LiveSession::Poke
        }
    }

    /// Whether the script or the live scenario holds this part in place for good.
    pub(crate) fn is_fixed_by_script(&self, part_name: &str) -> bool {
        let part = self.display_assembly().part_by_name(part_name);
        part.is_none_or(|p| p.fixed)
            || self
                .current_sim_test()
                .fixed_parts
                .iter()
                .any(|name| name == part_name)
    }

    pub(crate) fn is_anchored(&self, part_name: &str) -> bool {
        self.live_sim
            .as_ref()
            .is_some_and(|sim| sim.is_user_pinned(part_name))
    }

    pub(crate) fn anchored_part_count(&self) -> usize {
        self.live_sim
            .as_ref()
            .map_or(0, |sim| sim.user_pinned_parts().len())
    }

    /// Tells the user how to release `part_name` if it is anchored, and returns whether it is.
    pub(super) fn explain_anchor(&mut self, part_name: &str) -> bool {
        let anchored = self.is_anchored(part_name);
        if anchored {
            self.set_status(
                format!("`{part_name}` is anchored in space — right-click to release"),
                false,
            );
        }
        anchored
    }

    /// Anchors a part where it is in the live simulation, or releases it.
    pub(crate) fn toggle_live_pin(&mut self, part_name: &str) {
        // Interrupting scripted pushes restarts the simulation, which releases every anchor.
        let pin = !self.is_anchored(part_name);
        let verb = if pin { "anchor" } else { "release" };
        if !self.ensure_poke_session() {
            let reason = self.live_error.as_deref().unwrap_or("no live simulation");
            self.set_status(format!("Cannot {verb} `{part_name}`: {reason}"), true);
            return;
        }
        self.release_parts();
        let done = self
            .live_sim
            .as_mut()
            .is_some_and(|sim| sim.set_pinned(part_name, pin));
        self.live_playing = true;
        if !done {
            self.set_status(format!("Cannot {verb} `{part_name}`"), true);
        } else if pin {
            self.set_status(format!("Anchored `{part_name}` in space"), false);
        } else {
            self.set_status(format!("Released `{part_name}`"), false);
        }
    }

    pub(crate) fn unpin_all_live_parts(&mut self) {
        if let Some(sim) = &mut self.live_sim {
            sim.unpin_all();
            self.set_status("Released all anchored parts", false);
        }
    }
}
