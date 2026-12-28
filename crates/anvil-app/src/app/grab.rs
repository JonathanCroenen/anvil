//! Dragging parts of the live simulation with the pointer, as if by a spring.

use super::AnvilApp;
use crate::overlay::ViewportTool;
use crate::placement::Placement;
use anvil_render::{OrbitCamera, PickHit, ViewportCallback, ViewportResponse, pointer_ray};
use anvil_sim::LiveSim;
use eframe::egui::{self, PointerButton};
use glam::Vec3;
use std::sync::Arc;

const MIN_STIFFNESS_N_PER_M: f32 = 140.0;
const MAX_STIFFNESS_N_PER_M: f32 = 20_000.0;
/// Scales spring stiffness with part mass (`k = m * 800`), limiting gravitational sag to ~12 mm
/// on heavy parts while keeping light parts at `MIN_STIFFNESS_N_PER_M`.
const STIFFNESS_PER_KG: f32 = 800.0;
/// Critically damped, so that a part follows the pointer without overshoot.
const DAMPING_RATIO: f32 = 1.0;

/// A part that the pointer holds.
#[derive(Debug, Clone, PartialEq)]
pub struct ActiveGrab {
    pub part: String,
    /// Where the part is held, in its own frame (mm).
    pub local_anchor: Vec3,
    /// Where that point is pulled to in the simulation (mm).
    pub target: Vec3,
    /// How far an exploded view draws the part from where the simulation has it (mm).
    view_offset: Vec3,
    /// Distance of the plane in which the pointer moves the part, along the view direction (mm).
    depth: f32,
    /// Grabbed part mass in kilograms, used to scale grab spring stiffness.
    mass_kg: f32,
}

impl ActiveGrab {
    /// Spring stiffness in N/m scaled to the grabbed part's mass.
    pub fn stiffness_n_per_m(&self) -> f32 {
        (self.mass_kg * STIFFNESS_PER_KG).clamp(MIN_STIFFNESS_N_PER_M, MAX_STIFFNESS_N_PER_M)
    }

    /// Pulls the part towards the target during the next step.
    pub fn pull(&self, sim: &mut LiveSim) {
        sim.apply_spring_drag(
            &self.part,
            self.local_anchor.to_array(),
            self.target.to_array(),
            self.stiffness_n_per_m(),
            DAMPING_RATIO,
        );
    }
}

fn view_depth(camera: &OrbitCamera, point: Vec3) -> f32 {
    (camera.eye_position() - point).dot(camera.basis().2)
}

impl AnvilApp {
    /// Lets a drag in the viewport move a part instead of the camera, which was at `still_camera`
    /// before the viewport was shown.
    pub(super) fn update_grab(
        &mut self,
        ui: &egui::Ui,
        view: &mut ViewportResponse,
        still_camera: OrbitCamera,
    ) {
        if !view.response.dragged_by(PointerButton::Primary) {
            self.active_grab = None;
            return;
        }
        // Dragging with Shift moves the view with any tool.
        let starts = self.active_tool == ViewportTool::Grab
            && view.response.drag_started_by(PointerButton::Primary)
            && !ui.input(|i| i.modifiers.shift);
        if starts && let Some(pressed) = ui.input(|i| i.pointer.press_origin()) {
            // The pointer has moved a bit before it counts as a drag.
            view.pointer_ray = Some(pointer_ray(&still_camera, view.response.rect, pressed));
            if let Some(hit) = view.pick(self.display_assembly(), &self.render_options) {
                self.grab(&hit, &still_camera);
                ui.ctx().request_repaint();
            }
        }
        let Some(grab) = &mut self.active_grab else {
            return;
        };

        if let Some(pointer) = view.response.interact_pointer_pos() {
            let (origin, dir) = pointer_ray(&still_camera, view.response.rect, pointer);
            let forward = -still_camera.basis().2;
            let to_plane = grab.depth - view_depth(&still_camera, origin);
            let target = origin + dir * (to_plane / dir.dot(forward));
            if target.is_finite() {
                grab.target = target - grab.view_offset;
            }
        }
        if self.camera != still_camera {
            // The viewport has already been painted from where the drag moved the camera.
            self.camera = still_camera;
            let scene = ViewportCallback::new(
                view.response.id,
                Arc::clone(self.display_assembly()),
                self.camera,
                self.render_options.clone(),
            );
            ui.painter().add(scene.into_shape(view.response.rect));
        }
    }

    /// Takes hold of the part at `hit`, unless it is fixed or anchored, and starts the live simulation.
    fn grab(&mut self, hit: &PickHit, camera: &OrbitCamera) {
        let name = &hit.part_name;
        if self.is_fixed_by_script(name) || self.explain_anchor(name) {
            return;
        }
        let drawn = Placement::drawn(self.display_assembly(), &self.render_options);
        let designed = drawn.designed_point(name, Vec3::from(hit.point_mm));
        if !self.ensure_poke_session() {
            let reason = self.live_error.as_deref().unwrap_or("no live simulation");
            self.set_status(format!("Cannot grab `{name}`: {reason}"), true);
            return;
        }
        let Some(sim) = &self.live_sim else {
            return;
        };
        // The simulation may have the part in another pose than the exploded view or keyframe in
        // which it was picked.
        let live = Placement::new(self.display_assembly(), Some(&sim.current_poses()), 0.0)
            .place_point(name, designed);
        let Some(local_anchor) = sim.world_to_local(name, live.to_array()) else {
            return;
        };
        let shown =
            Placement::drawn(self.display_assembly(), &self.render_options).place_point(name, designed);
        let mass_kg = self
            .display_assembly()
            .part_by_name(name)
            .map(|p| (p.stats.mass_g * 1e-3).max(0.001))
            .unwrap_or(0.05);
        self.active_poke = None;
        self.active_grab = Some(ActiveGrab {
            part: name.clone(),
            local_anchor: Vec3::from(local_anchor),
            target: live,
            view_offset: shown - live,
            depth: view_depth(camera, shown),
            mass_kg,
        });
        self.live_playing = true;
    }

    /// Where the held point of the grabbed part and its target are drawn.
    pub(super) fn grab_tether(&self) -> Option<[Vec3; 2]> {
        let grab = self.active_grab.as_ref()?;
        let sim = self.live_sim.as_ref()?;
        let held = sim.local_to_world(&grab.part, grab.local_anchor.to_array())?;
        Some([Vec3::from(held), grab.target].map(|p| p + grab.view_offset))
    }
}
