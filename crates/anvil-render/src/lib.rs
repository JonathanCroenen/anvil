//! Shared `wgpu` CAD renderer for Anvil.
//!
//! The same scene pipeline drives two front ends:
//! - [`OffscreenRenderer`] renders an assembly to PNG bytes without a window.
//! - [`ViewportCallback`] / [`show_viewport`] embed the live 3D view in an `egui` panel.
//!
//! All coordinates are millimeters in a Z-up right-handed frame.

pub mod camera;
mod frame;
mod geometry;
pub mod offscreen;
mod overlay;
pub mod pick;
pub mod pipeline;
pub mod viewport;

pub use eframe::egui_wgpu::wgpu;

pub use camera::{
    OrbitCamera, ParseViewPresetError, RenderOptions, SceneStage, SectionPlane, ViewPreset,
};
pub use frame::{part_transforms, visible_bounds};
pub use offscreen::OffscreenRenderer;
pub use pick::{PickHit, pick_surface, pick_visible_surface};
pub use viewport::{
    ViewportCallback, ViewportRenderer, ViewportResponse, pointer_ray, show_viewport,
};
