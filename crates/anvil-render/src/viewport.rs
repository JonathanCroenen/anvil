//! Live 3D view inside `egui`, on top of `egui_wgpu` paint callbacks.
//!
//! Install the renderer once when the app starts, then show the view in any panel:
//!
//! ```no_run
//! # use anvil_render::{OrbitCamera, RenderOptions, ViewportRenderer, show_viewport};
//! # use std::sync::Arc;
//! # fn create(cc: &eframe::CreationContext<'_>) {
//! ViewportRenderer::install(cc.wgpu_render_state.as_ref().expect("eframe runs on wgpu"));
//! # }
//! # fn ui(ui: &mut eframe::egui::Ui, assembly: &Arc<anvil_core::Assembly>, camera: &mut OrbitCamera, opts: &RenderOptions) {
//! let view = show_viewport(ui, assembly, camera, opts);
//! if view.response.clicked()
//!     && let Some(hit) = view.pick(assembly, opts)
//! {
//!     println!("{} at {:?}", hit.part_name, hit.point_mm);
//! }
//! # }
//! ```
//!
//! The scene is drawn to its own multisampled, depth-tested texture and then copied into egui's
//! render pass, so the app needs no depth buffer or multisampling in its `NativeOptions`.

use crate::camera::{OrbitCamera, RenderOptions};
use crate::frame::{FrameData, FrameInput};
use crate::pick::{PickHit, pick_visible_on_line, pick_visible_surface};
use crate::pipeline::{
    CadPipeline, FrameBuffers, MSAA_SAMPLES, RenderTargets, SceneMeshes, supported_samples,
};
use crate::wgpu;
use anvil_core::Assembly;
use eframe::egui;
use eframe::egui_wgpu::{
    Callback, CallbackResources, CallbackTrait, RenderState, RendererOptions, ScreenDescriptor,
};
use glam::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// A view that was not shown during this many updates of any view is dropped, with its meshes and
/// textures. Views in different windows take turns, so the last few updates are not enough to tell.
const VIEW_LIFETIME_UPDATES: u64 = 256;

/// GPU state of all viewports, kept in [`CallbackResources`].
pub struct ViewportRenderer {
    pipeline: CadPipeline,
    blit: wgpu::RenderPipeline,
    blit_layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    views: HashMap<egui::Id, View>,
    /// Number of updates of any view so far.
    updates: u64,
}

struct View {
    /// Value of [`ViewportRenderer::updates`] when the view was last shown.
    last_shown: u64,
    /// Keeps the assembly alive, so a different one can never have the same address.
    assembly: Arc<Assembly>,
    /// `None` when the assembly could not be uploaded.
    meshes: Option<SceneMeshes>,
    target: Option<ViewTarget>,
}

struct ViewTarget {
    targets: RenderTargets,
    blit_group: wgpu::BindGroup,
    /// What `targets` currently shows. `None` when it has to be drawn again in any case.
    rendered: Option<FrameData>,
}

impl ViewportRenderer {
    /// Registers the renderer with egui. Call once, before the first [`ViewportCallback`] is
    /// painted. Suits apps that keep eframe's default of no depth buffer and no multisampling;
    /// see [`Self::install_with`] for others.
    pub fn install(render_state: &RenderState) {
        Self::install_with(render_state, RendererOptions::default());
    }

    /// Like [`Self::install`], for an egui renderer created with `egui_options`.
    pub fn install_with(render_state: &RenderState, egui_options: RendererOptions) {
        let renderer = Self::with_samples(
            &render_state.device,
            render_state.target_format,
            egui_options,
            supported_samples(&render_state.adapter),
        );
        render_state
            .renderer
            .write()
            .callback_resources
            .insert(renderer);
    }

    /// Creates the renderer for an egui pass that draws to `target_format`, on a device that
    /// supports [`MSAA_SAMPLES`]. [`Self::install_with`] also works on devices that do not.
    pub fn new(
        device: &wgpu::Device,
        target_format: wgpu::TextureFormat,
        egui_options: RendererOptions,
    ) -> Self {
        Self::with_samples(device, target_format, egui_options, MSAA_SAMPLES)
    }

    fn with_samples(
        device: &wgpu::Device,
        target_format: wgpu::TextureFormat,
        egui_options: RendererOptions,
        sample_count: u32,
    ) -> Self {
        let module = device.create_shader_module(wgpu::include_wgsl!("blit.wgsl"));
        let blit = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("anvil viewport blit"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs_main"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: egui_options.depth_stencil_format.map(|format| {
                wgpu::DepthStencilState {
                    format,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(wgpu::CompareFunction::Always),
                    stencil: Default::default(),
                    bias: Default::default(),
                }
            }),
            multisample: wgpu::MultisampleState {
                count: egui_options.msaa_samples.max(1),
                ..Default::default()
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some(blit_entry_point(target_format)),
                compilation_options: Default::default(),
                targets: &[Some(target_format.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        Self {
            pipeline: CadPipeline::new(device, sample_count),
            blit_layout: blit.get_bind_group_layout(0),
            blit,
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("anvil viewport blit"),
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                ..Default::default()
            }),
            views: HashMap::new(),
            updates: 0,
        }
    }

    /// Brings the texture of one view up to date. Does nothing while the image stays the same.
    fn prepare(
        &mut self,
        device: &wgpu::Device,
        encoder: &mut wgpu::CommandEncoder,
        callback: &ViewportCallback,
        size: [u32; 2],
        scale: f32,
    ) {
        self.updates += 1;
        let now = self.updates;
        if let Some(view) = self.views.get_mut(&callback.id) {
            view.last_shown = now;
        }
        self.views
            .retain(|_, view| now - view.last_shown < VIEW_LIFETIME_UPDATES);

        let limit = device.limits().max_texture_dimension_2d;
        let size = size.map(|v| v.min(limit));
        if size.contains(&0) {
            return;
        }

        let stale = self
            .views
            .get(&callback.id)
            .is_none_or(|view| !Arc::ptr_eq(&view.assembly, &callback.assembly));
        if stale {
            let meshes = SceneMeshes::upload(device, &callback.assembly)
                .inspect_err(|error| tracing::error!("cannot show assembly: {error:#}"))
                .ok();
            // The texture survives a new assembly; only its content is out of date.
            let target = self.views.remove(&callback.id).and_then(|view| view.target);
            self.views.insert(
                callback.id,
                View {
                    last_shown: now,
                    assembly: callback.assembly.clone(),
                    meshes,
                    target: target.map(|target| ViewTarget {
                        rendered: None,
                        ..target
                    }),
                },
            );
        }
        let Some(view) = self.views.get_mut(&callback.id) else {
            return;
        };
        let Some(meshes) = &mut view.meshes else {
            view.target = None;
            return;
        };

        if view.target.as_ref().is_none_or(|t| t.targets.size != size) {
            let targets = RenderTargets::new(
                device,
                &self.pipeline,
                size,
                wgpu::TextureUsages::TEXTURE_BINDING,
            );
            let blit_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("anvil viewport blit"),
                layout: &self.blit_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&targets.color_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(&self.sampler),
                    },
                ],
            });
            view.target = Some(ViewTarget {
                targets,
                blit_group,
                rendered: None,
            });
        }
        let Some(target) = &mut view.target else {
            return;
        };

        match meshes.update_overhangs(device, &callback.assembly, &callback.options) {
            Ok(false) => {}
            Ok(true) => target.rendered = None,
            Err(error) => {
                tracing::error!("cannot update overhangs: {error:#}");
                target.rendered = None;
                return;
            }
        }
        match meshes.update_stress(device, &callback.assembly, &callback.options) {
            Ok(false) => {}
            Ok(true) => target.rendered = None,
            Err(error) => {
                tracing::error!("cannot show stress: {error:#}");
                target.rendered = None;
                return;
            }
        }
        let data = FrameData::build(&FrameInput {
            assembly: &callback.assembly,
            initial: &meshes.initial,
            camera: &callback.camera,
            opts: &callback.options,
            size,
            scale,
            label: None,
        });
        if target.rendered.as_ref() == Some(&data) {
            return;
        }
        match FrameBuffers::new(device, &self.pipeline, &data) {
            Ok(buffers) => {
                self.pipeline
                    .encode(encoder, &target.targets, meshes, &buffers, &data);
                target.rendered = Some(data);
            }
            Err(error) => tracing::error!("cannot render viewport: {error:#}"),
        }
    }
}

/// Fragment shader of `blit.wgsl` for `target_format`.
fn blit_entry_point(target_format: wgpu::TextureFormat) -> &'static str {
    use wgpu::TextureFormat::{Rgba16Float, Rgba32Float};
    if target_format.is_srgb() || matches!(target_format, Rgba16Float | Rgba32Float) {
        "fs_linear"
    } else {
        "fs_gamma"
    }
}

/// Paint callback that shows an assembly in part of an egui frame.
///
/// Meshes are uploaded again only when `assembly` is a different `Arc`, so keep passing clones of
/// the same one while the design stays unchanged. All `options` can change at any time, including
/// the stress values, which are uploaded separately. The view, projection, width and height of
/// `options` are ignored in favor of `camera` and the painted rectangle.
pub struct ViewportCallback {
    pub id: egui::Id,
    pub assembly: Arc<Assembly>,
    pub camera: OrbitCamera,
    pub options: RenderOptions,
    rect: egui::Rect,
}

impl ViewportCallback {
    /// `id` tells viewports that are visible at the same time apart.
    pub fn new(
        id: egui::Id,
        assembly: Arc<Assembly>,
        camera: OrbitCamera,
        options: RenderOptions,
    ) -> Self {
        Self {
            id,
            assembly,
            camera,
            options,
            rect: egui::Rect::NOTHING,
        }
    }

    /// Shape to add to a painter, covering `rect`.
    pub fn into_shape(mut self, rect: egui::Rect) -> egui::PaintCallback {
        self.rect = rect;
        Callback::new_paint_callback(rect, self)
    }
}

impl CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        _queue: &wgpu::Queue,
        screen: &ScreenDescriptor,
        egui_encoder: &mut wgpu::CommandEncoder,
        resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(renderer) = resources.get_mut::<ViewportRenderer>() else {
            tracing::error!("ViewportRenderer::install was not called, the 3D view stays empty");
            return Vec::new();
        };
        let pixels = egui::PaintCallbackInfo {
            viewport: self.rect,
            clip_rect: self.rect,
            pixels_per_point: screen.pixels_per_point,
            screen_size_px: screen.size_in_pixels,
        }
        .viewport_in_pixels();
        let size = [pixels.width_px, pixels.height_px].map(|v| v.max(0) as u32);
        renderer.prepare(device, egui_encoder, self, size, screen.pixels_per_point);
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        resources: &CallbackResources,
    ) {
        let Some(renderer) = resources.get::<ViewportRenderer>() else {
            return;
        };
        let target = renderer
            .views
            .get(&self.id)
            .and_then(|view| view.target.as_ref());
        if let Some(target) = target {
            render_pass.set_pipeline(&renderer.blit);
            render_pass.set_bind_group(0, &target.blit_group, &[]);
            render_pass.draw(0..3, 0..1);
        }
    }
}

/// Result of [`show_viewport`].
pub struct ViewportResponse {
    pub response: egui::Response,
    /// World-space ray `(origin, unit direction)` under the pointer. `None` without a pointer, and
    /// for a viewport without any area.
    pub pointer_ray: Option<(Vec3, Vec3)>,
    /// Whether the view also shows what is behind the origin of `pointer_ray`.
    orthographic: bool,
}

impl ViewportResponse {
    /// Visible surface under the pointer.
    pub fn pick(&self, assembly: &Assembly, options: &RenderOptions) -> Option<PickHit> {
        let (origin, dir) = self.pointer_ray?;
        if self.orthographic {
            pick_visible_on_line(assembly, options, origin, dir)
        } else {
            pick_visible_surface(assembly, options, origin, dir)
        }
    }
}

/// Fills the available space with the 3D view and applies camera input: drag to orbit, drag with
/// the secondary or middle button or with Shift to pan, scroll or pinch to zoom.
pub fn show_viewport(
    ui: &mut egui::Ui,
    assembly: &Arc<Assembly>,
    camera: &mut OrbitCamera,
    options: &RenderOptions,
) -> ViewportResponse {
    let (rect, response) =
        ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
    let drag = response.drag_delta();
    if drag != egui::Vec2::ZERO {
        let pan = response.dragged_by(egui::PointerButton::Secondary)
            || response.dragged_by(egui::PointerButton::Middle)
            || ui.input(|i| i.modifiers.shift);
        if pan {
            camera.pan_in_viewport(drag.x, drag.y, rect.height());
        } else {
            camera.orbit(drag.x, drag.y);
        }
    }
    if response.hovered() {
        let zoom = ui.input(|i| i.zoom_delta() * (i.smooth_scroll_delta().y * 0.003).exp());
        if zoom != 1.0 {
            camera.zoom(zoom);
        }
    }
    let callback = ViewportCallback::new(response.id, assembly.clone(), *camera, options.clone());
    ui.painter().add(callback.into_shape(rect));

    let pointer = response
        .hover_pos()
        .or_else(|| response.interact_pointer_pos());
    ViewportResponse {
        pointer_ray: pointer
            .filter(|_| rect.width() > 0.0 && rect.height() > 0.0)
            .map(|pos| pointer_ray(camera, rect, pos)),
        orthographic: camera.orthographic,
        response,
    }
}

/// World-space ray `(origin, unit direction)` through `pos` in a viewport covering `rect`, which
/// must have a positive area.
pub fn pointer_ray(camera: &OrbitCamera, rect: egui::Rect, pos: egui::Pos2) -> (Vec3, Vec3) {
    let offset = (pos - rect.center()) / (0.5 * rect.size());
    camera.ray_from_ndc(offset.x, -offset.y, rect.aspect_ratio())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::SectionPlane;
    use crate::frame::visible_bounds;
    use crate::geometry::test_support::*;
    use crate::offscreen::{Gpu, Image, OffscreenRenderer};
    use anvil_core::Aabb3;
    use eframe::egui_wgpu::Renderer;
    use std::collections::BTreeMap;

    const RED: [f32; 4] = [0.9, 0.1, 0.1, 1.0];
    const GREEN: [f32; 4] = [0.1, 0.8, 0.1, 1.0];
    const SCREEN: [u32; 2] = [400, 300];

    fn cube(color: [f32; 4]) -> Arc<Assembly> {
        Arc::new(assembly(vec![part(
            "cube",
            box_mesh([0.0; 3], [20.0; 3]),
            color,
        )]))
    }

    /// An egui app without a window that shows only the viewport.
    struct App<'a> {
        gpu: &'a Gpu,
        ctx: egui::Context,
        egui: Renderer,
        camera: OrbitCamera,
        options: RenderOptions,
    }

    impl<'a> App<'a> {
        fn new(gpu: &'a Gpu, bounds: &Aabb3) -> Self {
            let format = wgpu::TextureFormat::Rgba8Unorm;
            let mut egui = Renderer::new(&gpu.device, format, RendererOptions::default());
            egui.callback_resources.insert(ViewportRenderer::new(
                &gpu.device,
                format,
                RendererOptions::default(),
            ));
            let mut camera = OrbitCamera::default();
            camera.fit_bounds(bounds);
            Self {
                gpu,
                ctx: egui::Context::default(),
                egui,
                camera,
                options: RenderOptions::default(),
            }
        }

        fn frame(
            &mut self,
            assembly: &Arc<Assembly>,
            events: Vec<egui::Event>,
        ) -> (Image, Option<PickHit>) {
            let size = egui::vec2(SCREEN[0] as f32, SCREEN[1] as f32);
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, size)),
                events,
                ..Default::default()
            };
            let mut hit = None;
            let mut output = self.ctx.clone().run_ui(input, |ui| {
                let view = show_viewport(ui, assembly, &mut self.camera, &self.options);
                hit = view.pick(assembly, &self.options);
            });

            let Gpu { device, queue, .. } = self.gpu;
            for (id, deltas) in &output.textures_delta.set {
                for delta in deltas {
                    self.egui.update_texture(device, queue, *id, delta);
                }
            }
            output.textures_delta.clear();
            let jobs = self.ctx.tessellate(output.shapes, 1.0);
            let screen = ScreenDescriptor {
                size_in_pixels: SCREEN,
                pixels_per_point: 1.0,
            };
            let mut encoder = device.create_command_encoder(&Default::default());
            self.egui
                .update_buffers(device, queue, &mut encoder, &jobs, &screen);
            let target = device.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d {
                    width: SCREEN[0],
                    height: SCREEN[1],
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8Unorm,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            });
            let view = target.create_view(&Default::default());
            let mut pass = encoder
                .begin_render_pass(&wgpu::RenderPassDescriptor {
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations::default(),
                    })],
                    ..Default::default()
                })
                .forget_lifetime();
            self.egui.render(&mut pass, &jobs, &screen);
            drop(pass);
            (self.gpu.submit_and_read(encoder, &target).unwrap(), hit)
        }
    }

    /// Color on the top face of the cube, clear of the feature lines that meet in the center.
    fn top_face(image: &Image) -> [u8; 3] {
        let [width, height] = image.size;
        let start = (((height / 2 - 30) * width + width / 2) * 3) as usize;
        image.pixels[start..start + 3].try_into().unwrap()
    }

    #[test]
    fn viewport_draws_picks_and_orbits_inside_egui() {
        let red = cube(RED);
        let bounds = visible_bounds(&red, &RenderOptions::default());
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                let mut app = App::new(gpu, &bounds);
                let middle = egui::pos2(200.0, 150.0);
                let button = |pos, pressed| egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::default(),
                };

                app.frame(&red, vec![egui::Event::PointerMoved(middle)]);
                let (image, hit) = app.frame(&red, vec![]);
                let [r, g, b] = top_face(&image);
                assert!(r > 200 && r > g + 100 && r > b + 100, "{r} {g} {b}");
                let hit = hit.expect("the pointer is over the cube");
                assert_eq!(hit.part_name, "cube");
                // The iso camera aims at the center of the cube, through its near corner.
                let corner = Vec3::new(20.0, 0.0, 20.0);
                assert!(Vec3::from(hit.point_mm).distance(corner) < 0.5, "{hit:?}");

                let (repeated, _) = app.frame(&red, vec![]);
                assert!(
                    image.pixels == repeated.pixels,
                    "an idle view keeps its image"
                );

                let (image, _) = app.frame(&cube(GREEN), vec![]);
                let [r, g, _] = top_face(&image);
                assert!(
                    g > r + 60,
                    "a new assembly replaces the old one, got {r} {g}"
                );

                let before = app.camera;
                app.frame(&red, vec![button(middle, true)]);
                let moved = middle + egui::vec2(60.0, 0.0);
                app.frame(&red, vec![egui::Event::PointerMoved(moved)]);
                app.frame(&red, vec![button(moved, false)]);
                assert!(app.camera.yaw < before.yaw - 0.1, "dragging orbits");
                assert_eq!(app.camera.target, before.target);
                Ok(())
            })
            .unwrap();
    }

    #[test]
    fn orthographic_viewport_picks_what_it_draws_at_any_zoom() {
        let red = cube(RED);
        let bounds = visible_bounds(&red, &RenderOptions::default());
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                let mut app = App::new(gpu, &bounds);
                app.options.show_grid = false;
                app.camera.orthographic = true;
                // 30 pixels above the center of the image, on the top face.
                let above = egui::pos2(200.5, 120.5);
                for distance in [app.camera.distance, 20.0, 2.0] {
                    app.camera.distance = distance;
                    app.frame(&red, vec![egui::Event::PointerMoved(above)]);
                    let (image, hit) = app.frame(&red, vec![]);
                    let [r, g, b] = top_face(&image);
                    assert!(r > 200 && r > g + 100 && r > b + 100, "{r} {g} {b}");

                    // The line of sight through the pointer, up to the top face.
                    let mm_per_pixel = distance * 20.0_f32.to_radians().tan() / 150.0;
                    let (right, up, back) = app.camera.basis();
                    let sight = app.camera.target + (right * 0.5 + up * 29.5) * mm_per_pixel;
                    let expected = sight + back * ((20.0 - sight.z) / back.z);
                    let hit = hit.expect("the pointer is over the cube");
                    let error = Vec3::from(hit.point_mm).distance(expected);
                    assert!(error < 1e-3, "{hit:?} instead of {expected}");
                    assert_eq!(Vec3::from(hit.normal), Vec3::Z);
                }
                Ok(())
            })
            .unwrap();
    }

    #[test]
    fn views_that_are_gone_are_dropped() {
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                let mut renderer = ViewportRenderer::new(
                    &gpu.device,
                    wgpu::TextureFormat::Rgba8Unorm,
                    RendererOptions::default(),
                );
                let asm = cube(RED);
                let closed = cube(GREEN);
                let mut show = |id: &str, assembly: &Arc<Assembly>| {
                    let callback = ViewportCallback::new(
                        egui::Id::unique(id),
                        assembly.clone(),
                        OrbitCamera::default(),
                        RenderOptions::default(),
                    );
                    let mut encoder = gpu.device.create_command_encoder(&Default::default());
                    renderer.prepare(&gpu.device, &mut encoder, &callback, [32, 32], 1.0);
                    renderer.views.len()
                };
                show("closed", &closed);
                for _ in 0..VIEW_LIFETIME_UPDATES / 2 - 1 {
                    show("left", &asm);
                    assert_eq!(show("right", &asm), 3);
                }
                show("left", &asm);
                assert_eq!(show("right", &asm), 2);
                assert_eq!(Arc::strong_count(&closed), 1, "its assembly is released");
                Ok(())
            })
            .unwrap();
    }

    #[test]
    fn renders_without_multisampling_and_to_float_targets() {
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                for (format, samples) in [
                    (wgpu::TextureFormat::Rgba8Unorm, 1),
                    (wgpu::TextureFormat::Rgba16Float, MSAA_SAMPLES),
                ] {
                    let mut renderer = ViewportRenderer::with_samples(
                        &gpu.device,
                        format,
                        RendererOptions::default(),
                        samples,
                    );
                    let options = RenderOptions {
                        section_plane: Some(SectionPlane::new([0.0, 0.0, 1.0], 10.0)),
                        ..RenderOptions::default()
                    };
                    let id = egui::Id::unique("view");
                    let camera = OrbitCamera::default();
                    let callback = ViewportCallback::new(id, cube(RED), camera, options);
                    let mut encoder = gpu.device.create_command_encoder(&Default::default());
                    renderer.prepare(&gpu.device, &mut encoder, &callback, [64, 64], 1.0);
                    gpu.queue.submit([encoder.finish()]);
                    let target = renderer.views[&id].target.as_ref();
                    assert!(target.is_some_and(|t| t.rendered.is_some()));
                }
                Ok(())
            })
            .unwrap();
    }

    #[test]
    fn blit_encodes_only_for_gamma_targets() {
        use wgpu::TextureFormat::*;
        for format in [Rgba8UnormSrgb, Bgra8UnormSrgb, Rgba16Float, Rgba32Float] {
            assert_eq!(blit_entry_point(format), "fs_linear", "{format:?}");
        }
        for format in [Rgba8Unorm, Bgra8Unorm] {
            assert_eq!(blit_entry_point(format), "fs_gamma", "{format:?}");
        }
    }

    #[test]
    fn viewport_that_collapses_during_a_drag_has_no_ray() {
        let ctx = egui::Context::default();
        let asm = cube(RED);
        let mut camera = OrbitCamera::default();
        let mut frame = |events: Vec<egui::Event>, height: f32| {
            let size = egui::vec2(300.0, 200.0);
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, size)),
                events,
                ..Default::default()
            };
            let mut result = None;
            let mut output = ctx.run_ui(input, |ui| {
                ui.set_max_height(height);
                let view = show_viewport(ui, &asm, &mut camera, &RenderOptions::default());
                let pointer = view.response.interact_pointer_pos();
                result = Some((pointer.is_some(), view.pointer_ray));
            });
            output.textures_delta.clear();
            result.unwrap()
        };
        let pos = egui::pos2(150.0, 100.0);
        frame(vec![egui::Event::PointerMoved(pos)], 200.0);
        let press = egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::default(),
        };
        let (pressed, ray) = frame(vec![press], 200.0);
        assert!(pressed && ray.is_some_and(|(_, dir)| dir.is_finite()));
        let (pressed, ray) = frame(vec![], 0.0);
        assert!(pressed, "the drag goes on");
        assert_eq!(ray, None);
        assert!(camera.eye_position().is_finite());
    }

    #[test]
    fn pointer_rays_follow_screen_orientation() {
        let camera = OrbitCamera::default();
        let rect = egui::Rect::from_min_size(egui::pos2(50.0, 20.0), egui::vec2(300.0, 200.0));
        let (right, up, back) = camera.basis();
        let (_, dir) = pointer_ray(&camera, rect, rect.center());
        assert!(dir.distance(-back) < 1e-5);
        let (_, dir) = pointer_ray(&camera, rect, rect.right_top());
        assert!(dir.dot(right) > 0.1 && dir.dot(up) > 0.1);

        let camera = OrbitCamera {
            orthographic: true,
            ..camera
        };
        let (origin, dir) = pointer_ray(&camera, rect, rect.right_top());
        assert_eq!(dir, -back);
        let offset = origin - camera.eye_position();
        assert!(offset.dot(up) > 1.0);
        assert!((offset.dot(right) - 1.5 * offset.dot(up)).abs() < 1e-3);
    }

    fn stress(values: Vec<f32>) -> Option<BTreeMap<String, Vec<f32>>> {
        Some([("cube".to_owned(), values)].into())
    }

    #[test]
    fn stress_changes_show_without_a_new_assembly() {
        let green = cube(GREEN);
        let bounds = visible_bounds(&green, &RenderOptions::default());
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                let mut app = App::new(gpu, &bounds);
                let mut show = |heatmap| {
                    app.options.stress_heatmap = heatmap;
                    app.frame(&green, vec![]).0
                };
                let plain = show(None);
                let [r, g, b] = top_face(&plain);
                assert!(g > r + 60 && g > b + 60, "{r} {g} {b}");

                for _ in 0..2 {
                    let [r, _, b] = top_face(&show(stress(vec![0.0; 12])));
                    assert!(b > r + 60, "low stress is blue, got {r} {b}");
                    let [r, _, b] = top_face(&show(stress(vec![1.0; 12])));
                    assert!(r > b + 60, "high stress is red, got {r} {b}");
                }
                let halves = stress_beyond(&green.parts[0].mesh, 10.0);
                let mirrored = halves.iter().map(|value| 1.0 - value).collect();
                let halves = show(stress(halves));
                assert!(halves.pixels != show(stress(mirrored)).pixels);

                // Such as from before a change of the design.
                assert!(show(stress(vec![1.0; 11])).pixels == plain.pixels);
                let [r, g, _] = top_face(&show(stress(vec![f32::NAN; 12])));
                assert!(g > r + 60, "without a value there is no stress color");
                show(stress(vec![1.0; 12]));
                assert!(show(None).pixels == plain.pixels);
                Ok(())
            })
            .unwrap();
    }

    #[test]
    fn build_steps_show_without_a_new_assembly() {
        // Seen from above, the lid covers the box.
        let asm = Arc::new(assembly(vec![
            part("box", box_mesh([0.0; 3], [20.0; 3]), RED),
            part("lid", box_mesh([0.0, 0.0, 20.0], [20.0, 20.0, 25.0]), GREEN),
        ]));
        let bounds = visible_bounds(&asm, &RenderOptions::default());
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                let mut app = App::new(gpu, &bounds);
                app.camera.set_view(&crate::ViewPreset::Top);
                let middle = egui::pos2(200.0, 150.0);
                app.frame(&asm, vec![egui::Event::PointerMoved(middle)]);
                let mut show = |hidden: &[&str], opacity: Option<f32>| {
                    app.options.hidden_parts = hidden.iter().map(|&name| name.into()).collect();
                    app.options.part_opacity_overrides =
                        opacity.map(|opacity| [("lid".to_owned(), opacity)].into());
                    let (image, hit) = app.frame(&asm, vec![]);
                    let [r, g, _] = top_face(&image).map(i32::from);
                    (r - g, hit.map(|hit| hit.part_name))
                };
                let (closed, hit) = show(&[], None);
                assert!(closed < -60, "the lid is green, got {closed}");
                assert_eq!(hit.as_deref(), Some("lid"));

                let (open, hit) = show(&["lid"], None);
                assert!(open > 100, "the box is red, got {open}");
                assert_eq!(hit.as_deref(), Some("box"));

                let (ghost, hit) = show(&[], Some(0.25));
                assert!(ghost > closed + 60 && ghost < open, "{ghost}");
                assert_eq!(hit.as_deref(), Some("lid"));

                assert!(show(&["box", "lid"], None).0.abs() < 30, "all is hidden");
                assert_eq!(show(&[], None).0, closed);
                Ok(())
            })
            .unwrap();
    }
}
