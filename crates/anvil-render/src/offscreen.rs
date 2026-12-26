//! Headless rendering to PNG.

use crate::camera::{OrbitCamera, RenderOptions, ViewPreset};
use crate::frame::{FrameData, FrameInput, visible_bounds};
use crate::pipeline::{
    COLOR_FORMAT, CadPipeline, DEPTH_FORMAT, FrameBuffers, MSAA_SAMPLES, RenderTargets, SceneMeshes,
};
use crate::wgpu;
use anvil_core::{Aabb3, Assembly};
use anyhow::{Context as _, Result, anyhow, bail, ensure};
use std::sync::{Mutex, PoisonError, mpsc};

/// Framed when nothing is visible.
const EMPTY_SCENE: Aabb3 = Aabb3 {
    min: [-40.0, -40.0, 0.0],
    max: [40.0, 40.0, 40.0],
};
/// Width of the line between contact sheet cells, in pixels.
const SEPARATOR_PX: u32 = 2;
const SEPARATOR_COLOR: [u8; 3] = [148, 158, 172];
const EMPTY_CELL_COLOR: [u8; 3] = [230, 234, 240];

/// Renders assemblies to PNG without a window.
///
/// The GPU device is created on first use and kept. A hardware adapter is preferred, with a
/// software rasterizer (llvmpipe, WARP) as fallback. `WGPU_BACKEND` restricts the backends.
/// Methods take `&self` and can be called from several threads; renders run one at a time.
#[derive(Default)]
pub struct OffscreenRenderer {
    software_only: bool,
    gpu: Mutex<Option<Gpu>>,
}

pub(crate) struct Gpu {
    info: wgpu::AdapterInfo,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pipeline: CadPipeline,
}

/// Tightly packed RGB8 pixels, top row first.
pub(crate) struct Image {
    pub size: [u32; 2],
    pub pixels: Vec<u8>,
}

impl OffscreenRenderer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Always uses a software rasterizer, for output that does not depend on the local GPU.
    pub fn software() -> Self {
        Self {
            software_only: true,
            ..Self::default()
        }
    }

    /// Name and backend of the adapter in use, creating the device if needed.
    pub fn adapter_name(&self) -> Result<String> {
        self.with_gpu(|gpu| Ok(format!("{} ({:?})", gpu.info.name, gpu.info.backend)))
    }

    /// Renders `opts.view` as a PNG of `opts.width` x `opts.height` pixels.
    pub fn render_png(&self, assembly: &Assembly, opts: &RenderOptions) -> Result<Vec<u8>> {
        validate(assembly, opts)?;
        let image = self.with_gpu(|gpu| {
            let size = [opts.width, opts.height];
            gpu.check_size(size)?;
            let meshes = SceneMeshes::upload(&gpu.device, assembly)?;
            gpu.render(assembly, &meshes, opts, &opts.view, size, None)
        })?;
        encode_png(&image)
    }

    /// Renders several labeled views side by side in one PNG. `opts.width` and `opts.height` are
    /// the size of the whole sheet, and `opts.view` is ignored. Four views form a 2 x 2 grid.
    pub fn render_contact_sheet(
        &self,
        assembly: &Assembly,
        views: &[ViewPreset],
        opts: &RenderOptions,
    ) -> Result<Vec<u8>> {
        validate(assembly, opts)?;
        ensure!(!views.is_empty(), "a contact sheet needs at least one view");
        let columns = (views.len() as f64).sqrt().ceil() as u32;
        let rows = (views.len() as u32).div_ceil(columns);
        ensure!(
            opts.width >= columns * 16 && opts.height >= rows * 16,
            "{} x {} pixels is too small for {} views",
            opts.width,
            opts.height,
            views.len()
        );

        let sheet = self.with_gpu(|gpu| {
            let mut sheet = Image::filled([opts.width, opts.height], EMPTY_CELL_COLOR);
            let meshes = SceneMeshes::upload(&gpu.device, assembly)?;
            for (i, view) in views.iter().enumerate() {
                let (x, width) = cell_span(opts.width, columns, i as u32 % columns);
                let (y, height) = cell_span(opts.height, rows, i as u32 / columns);
                gpu.check_size([width, height])?;
                let cell = gpu.render(
                    assembly,
                    &meshes,
                    opts,
                    view,
                    [width, height],
                    Some(view.name()),
                )?;
                sheet.paste(&cell, [x, y]);
            }
            for column in 1..columns {
                let x = cell_span(opts.width, columns, column).0 - SEPARATOR_PX;
                sheet.fill_rect([x, 0], [SEPARATOR_PX, opts.height], SEPARATOR_COLOR);
            }
            for row in 1..rows {
                let y = cell_span(opts.height, rows, row).0 - SEPARATOR_PX;
                sheet.fill_rect([0, y], [opts.width, SEPARATOR_PX], SEPARATOR_COLOR);
            }
            Ok(sheet)
        })?;
        encode_png(&sheet)
    }

    /// Runs `work` with the shared device. A device that raised a GPU error is dropped, so that
    /// the next call starts fresh.
    pub(crate) fn with_gpu<T>(&self, work: impl FnOnce(&Gpu) -> Result<T>) -> Result<T> {
        let mut slot = self.gpu.lock().unwrap_or_else(PoisonError::into_inner);
        let gpu = match slot.take() {
            Some(gpu) => gpu,
            None => Gpu::new(self.software_only)?,
        };
        let validation = gpu.device.push_error_scope(wgpu::ErrorFilter::Validation);
        let memory = gpu.device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
        let result = work(&gpu);
        let memory = pollster::block_on(memory.pop());
        let validation = pollster::block_on(validation.pop());
        if let Some(error) = memory.or(validation) {
            return Err(anyhow!(error).context("GPU error while rendering"));
        }
        *slot = Some(gpu);
        result
    }
}

fn validate(assembly: &Assembly, opts: &RenderOptions) -> Result<()> {
    if let Some(name) = &opts.highlight_part
        && assembly.part_by_name(name).is_none()
    {
        let names: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
        bail!(
            "cannot highlight unknown part `{name}`, the assembly has: {}",
            names.join(", ")
        );
    }
    if let Some(plane) = &opts.section_plane {
        ensure!(
            plane.normalized().is_some(),
            "section plane needs a non-zero axis and a finite offset, got {plane:?}"
        );
    }
    Ok(())
}

/// Start and length of cell `index` when `total` pixels are split into `count` cells with
/// separators in between.
fn cell_span(total: u32, count: u32, index: u32) -> (u32, u32) {
    let usable = total - (count - 1) * SEPARATOR_PX;
    let start = usable * index / count;
    let end = usable * (index + 1) / count;
    (start + index * SEPARATOR_PX, end - start)
}

impl Gpu {
    fn new(software_only: bool) -> Result<Self> {
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
        let mut failures = Vec::new();
        for software in [false, true] {
            if software_only && !software {
                continue;
            }
            match pollster::block_on(Self::open(&instance, software)) {
                Ok(gpu) => {
                    tracing::info!(adapter = %gpu.info.name, backend = ?gpu.info.backend, "offscreen renderer ready");
                    return Ok(gpu);
                }
                Err(error) => failures.push(format!("{error:#}")),
            }
        }
        bail!(
            "no usable GPU or software adapter for offscreen rendering: {}. On Linux, installing \
             the Mesa Vulkan drivers provides a software fallback",
            failures.join("; ")
        )
    }

    async fn open(instance: &wgpu::Instance, software: bool) -> Result<Self> {
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                force_fallback_adapter: software,
                ..Default::default()
            })
            .await?;
        let info = adapter.get_info();
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor {
                label: Some("anvil offscreen"),
                required_limits: adapter.limits(),
                ..Default::default()
            })
            .await
            .with_context(|| format!("adapter {}", info.name))?;
        let multisampled = [COLOR_FORMAT, DEPTH_FORMAT].into_iter().all(|format| {
            adapter
                .get_texture_format_features(format)
                .flags
                .sample_count_supported(MSAA_SAMPLES)
        });

        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let pipeline = CadPipeline::new(&device, if multisampled { MSAA_SAMPLES } else { 1 });
        if let Some(error) = scope.pop().await {
            return Err(anyhow!(error).context(format!("pipelines on {}", info.name)));
        }
        Ok(Self {
            info,
            device,
            queue,
            pipeline,
        })
    }

    fn check_size(&self, [width, height]: [u32; 2]) -> Result<()> {
        let limit = self.device.limits().max_texture_dimension_2d;
        ensure!(
            (1..=limit).contains(&width) && (1..=limit).contains(&height),
            "image size {width} x {height} is outside 1..={limit} pixels"
        );
        Ok(())
    }

    fn render(
        &self,
        assembly: &Assembly,
        meshes: &SceneMeshes,
        opts: &RenderOptions,
        view: &ViewPreset,
        size: [u32; 2],
        label: Option<&str>,
    ) -> Result<Image> {
        let [width, height] = size;
        let mut bounds = visible_bounds(assembly, opts);
        if !bounds.is_valid() {
            bounds = EMPTY_SCENE;
        }
        let camera = OrbitCamera::from_preset(view, &bounds, width as f32 / height as f32);
        let data = FrameData::build(&FrameInput {
            assembly,
            initial: &meshes.initial,
            camera: &camera,
            opts,
            size,
            scale: (width.min(height) as f32 / 600.0).clamp(0.7, 4.0),
            label,
        });

        let buffers = FrameBuffers::new(&self.device, &self.pipeline, &data)?;
        let targets = RenderTargets::new(
            &self.device,
            &self.pipeline,
            size,
            wgpu::TextureUsages::COPY_SRC,
        );
        let mut encoder = self.device.create_command_encoder(&Default::default());
        self.pipeline
            .encode(&mut encoder, &targets, meshes, &buffers, &data);
        self.submit_and_read(encoder, &targets.color)
    }

    /// Submits `encoder` and reads back `texture`, an RGBA8 color target with `COPY_SRC` usage.
    pub(crate) fn submit_and_read(
        &self,
        mut encoder: wgpu::CommandEncoder,
        texture: &wgpu::Texture,
    ) -> Result<Image> {
        let size = [texture.width(), texture.height()];
        let row_bytes = size[0] * 4;
        let padded_row_bytes = row_bytes.next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
        let readback = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("anvil readback"),
            size: u64::from(padded_row_bytes) * u64::from(size[1]),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            texture.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_row_bytes),
                    rows_per_image: None,
                },
            },
            texture.size(),
        );
        self.queue.submit([encoder.finish()]);

        let (sender, receiver) = mpsc::channel();
        readback.map_async(wgpu::MapMode::Read, .., move |result| {
            // The receiver only disappears when this function already returned an error.
            let _ = sender.send(result);
        });
        self.device
            .poll(wgpu::PollType::wait_indefinitely())
            .context("waiting for the GPU")?;
        receiver
            .recv()
            .context("GPU readback was dropped")?
            .context("mapping the rendered image")?;

        let mapped = readback.get_mapped_range(..)?;
        let mut pixels = Vec::with_capacity(size[0] as usize * size[1] as usize * 3);
        // Rows are copied out whole, since reading mapped memory byte by byte can be very slow.
        let mut row = vec![0; row_bytes as usize];
        for padded_row in mapped.chunks_exact(padded_row_bytes as usize) {
            row.copy_from_slice(&padded_row[..row_bytes as usize]);
            pixels.extend(
                row.as_chunks::<4>()
                    .0
                    .iter()
                    .flat_map(|p| [p[0], p[1], p[2]]),
            );
        }
        Ok(Image { size, pixels })
    }
}

impl Image {
    fn filled(size: [u32; 2], color: [u8; 3]) -> Self {
        Self {
            size,
            pixels: color.repeat(size[0] as usize * size[1] as usize),
        }
    }

    /// Byte range of `width` pixels starting at `(x, y)`.
    fn row(&self, x: u32, y: u32, width: u32) -> std::ops::Range<usize> {
        let start = (y as usize * self.size[0] as usize + x as usize) * 3;
        start..start + width as usize * 3
    }

    fn paste(&mut self, other: &Image, [x, y]: [u32; 2]) {
        let [width, height] = other.size;
        for row in 0..height {
            let target = self.row(x, y + row, width);
            self.pixels[target].copy_from_slice(&other.pixels[other.row(0, row, width)]);
        }
    }

    fn fill_rect(&mut self, [x, y]: [u32; 2], [width, height]: [u32; 2], color: [u8; 3]) {
        for row in y..y + height {
            let target = self.row(x, row, width);
            for pixel in self.pixels[target].as_chunks_mut::<3>().0 {
                pixel.copy_from_slice(&color);
            }
        }
    }
}

fn encode_png(image: &Image) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    let mut encoder = png::Encoder::new(&mut bytes, image.size[0], image.size[1]);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
    // Flat backgrounds and repeated grid lines compress best unfiltered.
    encoder.set_filter(png::FilterType::NoFilter);
    encoder.set_compression(png::Compression::Best);
    let mut writer = encoder.write_header()?;
    writer.write_image_data(&image.pixels)?;
    writer.finish()?;
    Ok(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::SectionPlane;
    use crate::geometry::test_support::*;
    use std::sync::LazyLock;

    static RENDERER: LazyLock<OffscreenRenderer> = LazyLock::new(OffscreenRenderer::new);

    const BLUE: [f32; 4] = [0.15, 0.35, 0.85, 1.0];

    fn cube() -> Assembly {
        assembly(vec![part("cube", box_mesh([0.0; 3], [20.0; 3]), BLUE)])
    }

    /// Post with a wide slab on top, whose underside is a horizontal overhang.
    fn mushroom() -> Assembly {
        let gray = [0.6, 0.6, 0.6, 1.0];
        let mut slab = box_mesh([-20.0, -20.0, 20.0], [20.0, 20.0, 25.0]);
        let post = box_mesh([-4.0, -4.0, 0.0], [4.0, 4.0, 20.0]);
        let base = slab.positions.len() as u32;
        slab.positions.extend(&post.positions);
        slab.indices
            .extend(post.indices.iter().map(|tri| tri.map(|i| i + base)));
        assembly(vec![part("mushroom", slab, gray)])
    }

    fn small() -> RenderOptions {
        RenderOptions {
            width: 322,
            height: 240,
            show_grid: false,
            ..RenderOptions::default()
        }
    }

    fn decode(png: &[u8]) -> Image {
        let mut reader = png::Decoder::new(png)
            .read_info()
            .expect("valid PNG header");
        let mut pixels = vec![0; reader.output_buffer_size()];
        let info = reader.next_frame(&mut pixels).expect("valid PNG data");
        assert_eq!(info.color_type, png::ColorType::Rgb);
        Image {
            size: [info.width, info.height],
            pixels,
        }
    }

    impl Image {
        fn at(&self, x: u32, y: u32) -> [u8; 3] {
            self.pixels[self.row(x, y, 1)].try_into().unwrap()
        }

        fn count(&self, matches: impl Fn([i32; 3]) -> bool) -> usize {
            self.pixels
                .as_chunks::<3>()
                .0
                .iter()
                .filter(|p| matches([p[0], p[1], p[2]].map(i32::from)))
                .count()
        }
    }

    fn is_blue([r, _, b]: [i32; 3]) -> bool {
        b > r + 50
    }

    fn is_hot([r, _, b]: [i32; 3]) -> bool {
        r > 150 && r > b + 100
    }

    #[test]
    fn cube_renders_to_a_valid_png() {
        let opts = RenderOptions::default();
        let image = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        assert_eq!(image.size, [800, 600]);
        assert!(is_blue(image.at(400, 300).map(i32::from)));
        let corner = image.at(790, 10);
        assert!(corner.iter().all(|&c| c > 200), "backdrop is {corner:?}");
        let covered = image.count(is_blue) as f32 / (800.0 * 600.0);
        assert!((0.15..0.7).contains(&covered), "cube covers {covered}");

        // Three visible faces with clearly different brightness.
        let sum = |x, y| image.at(x, y).iter().map(|&c| i32::from(c)).sum::<i32>();
        let (top, left, right) = (sum(400, 170), sum(300, 380), sum(500, 380));
        assert!(top > left + 40 && left > right + 20, "{top} {left} {right}");
    }

    #[test]
    fn row_padding_does_not_skew_the_image() {
        for width in [63, 64, 65, 257] {
            let opts = RenderOptions {
                width,
                height: 64,
                view: ViewPreset::Front,
                ..small()
            };
            let image = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
            assert_eq!(image.size, [width, 64]);
            for y in [20, 32, 44] {
                assert!(is_blue(image.at(width / 2, y).map(i32::from)));
            }
        }
    }

    #[test]
    fn section_plane_shows_a_hatched_cut() {
        let mut opts = RenderOptions {
            view: ViewPreset::Top,
            ..small()
        };
        let whole = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        opts.section_plane = Some(SectionPlane::new([0.0, 0.0, 1.0], 10.0));
        let cut = decode(&RENDERER.render_png(&cube(), &opts).unwrap());

        let contrast = |image: &Image| {
            let greens = (130..190).map(|x| image.at(x, 120)[1]);
            greens.clone().max().unwrap() - greens.min().unwrap()
        };
        assert!(
            contrast(&whole) < 20,
            "flat top varies by {}",
            contrast(&whole)
        );
        assert!(contrast(&cut) > 60, "hatch varies by {}", contrast(&cut));

        opts.section_plane = Some(SectionPlane::new([0.0, 0.0, 1.0], -1.0));
        let removed = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        assert!(!is_blue(removed.at(161, 120).map(i32::from)));
    }

    #[test]
    fn overhang_heatmap_marks_only_unsupported_faces() {
        let below = ViewPreset::Custom {
            eye: [60.0, -80.0, -40.0],
            target: [0.0, 0.0, 14.0],
        };
        let mut opts = RenderOptions {
            view: below,
            ..small()
        };
        let plain = decode(&RENDERER.render_png(&mushroom(), &opts).unwrap());
        // The orientation gizmo contributes a few red pixels to every image.
        let baseline = plain.count(is_hot);
        opts.overhang_heatmap = true;
        let heat = decode(&RENDERER.render_png(&mushroom(), &opts).unwrap());
        assert!(heat.count(is_hot) > baseline + 1000);

        // The underside of a cube rests on the bed.
        let supported = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        assert!(supported.count(is_hot) < 200);
    }

    #[test]
    fn contact_sheet_has_the_requested_size_and_distinct_views() {
        let opts = RenderOptions::default();
        let sheet = RENDERER
            .render_contact_sheet(&mushroom(), &ViewPreset::CONTACT_SHEET, &opts)
            .unwrap();
        let sheet = decode(&sheet);
        assert_eq!(sheet.size, [800, 600]);
        let cell = |x0: u32, y0: u32| -> Vec<[u8; 3]> {
            (0..290)
                .flat_map(|y| (0..390).map(move |x| (x0 + x, y0 + y)))
                .map(|(x, y)| sheet.at(x, y))
                .collect()
        };
        let cells = [cell(0, 0), cell(402, 0), cell(0, 302), cell(402, 302)];
        for i in 0..4 {
            for j in 0..i {
                assert_ne!(cells[i], cells[j], "views {i} and {j} are the same");
            }
        }
        assert_eq!(sheet.at(399, 100), SEPARATOR_COLOR);

        let three = [ViewPreset::Top, ViewPreset::Bottom, ViewPreset::Left];
        let sheet = RENDERER.render_contact_sheet(&cube(), &three, &small());
        let sheet = decode(&sheet.unwrap());
        assert_eq!(sheet.size, [322, 240]);
        assert_eq!(sheet.at(250, 200), EMPTY_CELL_COLOR);
    }

    #[test]
    fn payloads_highlight_and_explosion_change_the_image() {
        let mut asm = cube();
        let mut load = part("load", box_mesh([0.0, 0.0, 20.0], [20.0, 20.0, 40.0]), BLUE);
        load.is_payload = true;
        asm.parts.push(load);
        let base = small();
        let render = |opts: &RenderOptions| RENDERER.render_png(&asm, opts).unwrap();
        let reference = render(&base);
        assert_eq!(reference, render(&base), "rendering is deterministic");
        for changed in [
            RenderOptions {
                show_payloads: false,
                ..base.clone()
            },
            RenderOptions {
                explode_factor: 1.0,
                ..base.clone()
            },
            RenderOptions {
                highlight_part: Some("cube".into()),
                ..base.clone()
            },
            RenderOptions {
                show_grid: true,
                ..base.clone()
            },
        ] {
            assert_ne!(reference, render(&changed), "{changed:?}");
        }
    }

    #[test]
    fn empty_assembly_still_renders() {
        let image = RENDERER.render_png(&Assembly::default(), &small()).unwrap();
        assert_eq!(decode(&image).size, [322, 240]);
    }

    #[test]
    fn bad_options_are_reported_and_leave_the_renderer_usable() {
        let error = |opts: RenderOptions| {
            let error = RENDERER.render_png(&cube(), &opts).unwrap_err();
            format!("{error:#}")
        };
        let unknown = error(RenderOptions {
            highlight_part: Some("lid".into()),
            ..small()
        });
        assert!(unknown.contains("lid") && unknown.contains("cube"));
        assert!(
            error(RenderOptions {
                section_plane: Some(SectionPlane::new([0.0; 3], 1.0)),
                ..small()
            })
            .contains("axis")
        );
        for width in [0, 1_000_000] {
            assert!(error(RenderOptions { width, ..small() }).contains("image size"));
        }
        RENDERER.render_png(&cube(), &small()).unwrap();
    }

    #[test]
    fn software_adapter_draws_the_same_scene() {
        let software = OffscreenRenderer::software();
        if let Err(error) = software.adapter_name() {
            eprintln!("skipped, this machine has no software adapter: {error:#}");
            return;
        }
        let mut opts = small();
        opts.section_plane = Some(SectionPlane::new([1.0, 0.0, 0.0], 10.0));
        let ours = decode(&software.render_png(&cube(), &opts).unwrap());
        let reference = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        let different = ours
            .pixels
            .as_chunks::<3>()
            .0
            .iter()
            .zip(reference.pixels.as_chunks::<3>().0)
            .filter(|(a, b)| a.iter().zip(b.iter()).any(|(a, b)| a.abs_diff(*b) > 24))
            .count();
        // Antialiased edges and hatch lines may differ between rasterizers.
        assert!(different < 322 * 240 / 50, "{different} pixels differ");
    }

    #[test]
    fn cells_and_separators_fill_the_sheet() {
        for (total, count) in [(800, 2), (601, 2), (1000, 3), (100, 1)] {
            let mut next = 0;
            for index in 0..count {
                let (start, length) = cell_span(total, count, index);
                assert_eq!(start, next);
                next = start + length + SEPARATOR_PX;
            }
            assert_eq!(next - SEPARATOR_PX, total);
        }
    }
}
