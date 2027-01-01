//! Headless rendering to PNG.

use crate::camera::{OrbitCamera, RenderOptions, ViewPreset};
use crate::frame::{FrameData, FrameInput, visible_bounds};
use crate::pipeline::{CadPipeline, FrameBuffers, RenderTargets, SceneMeshes, supported_samples};
use crate::wgpu;
use anvil_core::{Aabb3, Assembly};
use anyhow::{Context as _, Result, anyhow, bail, ensure};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError, mpsc};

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
/// The GPU device is created on first use and kept until it fails. A hardware adapter is preferred, with a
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
    /// Set from wgpu callbacks when the device is lost or raised an error outside of any scope.
    failed: Arc<AtomicBool>,
}

/// Tightly packed RGB8 pixels, top row first.
pub(crate) struct Image {
    pub size: [u32; 2],
    pub pixels: Vec<u8>,
}

/// Serializes Vulkan/GL instance and device creation/teardown across independent
/// `OffscreenRenderer` instances so concurrent driver init/destroy calls cannot race.
static GPU_LIFECYCLE_LOCK: Mutex<()> = Mutex::new(());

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
            let meshes = gpu.upload(assembly, opts)?;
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
        let labeled: Vec<_> = views.iter().map(|view| (*view, view.name())).collect();
        self.render_labeled_contact_sheet(assembly, &labeled, opts)
    }

    /// Like [`Self::render_contact_sheet`], with a label of choice for each view.
    ///
    /// Labels are drawn in capitals and shrink to fit their cell. They can contain the letters A to
    /// Z, digits, `-` and `.`; any other character leaves a gap.
    pub fn render_labeled_contact_sheet(
        &self,
        assembly: &Assembly,
        views: &[(ViewPreset, &str)],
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
            // All sizes are checked before anything is allocated or uploaded for them.
            let size = [opts.width, opts.height];
            gpu.check_size(size)?;
            let mut cells = Vec::with_capacity(views.len());
            for (i, (view, label)) in views.iter().enumerate() {
                let (x, width) = cell_span(opts.width, columns, i as u32 % columns);
                let (y, height) = cell_span(opts.height, rows, i as u32 / columns);
                gpu.check_size([width, height])?;
                cells.push((view, *label, [x, y], [width, height]));
            }

            let mut sheet = Image::filled(size, EMPTY_CELL_COLOR);
            let meshes = gpu.upload(assembly, opts)?;
            for (view, label, position, size) in cells {
                let cell = gpu.render(assembly, &meshes, opts, view, size, Some(label))?;
                sheet.paste(&cell, position);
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

    /// Runs `work` with the shared device. A device that raised a GPU error or was lost is
    /// dropped, so that the next call starts fresh.
    pub(crate) fn with_gpu<T>(&self, work: impl FnOnce(&Gpu) -> Result<T>) -> Result<T> {
        let mut slot = self.gpu.lock().unwrap_or_else(PoisonError::into_inner);
        let gpu = match slot.take() {
            Some(gpu) if gpu.is_usable() => gpu,
            stale => {
                let _lifecycle = GPU_LIFECYCLE_LOCK
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                drop(stale);
                Gpu::new(self.software_only)?
            }
        };
        let (result, error) = capture_errors(&gpu.device, || work(&gpu));
        if let Some(error) = error {
            let _lifecycle = GPU_LIFECYCLE_LOCK
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            drop(gpu);
            return Err(anyhow!(error).context("GPU error while rendering"));
        }
        if gpu.is_usable() {
            *slot = Some(gpu);
            return result;
        }
        let _lifecycle = GPU_LIFECYCLE_LOCK
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        drop(gpu);
        result.context("the GPU device failed while rendering")
    }
}

/// Runs `work` and returns its result with the most telling error that it raised on `device`.
fn capture_errors<T>(device: &wgpu::Device, work: impl FnOnce() -> T) -> (T, Option<wgpu::Error>) {
    let validation = device.push_error_scope(wgpu::ErrorFilter::Validation);
    let internal = device.push_error_scope(wgpu::ErrorFilter::Internal);
    let memory = device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
    let result = work();
    let memory = pollster::block_on(memory.pop());
    let internal = pollster::block_on(internal.pop());
    let validation = pollster::block_on(validation.pop());
    (result, memory.or(internal).or(validation))
}

fn validate(assembly: &Assembly, opts: &RenderOptions) -> Result<()> {
    let find = |action: &str, name: &str| {
        assembly.part_by_name(name).with_context(|| {
            let names: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
            format!(
                "cannot {action} unknown part `{name}`, the assembly has: {}",
                names.join(", ")
            )
        })
    };
    if let Some(name) = &opts.highlight_part {
        find("highlight", name)?;
    }
    for name in &opts.hidden_parts {
        find("hide", name)?;
    }
    for (name, opacity) in opts.part_opacity_overrides.iter().flatten() {
        find("set the opacity of", name)?;
        ensure!(
            opacity.is_finite(),
            "the opacity of part `{name}` must be a number from 0 to 1, got {opacity}"
        );
    }
    for (name, severity) in opts.stress_heatmap.iter().flatten() {
        let triangles = find("show the stress in", name)?.mesh.indices.len();
        ensure!(
            severity.len() == triangles,
            "the stress heatmap of part `{name}` needs one value for each of its {triangles} \
             triangles, got {}",
            severity.len()
        );
        if let Some(index) = severity.iter().position(|value| !value.is_finite()) {
            bail!(
                "the stress heatmap of part `{name}` must have numbers from 0 to 1, got {} for \
                 triangle {index}",
                severity[index]
            );
        }
    }
    for (name, field) in opts.stress_fields.iter().flatten() {
        find("show the stress field in", name)?;
        let n = field.positions.len();
        ensure!(
            n > 0 && n.is_multiple_of(3) && field.normals.len() == n && field.severity.len() == n,
            "the stress field of part `{name}` has mismatched or empty buffers (positions={}, normals={}, severity={})",
            field.positions.len(),
            field.normals.len(),
            field.severity.len()
        );
        if let Some(index) = field.severity.iter().position(|value| !value.is_finite()) {
            bail!(
                "the stress field of part `{name}` must have finite severities, got {} at vertex {index}",
                field.severity[index]
            );
        }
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
    let usable = u64::from(total - (count - 1) * SEPARATOR_PX);
    let edge = |index: u32| (usable * u64::from(index) / u64::from(count)) as u32;
    let (start, end) = (edge(index), edge(index + 1));
    (start + index * SEPARATOR_PX, end - start)
}

/// Bytes per row and in total of the buffer that an image of `size` pixels is read back through.
fn readback_layout([width, height]: [u32; 2]) -> (u64, u64) {
    let row =
        (u64::from(width) * 4).next_multiple_of(u64::from(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT));
    (row, row.saturating_mul(u64::from(height)))
}

fn check_size(size: [u32; 2], limits: &wgpu::Limits) -> Result<()> {
    let [width, height] = size;
    let limit = limits.max_texture_dimension_2d;
    ensure!(
        (1..=limit).contains(&width) && (1..=limit).contains(&height),
        "image size {width} x {height} is outside 1..={limit} pixels"
    );
    let (_, bytes) = readback_layout(size);
    ensure!(
        bytes <= limits.max_buffer_size,
        "image size {width} x {height} needs {bytes} bytes, but this GPU allows {} per buffer",
        limits.max_buffer_size
    );
    Ok(())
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
        let failed = Arc::new(AtomicBool::new(false));
        device.on_uncaptured_error(Arc::new({
            let failed = failed.clone();
            move |error| {
                tracing::error!("uncaptured GPU error: {error}");
                failed.store(true, Ordering::Release);
            }
        }));
        device.set_device_lost_callback({
            let failed = failed.clone();
            move |reason, message| {
                tracing::warn!(?reason, "GPU device lost: {message}");
                failed.store(true, Ordering::Release);
            }
        });

        let samples = supported_samples(&adapter);
        let (pipeline, error) = capture_errors(&device, || CadPipeline::new(&device, samples));
        if let Some(error) = error {
            return Err(anyhow!(error).context(format!("pipelines on {}", info.name)));
        }
        Ok(Self {
            info,
            device,
            queue,
            pipeline,
            failed,
        })
    }

    /// Whether the device still works, as far as the driver has told.
    fn is_usable(&self) -> bool {
        // Some losses are only reported while polling.
        let polled = self.poll(wgpu::PollType::Poll);
        polled.is_ok() && !self.failed.load(Ordering::Acquire)
    }

    /// Polls the device. wgpu panics when the driver reports a failure at this point, which is
    /// turned into an error.
    fn poll(&self, poll_type: wgpu::PollType) -> Result<()> {
        match catch_unwind(AssertUnwindSafe(|| self.device.poll(poll_type))) {
            Ok(status) => {
                status.context("waiting for the GPU")?;
                Ok(())
            }
            Err(_) => {
                self.failed.store(true, Ordering::Release);
                bail!("the GPU failed while waiting for it")
            }
        }
    }

    fn check_size(&self, size: [u32; 2]) -> Result<()> {
        check_size(size, &self.device.limits())
    }

    /// Uploads the meshes of `assembly` with the overhang and stress colors in `opts`.
    fn upload(&self, assembly: &Assembly, opts: &RenderOptions) -> Result<SceneMeshes> {
        let mut meshes = SceneMeshes::upload(&self.device, assembly)?;
        meshes.update_overhangs(&self.device, assembly, opts)?;
        meshes.update_stress(&self.device, assembly, opts)?;
        Ok(meshes)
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
        let aspect = width as f32 / height as f32;
        let camera = OrbitCamera::from_preset_ortho(view, &bounds, aspect, opts.orthographic);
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
        let row_bytes = size[0] as usize * 4;
        let (padded_row_bytes, bytes) = readback_layout(size);
        let readback = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("anvil readback"),
            size: bytes,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            texture.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_row_bytes as u32),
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
        self.poll(wgpu::PollType::wait_indefinitely())?;
        receiver
            .recv()
            .context("GPU readback was dropped")?
            .context("mapping the rendered image")?;

        let mapped = readback.get_mapped_range(..)?;
        let mut pixels = Vec::with_capacity(size[0] as usize * size[1] as usize * 3);
        // Rows are copied out whole, since reading mapped memory byte by byte can be very slow.
        let mut row = vec![0; row_bytes];
        for padded_row in mapped.chunks_exact(padded_row_bytes as usize) {
            row.copy_from_slice(&padded_row[..row_bytes]);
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
    use anvil_core::Pose;
    use glam::Vec3;
    use std::sync::LazyLock;

    static RENDERER: LazyLock<OffscreenRenderer> = LazyLock::new(OffscreenRenderer::new);

    const BLUE: [f32; 4] = [0.15, 0.35, 0.85, 1.0];
    const RED: [f32; 4] = [0.85, 0.15, 0.15, 1.0];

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

    /// Range of brightness along a line across the center of a [`small`] image.
    fn hatch_contrast(image: &Image) -> u8 {
        let greens = (130..190).map(|x| image.at(x, 120)[1]);
        greens.clone().max().unwrap() - greens.min().unwrap()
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

        let (whole, cut) = (hatch_contrast(&whole), hatch_contrast(&cut));
        assert!(whole < 20, "flat top varies by {whole}");
        assert!(cut > 60, "hatch varies by {cut}");

        opts.section_plane = Some(SectionPlane::new([0.0, 0.0, 1.0], -1.0));
        let removed = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        assert!(!is_blue(removed.at(161, 120).map(i32::from)));
    }

    fn cut_at(offset: f32, view: ViewPreset) -> RenderOptions {
        RenderOptions {
            view,
            section_plane: Some(SectionPlane::new([0.0, 0.0, 1.0], offset)),
            ..small()
        }
    }

    #[test]
    fn cut_surface_covers_everything_behind_the_plane() {
        // The insert starts just below the plane, above every remaining face of the cube around it.
        let mut filled = cube();
        let insert = box_mesh([3.0, 3.0, 2.0], [17.0, 17.0, 9.95]);
        filled.parts.push(part("insert", insert, RED));
        for view in [ViewPreset::Top, ViewPreset::Iso] {
            for orthographic in [false, true] {
                let opts = RenderOptions {
                    orthographic,
                    ..cut_at(10.0, view)
                };
                assert!(
                    RENDERER.render_png(&cube(), &opts).unwrap()
                        == RENDERER.render_png(&filled, &opts).unwrap(),
                    "the insert shows through the cut in the {} view",
                    view.name()
                );
            }
        }
    }

    #[test]
    fn orthographic_cut_is_hatched_and_complete() {
        let opts = RenderOptions {
            orthographic: true,
            ..cut_at(10.0, ViewPreset::Top)
        };
        let image = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        assert!(hatch_contrast(&image) > 60);
        // The cube is 20 mm wide, and the image shows 14% more than that in height.
        let half = 0.5 * 240.0 / 1.14;
        for (x, y) in (0..240).flat_map(|y| (90..322).map(move |x| (x, y))) {
            let offset = (x as f32 + 0.5 - 161.0)
                .abs()
                .max((y as f32 + 0.5 - 120.0).abs());
            let [r, _, b] = image.at(x, y).map(i32::from);
            if offset < half - 2.0 {
                assert!(b > r + 20, "hole in the cut at {x}, {y}");
            } else if offset > half + 2.0 {
                assert!(b < r + 20, "the cut is too large at {x}, {y}");
            }
        }
    }

    /// Straight down on the center of a cut at z = 10. The `distance` between eye and target sets
    /// the scale.
    fn close_up(eye_z: f32, distance: f32) -> RenderOptions {
        let view = ViewPreset::Custom {
            eye: [10.0, 10.0, eye_z],
            target: [10.0, 10.0, eye_z - distance],
        };
        RenderOptions {
            orthographic: true,
            ..cut_at(10.0, view)
        }
    }

    #[test]
    fn orthographic_close_ups_show_the_cut_from_any_height() {
        let render = |eye_z| {
            RENDERER
                .render_png(&cube(), &close_up(eye_z, 10.0))
                .unwrap()
        };
        // The eye is above the cut, inside the cube, and below the cube.
        let above = decode(&render(200.0));
        assert!(hatch_contrast(&above) > 60);
        for eye_z in [10.5, 5.0, -50.0] {
            let other = decode(&render(eye_z));
            let steps = above.pixels.iter().zip(&other.pixels);
            let largest = steps.map(|(a, b)| a.abs_diff(*b)).max().unwrap();
            assert!(largest <= 2, "from {eye_z} the cut differs by {largest}");
        }
    }

    #[test]
    fn orthographic_close_ups_outline_the_cut() {
        let halves = assembly(vec![
            part("left", box_mesh([0.0; 3], [10.0, 20.0, 20.0]), BLUE),
            part("right", box_mesh([10.0, 0.0, 0.0], [20.0; 3]), BLUE),
        ]);
        let image = decode(&RENDERER.render_png(&halves, &close_up(11.0, 1.0)).unwrap());
        // The two cuts meet in the middle of the image.
        for y in 0..240 {
            let darkest = (158..164).map(|x| image.at(x, y)[0]).min().unwrap();
            assert!(darkest < 100, "gap in the outline at {y}: {darkest}");
        }
    }

    /// Width and height of the box around all pixels that match, clear of the orientation gizmo.
    fn extent(image: &Image, matches: impl Fn([i32; 3]) -> bool) -> [u32; 2] {
        let [width, height] = image.size;
        let (mut min, mut max) = ([u32::MAX; 2], [0; 2]);
        for (x, y) in (0..height).flat_map(|y| (120..width).map(move |x| (x, y))) {
            if matches(image.at(x, y).map(i32::from)) {
                min = [min[0].min(x), min[1].min(y)];
                max = [max[0].max(x), max[1].max(y)];
            }
        }
        assert!(min[0] <= max[0], "nothing matches");
        [max[0] - min[0] + 1, max[1] - min[1] + 1]
    }

    #[test]
    fn orthographic_views_have_no_foreshortening() {
        // The blue cube is 100 mm behind the red one, both from the front and from the top.
        let asm = assembly(vec![
            part("near", box_mesh([0.0; 3], [20.0; 3]), RED),
            part(
                "far",
                box_mesh([40.0, 100.0, -100.0], [60.0, 120.0, -80.0]),
                BLUE,
            ),
        ]);
        let is_red = |[r, _, b]: [i32; 3]| r > b + 50;
        for view in [ViewPreset::Front, ViewPreset::Top] {
            let sizes = |orthographic| {
                let opts = RenderOptions {
                    view,
                    orthographic,
                    show_grid: false,
                    ..RenderOptions::default()
                };
                let image = decode(&RENDERER.render_png(&asm, &opts).unwrap());
                (extent(&image, is_red), extent(&image, is_blue))
            };
            let (near, far) = sizes(true);
            // 20 of the 120 mm that fill the image up to the margin.
            let expected = 600.0 / 1.14 * 20.0 / 120.0;
            for (near, far) in near.into_iter().zip(far) {
                assert!(near.abs_diff(far) <= 1, "{near} and {far} in {view:?}");
                assert!((near as f32 - expected).abs() <= 3.0, "{near} in {view:?}");
            }
            let (near, far) = sizes(false);
            assert!(near[0] * 10 > far[0] * 12, "{near:?} and {far:?}");
        }
    }

    #[test]
    fn flat_faces_have_one_color_in_orthographic_views() {
        let opts = RenderOptions {
            orthographic: true,
            ..small()
        };
        let image = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        let bounds = cube().parts[0].mesh.bounds();
        let aspect = 322.0 / 240.0;
        let camera = OrbitCamera::from_preset_ortho(&ViewPreset::Iso, &bounds, aspect, true);
        let color = |x: f32, y: f32| {
            let ndc = camera
                .view_proj(aspect)
                .project_point3(Vec3::new(x, y, 20.0));
            let pixel = [(ndc.x + 1.0) * 161.0, (1.0 - ndc.y) * 120.0].map(|v| v as u32);
            image.at(pixel[0], pixel[1])
        };
        let center = color(10.0, 10.0);
        assert!(is_blue(center.map(i32::from)));
        for (x, y) in [(2.0, 2.0), (18.0, 2.0), (2.0, 18.0), (18.0, 18.0)] {
            assert_eq!(color(x, y), center, "at {x}, {y}");
        }
    }

    #[test]
    fn grid_stays_behind_the_bottom_of_a_part_in_orthographic_views() {
        for view in [ViewPreset::Top, ViewPreset::Bottom] {
            let mut opts = RenderOptions {
                view,
                orthographic: true,
                ..small()
            };
            let plain = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
            opts.show_grid = true;
            let grid = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
            for (x, y) in (60..180).flat_map(|y| (101..221).map(move |x| (x, y))) {
                assert_eq!(plain.at(x, y), grid.at(x, y), "{view:?} at {x}, {y}");
            }
            // The grid line along the right side of the cube goes on below it.
            assert!((264..269).any(|x| plain.at(x, 236) != grid.at(x, 236)));
        }
    }

    #[test]
    fn grid_does_not_show_through_a_cut() {
        // Sunk halfway into the build plate.
        let sunk = Pose::from_pos_euler_deg([0.0, 0.0, -10.0], [0.0; 3]);
        let mut opts = RenderOptions {
            pose_overrides: Some([("cube".to_owned(), sunk)].into()),
            ..cut_at(5.0, ViewPreset::Top)
        };
        let plain = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        opts.show_grid = true;
        let grid = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
        assert_ne!(plain.pixels, grid.pixels);
        for (x, y) in (60..180).flat_map(|y| (101..221).map(move |x| (x, y))) {
            assert_eq!(plain.at(x, y), grid.at(x, y), "at {x}, {y}");
        }
    }

    #[test]
    fn part_below_the_plane_is_not_cut() {
        for view in [ViewPreset::Top, ViewPreset::Iso] {
            let whole = RenderOptions { view, ..small() };
            let whole = decode(&RENDERER.render_png(&cube(), &whole).unwrap());
            let below = decode(&RENDERER.render_png(&cube(), &cut_at(25.0, view)).unwrap());
            // Two shaders draw these images, so the last bits may differ.
            let steps = whole.pixels.iter().zip(&below.pixels);
            let largest = steps.map(|(a, b)| a.abs_diff(*b)).max().unwrap();
            assert!(
                largest <= 2,
                "a plane above the cube changes the {} view by {largest}",
                view.name()
            );
        }
        // The plane touches the top face, which stays a face of the cube.
        let touched = RENDERER.render_png(&cube(), &cut_at(20.0, ViewPreset::Top));
        assert!(hatch_contrast(&decode(&touched.unwrap())) < 20);
    }

    #[test]
    fn overlapping_cuts_do_not_flicker() {
        let mut overlapping = cube();
        let last = box_mesh([-5.0, -5.0, 5.0], [15.0; 3]);
        overlapping.parts.push(part("last", last, RED));
        let opts = RenderOptions {
            section_plane: Some(SectionPlane::new([0.3, -0.2, 1.0], 11.0)),
            ..cut_at(0.0, ViewPreset::Top)
        };
        let image = decode(&RENDERER.render_png(&overlapping, &opts).unwrap());
        // Around the center of the view, which is inside both parts.
        for (x, y) in (100..140).flat_map(|y| (141..181).map(move |x| (x, y))) {
            let [r, _, b] = image.at(x, y);
            assert!(r > b, "the first part shows at {x}, {y}");
        }
    }

    #[test]
    fn cut_through_a_translucent_part_is_hatched() {
        let mut asm = cube();
        asm.parts[0].color[3] = 0.4;
        let contrast = |offset| {
            let opts = cut_at(offset, ViewPreset::Top);
            hatch_contrast(&decode(&RENDERER.render_png(&asm, &opts).unwrap()))
        };
        assert!(contrast(10.0) > 30, "hatch varies by {}", contrast(10.0));
        assert!(contrast(25.0) < 20, "flat top varies by {}", contrast(25.0));
    }

    /// A red block inside a translucent shell that reaches much further in +Y than in -Y, with an
    /// opaque screen in front of the left half when seen from the front.
    fn shell_with_contents() -> Assembly {
        let shell = box_mesh([-20.0, -10.0, 0.0], [20.0, 80.0, 40.0]);
        let load = box_mesh([-15.0, 0.0, 5.0], [15.0, 10.0, 35.0]);
        let screen = box_mesh([-20.0, -20.0, 0.0], [0.0, -15.0, 40.0]);
        assembly(vec![
            part("shell", shell, [0.7, 0.8, 0.9, 0.3]),
            part("screen", screen, [0.2, 0.5, 0.2, 1.0]),
            part("load", load, [0.9, 0.1, 0.1, 0.8]),
        ])
    }

    #[test]
    fn contents_of_a_translucent_shell_are_visible_from_both_sides() {
        let full = shell_with_contents();
        let mut empty = shell_with_contents();
        empty.parts.pop();
        let section = SectionPlane::new([0.0, 0.0, 1.0], 30.0);
        for section_plane in [None, Some(section)] {
            // The center of the shell is behind the block from the front, and before it from the
            // back.
            for (eye_y, right) in [(-150.0, 1.0), (180.0, -1.0)] {
                let opts = RenderOptions {
                    view: ViewPreset::Custom {
                        eye: [0.0, eye_y, 20.0],
                        target: [0.0, 5.0, 20.0],
                    },
                    section_plane,
                    ..small()
                };
                let with = decode(&RENDERER.render_png(&full, &opts).unwrap());
                let without = decode(&RENDERER.render_png(&empty, &opts).unwrap());
                let redness = |image: &Image, x: f32| {
                    let [r, _, b] = image.at((161.0 + 15.0 * x) as u32, 120).map(i32::from);
                    r - b
                };
                assert!(
                    redness(&with, right) > redness(&without, right) + 40,
                    "the shell hides its contents from y = {eye_y}: {} and {}",
                    redness(&with, right),
                    redness(&without, right)
                );
                if eye_y < 0.0 {
                    assert_eq!(
                        with.at(161 - 15, 120),
                        without.at(161 - 15, 120),
                        "the opaque screen hides the contents"
                    );
                }
            }
        }
    }

    #[test]
    fn head_on_views_have_no_invalid_pixels() {
        // The vertical field of view is fixed, so a tall image has very small pixels. Close to the
        // view axis, rounding can make the cosine between view and normal exceed 1.
        let [width, height] = [17, 4097];
        for step in 0..30 {
            let tilt = [step as f32 * 7.3, step as f32 * 3.1, step as f32 * 11.7];
            let mut block = part("block", box_mesh([-10.0; 3], [10.0; 3]), [1.0; 4]);
            block.initial_pose = Pose::from_pos_euler_deg([0.0; 3], tilt);
            let normal = block.initial_pose.to_mat4().transform_vector3(Vec3::Z);
            let opts = RenderOptions {
                view: ViewPreset::Custom {
                    eye: (normal * 40.0).to_array(),
                    target: [0.0; 3],
                },
                width,
                height,
                ..small()
            };
            let image = RENDERER.render_png(&assembly(vec![block]), &opts);
            let image = decode(&image.unwrap());
            // NaN is stored as black, while a lit white face is bright.
            for y in height / 2 - 8..=height / 2 + 8 {
                for x in 0..width {
                    let pixel = image.at(x, y);
                    assert!(pixel.iter().all(|&c| c > 90), "{pixel:?} at {tilt:?}");
                }
            }
        }
    }

    #[test]
    fn overhang_heatmap_accepts_faces_at_the_threshold() {
        // Block that widens upward, with sides tilted by `angle` from vertical.
        let hot = |angle: f32| {
            let mut mesh = box_mesh([-10.0, -10.0, 0.0], [10.0, 10.0, 10.0]);
            for p in mesh.positions.iter_mut().filter(|p| p[2] > 5.0) {
                let reach = 10.0 * angle.to_radians().tan();
                p[0] += p[0].signum() * reach;
                p[1] += p[1].signum() * reach;
            }
            let asm = assembly(vec![part("block", mesh, [0.6, 0.6, 0.6, 1.0])]);
            let opts = RenderOptions {
                view: ViewPreset::Front,
                overhang_heatmap: true,
                overhang_angle_deg: 45.0,
                ..small()
            };
            decode(&RENDERER.render_png(&asm, &opts).unwrap()).count(is_hot)
        };
        let gizmo = hot(30.0);
        assert_eq!(hot(45.0), gizmo);
        assert_eq!(hot(45.2), gizmo);
        assert!(hot(45.4) > gizmo + 1000);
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
    fn overhang_heatmap_colors_floating_slanted_start_pure_red_even_in_print_bed_pose() {
        // Part resting on the bed at z = 0..2 with a floating 40° slanted wedge (BELOW the 45°
        // threshold!) hanging at z = 12..20 with nothing underneath. Authored upside-down and
        // flipped upright into print orientation via `pose_overrides` on a `PrintBed` stage.
        let dz = 6.0_f32;
        let dy = dz * 40.0_f32.to_radians().tan();
        let mut mesh = box_mesh([-15.0, 10.0, 0.0], [15.0, 20.0, 2.0]);
        let base = mesh.positions.len() as u32;
        mesh.positions.extend([
            [-10.0, 0.0, 12.0],
            [-10.0, 0.0, 20.0],
            [-10.0, -dy, 20.0],
            [-10.0, -dy, 12.0 + dz],
            [10.0, 0.0, 12.0],
            [10.0, 0.0, 20.0],
            [10.0, -dy, 20.0],
            [10.0, -dy, 12.0 + dz],
        ]);
        mesh.indices.extend(
            [
                [0, 1, 5], [0, 5, 4],
                [1, 2, 6], [1, 6, 5],
                [2, 3, 7], [2, 7, 6],
                [3, 0, 4], [3, 4, 7],
                [0, 2, 1], [0, 3, 2],
                [4, 5, 6], [4, 6, 7],
            ]
            .into_iter()
            .map(|tri| tri.map(|i| i + base)),
        );
        // Flip 180° in designed pose, then flip back upright via `pose_overrides` on PrintBed.
        let mut p = part("wedge", mesh, [0.6, 0.6, 0.6, 1.0]);
        p.initial_pose = Pose::from_pos_euler_deg([0.0, 0.0, 20.0], [180.0, 0.0, 0.0]);
        let asm = assembly(vec![p]);
        let mut poses = std::collections::BTreeMap::new();
        poses.insert("wedge".into(), Pose::default());

        let opts = RenderOptions {
            view: ViewPreset::Custom {
                eye: [0.0, -25.0, -10.0],
                target: [0.0, -dy * 0.5, 14.0],
            },
            overhang_heatmap: true,
            overhang_angle_deg: 45.0,
            stage: crate::SceneStage::PrintBed {
                size_mm: [220.0, 220.0],
            },
            pose_overrides: Some(poses),
            show_gizmo: false,
            show_grid: false,
            ..small()
        };
        let img = decode(&RENDERER.render_png(&asm, &opts).unwrap());
        let is_pure_red = |rgb: [i32; 3]| rgb[0] > 170 && rgb[1] < 55 && rgb[2] < 55;
        let red_px = img.count(is_pure_red);
        assert!(
            red_px > 500,
            "expected floating 40° slanted underside to render pure red in PrintBed pose, got {red_px} red px"
        );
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
    fn contact_sheet_labels_can_be_chosen() {
        let opts = RenderOptions {
            show_grid: false,
            ..RenderOptions::default()
        };
        let below = ViewPreset::Custom {
            eye: [60.0, -80.0, -40.0],
            target: [0.0, 0.0, 14.0],
        };
        let labeled = |label| {
            let views = [(ViewPreset::Iso, "iso"), (below, label)];
            RENDERER
                .render_labeled_contact_sheet(&mushroom(), &views, &opts)
                .unwrap()
        };
        let named = RENDERER.render_contact_sheet(&mushroom(), &[ViewPreset::Iso, below], &opts);
        assert!(labeled("custom") == named.unwrap(), "views have their name");
        assert!(labeled("custom") != labeled("underside"));
        assert!(labeled("UNDERSIDE") == labeled("underside"));

        // Everything that the label adds is in the top left corner of the second cell.
        let blank = decode(&labeled(""));
        let area = |label| {
            let sheet = decode(&labeled(label));
            let changed: Vec<(u32, u32)> = (0..600)
                .flat_map(|y| (0..800).map(move |x| (x, y)))
                .filter(|&(x, y)| sheet.at(x, y) != blank.at(x, y))
                .collect();
            let xs = changed.iter().map(|p| p.0);
            let ys = changed.iter().map(|p| p.1);
            [
                xs.clone().min().unwrap(),
                xs.max().unwrap(),
                ys.clone().min().unwrap(),
                ys.max().unwrap(),
            ]
        };
        let [left, right, top, bottom] = area("UNDERSIDE");
        assert!((409..413).contains(&left) && (8..12).contains(&top));
        assert!((484..494).contains(&right) && (17..22).contains(&bottom));
        let [left, right, ..] = area(&"LONG LABEL ".repeat(9));
        assert!(
            left >= 409 && (700..792).contains(&right),
            "ends at {right}"
        );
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
        let hidden = error(RenderOptions {
            hidden_parts: ["cube".to_owned(), "lid".to_owned()].into(),
            ..small()
        });
        assert!(hidden.contains("cannot hide unknown part `lid`"));
        let opacity = |name: &str, opacity: f32| {
            error(RenderOptions {
                part_opacity_overrides: Some([(name.to_owned(), opacity)].into()),
                ..small()
            })
        };
        assert!(opacity("lid", 0.5).contains("unknown part `lid`"));
        for bad in [f32::NAN, f32::INFINITY] {
            let message = opacity("cube", bad);
            assert!(message.contains("opacity of part `cube`"), "{message}");
        }
        for width in [0, 1_000_000] {
            assert!(error(RenderOptions { width, ..small() }).contains("image size"));
        }
        RENDERER.render_png(&cube(), &small()).unwrap();
    }

    #[test]
    fn oversized_contact_sheets_are_rejected_up_front() {
        for (width, height) in [
            (1_000_000, 1_000_000),
            (u32::MAX, u32::MAX),
            (u32::MAX, 64),
            (64, u32::MAX),
        ] {
            let opts = RenderOptions {
                width,
                height,
                ..small()
            };
            let error = RENDERER
                .render_contact_sheet(&cube(), &ViewPreset::CONTACT_SHEET, &opts)
                .unwrap_err();
            assert!(format!("{error:#}").contains("image size"), "{error:#}");
        }

        // The cells of this sheet are small enough, but the sheet is not.
        let limit = RENDERER
            .with_gpu(|gpu| Ok(gpu.device.limits().max_texture_dimension_2d))
            .unwrap();
        let opts = RenderOptions {
            width: limit + 1,
            height: 64,
            ..small()
        };
        let sheet = RENDERER.render_contact_sheet(&cube(), &ViewPreset::CONTACT_SHEET, &opts);
        assert!(sheet.is_err());
    }

    #[test]
    fn image_size_is_limited_by_texture_and_buffer_size() {
        let limits = wgpu::Limits {
            max_texture_dimension_2d: 4096,
            max_buffer_size: 1 << 20,
            ..wgpu::Limits::default()
        };
        // 512 x 512 pixels of 4 bytes fill the buffer exactly.
        check_size([512, 512], &limits).unwrap();
        let error = check_size([512, 513], &limits).unwrap_err().to_string();
        assert!(error.contains("bytes"), "{error}");
        // Rows are padded to 256 bytes.
        check_size([1, 4096], &limits).unwrap();
        check_size([65, 2048], &limits).unwrap();
        assert!(check_size([65, 2049], &limits).is_err());
        assert!(check_size([4097, 1], &limits).is_err());
        assert!(check_size([0, 1], &limits).is_err());
    }

    /// The device of `renderer`, and a flag that tells it apart from any other.
    fn current_device(renderer: &OffscreenRenderer) -> (wgpu::Device, Arc<AtomicBool>) {
        renderer
            .with_gpu(|gpu| Ok((gpu.device.clone(), gpu.failed.clone())))
            .unwrap()
    }

    #[test]
    fn lost_device_is_replaced_before_the_next_render() {
        let renderer = OffscreenRenderer::new();
        let (device, id) = current_device(&renderer);
        renderer.render_png(&cube(), &small()).unwrap();
        let kept = current_device(&renderer).1;
        assert!(Arc::ptr_eq(&id, &kept), "a working device is kept");

        device.destroy();
        renderer.render_png(&cube(), &small()).unwrap();
        assert!(!Arc::ptr_eq(&id, &current_device(&renderer).1));
    }

    #[test]
    fn losing_the_device_during_a_render_is_an_error() {
        let renderer = OffscreenRenderer::new();
        let (asm, opts) = (cube(), small());
        let size = [opts.width, opts.height];
        for lose_before_upload in [true, false] {
            let result = renderer.with_gpu(|gpu| {
                if lose_before_upload {
                    gpu.device.destroy();
                }
                let meshes = gpu.upload(&asm, &opts)?;
                gpu.device.destroy();
                gpu.render(&asm, &meshes, &opts, &opts.view, size, None)
            });
            assert!(result.is_err());
            renderer.render_png(&asm, &opts).unwrap();
        }
    }

    #[test]
    fn uncaptured_error_does_not_panic_and_replaces_the_device() {
        let renderer = OffscreenRenderer::new();
        let (device, id) = current_device(&renderer);
        // Error scopes only see errors of their own thread, and there is none here.
        let _ = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("invalid"),
            size: 4,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::MAP_WRITE,
            mapped_at_creation: false,
        });
        renderer.render_png(&cube(), &small()).unwrap();
        assert!(!Arc::ptr_eq(&id, &current_device(&renderer).1));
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
        for orthographic in [false, true] {
            opts.orthographic = orthographic;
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
    }

    #[test]
    fn cells_and_separators_fill_the_sheet() {
        for (total, count) in [(800, 2), (601, 2), (1000, 3), (100, 1), (u32::MAX - 2, 7)] {
            let mut next = 0;
            for index in 0..count {
                let (start, length) = cell_span(total, count, index);
                assert_eq!(start, next);
                next = start + length + SEPARATOR_PX;
            }
            assert_eq!(next - SEPARATOR_PX, total);
        }
    }

    fn stressed(name: &str, severity: Vec<f32>) -> RenderOptions {
        RenderOptions {
            view: ViewPreset::Front,
            orthographic: true,
            stress_heatmap: Some([(name.to_owned(), severity)].into()),
            ..small()
        }
    }

    #[test]
    fn stress_heatmap_colors_each_triangle() {
        let low_and_high = stress_beyond(&cube().parts[0].mesh, 10.0);
        let opts = stressed("cube", low_and_high);
        for section_plane in [None, Some(SectionPlane::new([0.0, 0.0, 1.0], 19.5))] {
            let opts = RenderOptions {
                section_plane,
                ..opts.clone()
            };
            let image = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
            // The front is split from the bottom left to the top right corner.
            for (x, y) in (30..210).flat_map(|y| (71..251).map(move |x| (x, y))) {
                let above_diagonal = (240 - y) as i32 - (x as i32 - 41);
                let [r, _, b] = image.at(x, y).map(i32::from);
                if above_diagonal > 3 {
                    assert!(b > r + 60, "low stress at {x}, {y} is {r} {b}");
                } else if above_diagonal < -3 {
                    assert!(r > b + 60, "high stress at {x}, {y} is {r} {b}");
                }
            }
        }
    }

    #[test]
    fn stress_colors_run_from_blue_over_green_to_red() {
        let front = |severity: f32| {
            let opts = stressed("cube", vec![severity; 12]);
            let image = decode(&RENDERER.render_png(&cube(), &opts).unwrap());
            image.at(161, 120).map(i32::from)
        };
        let [r, g, b] = front(0.0);
        assert!(b > g + 40 && g > r + 20, "blue is {r} {g} {b}");
        let [r, g, b] = front(0.25);
        assert!(b > g && g > r + 80, "cyan is {r} {g} {b}");
        let [r, g, b] = front(0.5);
        assert!(g > r + 20 && r > b + 60, "green is {r} {g} {b}");
        let [r, g, b] = front(0.75);
        assert!(r > g + 60 && g > b + 40, "orange is {r} {g} {b}");
        let [r, g, b] = front(1.0);
        assert!(r > g + 100 && (g - b).abs() < 15, "red is {r} {g} {b}");

        // The scale is continuous, and ends at 0 and 1.
        let between = front(0.125);
        for (channel, (low, high)) in front(0.0).into_iter().zip(front(0.25)).enumerate() {
            assert!((low.min(high)..=low.max(high)).contains(&between[channel]));
        }
        assert_eq!(front(1.5), front(1.0));
        assert_eq!(front(-0.5), front(0.0));
    }

    #[test]
    fn stress_values_follow_the_triangles_of_the_mesh() {
        let clean = stress_beyond(&cube().parts[0].mesh, 10.0);
        let expected = RENDERER.render_png(&cube(), &stressed("cube", clean.clone()));

        // Triangles that are never drawn have a value as well.
        let mut broken = cube();
        let mut severity = clean;
        for (index, triangle) in [(0, [0, 0, 1]), (5, [0, 1, 999])] {
            broken.parts[0].mesh.indices.insert(index, triangle);
            severity.insert(index, 0.5);
        }
        let image = RENDERER.render_png(&broken, &stressed("cube", severity));
        assert!(image.unwrap() == expected.unwrap());
    }

    #[test]
    fn stressed_part_keeps_its_context_and_its_form() {
        let mut asm = cube();
        let other = box_mesh([40.0, 0.0, 0.0], [60.0, 20.0, 20.0]);
        asm.parts.push(part("other", other, RED));
        // Dark parts have light feature lines, which would disappear on the stress colors.
        asm.parts[0].color = [0.02, 0.02, 0.02, 1.0];
        let opts = RenderOptions {
            view: ViewPreset::Iso,
            ..stressed("cube", vec![0.5; 12])
        };
        let plain = RenderOptions {
            stress_heatmap: None,
            ..opts.clone()
        };
        let image = decode(&RENDERER.render_png(&asm, &opts).unwrap());
        let plain = decode(&RENDERER.render_png(&asm, &plain).unwrap());
        let is_red = |[r, _, b]: [i32; 3]| r > b + 50 && r > 80;
        let is_green = |[r, g, b]: [i32; 3]| g > r + 15 && r > b + 30;
        assert!(image.count(is_green) > plain.count(is_green) + 2000);
        for (x, y) in (0..240).flat_map(|y| (120..322).map(move |x| (x, y))) {
            let color = plain.at(x, y);
            if is_red(color.map(i32::from)) {
                assert_eq!(image.at(x, y), color, "the other part changes at {x}, {y}");
            }
        }

        // The faces have different brightness, with dark lines in between.
        let bounds = visible_bounds(&asm, &opts);
        let aspect = 322.0 / 240.0;
        let camera = OrbitCamera::from_preset_ortho(&ViewPreset::Iso, &bounds, aspect, true);
        let green = |point: [f32; 3], reach: u32| {
            let ndc = camera.view_proj(aspect).project_point3(Vec3::from(point));
            let [x, y] = [(ndc.x + 1.0) * 161.0, (1.0 - ndc.y) * 120.0].map(|v| v as u32);
            let image = &image;
            let around = (y - reach..=y + reach)
                .flat_map(|y| (x - reach..=x + reach).map(move |x| image.at(x, y)[1]));
            around.min().unwrap()
        };
        let (top, front) = (green([10.0, 10.0, 20.0], 0), green([10.0, 0.0, 10.0], 0));
        assert!(top > front + 10, "{top} {front}");
        assert!(green([10.0, 0.0, 20.0], 1) < 90, "the edge is dark");
    }

    #[test]
    fn stress_heatmap_must_fit_the_assembly() {
        let error = |name: &str, severity: Vec<f32>| {
            let opts = stressed(name, severity);
            let sheet = RENDERER.render_contact_sheet(&cube(), &ViewPreset::CONTACT_SHEET, &opts);
            let single = RENDERER.render_png(&cube(), &opts).unwrap_err();
            assert_eq!(sheet.unwrap_err().to_string(), single.to_string());
            single.to_string()
        };
        let unknown = error("lid", vec![0.0; 12]);
        assert!(unknown.contains("unknown part `lid`") && unknown.contains("cube"));
        for count in [0, 11, 13, 36] {
            let message = error("cube", vec![0.0; count]);
            let expected = format!("each of its 12 triangles, got {count}");
            assert!(message.contains(&expected), "{message}");
        }
        let mut severity = vec![0.0; 12];
        severity[7] = f32::NAN;
        let message = error("cube", severity);
        assert!(message.contains("got NaN for triangle 7"), "{message}");
    }

    /// A blue cube in front of a red one of the same size, when seen from the front.
    fn front_and_back() -> Assembly {
        let mut asm = cube();
        let back = box_mesh([0.0, 40.0, 0.0], [20.0, 60.0, 20.0]);
        asm.parts.push(part("back", back, RED));
        asm
    }

    #[test]
    fn hidden_parts_are_left_out() {
        let mut opts = RenderOptions {
            view: ViewPreset::Front,
            ..small()
        };
        let whole = decode(&RENDERER.render_png(&front_and_back(), &opts).unwrap());
        assert!(is_blue(whole.at(161, 120).map(i32::from)));

        opts.hidden_parts.insert("cube".to_owned());
        let image = RENDERER.render_png(&front_and_back(), &opts).unwrap();
        let [r, _, b] = decode(&image).at(161, 120).map(i32::from);
        assert!(r > b + 50, "the red cube shows, got {r} {b}");
        // Also without leaving any space for the hidden part.
        let mut alone = front_and_back();
        alone.parts.remove(0);
        opts.hidden_parts.clear();
        assert!(image == RENDERER.render_png(&alone, &opts).unwrap());

        opts.hidden_parts = ["cube".to_owned(), "back".to_owned()].into();
        let nothing = decode(&RENDERER.render_png(&front_and_back(), &opts).unwrap());
        assert!(nothing.at(161, 120).iter().all(|&c| c > 200));
    }

    #[test]
    fn opacity_overrides_show_what_is_behind() {
        let render = |opacity: Option<f32>, section_plane| {
            let opts = RenderOptions {
                view: ViewPreset::Front,
                part_opacity_overrides: opacity.map(|value| [("cube".to_owned(), value)].into()),
                section_plane,
                ..small()
            };
            RENDERER.render_png(&front_and_back(), &opts).unwrap()
        };
        let redness = |png: &[u8]| {
            let [r, _, b] = decode(png).at(161, 120).map(i32::from);
            r - b
        };
        assert!(redness(&render(None, None)) < -50);
        assert!(redness(&render(Some(0.3), None)) > 30, "red shows through");
        assert!(render(Some(1.0), None) == render(None, None));
        // Fainter parts let more through, up to those that are not there at all.
        let steps = [0.7, 0.3, 0.1, 0.0].map(|opacity| redness(&render(Some(opacity), None)));
        assert!(steps.is_sorted_by(|a, b| a < b), "{steps:?}");

        // That includes the cut surface, here in front of the center of the view.
        let cut = Some(SectionPlane::new([0.0, -1.0, 0.0], -10.0));
        let steps = [0.7, 0.3, 0.1, 0.0].map(|opacity| redness(&render(Some(opacity), cut)));
        assert!(steps.is_sorted_by(|a, b| a < b), "{steps:?}");
    }

    #[test]
    fn invisible_parts_only_keep_their_place() {
        let mut opts = RenderOptions {
            view: ViewPreset::Iso,
            part_opacity_overrides: Some([("cube".to_owned(), 0.0)].into()),
            ..small()
        };
        let bounds = visible_bounds(&front_and_back(), &opts);
        assert_eq!(bounds.min[1], 0.0);
        let image = decode(&RENDERER.render_png(&front_and_back(), &opts).unwrap());
        assert!(image.count(|[r, _, b]| r > b + 50) > 1000);

        // Without the red cube, there is nothing but the gizmo and the background.
        opts.hidden_parts.insert("back".to_owned());
        let empty = decode(&RENDERER.render_png(&front_and_back(), &opts).unwrap());
        opts.hidden_parts.insert("cube".to_owned());
        let hidden = decode(&RENDERER.render_png(&front_and_back(), &opts).unwrap());
        assert!(empty.pixels == hidden.pixels);
    }

    #[test]
    fn opaque_override_makes_a_payload_solid() {
        let mut asm = front_and_back();
        asm.parts[0].is_payload = true;
        let mut opts = RenderOptions {
            view: ViewPreset::Front,
            ..small()
        };
        let red = |asm: &Assembly, opts: &RenderOptions| {
            let image = decode(&RENDERER.render_png(asm, opts).unwrap());
            image.at(161, 120)[0]
        };
        let translucent = red(&asm, &opts);
        opts.part_opacity_overrides = Some([("cube".to_owned(), 1.0)].into());
        let solid = red(&asm, &opts);
        assert!(solid + 40 < translucent, "{solid} {translucent}");
        asm.parts.pop();
        assert!(
            red(&asm, &opts).abs_diff(solid) <= 3,
            "nothing shows through"
        );
    }
}
