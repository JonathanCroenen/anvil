//! GPU side of the renderer: pipelines, uploaded part meshes, per-frame buffers and targets.

use crate::frame::{Draw, FrameData, FrameUniform, ObjectUniform, initial_bounds};
use crate::geometry::{EdgeInstance, MeshVertex, build_part_geometry};
use crate::overlay::LineInstance;
use crate::wgpu;
use anvil_core::{Aabb3, Assembly};
use anyhow::{Result, ensure};
use bytemuck::Pod;
use std::num::NonZeroU64;
use wgpu::util::DeviceExt as _;

pub const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Sample count that WebGPU guarantees for [`COLOR_FORMAT`] and [`DEPTH_FORMAT`].
pub const MSAA_SAMPLES: u32 = 4;

const MESH_ATTRIBUTES: [wgpu::VertexAttribute; 3] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32];
const EDGE_ATTRIBUTES: [wgpu::VertexAttribute; 5] = wgpu::vertex_attr_array![
    0 => Float32x3, 1 => Float32x3, 2 => Float32x3, 3 => Float32x3, 4 => Float32
];
const LINE_ATTRIBUTES: [wgpu::VertexAttribute; 4] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x4, 3 => Float32];

fn vertex_layout<T>(
    step_mode: wgpu::VertexStepMode,
    attributes: &[wgpu::VertexAttribute],
) -> wgpu::VertexBufferLayout<'_> {
    wgpu::VertexBufferLayout {
        array_stride: size_of::<T>() as u64,
        step_mode,
        attributes,
    }
}

/// Replaces the color only where the target alpha is 1. Opaque surfaces write alpha 1, except cut
/// surfaces, which nothing that remains of the model can be in front of.
const UNLESS_CUT: wgpu::BlendState = wgpu::BlendState {
    color: wgpu::BlendComponent {
        src_factor: wgpu::BlendFactor::DstAlpha,
        dst_factor: wgpu::BlendFactor::OneMinusDstAlpha,
        operation: wgpu::BlendOperation::Add,
    },
    alpha: wgpu::BlendComponent {
        src_factor: wgpu::BlendFactor::Zero,
        dst_factor: wgpu::BlendFactor::One,
        operation: wgpu::BlendOperation::Add,
    },
};

/// Pipelines for solids, which exist once for whole parts and once for parts cut by a section
/// plane.
struct SolidPipelines {
    opaque: wgpu::RenderPipeline,
    /// Fills depth only, so that a translucent part shows just its nearest surface.
    prepass: wgpu::RenderPipeline,
    translucent: wgpu::RenderPipeline,
    /// Feature lines of opaque parts.
    edges: wgpu::RenderPipeline,
    /// Feature lines of translucent parts, and outlines of cut surfaces.
    blended_edges: wgpu::RenderPipeline,
}

/// Render pipelines shared by the offscreen renderer and the interactive viewport.
pub struct CadPipeline {
    sample_count: u32,
    frame_layout: wgpu::BindGroupLayout,
    object_layout: wgpu::BindGroupLayout,
    backdrop: wgpu::RenderPipeline,
    whole: SolidPipelines,
    section: SolidPipelines,
    grid: wgpu::RenderPipeline,
    scene_lines: wgpu::RenderPipeline,
    overlay_lines: wgpu::RenderPipeline,
}

impl CadPipeline {
    /// `sample_count` is 1 or [`MSAA_SAMPLES`].
    pub fn new(device: &wgpu::Device, sample_count: u32) -> Self {
        let module = device.create_shader_module(wgpu::include_wgsl!("shader.wgsl"));
        let uniform_layout = |label, size, has_dynamic_offset| {
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some(label),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset,
                        min_binding_size: NonZeroU64::new(size as u64),
                    },
                    count: None,
                }],
            })
        };
        let frame_layout = uniform_layout("anvil frame", size_of::<FrameUniform>(), false);
        let object_layout = uniform_layout("anvil object", size_of::<ObjectUniform>(), true);
        let frame_only = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("anvil frame"),
            bind_group_layouts: &[Some(&frame_layout)],
            immediate_size: 0,
        });
        let frame_and_object = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("anvil frame and object"),
            bind_group_layouts: &[Some(&frame_layout), Some(&object_layout)],
            immediate_size: 0,
        });

        let build = |spec: PipelineSpec<'_>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(spec.fragment),
                layout: Some(spec.layout),
                vertex: wgpu::VertexState {
                    module: &module,
                    entry_point: Some(spec.vertex),
                    compilation_options: Default::default(),
                    buffers: spec.buffers,
                },
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(spec.depth_write),
                    depth_compare: Some(spec.depth_compare),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: sample_count,
                    ..Default::default()
                },
                fragment: Some(wgpu::FragmentState {
                    module: &module,
                    entry_point: Some(spec.fragment),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: COLOR_FORMAT,
                        blend: spec.blend,
                        write_mask: spec.write_mask,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };

        let mesh_buffers = [Some(vertex_layout::<MeshVertex>(
            wgpu::VertexStepMode::Vertex,
            &MESH_ATTRIBUTES,
        ))];
        let edge_buffers = [Some(vertex_layout::<EdgeInstance>(
            wgpu::VertexStepMode::Instance,
            &EDGE_ATTRIBUTES,
        ))];
        let line_buffers = [Some(vertex_layout::<LineInstance>(
            wgpu::VertexStepMode::Instance,
            &LINE_ATTRIBUTES,
        ))];

        let solids = |solid_fragment, edge_fragment| {
            let solid = PipelineSpec {
                layout: &frame_and_object,
                vertex: "vs_solid",
                fragment: solid_fragment,
                buffers: &mesh_buffers,
                blend: None,
                write_mask: wgpu::ColorWrites::ALL,
                depth_write: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
            };
            let edge = PipelineSpec {
                vertex: "vs_edge",
                fragment: edge_fragment,
                buffers: &edge_buffers,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                depth_write: false,
                ..solid
            };
            SolidPipelines {
                opaque: build(solid),
                prepass: build(PipelineSpec {
                    write_mask: wgpu::ColorWrites::empty(),
                    ..solid
                }),
                translucent: build(PipelineSpec {
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    depth_write: false,
                    ..solid
                }),
                edges: build(PipelineSpec {
                    blend: Some(UNLESS_CUT),
                    ..edge
                }),
                blended_edges: build(edge),
            }
        };
        let blended = PipelineSpec {
            layout: &frame_only,
            vertex: "vs_grid",
            fragment: "fs_grid",
            buffers: &[],
            blend: Some(wgpu::BlendState::ALPHA_BLENDING),
            write_mask: wgpu::ColorWrites::ALL,
            depth_write: false,
            depth_compare: wgpu::CompareFunction::LessEqual,
        };

        Self {
            sample_count,
            backdrop: build(PipelineSpec {
                vertex: "vs_screen",
                fragment: "fs_backdrop",
                blend: None,
                depth_compare: wgpu::CompareFunction::Always,
                ..blended
            }),
            whole: solids("fs_solid", "fs_edge"),
            section: solids("fs_solid_section", "fs_edge_section"),
            grid: build(blended),
            scene_lines: build(PipelineSpec {
                vertex: "vs_scene_line",
                fragment: "fs_line",
                buffers: &line_buffers,
                blend: Some(UNLESS_CUT),
                ..blended
            }),
            overlay_lines: build(PipelineSpec {
                vertex: "vs_overlay_line",
                fragment: "fs_line",
                buffers: &line_buffers,
                depth_compare: wgpu::CompareFunction::Always,
                ..blended
            }),
            frame_layout,
            object_layout,
        }
    }

    /// Records the full scene into `targets`.
    pub(crate) fn encode(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        targets: &RenderTargets,
        meshes: &SceneMeshes,
        buffers: &FrameBuffers,
        data: &FrameData,
    ) {
        let (view, resolve_target) = match &targets.multisampled {
            Some(multisampled) => (multisampled, Some(&targets.color_view)),
            None => (&targets.color_view, None),
        };
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("anvil scene"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view,
                depth_slice: None,
                resolve_target,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                    store: if resolve_target.is_some() {
                        wgpu::StoreOp::Discard
                    } else {
                        wgpu::StoreOp::Store
                    },
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &targets.depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            ..Default::default()
        });

        let solids = if data.section {
            &self.section
        } else {
            &self.whole
        };
        let split = data.draws.partition_point(|d| !d.translucent);
        let (opaque, translucent) = data.draws.split_at(split);

        pass.set_bind_group(0, &buffers.frame_group, &[]);
        pass.set_pipeline(&self.backdrop);
        pass.draw(0..3, 0..1);

        pass.set_pipeline(&solids.opaque);
        for draw in opaque {
            buffers.bind_object(&mut pass, draw);
            draw_mesh(&mut pass, meshes, draw);
        }
        if data.show_grid {
            pass.set_pipeline(&self.grid);
            pass.draw(0..6, 0..1);
        }
        draw_lines(&mut pass, &self.scene_lines, &buffers.scene_lines);
        pass.set_pipeline(&solids.edges);
        for draw in opaque {
            buffers.bind_object(&mut pass, draw);
            draw_edges(&mut pass, meshes, draw);
        }
        pass.set_pipeline(&solids.blended_edges);
        for draw in opaque {
            buffers.bind_object(&mut pass, draw);
            draw_contour(&mut pass, buffers, draw);
        }

        for draw in translucent {
            buffers.bind_object(&mut pass, draw);
            pass.set_pipeline(&solids.prepass);
            draw_mesh(&mut pass, meshes, draw);
            pass.set_pipeline(&solids.translucent);
            draw_mesh(&mut pass, meshes, draw);
            pass.set_pipeline(&solids.blended_edges);
            draw_edges(&mut pass, meshes, draw);
            draw_contour(&mut pass, buffers, draw);
        }
        draw_lines(&mut pass, &self.overlay_lines, &buffers.overlay_lines);
    }
}

#[derive(Clone, Copy)]
struct PipelineSpec<'a> {
    layout: &'a wgpu::PipelineLayout,
    vertex: &'a str,
    fragment: &'a str,
    buffers: &'a [Option<wgpu::VertexBufferLayout<'a>>],
    blend: Option<wgpu::BlendState>,
    write_mask: wgpu::ColorWrites,
    depth_write: bool,
    depth_compare: wgpu::CompareFunction,
}

fn draw_mesh(pass: &mut wgpu::RenderPass<'_>, meshes: &SceneMeshes, draw: &Draw) {
    if let Some(vertices) = &meshes.parts[draw.part].vertices {
        pass.set_vertex_buffer(0, vertices.buffer.slice(..));
        pass.draw(0..vertices.count, 0..1);
    }
}

fn draw_edges(pass: &mut wgpu::RenderPass<'_>, meshes: &SceneMeshes, draw: &Draw) {
    if let Some(edges) = &meshes.parts[draw.part].edges {
        pass.set_vertex_buffer(0, edges.buffer.slice(..));
        pass.draw(0..6, 0..edges.count);
    }
}

fn draw_contour(pass: &mut wgpu::RenderPass<'_>, buffers: &FrameBuffers, draw: &Draw) {
    if let Some(contours) = &buffers.contours
        && !draw.contour.is_empty()
    {
        pass.set_vertex_buffer(0, contours.buffer.slice(..));
        pass.draw(0..6, draw.contour.clone());
    }
}

fn draw_lines(
    pass: &mut wgpu::RenderPass<'_>,
    pipeline: &wgpu::RenderPipeline,
    lines: &Option<CountedBuffer>,
) {
    if let Some(lines) = lines {
        pass.set_pipeline(pipeline);
        pass.set_vertex_buffer(0, lines.buffer.slice(..));
        pass.draw(0..6, 0..lines.count);
    }
}

struct CountedBuffer {
    buffer: wgpu::Buffer,
    count: u32,
}

impl CountedBuffer {
    /// `None` for an empty slice.
    fn new<T: Pod>(device: &wgpu::Device, label: &str, items: &[T]) -> Result<Option<Self>> {
        if items.is_empty() {
            return Ok(None);
        }
        let bytes: &[u8] = bytemuck::cast_slice(items);
        let limit = device.limits().max_buffer_size;
        ensure!(
            bytes.len() as u64 <= limit,
            "{label} needs {} bytes, but this GPU allows {limit} per buffer",
            bytes.len()
        );
        Ok(Some(Self {
            buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: bytes,
                usage: wgpu::BufferUsages::VERTEX,
            }),
            count: items.len() as u32,
        }))
    }
}

struct PartMesh {
    vertices: Option<CountedBuffer>,
    edges: Option<CountedBuffer>,
}

/// Uploaded meshes of one assembly, in part order.
pub(crate) struct SceneMeshes {
    parts: Vec<PartMesh>,
    pub initial: Vec<Aabb3>,
}

impl SceneMeshes {
    pub fn upload(device: &wgpu::Device, assembly: &Assembly) -> Result<Self> {
        let parts = assembly
            .parts
            .iter()
            .map(|part| {
                let geometry = build_part_geometry(part);
                let label = |kind| format!("{} of part `{}`", kind, part.name);
                Ok(PartMesh {
                    vertices: CountedBuffer::new(device, &label("mesh"), &geometry.vertices)?,
                    edges: CountedBuffer::new(device, &label("edges"), &geometry.edges)?,
                })
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            parts,
            initial: initial_bounds(assembly),
        })
    }
}

/// Uniforms and line art of one frame.
pub(crate) struct FrameBuffers {
    frame_group: wgpu::BindGroup,
    object_group: wgpu::BindGroup,
    object_stride: u32,
    contours: Option<CountedBuffer>,
    scene_lines: Option<CountedBuffer>,
    overlay_lines: Option<CountedBuffer>,
}

impl FrameBuffers {
    pub fn new(device: &wgpu::Device, pipeline: &CadPipeline, data: &FrameData) -> Result<Self> {
        let alignment = device.limits().min_uniform_buffer_offset_alignment as usize;
        let object_size = size_of::<ObjectUniform>();
        let stride = object_size.next_multiple_of(alignment);
        let mut objects = vec![0_u8; stride * data.objects.len().max(1)];
        for (slot, object) in objects.chunks_exact_mut(stride).zip(&data.objects) {
            slot[..object_size].copy_from_slice(bytemuck::bytes_of(object));
        }

        let uniform_group = |label, layout, contents: &[u8], size: usize| {
            let buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents,
                usage: wgpu::BufferUsages::UNIFORM,
            });
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: &buffer,
                        offset: 0,
                        size: NonZeroU64::new(size as u64),
                    }),
                }],
            })
        };
        Ok(Self {
            frame_group: uniform_group(
                "anvil frame",
                &pipeline.frame_layout,
                bytemuck::bytes_of(&data.frame),
                size_of::<FrameUniform>(),
            ),
            object_group: uniform_group(
                "anvil objects",
                &pipeline.object_layout,
                &objects,
                object_size,
            ),
            object_stride: stride as u32,
            contours: CountedBuffer::new(device, "section contours", &data.contours)?,
            scene_lines: CountedBuffer::new(device, "origin axes", &data.scene_lines)?,
            overlay_lines: CountedBuffer::new(device, "overlay lines", &data.overlay_lines)?,
        })
    }

    fn bind_object(&self, pass: &mut wgpu::RenderPass<'_>, draw: &Draw) {
        let offset = draw.part as u32 * self.object_stride;
        pass.set_bind_group(1, &self.object_group, &[offset]);
    }
}

/// Color and depth textures of one view.
pub(crate) struct RenderTargets {
    pub size: [u32; 2],
    /// Single-sampled result. Its alpha channel is not meaningful.
    pub color: wgpu::Texture,
    pub color_view: wgpu::TextureView,
    multisampled: Option<wgpu::TextureView>,
    depth: wgpu::TextureView,
}

impl RenderTargets {
    /// `usage` is added to the result texture, on top of being a render target.
    pub fn new(
        device: &wgpu::Device,
        pipeline: &CadPipeline,
        size: [u32; 2],
        usage: wgpu::TextureUsages,
    ) -> Self {
        let texture = |label, format, sample_count, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d {
                    width: size[0],
                    height: size[1],
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: usage | wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            })
        };
        let none = wgpu::TextureUsages::empty();
        let samples = pipeline.sample_count;
        let color = texture("anvil color", COLOR_FORMAT, 1, usage);
        Self {
            size,
            color_view: color.create_view(&Default::default()),
            color,
            multisampled: (samples > 1).then(|| {
                texture("anvil multisampled color", COLOR_FORMAT, samples, none)
                    .create_view(&Default::default())
            }),
            depth: texture("anvil depth", DEPTH_FORMAT, samples, none)
                .create_view(&Default::default()),
        }
    }
}
