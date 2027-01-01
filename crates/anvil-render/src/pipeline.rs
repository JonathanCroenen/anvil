//! GPU side of the renderer: pipelines, uploaded part meshes, per-frame buffers and targets.

use crate::camera::{RenderOptions, SceneStage};
use crate::frame::{
    Draw, FrameData, FrameUniform, ObjectUniform, initial_bounds, part_stress, part_stress_field,
};
use crate::geometry::{EdgeInstance, MeshVertex, build_part_geometry_at, transformed_bounds};
use crate::overlay::LineInstance;
use crate::wgpu;
use anvil_core::{Aabb3, Assembly, Part, StressField};
use anyhow::{Context as _, Result, ensure};
use bytemuck::Pod;
use std::num::NonZeroU64;

pub const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
/// The stencil finds the pixels that show a cut surface.
pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth24PlusStencil8;
/// Preferred sample count, see [`supported_samples`].
pub const MSAA_SAMPLES: u32 = 4;
/// Stencil value for "outside", in the middle of the range so that the count can go both ways.
const STENCIL_OUTSIDE: u32 = 128;
/// Stress value of a vertex that shows the color of its part.
const NO_STRESS: f32 = -1.0;

/// [`MSAA_SAMPLES`] where `adapter` can render to [`COLOR_FORMAT`] and [`DEPTH_FORMAT`] with that
/// many samples, and otherwise 1.
pub fn supported_samples(adapter: &wgpu::Adapter) -> u32 {
    samples_for(|format| adapter.get_texture_format_features(format).flags)
}

fn samples_for(features: impl Fn(wgpu::TextureFormat) -> wgpu::TextureFormatFeatureFlags) -> u32 {
    let multisampled = [COLOR_FORMAT, DEPTH_FORMAT]
        .into_iter()
        .all(|format| features(format).sample_count_supported(MSAA_SAMPLES));
    if multisampled { MSAA_SAMPLES } else { 1 }
}

const MESH_ATTRIBUTES: [wgpu::VertexAttribute; 4] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3, 3 => Float32];
const STRESS_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![4 => Float32];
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
    /// Fills depth only.
    prepass: wgpu::RenderPipeline,
    translucent: wgpu::RenderPipeline,
    /// Feature lines of opaque parts.
    edges: wgpu::RenderPipeline,
    /// Feature lines of translucent parts, and outlines of cut surfaces.
    blended_edges: wgpu::RenderPipeline,
}

/// Pipelines that close solids where the section plane opens them.
struct CutPipelines {
    /// Counts the remaining surfaces of a part in the stencil.
    count: wgpu::RenderPipeline,
    /// Draw the cut surface where the count says so, and reset the stencil for the next part.
    opaque: wgpu::RenderPipeline,
    translucent: wgpu::RenderPipeline,
    depth_only: wgpu::RenderPipeline,
}

/// Render pipelines shared by the offscreen renderer and the interactive viewport.
pub struct CadPipeline {
    sample_count: u32,
    frame_layout: wgpu::BindGroupLayout,
    object_layout: wgpu::BindGroupLayout,
    backdrop: wgpu::RenderPipeline,
    whole: SolidPipelines,
    section: SolidPipelines,
    cut: CutPipelines,
    erase_depth: wgpu::RenderPipeline,
    grid: wgpu::RenderPipeline,
    scene_lines: wgpu::RenderPipeline,
    overlay_lines: wgpu::RenderPipeline,
}

impl CadPipeline {
    /// `sample_count` is 1 or [`MSAA_SAMPLES`], see [`supported_samples`].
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
                    stencil: spec.stencil.cloned().unwrap_or_default(),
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

        let mesh_buffers = [
            Some(vertex_layout::<MeshVertex>(
                wgpu::VertexStepMode::Vertex,
                &MESH_ATTRIBUTES,
            )),
            Some(vertex_layout::<f32>(
                wgpu::VertexStepMode::Vertex,
                &STRESS_ATTRIBUTES,
            )),
        ];
        let edge_buffers = [Some(vertex_layout::<EdgeInstance>(
            wgpu::VertexStepMode::Instance,
            &EDGE_ATTRIBUTES,
        ))];
        let line_buffers = [Some(vertex_layout::<LineInstance>(
            wgpu::VertexStepMode::Instance,
            &LINE_ATTRIBUTES,
        ))];

        let solid = PipelineSpec {
            layout: &frame_and_object,
            vertex: "vs_solid",
            fragment: "fs_solid",
            buffers: &mesh_buffers,
            blend: None,
            write_mask: wgpu::ColorWrites::ALL,
            depth_write: true,
            depth_compare: wgpu::CompareFunction::LessEqual,
            stencil: None,
        };
        let solids = |solid_fragment, edge_fragment| {
            let solid = PipelineSpec {
                fragment: solid_fragment,
                ..solid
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
        let cut = PipelineSpec {
            vertex: "vs_cut",
            fragment: "fs_cut",
            buffers: &[],
            stencil: Some(&CUT_STENCIL),
            ..solid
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
            stencil: None,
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
            cut: CutPipelines {
                count: build(PipelineSpec {
                    fragment: "fs_cut_count",
                    write_mask: wgpu::ColorWrites::empty(),
                    depth_write: false,
                    depth_compare: wgpu::CompareFunction::Always,
                    stencil: Some(&COUNT_STENCIL),
                    ..solid
                }),
                opaque: build(cut),
                translucent: build(PipelineSpec {
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    ..cut
                }),
                depth_only: build(PipelineSpec {
                    write_mask: wgpu::ColorWrites::empty(),
                    ..cut
                }),
            },
            erase_depth: build(PipelineSpec {
                fragment: "fs_erase_depth",
                write_mask: wgpu::ColorWrites::empty(),
                depth_compare: wgpu::CompareFunction::Always,
                ..solid
            }),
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
                stencil_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(STENCIL_OUTSIDE),
                    store: wgpu::StoreOp::Discard,
                }),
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

        // Draws the surfaces of a part, and its cut surface where the section plane shows one.
        let draw_solid = |pass: &mut wgpu::RenderPass<'_>, draw: &Draw, surfaces, cut| {
            buffers.bind_object(pass, draw);
            pass.set_pipeline(surfaces);
            draw_mesh(pass, meshes, draw);
            if data.shows_cut {
                pass.set_pipeline(&self.cut.count);
                draw_mesh(pass, meshes, draw);
                pass.set_pipeline(cut);
                pass.draw(0..6, 0..1);
            }
        };

        pass.set_stencil_reference(STENCIL_OUTSIDE);
        pass.set_bind_group(0, &buffers.frame_group, &[]);
        pass.set_pipeline(&self.backdrop);
        pass.draw(0..3, 0..1);

        for draw in opaque {
            draw_solid(&mut pass, draw, &solids.opaque, &self.cut.opaque);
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

        for (i, draw) in translucent.iter().enumerate() {
            // With its depth in place, a translucent part shows just its nearest surface.
            draw_solid(&mut pass, draw, &solids.prepass, &self.cut.translucent);
            pass.set_pipeline(&solids.translucent);
            draw_mesh(&mut pass, meshes, draw);
            pass.set_pipeline(&solids.blended_edges);
            draw_edges(&mut pass, meshes, draw);
            draw_contour(&mut pass, buffers, draw);

            // Only opaque parts may hide the next translucent part, so the depth buffer goes back
            // to what they left in it.
            if i + 1 < translucent.len() {
                pass.set_pipeline(&self.erase_depth);
                draw_mesh(&mut pass, meshes, draw);
                for draw in opaque {
                    draw_solid(&mut pass, draw, &solids.prepass, &self.cut.depth_only);
                }
            }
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
    stencil: Option<&'a wgpu::StencilState>,
}

/// Adds one per back face and subtracts one per front face, whether hidden or not.
const COUNT_STENCIL: wgpu::StencilState = {
    const fn count(pass_op: wgpu::StencilOperation) -> wgpu::StencilFaceState {
        wgpu::StencilFaceState {
            compare: wgpu::CompareFunction::Always,
            fail_op: wgpu::StencilOperation::Keep,
            depth_fail_op: wgpu::StencilOperation::Keep,
            pass_op,
        }
    }
    wgpu::StencilState {
        front: count(wgpu::StencilOperation::DecrementClamp),
        back: count(wgpu::StencilOperation::IncrementClamp),
        read_mask: 0xff,
        write_mask: 0xff,
    }
};

/// Passes where the count is above [`STENCIL_OUTSIDE`], and resets it everywhere.
const CUT_STENCIL: wgpu::StencilState = {
    const FACE: wgpu::StencilFaceState = wgpu::StencilFaceState {
        compare: wgpu::CompareFunction::Less,
        fail_op: wgpu::StencilOperation::Replace,
        depth_fail_op: wgpu::StencilOperation::Replace,
        pass_op: wgpu::StencilOperation::Replace,
    };
    wgpu::StencilState {
        front: FACE,
        back: FACE,
        read_mask: 0xff,
        write_mask: 0xff,
    }
};

fn draw_mesh(pass: &mut wgpu::RenderPass<'_>, meshes: &SceneMeshes, draw: &Draw) {
    let part = &meshes.parts[draw.part];
    let (vertices, stress) = match &part.stress {
        Some(stress) => (
            stress.field_vertices.as_ref().or(part.vertices.as_ref()),
            stress.vertices.as_ref(),
        ),
        None => (part.vertices.as_ref(), meshes.no_stress.as_ref()),
    };
    if let (Some(vertices), Some(stress)) = (vertices, stress) {
        pass.set_vertex_buffer(0, vertices.buffer.slice(..));
        pass.set_vertex_buffer(1, stress.buffer.slice(..));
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

/// Creates a buffer filled with `contents`, whose size must be a multiple of four. Fails when the
/// GPU is out of memory or lost.
fn filled_buffer(
    device: &wgpu::Device,
    label: &str,
    contents: &[u8],
    usage: wgpu::BufferUsages,
) -> Result<wgpu::Buffer> {
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: contents.len() as u64,
        usage,
        mapped_at_creation: true,
    });
    buffer
        .get_mapped_range_mut(..)
        .with_context(|| format!("cannot allocate {label} on the GPU"))?
        .copy_from_slice(contents);
    buffer.unmap();
    Ok(buffer)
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
            buffer: filled_buffer(device, label, bytes, wgpu::BufferUsages::VERTEX)?,
            count: items.len() as u32,
        }))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct OverhangKey {
    rotation: [u32; 4],
    pos_z: u32,
    min_z: u32,
}

impl OverhangKey {
    fn new(rotation: [f32; 4], pos_z: f32, min_z: f32) -> Self {
        Self {
            rotation: rotation.map(f32::to_bits),
            pos_z: pos_z.to_bits(),
            min_z: min_z.to_bits(),
        }
    }
}

struct PartMesh {
    vertices: Option<CountedBuffer>,
    /// See [`PartGeometry::sources`].
    ///
    /// [`PartGeometry::sources`]: crate::geometry::PartGeometry::sources
    sources: Vec<u32>,
    edges: Option<CountedBuffer>,
    overhang_key: OverhangKey,
    stress: Option<PartStress>,
}

enum StressSource {
    Triangles(Vec<f32>),
    Field(StressField),
}

/// Uploaded stress colors (and optional subdivided display mesh) of one part.
struct PartStress {
    source: StressSource,
    /// Optional subdivided display mesh overriding [`PartMesh::vertices`] for smooth gradients.
    field_vertices: Option<CountedBuffer>,
    /// One value per drawn vertex (`field_vertices` when present, otherwise `PartMesh::vertices`).
    vertices: Option<CountedBuffer>,
}

impl PartStress {
    fn upload(
        device: &wgpu::Device,
        part: &Part,
        sources: &[u32],
        severity: &[f32],
    ) -> Result<Self> {
        let vertices: Vec<f32> = sources
            .iter()
            .map(|&triangle| severity[triangle as usize])
            .map(|value| {
                if value.is_nan() {
                    NO_STRESS
                } else {
                    value.clamp(0.0, 1.0)
                }
            })
            .flat_map(|value| [value; 3])
            .collect();
        let label = format!("stress of part `{}`", part.name);
        Ok(Self {
            source: StressSource::Triangles(severity.to_vec()),
            field_vertices: None,
            vertices: CountedBuffer::new(device, &label, &vertices)?,
        })
    }

    fn upload_field(device: &wgpu::Device, part: &Part, field: &StressField) -> Result<Self> {
        let mesh_verts: Vec<MeshVertex> = field
            .positions
            .iter()
            .zip(&field.normals)
            .map(|(&position, &normal)| MeshVertex {
                position,
                normal,
                face_normal: normal,
                overhang_deg: 0.0,
            })
            .collect();
        let stress_verts: Vec<f32> = field
            .severity
            .iter()
            .map(|&value| {
                if value.is_nan() {
                    NO_STRESS
                } else {
                    value.clamp(0.0, 1.0)
                }
            })
            .collect();
        let mesh_label = format!("stress mesh of part `{}`", part.name);
        let stress_label = format!("stress field of part `{}`", part.name);
        Ok(Self {
            source: StressSource::Field(field.clone()),
            field_vertices: CountedBuffer::new(device, &mesh_label, &mesh_verts)?,
            vertices: CountedBuffer::new(device, &stress_label, &stress_verts)?,
        })
    }

    fn matches_triangles(&self, severity: &[f32]) -> bool {
        fn bits(s: &[f32]) -> &[u32] {
            bytemuck::cast_slice(s)
        }
        matches!(&self.source, StressSource::Triangles(cur) if bits(cur) == bits(severity))
    }

    fn matches_field(&self, field: &StressField) -> bool {
        fn bits(s: &[f32]) -> &[u32] {
            bytemuck::cast_slice(s)
        }
        fn vec3_bits(s: &[[f32; 3]]) -> &[u32] {
            bytemuck::cast_slice(s)
        }
        matches!(
            &self.source,
            StressSource::Field(cur)
                if vec3_bits(&cur.positions) == vec3_bits(&field.positions)
                    && vec3_bits(&cur.normals) == vec3_bits(&field.normals)
                    && bits(&cur.severity) == bits(&field.severity)
        )
    }
}

/// Uploaded meshes of one assembly, in part order.
pub(crate) struct SceneMeshes {
    parts: Vec<PartMesh>,
    /// Bound in place of [`PartStress::vertices`] for parts without stress colors, and as long as
    /// the largest of them needs.
    no_stress: Option<CountedBuffer>,
    pub initial: Vec<Aabb3>,
}

impl SceneMeshes {
    /// Uploads the parts without stress colors, which [`Self::update_stress`] adds.
    pub fn upload(device: &wgpu::Device, assembly: &Assembly) -> Result<Self> {
        let initial = initial_bounds(assembly);
        let parts: Vec<PartMesh> = assembly
            .parts
            .iter()
            .zip(&initial)
            .map(|(part, bounds)| {
                let pose_mat = part.initial_pose.to_mat4();
                let min_z = bounds.min[2];
                let geometry = build_part_geometry_at(part, &pose_mat, min_z);
                let label = |kind| format!("{} of part `{}`", kind, part.name);
                Ok(PartMesh {
                    vertices: CountedBuffer::new(device, &label("mesh"), &geometry.vertices)?,
                    sources: geometry.sources,
                    edges: CountedBuffer::new(device, &label("edges"), &geometry.edges)?,
                    overhang_key: OverhangKey::new(
                        part.initial_pose.rotation,
                        part.initial_pose.position[2],
                        min_z,
                    ),
                    stress: None,
                })
            })
            .collect::<Result<_>>()?;
        let largest = parts.iter().map(|part| part.sources.len() * 3).max();
        let no_stress = vec![NO_STRESS; largest.unwrap_or(0)];
        Ok(Self {
            no_stress: CountedBuffer::new(device, "stress of plain parts", &no_stress)?,
            parts,
            initial,
        })
    }

    /// Re-bakes per-vertex effective overhang angles (including mid-air floating-start detection)
    /// whenever `opts.overhang_heatmap` is enabled and a part's active pose or bed plane differs
    /// from what was last uploaded.
    pub fn update_overhangs(
        &mut self,
        device: &wgpu::Device,
        assembly: &Assembly,
        opts: &RenderOptions,
    ) -> Result<bool> {
        if !opts.overhang_heatmap {
            return Ok(false);
        }
        let shared_bed_z = (matches!(opts.stage, SceneStage::PrintBed { .. })
            && opts.pose_overrides.is_none())
        .then(|| {
            assembly
                .parts
                .iter()
                .zip(&self.initial)
                .filter(|(part, _)| !part.is_payload)
                .fold(Aabb3::empty(), |acc, (_, b)| acc.union(b))
        })
        .filter(|b| b.is_valid())
        .map(|b| b.min[2]);

        let mut changed = false;
        for (mesh, part) in self.parts.iter_mut().zip(&assembly.parts) {
            let pose = opts
                .pose_overrides
                .as_ref()
                .and_then(|map| map.get(&part.name).copied())
                .unwrap_or(part.initial_pose);
            let pose_mat = pose.to_mat4();
            let min_z =
                shared_bed_z.unwrap_or_else(|| transformed_bounds(&part.mesh, &pose_mat).min[2]);
            let key = OverhangKey::new(pose.rotation, pose.position[2], min_z);
            if mesh.overhang_key == key {
                continue;
            }
            let geometry = build_part_geometry_at(part, &pose_mat, min_z);
            let label = format!("mesh of part `{}`", part.name);
            mesh.vertices = CountedBuffer::new(device, &label, &geometry.vertices)?;
            mesh.overhang_key = key;
            changed = true;
        }
        Ok(changed)
    }

    /// Makes the stress colors of all parts match `opts`, uploading only what differs. Returns
    /// whether anything did, so that images drawn with these meshes before are out of date.
    ///
    /// `assembly` must be the one that was uploaded. After an error, some parts may have changed.
    pub fn update_stress(
        &mut self,
        device: &wgpu::Device,
        assembly: &Assembly,
        opts: &RenderOptions,
    ) -> Result<bool> {
        let mut changed = false;
        for (mesh, part) in self.parts.iter_mut().zip(&assembly.parts) {
            if let Some(field) = part_stress_field(part, opts) {
                if mesh.stress.as_ref().is_some_and(|s| s.matches_field(field)) {
                    continue;
                }
                mesh.stress = Some(PartStress::upload_field(device, part, field)?);
                changed = true;
            } else if let Some(severity) = part_stress(part, opts) {
                if mesh
                    .stress
                    .as_ref()
                    .is_some_and(|s| s.matches_triangles(severity))
                {
                    continue;
                }
                mesh.stress = Some(PartStress::upload(device, part, &mesh.sources, severity)?);
                changed = true;
            } else if mesh.stress.is_some() {
                mesh.stress = None;
                changed = true;
            }
        }
        Ok(changed)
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
            let buffer = filled_buffer(device, label, contents, wgpu::BufferUsages::UNIFORM)?;
            anyhow::Ok(device.create_bind_group(&wgpu::BindGroupDescriptor {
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
            }))
        };
        Ok(Self {
            frame_group: uniform_group(
                "anvil frame",
                &pipeline.frame_layout,
                bytemuck::bytes_of(&data.frame),
                size_of::<FrameUniform>(),
            )?,
            object_group: uniform_group(
                "anvil objects",
                &pipeline.object_layout,
                &objects,
                object_size,
            )?,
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::test_support::*;
    use crate::offscreen::OffscreenRenderer;

    #[test]
    fn multisampling_needs_support_for_both_formats() {
        use wgpu::TextureFormatFeatureFlags as Flags;
        assert_eq!(samples_for(|_| Flags::MULTISAMPLE_X4), MSAA_SAMPLES);
        assert_eq!(samples_for(|_| Flags::MULTISAMPLE_X2), 1);
        for missing in [COLOR_FORMAT, DEPTH_FORMAT] {
            let flags = |format| {
                if format == missing {
                    Flags::empty()
                } else {
                    Flags::MULTISAMPLE_X4
                }
            };
            assert_eq!(samples_for(flags), 1, "{missing:?}");
        }
    }

    #[test]
    fn stress_is_uploaded_only_where_it_changes() {
        let mesh = box_mesh([0.0; 3], [10.0; 3]);
        let asm = assembly(vec![
            part("a", mesh.clone(), [1.0; 4]),
            part("b", mesh, [1.0; 4]),
        ]);
        let opts = |a: Vec<f32>| RenderOptions {
            stress_heatmap: Some([("a".to_owned(), a), ("b".to_owned(), vec![0.5; 12])].into()),
            ..RenderOptions::default()
        };
        OffscreenRenderer::new()
            .with_gpu(|gpu| {
                let mut meshes = SceneMeshes::upload(&gpu.device, &asm)?;
                let mut update = |opts: &RenderOptions| {
                    let changed = meshes.update_stress(&gpu.device, &asm, opts).unwrap();
                    let buffer = |part: &PartMesh| {
                        let stress = part.stress.as_ref()?;
                        Some(stress.vertices.as_ref()?.buffer.clone())
                    };
                    (changed, buffer(&meshes.parts[0]), buffer(&meshes.parts[1]))
                };
                assert_eq!(update(&RenderOptions::default()), (false, None, None));
                let (changed, a, b) = update(&opts(vec![0.0; 12]));
                assert!(changed && a.is_some() && b.is_some());
                assert_eq!(update(&opts(vec![0.0; 12])), (false, a.clone(), b.clone()));

                // Values that are not numbers do not count as a change every time.
                let mut values = vec![0.0; 12];
                values[7] = f32::NAN;
                let (changed, new_a, same_b) = update(&opts(values.clone()));
                assert!(changed && new_a != a && same_b == b);
                assert!(!update(&opts(values)).0);

                // Without an entry that fits, a part has no stress colors.
                assert_eq!(update(&opts(vec![0.0; 11])), (true, None, b));
                assert_eq!(update(&RenderOptions::default()), (true, None, None));
                Ok(())
            })
            .unwrap();
    }
}
