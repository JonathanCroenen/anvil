// Copies a rendered view into the egui render pass.

@group(0) @binding(0) var source: texture_2d<f32>;
@group(0) @binding(1) var source_sampler: sampler;

struct Varying {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) index: u32) -> Varying {
    let uv = vec2<f32>(f32((index << 1u) & 2u), f32(index & 2u));
    var out: Varying;
    out.clip = vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0);
    out.uv = uv;
    return out;
}

// For targets that take linear values: sRGB formats, which encode on write, and float formats.
@fragment
fn fs_linear(in: Varying) -> @location(0) vec4<f32> {
    return vec4<f32>(textureSample(source, source_sampler, in.uv).rgb, 1.0);
}

// For the gamma-space targets that egui prefers.
@fragment
fn fs_gamma(in: Varying) -> @location(0) vec4<f32> {
    let c = textureSample(source, source_sampler, in.uv).rgb;
    let high = 1.055 * pow(max(c, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.4)) - 0.055;
    return vec4<f32>(select(high, c * 12.92, c <= vec3<f32>(0.0031308)), 1.0);
}
