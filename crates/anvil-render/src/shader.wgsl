// CAD scene shader: lit solids with section cut, overhang and stress heatmaps, feature lines,
// build-plate grid, backdrop and overlay line art. World space is Z-up in mm. Output is linear RGB
// for an sRGB target.

struct Frame {
    view_proj: mat4x4<f32>,
    // Homogeneous: the position of the eye with w = 1, or in an orthographic view a vector toward
    // the viewer with w = 0.
    eye: vec4<f32>,
    cam_right: vec4<f32>,
    cam_up: vec4<f32>,
    cam_back: vec4<f32>,
    // Width, height and feature line width in pixels.
    viewport: vec4<f32>,
    // Unit normal and offset; the side beyond the offset is removed.
    section: vec4<f32>,
    // Hatch spacing and plane tolerance in mm.
    section_params: vec4<f32>,
    // Center on the section plane, and half extent of a square that contains all cuts.
    cut: vec4<f32>,
    // Enabled flag, threshold and tolerance in degrees.
    overhang: vec4<f32>,
    // Z, half extent, center x, center y.
    grid: vec4<f32>,
    // Stage mode (0 = studio grid, 1 = print bed, 2 = tabletop), half_x, half_y, reserved.
    stage: vec4<f32>,
};

struct Object {
    model: mat4x4<f32>,
    color: vec4<f32>,
    edge_color: vec4<f32>,
    // Highlight amount, hatch slant, edge width scale, alpha of translucent cut surfaces.
    params: vec4<f32>,
};

@group(0) @binding(0) var<uniform> frame: Frame;
@group(1) @binding(0) var<uniform> object: Object;

fn srgb(c: vec3<f32>) -> vec3<f32> {
    return select(pow((c + 0.055) / 1.055, vec3<f32>(2.4)), c / 12.92, c <= vec3<f32>(0.04045));
}

fn section_height(p: vec3<f32>) -> f32 {
    return dot(p, frame.section.xyz) - frame.section.w;
}

// Vector from a point toward the viewer, the same everywhere in an orthographic view.
fn to_eye(p: vec3<f32>) -> vec3<f32> {
    return frame.eye.xyz - p * frame.eye.w;
}

// ---------------------------------------------------------------------------------------------
// Solids

struct Surface {
    albedo: vec3<f32>,
    // Share of the albedo that shows regardless of lighting.
    glow: f32,
};

struct SolidIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) face_normal: vec3<f32>,
    @location(3) overhang_deg: f32,
    // Severity from 0 to 1, or negative without a stress heatmap.
    @location(4) stress: f32,
};

struct SolidVarying {
    @invariant @builtin(position) clip: vec4<f32>,
    @location(0) @interpolate(perspective, centroid) world: vec3<f32>,
    @location(1) @interpolate(perspective, centroid) normal: vec3<f32>,
    @location(2) @interpolate(flat) overhang_deg: f32,
    @location(3) @interpolate(perspective, centroid) stress: f32,
    @location(4) @interpolate(flat) face_normal: vec3<f32>,
};

@vertex
fn vs_solid(in: SolidIn) -> SolidVarying {
    var out: SolidVarying;
    let world = object.model * vec4<f32>(in.position, 1.0);
    out.clip = frame.view_proj * world;
    out.world = world.xyz;
    out.normal = (object.model * vec4<f32>(in.normal, 0.0)).xyz;
    out.face_normal = (object.model * vec4<f32>(in.face_normal, 0.0)).xyz;
    out.overhang_deg = in.overhang_deg;
    out.stress = in.stress;
    return out;
}

// Color scale of the stress heatmap, blended between its stops as displayed colors.
fn stress_color(severity: f32) -> vec3<f32> {
    let t = severity * 4.0;
    var color = vec3<f32>(0.18, 0.32, 0.62);
    color = mix(color, vec3<f32>(0.12, 0.68, 0.78), clamp(t, 0.0, 1.0));
    color = mix(color, vec3<f32>(0.65, 0.85, 0.22), clamp(t - 1.0, 0.0, 1.0));
    color = mix(color, vec3<f32>(0.96, 0.52, 0.10), clamp(t - 2.0, 0.0, 1.0));
    color = mix(color, vec3<f32>(0.92, 0.12, 0.12), clamp(t - 3.0, 0.0, 1.0));
    return srgb(color);
}

fn surface(overhang_deg: f32, stress: f32) -> Surface {
    if (stress >= 0.0) {
        // Enough glow to recognize a color on a face in the shade.
        return Surface(stress_color(stress), 0.3);
    }
    var glow = 0.0;
    var albedo = mix(object.color.rgb, srgb(vec3<f32>(0.10, 0.62, 1.0)), 0.55 * object.params.x);
    if (frame.overhang.x > 0.5) {
        let threshold = frame.overhang.y;
        let gray = vec3<f32>(dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722)));
        albedo = mix(mix(gray, albedo, 0.15), vec3<f32>(0.45), 0.55);
        if (overhang_deg > threshold + frame.overhang.z) {
            let t = clamp((overhang_deg - threshold) / max(90.0 - threshold, 1.0), 0.0, 1.0);
            let yellow = vec3<f32>(1.0, 0.72, 0.02);
            let orange = vec3<f32>(1.0, 0.24, 0.01);
            let red = vec3<f32>(0.86, 0.02, 0.02);
            albedo = mix(mix(yellow, orange, min(t * 2.0, 1.0)), red, max(t * 2.0 - 1.0, 0.0));
            // These faces point down, where little light reaches.
            glow = 0.65;
        } else if (overhang_deg > threshold - 5.0) {
            // Subtle warm-sand tint within 5° below the threshold so near-limit slopes are readable.
            let near = clamp((overhang_deg - (threshold - 5.0)) / 5.0, 0.0, 1.0);
            albedo = mix(albedo, vec3<f32>(0.54, 0.49, 0.36), near * 0.42);
        }
    }
    return Surface(albedo, glow);
}

// Integer powers by multiplication: `pow` is undefined for a negative base, which rounding can
// produce in `1 - cos` when a surface faces the eye head-on.
fn pow4(x: f32) -> f32 {
    return (x * x) * (x * x);
}

fn pow5(x: f32) -> f32 {
    return pow4(x) * x;
}

// Key and fill lights travel with the camera so that every view is readable; the hemisphere
// light is fixed to the world and separates floors, walls and ceilings.
fn shade(material: Surface, n: vec3<f32>, world: vec3<f32>) -> vec3<f32> {
    let v = normalize(to_eye(world));
    let right = frame.cam_right.xyz;
    let up = frame.cam_up.xyz;
    let back = frame.cam_back.xyz;
    let key = normalize(-0.50 * right + 0.75 * up + 0.62 * back);
    let fill = normalize(0.85 * right + 0.05 * up + 0.55 * back);

    let n_key = max(dot(n, key), 0.0);
    let n_fill = max(dot(n, fill), 0.0);
    let n_view = clamp(dot(n, v), 1e-3, 1.0);
    let sky = vec3<f32>(0.33, 0.37, 0.43);
    let ground = vec3<f32>(0.21, 0.185, 0.165);
    let ambient = mix(ground, sky, 0.5 + 0.5 * n.z);
    let diffuse = vec3<f32>(0.74, 0.72, 0.69) * n_key + vec3<f32>(0.10, 0.11, 0.13) * n_fill;

    // GGX highlight of a satin plastic.
    let h = normalize(key + v);
    let n_half = max(dot(n, h), 0.0);
    let a2 = 0.045;
    let d_denom = n_half * n_half * (a2 - 1.0) + 1.0;
    let distribution = a2 / (3.14159 * d_denom * d_denom);
    let k = 0.28;
    let visibility = 0.25 / ((n_key * (1.0 - k) + k) * (n_view * (1.0 - k) + k));
    let fresnel = 0.04 + 0.96 * pow5(1.0 - clamp(dot(h, v), 0.0, 1.0));
    let specular = 0.9 * distribution * visibility * fresnel * n_key;

    let rim = pow4(1.0 - n_view) * 0.16 * vec3<f32>(0.80, 0.90, 1.0);
    let light = mix(diffuse + ambient, vec3<f32>(1.0), material.glow);
    return material.albedo * light + (vec3<f32>(specular) + rim) * (1.0 - material.glow);
}

fn effective_overhang(baked_deg: f32, n: vec3<f32>, world: vec3<f32>) -> f32 {
    if (frame.stage.x > 0.5 && frame.stage.x < 1.5) {
        let down = -n.z;
        if (down > 0.0 && world.z > frame.grid.x + 0.16) {
            return degrees(asin(min(down, 1.0)));
        }
        return -1.0;
    }
    return baked_deg;
}

@fragment
fn fs_solid(in: SolidVarying, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let n = normalize(select(-in.normal, in.normal, front));
    let flat_n = normalize(select(-in.face_normal, in.face_normal, front));
    let oh = effective_overhang(in.overhang_deg, flat_n, in.world);
    return vec4<f32>(shade(surface(oh, in.stress), n, in.world), object.color.a);
}

// Whether the section plane removes a surface point. A face that lies in the plane belongs to the
// solid behind it, so it stays when it faces the removed side and goes when it faces away.
fn is_removed(world: vec3<f32>, front: bool) -> bool {
    let tolerance = frame.section_params.y;
    return section_height(world) > select(-tolerance, tolerance, front);
}

@fragment
fn fs_solid_section(in: SolidVarying, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    if (is_removed(in.world, front)) {
        discard;
    }
    let n = normalize(select(-in.normal, in.normal, front));
    let flat_n = normalize(select(-in.face_normal, in.face_normal, front));
    let oh = effective_overhang(in.overhang_deg, flat_n, in.world);
    return vec4<f32>(shade(surface(oh, in.stress), n, in.world), object.color.a);
}

// Feeds the stencil count of the surfaces that remain behind a pixel. Back faces add one and front
// faces subtract one, so what is left is positive exactly where the view ray is inside the solid
// when it crosses the plane.
@fragment
fn fs_cut_count(in: SolidVarying, @builtin(front_facing) front: bool) {
    if (is_removed(in.world, front)) {
        discard;
    }
}

struct CutVarying {
    @invariant @builtin(position) clip: vec4<f32>,
    // Plane coordinates in mm.
    @location(0) plane: vec2<f32>,
};

// A square in the section plane that is large enough for the cut of every part. All parts use the
// same one, so that overlapping cuts have exactly the same depth.
@vertex
fn vs_cut(@builtin(vertex_index) index: u32) -> CutVarying {
    let axis = frame.section.xyz;
    let helper = select(vec3<f32>(0.0, 0.0, 1.0), vec3<f32>(1.0, 0.0, 0.0), abs(axis.z) > 0.9);
    let u = normalize(cross(helper, axis));
    let w = cross(axis, u);
    let corner = line_corner(index);
    let world = frame.cut.xyz + (u * (corner.along * 2.0 - 1.0) + w * corner.side) * frame.cut.w;
    var out: CutVarying;
    out.clip = frame.view_proj * vec4<f32>(world, 1.0);
    out.plane = vec2<f32>(dot(world, u), dot(world, w));
    return out;
}

// Cut surface in flat color with a diagonal hatch, whose slant alternates between neighboring
// parts. Opaque cut surfaces write zero alpha, which keeps lines just behind the plane from being
// lifted through it.
@fragment
fn fs_cut(in: CutVarying) -> @location(0) vec4<f32> {
    let slant = object.params.y;
    let hatch = (in.plane.x * slant + in.plane.y) * 0.70711 / frame.section_params.x;
    let hatch_width = max(fwidth(hatch), 1e-5);
    let from_line = abs(fract(hatch) - 0.5);
    let line = 1.0 - smoothstep(0.08 - 0.5 * hatch_width, 0.08 + 0.5 * hatch_width, from_line);
    let base = mix(object.color.rgb, vec3<f32>(1.0), 0.30) * 0.92;
    let ink = mix(object.color.rgb, srgb(vec3<f32>(0.05, 0.35, 0.70)), object.params.x) * 0.20;
    let alpha = select(0.0, object.params.w, object.color.a < 1.0);
    return vec4<f32>(mix(base, ink, 0.75 * line), alpha);
}

// Resets the depth buffer to empty wherever a part is.
@fragment
fn fs_erase_depth(in: SolidVarying) -> @builtin(frag_depth) f32 {
    return 1.0;
}

// ---------------------------------------------------------------------------------------------
// Lines, expanded to screen-space quads of constant pixel width

const HIDDEN: vec4<f32> = vec4<f32>(0.0, 0.0, -1.0, 1.0);

struct Corner {
    // 0 at the first end point, 1 at the second.
    along: f32,
    side: f32,
};

fn line_corner(index: u32) -> Corner {
    var out: Corner;
    out.along = select(0.0, 1.0, index == 1u || index == 2u || index == 4u);
    out.side = select(-1.0, 1.0, index == 2u || index == 4u || index == 5u);
    return out;
}

fn expand_line(index: u32, a: vec4<f32>, b: vec4<f32>, width_px: f32) -> vec4<f32> {
    if (a.z < 0.0 && b.z < 0.0) {
        return HIDDEN;
    }
    var c0 = a;
    var c1 = b;
    if (a.z < 0.0) {
        c0 = mix(a, b, a.z / (a.z - b.z));
    } else if (b.z < 0.0) {
        c1 = mix(b, a, b.z / (b.z - a.z));
    }
    let half_size = 0.5 * frame.viewport.xy;
    let delta = (c1.xy / c1.w - c0.xy / c0.w) * half_size;
    let len = length(delta);
    let dir = select(vec2<f32>(1.0, 0.0), delta / max(len, 1e-6), len > 1e-4);
    let corner = line_corner(index);
    var p = select(c0, c1, corner.along > 0.5);
    let offset = vec2<f32>(-dir.y, dir.x) * corner.side + dir * (corner.along - 0.5);
    p = vec4<f32>(p.xy + offset * 0.5 * width_px / half_size * p.w, p.z, p.w);
    return p;
}

// Moves a point slightly toward the eye so that lines win over the faces they lie on.
fn lift(p: vec3<f32>) -> vec3<f32> {
    return p + to_eye(p) * 0.0012;
}

struct EdgeIn {
    @location(0) p0: vec3<f32>,
    @location(1) p1: vec3<f32>,
    @location(2) n0: vec3<f32>,
    @location(3) n1: vec3<f32>,
    // 0 smooth, 1 sharp, 2 section contour.
    @location(4) kind: f32,
};

struct EdgeVarying {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) @interpolate(flat) kind: f32,
};

@vertex
fn vs_edge(@builtin(vertex_index) index: u32, in: EdgeIn) -> EdgeVarying {
    let p0 = (object.model * vec4<f32>(in.p0, 1.0)).xyz;
    let p1 = (object.model * vec4<f32>(in.p1, 1.0)).xyz;
    var out: EdgeVarying;
    out.kind = in.kind;
    out.world = select(p0, p1, line_corner(index).along > 0.5);
    if (in.kind < 0.5) {
        let view = to_eye(p0);
        let facing0 = dot((object.model * vec4<f32>(in.n0, 0.0)).xyz, view);
        let facing1 = dot((object.model * vec4<f32>(in.n1, 0.0)).xyz, view);
        if (facing0 * facing1 > 0.0) {
            out.clip = HIDDEN;
            return out;
        }
    }
    let width = frame.viewport.z * object.params.z * select(1.0, 1.35, in.kind > 1.5);
    out.clip = expand_line(
        index,
        frame.view_proj * vec4<f32>(lift(p0), 1.0),
        frame.view_proj * vec4<f32>(lift(p1), 1.0),
        width,
    );
    return out;
}

@fragment
fn fs_edge(in: EdgeVarying) -> @location(0) vec4<f32> {
    return object.edge_color;
}

@fragment
fn fs_edge_section(in: EdgeVarying) -> @location(0) vec4<f32> {
    if (in.kind < 1.5 && section_height(in.world) > -frame.section_params.y) {
        discard;
    }
    return object.edge_color;
}

struct LineIn {
    @location(0) p0: vec3<f32>,
    @location(1) p1: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) width_px: f32,
};

struct LineVarying {
    @builtin(position) clip: vec4<f32>,
    @location(0) @interpolate(flat) color: vec4<f32>,
};

@vertex
fn vs_scene_line(@builtin(vertex_index) index: u32, in: LineIn) -> LineVarying {
    var out: LineVarying;
    out.clip = expand_line(
        index,
        frame.view_proj * vec4<f32>(lift(in.p0), 1.0),
        frame.view_proj * vec4<f32>(lift(in.p1), 1.0),
        in.width_px,
    );
    out.color = vec4<f32>(srgb(in.color.rgb), in.color.a);
    return out;
}

@vertex
fn vs_overlay_line(@builtin(vertex_index) index: u32, in: LineIn) -> LineVarying {
    var out: LineVarying;
    let a = in.p0.xy / frame.viewport.xy * 2.0 - 1.0;
    let b = in.p1.xy / frame.viewport.xy * 2.0 - 1.0;
    out.clip = expand_line(index, vec4<f32>(a, 0.0, 1.0), vec4<f32>(b, 0.0, 1.0), in.width_px);
    out.color = vec4<f32>(srgb(in.color.rgb), in.color.a);
    return out;
}

@fragment
fn fs_line(in: LineVarying) -> @location(0) vec4<f32> {
    return in.color;
}

// ---------------------------------------------------------------------------------------------
// Build-plate grid

struct GridVarying {
    @builtin(position) clip: vec4<f32>,
    @location(0) plate: vec2<f32>,
};

@vertex
fn vs_grid(@builtin(vertex_index) index: u32) -> GridVarying {
    let corner = line_corner(index);
    let half_extent = frame.grid.y;
    let plate = frame.grid.zw + vec2<f32>(corner.along * 2.0 - 1.0, corner.side) * half_extent;
    // Slightly behind the plate as seen from the eye, so that parts resting on it cover it.
    let from_above = to_eye(vec3<f32>(plate, frame.grid.x)).z > 0.0;
    let gap = select(1.0, -1.0, from_above) * 0.0004 * half_extent;
    var out: GridVarying;
    out.clip = frame.view_proj * vec4<f32>(plate, frame.grid.x + gap, 1.0);
    out.plate = plate;
    return out;
}

fn grid_line(plate: vec2<f32>, footprint: vec2<f32>, cell: f32, width_px: f32) -> f32 {
    let q = plate / cell;
    let fw = max(footprint / cell, vec2<f32>(1e-6));
    let distance_px = abs(fract(q - 0.5) - 0.5) / fw;
    let line = 1.0 - smoothstep(vec2<f32>(0.5 * width_px - 0.5), vec2<f32>(0.5 * width_px + 0.5), distance_px);
    // Fades out where cells shrink to a few pixels.
    let visible = 1.0 - smoothstep(vec2<f32>(0.12), vec2<f32>(0.40), fw);
    return max(line.x * visible.x, line.y * visible.y);
}

fn rounded_box_sdf(p: vec2<f32>, half_size: vec2<f32>, r: f32) -> f32 {
    let q = abs(p) - half_size + vec2<f32>(r);
    return length(max(q, vec2<f32>(0.0))) + min(max(q.x, q.y), 0.0) - r;
}

@fragment
fn fs_grid(in: GridVarying) -> @location(0) vec4<f32> {
    let from_above = to_eye(vec3<f32>(in.plate, frame.grid.x)).z > 0.0;
    let footprint = fwidth(in.plate);
    let scale = frame.viewport.z / 1.5;

    // 1. Dedicated 3D printer PEI build plate
    if (frame.stage.x > 0.5 && frame.stage.x < 1.5) {
        let half_bed = frame.stage.yz;
        let rel = in.plate - frame.grid.zw;
        let sdf = rounded_box_sdf(rel, half_bed, 4.0);
        let px = max(length(footprint), 1e-4);
        let minor = grid_line(rel, footprint, 10.0, 1.0 * scale) * 0.22;
        let major = grid_line(rel, footprint, 50.0, 1.45 * scale) * 0.50;
        let axis_x = 1.0 - smoothstep(0.5 * px, 1.8 * px, abs(rel.y));
        let axis_y = 1.0 - smoothstep(0.5 * px, 1.8 * px, abs(rel.x));
        let front_strip = (1.0 - smoothstep(2.0, 3.6, rel.y + half_bed.y))
            * (1.0 - smoothstep(half_bed.x * 0.28, half_bed.x * 0.32, abs(rel.x)));
        let border = 1.0 - smoothstep(0.6 * px, 2.2 * px, abs(sdf));

        if (!from_above) {
            // Solid floor turns transparent from below while etched grid lines, origin axes,
            // and the bed perimeter remain visible for spatial reference.
            if (sdf > px * 2.5) {
                discard;
            }
            let inside = 1.0 - smoothstep(-0.5 * px, 0.8 * px, sdf);
            let grid_a = max(minor * 0.85, major * 0.90) * inside;
            let ax_a = axis_x * 0.42 * inside;
            let ay_a = axis_y * 0.42 * inside;
            let strip_a = front_strip * 0.55 * inside;
            let rim_a = border * 0.65;
            let alpha = max(max(grid_a, rim_a), max(max(ax_a, ay_a), strip_a));
            if (alpha < 0.01) {
                discard;
            }
            var col = vec3<f32>(0.52, 0.60, 0.74);
            if (ax_a >= grid_a && ax_a >= ay_a && ax_a >= rim_a && ax_a >= strip_a) {
                col = vec3<f32>(0.80, 0.34, 0.34);
            } else if (ay_a >= grid_a && ay_a >= rim_a && ay_a >= strip_a) {
                col = vec3<f32>(0.28, 0.72, 0.44);
            } else if (strip_a >= grid_a && strip_a >= rim_a) {
                col = vec3<f32>(0.30, 0.58, 0.98);
            }
            return vec4<f32>(srgb(col), alpha);
        }
        if (sdf > px * 10.0) {
            discard;
        }
        // Soft shadow right outside the PEI plate edge
        if (sdf > 0.0) {
            let shadow = (1.0 - smoothstep(0.0, px * 10.0, sdf)) * 0.42;
            return vec4<f32>(srgb(vec3<f32>(0.02, 0.03, 0.05)), shadow);
        }
        let radial = length(rel / max(half_bed, vec2<f32>(1.0)));
        var col = mix(vec3<f32>(0.155, 0.185, 0.235), vec3<f32>(0.105, 0.128, 0.168), clamp(radial * 0.72, 0.0, 1.0));
        col = mix(col, vec3<f32>(0.50, 0.58, 0.70), max(minor, major));
        col = mix(col, vec3<f32>(0.78, 0.30, 0.30), axis_x * 0.38);
        col = mix(col, vec3<f32>(0.24, 0.68, 0.40), axis_y * 0.38);
        col = mix(col, vec3<f32>(0.23, 0.51, 0.96), front_strip * 0.85);
        col = mix(col, vec3<f32>(0.42, 0.52, 0.68), border * 0.90);
        return vec4<f32>(srgb(col), 0.98);
    }

    // 2. Grounded matte studio workbench tabletop for live physics
    if (frame.stage.x >= 1.5) {
        let half_table = frame.stage.yz;
        let rel = in.plate - frame.grid.zw;
        let sdf = rounded_box_sdf(rel, half_table, 12.0);
        let px = max(length(footprint), 1e-4);
        let subtle_grid = grid_line(rel, footprint, 50.0, 1.15 * scale);
        let rim = 1.0 - smoothstep(0.8 * px, 2.6 * px, abs(sdf));

        if (!from_above) {
            // Solid tabletop becomes see-through from underneath while keeping the 50 mm grid
            // lines and rounded table perimeter visible.
            if (sdf > px * 2.6) {
                discard;
            }
            let inside = 1.0 - smoothstep(-0.5 * px, 0.8 * px, sdf);
            let alpha = max(subtle_grid * 0.32 * inside, rim * 0.52);
            if (alpha < 0.01) {
                discard;
            }
            return vec4<f32>(srgb(vec3<f32>(0.50, 0.55, 0.64)), alpha);
        }
        if (sdf > px * 12.0) {
            discard;
        }
        if (sdf > 0.0) {
            let shadow = (1.0 - smoothstep(0.0, px * 12.0, sdf)) * 0.38;
            return vec4<f32>(srgb(vec3<f32>(0.02, 0.025, 0.035)), shadow);
        }
        let radial = length(rel / max(half_table, vec2<f32>(1.0)));
        var col = mix(vec3<f32>(0.245, 0.258, 0.282), vec3<f32>(0.165, 0.178, 0.200), clamp(radial * 0.85, 0.0, 1.0));
        col = mix(col, vec3<f32>(0.48, 0.52, 0.60), subtle_grid * 0.14);
        col = mix(col, vec3<f32>(0.38, 0.42, 0.49), rim * 0.75);
        return vec4<f32>(srgb(col), 0.96);
    }

    // 3. Default infinite StudioGrid CAD plane (subtle lines from below so undersides stay clear)
    let minor = grid_line(in.plate, footprint, 10.0, 1.0 * scale) * 0.30;
    let major = grid_line(in.plate, footprint, 50.0, 1.5 * scale) * 0.62;
    let radius = length(in.plate - frame.grid.zw) / frame.grid.y;
    let fade = 1.0 - smoothstep(0.45, 1.0, radius);
    let side_scale = select(0.30, 1.0, from_above);
    return vec4<f32>(srgb(vec3<f32>(0.40, 0.46, 0.54)), max(minor, major) * fade * side_scale);
}

// ---------------------------------------------------------------------------------------------
// Backdrop and blit

struct ScreenVarying {
    @builtin(position) clip: vec4<f32>,
    // Origin at the top-left corner.
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_screen(@builtin(vertex_index) index: u32) -> ScreenVarying {
    let uv = vec2<f32>(f32((index << 1u) & 2u), f32(index & 2u));
    var out: ScreenVarying;
    out.clip = vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0);
    out.uv = uv;
    return out;
}

@fragment
fn fs_backdrop(in: ScreenVarying) -> @location(0) vec4<f32> {
    var top = vec3<f32>(0.965, 0.973, 0.984);
    var bottom = vec3<f32>(0.835, 0.858, 0.886);
    if (frame.stage.x > 0.5 && frame.stage.x < 1.5) {
        // Dark workshop backdrop for 3D Print Bed mode
        top = vec3<f32>(0.105, 0.128, 0.168);
        bottom = vec3<f32>(0.058, 0.072, 0.098);
    } else if (frame.stage.x >= 1.5) {
        // Warm studio dark slate for Physics Tabletop mode
        top = vec3<f32>(0.138, 0.155, 0.188);
        bottom = vec3<f32>(0.078, 0.090, 0.114);
    }
    return vec4<f32>(srgb(mix(top, bottom, clamp(in.uv.y, 0.0, 1.0))), 1.0);
}
