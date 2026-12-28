//! Watertight mesh and part builders shared by the unit tests.

use anvil_core::{
    Assembly, ColliderHint, GearMeta, JointDef, JointKind, Material, MeshData, Part, PartStats,
    Pose,
};
use std::collections::HashMap;

/// Solid made of the filled cells of a rectilinear grid, emitted as one welded surface.
pub(crate) fn grid_solid(
    xs: &[f32],
    ys: &[f32],
    zs: &[f32],
    filled: impl Fn(usize, usize, usize) -> bool,
) -> MeshData {
    let cells = [xs.len() - 1, ys.len() - 1, zs.len() - 1];
    let solid = |c: [i32; 3]| {
        (0..3).all(|k| c[k] >= 0 && (c[k] as usize) < cells[k])
            && filled(c[0] as usize, c[1] as usize, c[2] as usize)
    };
    let mut ids: HashMap<[usize; 3], u32> = HashMap::new();
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    for i in 0..cells[0] {
        for j in 0..cells[1] {
            for k in 0..cells[2] {
                let cell = [i as i32, j as i32, k as i32];
                if !solid(cell) {
                    continue;
                }
                for axis in 0..3 {
                    for side in 0..2 {
                        let mut neighbor = cell;
                        neighbor[axis] += 2 * side - 1;
                        if solid(neighbor) {
                            continue;
                        }
                        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                        let quad = [[0, 0], [1, 0], [1, 1], [0, 1]].map(|[du, dv]| {
                            let mut corner = [i, j, k];
                            corner[axis] += side as usize;
                            corner[u] += du;
                            corner[v] += dv;
                            *ids.entry(corner).or_insert_with(|| {
                                positions.push([xs[corner[0]], ys[corner[1]], zs[corner[2]]]);
                                positions.len() as u32 - 1
                            })
                        });
                        let [a, b, c, d] = quad;
                        if side == 1 {
                            indices.extend([[a, b, c], [a, c, d]]);
                        } else {
                            indices.extend([[a, c, b], [a, d, c]]);
                        }
                    }
                }
            }
        }
    }
    MeshData::new(positions, indices)
}

pub(crate) fn box_mesh(min: [f32; 3], max: [f32; 3]) -> MeshData {
    grid_solid(
        &[min[0], max[0]],
        &[min[1], max[1]],
        &[min[2], max[2]],
        |_, _, _| true,
    )
}

/// Cube of half-size `outer` with a sealed internal cavity of half-size `inner`.
pub(crate) fn hollow_box_mesh(outer: f32, inner: f32) -> MeshData {
    let s = [-outer, -inner, inner, outer];
    grid_solid(&s, &s, &s, |i, j, k| [i, j, k] != [1, 1, 1])
}

/// 40 x 30 x 30 mm channel, open at the top and ends, with a 5 mm floor and 5 mm walls.
pub(crate) fn u_channel_mesh() -> MeshData {
    grid_solid(
        &[-20.0, -15.0, 15.0, 20.0],
        &[-15.0, 15.0],
        &[0.0, 5.0, 30.0],
        |i, _, k| k == 0 || i != 1,
    )
}

/// Prism over a polygon that is star-shaped about the origin (counter-clockwise outline).
fn prism(outline: &[[f32; 2]], z0: f32, z1: f32) -> MeshData {
    let n = outline.len() as u32;
    let mut positions: Vec<[f32; 3]> = Vec::new();
    for z in [z0, z1] {
        positions.extend(outline.iter().map(|p| [p[0], p[1], z]));
    }
    positions.extend([[0.0, 0.0, z0], [0.0, 0.0, z1]]);
    let mut indices = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        indices.extend([
            [i, j, n + j],
            [i, n + j, n + i],
            [2 * n, j, i],
            [2 * n + 1, n + i, n + j],
        ]);
    }
    MeshData::new(positions, indices)
}

pub(crate) fn cylinder_mesh(radius: f32, z0: f32, z1: f32, segments: usize) -> MeshData {
    let outline: Vec<[f32; 2]> = (0..segments)
        .map(|i| {
            let a = i as f32 / segments as f32 * std::f32::consts::TAU;
            [radius * a.cos(), radius * a.sin()]
        })
        .collect();
    prism(&outline, z0, z1)
}

/// Ball around the origin made of `segments` meridians and half as many rings.
pub(crate) fn sphere_mesh(radius: f32, segments: usize) -> MeshData {
    let rings = segments / 2;
    let mut positions = vec![[0.0, 0.0, -radius], [0.0, 0.0, radius]];
    for ring in 1..rings {
        let (r, z) = (ring as f32 / rings as f32 * std::f32::consts::PI).sin_cos();
        positions.extend((0..segments).map(|i| {
            let (y, x) = (i as f32 / segments as f32 * std::f32::consts::TAU).sin_cos();
            [radius * r * x, radius * r * y, -radius * z]
        }));
    }
    let vertex = |ring: usize, i: usize| (2 + (ring - 1) * segments + i % segments) as u32;
    let mut indices = Vec::new();
    for i in 0..segments {
        indices.push([0, vertex(1, i + 1), vertex(1, i)]);
        indices.push([1, vertex(rings - 1, i), vertex(rings - 1, i + 1)]);
        for ring in 1..rings - 1 {
            let (a, b) = (vertex(ring, i), vertex(ring, i + 1));
            let (c, d) = (vertex(ring + 1, i + 1), vertex(ring + 1, i));
            indices.extend([[a, b, c], [a, c, d]]);
        }
    }
    MeshData::new(positions, indices)
}

pub(crate) fn part(name: &str, mesh: MeshData) -> Part {
    part_at(name, mesh, [0.0; 3])
}

pub(crate) fn part_at(name: &str, mesh: MeshData, position: [f32; 3]) -> Part {
    let mut part = Part {
        name: name.into(),
        mesh,
        color: [0.5, 0.5, 0.5, 1.0],
        material: Material::preset("pla"),
        infill: 1.0,
        mass_override_g: None,
        is_payload: false,
        fixed: false,
        initial_pose: Pose {
            position,
            ..Pose::default()
        },
        collider_hint: ColliderHint::AutoVhacd,
        explode_dir: None,
        print_up: None,
        stats: PartStats::default(),
    };
    part.recompute_stats();
    part
}

/// Involute spur gear (20° pressure angle) centered on Z with a tooth pointing along
/// `phase_deg`, and one convex hull per tooth plus the hub as its collider hint.
pub(crate) fn gear(
    name: &str,
    teeth: u32,
    module: f32,
    thickness: f32,
    phase_deg: f32,
    backlash_mm: f32,
) -> Part {
    let pressure = 20.0_f32.to_radians();
    let involute = |a: f32| a.tan() - a;
    let pitch = module * teeth as f32 / 2.0;
    let base = pitch * pressure.cos();
    let (root, tip) = (pitch - 1.25 * module, pitch + module);
    let half_width = |r: f32| {
        let at_r = (base / r.max(base)).min(1.0).acos();
        std::f32::consts::PI / (2.0 * teeth as f32) + involute(pressure)
            - involute(at_r)
            - backlash_mm / (2.0 * pitch)
    };
    let polar = |r: f32, a: f32| [r * a.cos(), r * a.sin()];
    let radii: Vec<f32> = (0..=6)
        .map(|i| root + (tip - root) * i as f32 / 6.0)
        .collect();

    let mut outline = Vec::new();
    let mut hulls = Vec::new();
    let mut hub = Vec::new();
    for t in 0..teeth {
        let center = phase_deg.to_radians() + t as f32 / teeth as f32 * std::f32::consts::TAU;
        let right = radii.iter().map(|&r| polar(r, center - half_width(r)));
        let left = radii
            .iter()
            .rev()
            .map(|&r| polar(r, center + half_width(r)));
        let tooth: Vec<[f32; 2]> = right.chain(left).collect();
        let slab = |points: &[[f32; 2]]| -> Vec<[f32; 3]> {
            [0.0, thickness]
                .iter()
                .flat_map(|&z| points.iter().map(move |p| [p[0], p[1], z]))
                .collect()
        };
        hulls.push(slab(&tooth));
        hub.extend(slab(&[tooth[0], tooth[tooth.len() - 1]]));
        outline.extend(tooth);
    }
    hulls.push(hub);

    let mut part = part(name, prism(&outline, 0.0, thickness));
    part.collider_hint = ColliderHint::CompoundConvex(hulls);
    part.stats.gear = Some(GearMeta {
        teeth,
        module_mm: module,
        pressure_angle_deg: 20.0,
        pitch_radius_mm: pitch,
        thickness_mm: thickness,
    });
    part
}

/// Rack along X with its teeth pointing to +Y, its pitch line at `y = 0` and a tooth gap centered at
/// `x = 0`, meshing with [`gear`]. One convex hull per tooth plus the bar form its collider hint.
pub(crate) fn rack(
    name: &str,
    teeth: u32,
    module: f32,
    thickness: f32,
    position: [f32; 3],
    backlash_mm: f32,
) -> Part {
    let pitch = std::f32::consts::PI * module;
    let (root, tip) = (-1.25 * module, module);
    let bottom = root - 2.0 * module;
    let half_width = |y: f32| 0.25 * pitch - 0.5 * backlash_mm - y * 20.0_f32.to_radians().tan();
    let start = -((teeth / 2) as f32) * pitch;
    let end = start + teeth as f32 * pitch;
    let slab = |points: &[[f32; 2]]| -> Vec<[f32; 3]> {
        [0.0, thickness]
            .iter()
            .flat_map(|&z| points.iter().map(move |p| [p[0], p[1], z]))
            .collect()
    };

    let mut xs = vec![start];
    let mut top = vec![root];
    let mut hulls = vec![slab(&[
        [start, bottom],
        [end, bottom],
        [end, root],
        [start, root],
    ])];
    for t in 0..teeth {
        let center = start + (t as f32 + 0.5) * pitch;
        let (wide, narrow) = (half_width(root), half_width(tip));
        let tooth = [
            [center - wide, root],
            [center - narrow, tip],
            [center + narrow, tip],
            [center + wide, root],
        ];
        hulls.push(slab(&tooth));
        xs.extend(tooth.map(|p| p[0]));
        top.extend(tooth.map(|p| p[1]));
    }
    xs.push(end);
    top.push(root);

    // Strips between the underside and the toothed top, closed by the two ends.
    let columns = xs.len() as u32;
    let mut positions = Vec::new();
    for (&x, &y) in xs.iter().zip(&top) {
        positions.extend([
            [x, bottom, 0.0],
            [x, y, 0.0],
            [x, bottom, thickness],
            [x, y, thickness],
        ]);
    }
    let mut indices = vec![[0, 2, 3], [0, 3, 1]];
    for c in 0..columns - 1 {
        let (a, b) = (4 * c, 4 * (c + 1));
        for [p, q, r, s] in [
            [a, a + 1, b + 1, b],
            [a + 2, b + 2, b + 3, a + 3],
            [a, b, b + 2, a + 2],
            [a + 1, a + 3, b + 3, b + 1],
        ] {
            indices.extend([[p, q, r], [p, r, s]]);
        }
    }
    let last = 4 * (columns - 1);
    indices.extend([[last, last + 1, last + 3], [last, last + 3, last + 2]]);

    let mut part = part_at(name, MeshData::new(positions, indices), position);
    part.collider_hint = ColliderHint::CompoundConvex(hulls);
    part
}

pub(crate) fn joint(name: &str, kind: JointKind, parent: &str, child: &str) -> JointDef {
    JointDef {
        name: name.into(),
        kind,
        parent: parent.into(),
        child: child.into(),
        anchor: [0.0; 3],
        axis: [0.0, 0.0, 1.0],
        limits: None,
        motor_velocity: None,
        motor_max_force: None,
        gear_ratio: None,
        contacts: false,
        stiffness: None,
        damping: None,
        rest_pos: None,
        friction: None,
    }
}

pub(crate) fn assembly(parts: Vec<Part>, joints: Vec<JointDef>) -> Assembly {
    Assembly {
        name: "test".into(),
        parts,
        joints,
        ..Assembly::default()
    }
}
