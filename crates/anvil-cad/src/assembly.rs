//! The `param()` and `assembly()` script API, and the checks run on the finished assembly.

use crate::args::{Args, Opts};
use crate::bindings::{Entry, JsSolid, define, script_class};
use crate::check::validate_sim_check;
use crate::geom::{MAX_COLLIDER_HULLS, Solid, convex_hull_points, rotation_xyz_deg};
use crate::runtime::HostRef;
use anvil_core::{
    Assembly, AssemblyStep, BomItem, ColliderHint, JointDef, JointKind, LoadCase, Material,
    MotionExpectation, OverlapAllowance, ParamDef, ParamOverrides, Part, PartStats,
    PhysicsSceneDef, Pose, PushDef, SimTestDef, StepCameraView, StepPartMotion, StressCaseDef,
    StressResolution, SupportMode,
};
use std::collections::{BTreeMap, HashSet};
use anyhow::{Result as AnyResult, bail, ensure};
use glam::DQuat;
use rquickjs::class::{JsClass, Readable, Trace, Tracer};
use rquickjs::function::Constructor;
use rquickjs::{Class, Ctx, IntoJs, JsLifetime, Object, Result, Value};

/// Joint parent name that stands for the fixed world.
const GROUND: &str = "ground";
const DEFAULT_INFILL: f64 = 0.2;
const DEFAULT_PUSH_DURATION_S: f64 = 0.5;
const PAYLOAD_COLOR: [f32; 4] = [0.28, 0.33, 0.41, 1.0];
/// Colors given to parts that do not set one, in order of declaration.
const PART_COLORS: [[f32; 4]; 6] = [
    [0.23, 0.51, 0.96, 1.0],
    [0.98, 0.45, 0.09, 1.0],
    [0.06, 0.73, 0.51, 1.0],
    [0.66, 0.33, 0.97, 1.0],
    [0.92, 0.70, 0.03, 1.0],
    [0.93, 0.28, 0.60, 1.0],
];

/// The builder returned by `assembly()`. The assembly itself lives in the host.
pub struct JsAssembly;
script_class!(JsAssembly, "Assembly", ASSEMBLY_METHODS);

pub const GLOBALS: &[Entry] = &[
    (
        "param(name, default, { min, max, step, unit, description }?)",
        param,
    ),
    ("assembly(name?)", |a| {
        if a.host.assembly_declared.replace(true) {
            return Err(a.error(
                "a script builds exactly one assembly; keep the first one in a variable and add every part to it",
            ));
        }
        if let Some(name) = a.opt_string(0, "name")? {
            a.host.assembly.borrow_mut().name = name;
        }
        Class::instance(a.ctx.clone(), JsAssembly)?.into_js(&a.ctx)
    }),
];

pub const ASSEMBLY_METHODS: &[Entry] = &[
    ("part(name, solid, opts?)", |a| add_part(a, "part", false)),
    ("payload(name, solid, opts?)", |a| {
        add_part(a, "payload", true)
    }),
    (
        "joint({ name, kind, parent, child, anchor, axis, limits?, motor_velocity?, motor_max_force?, gear_ratio?, contacts?, stiffness?, damping?, rest_pos?, friction? })",
        add_joint,
    ),
    ("test(name, opts?)", add_test),
    (
        "scene(name, { description?, gravity?, ground_plane?, ground_z_mm?, ground_friction?, contact_mode?, fixed_parts?, motors?, params?, view? }?)",
        add_scene,
    ),
    ("bom(name, qty, { spec?, notes? }?)", add_bom),
    (
        "step(title, { parts, instruction, hardware?, slide_dir?, slide_mm?, rot_start_deg?, view?, part_motion? })",
        add_step,
    ),
    (
        "stress(name, { part, force_n, point_mm?, support?, layer_normal?, resolution?, min_safety_factor?, description?, ghost_parts?, hide_parts?, params? })",
        add_stress,
    ),
];

fn param<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let name = a.string(0, "name")?;
    let default = a.number(1, "default")?;
    let keys = &["min", "max", "step", "unit", "description"];
    let o = a.opts(2, &format!("param({name:?})"), keys)?;
    let (min, max) = (o.number("min")?, o.number("max")?);
    let low = min.unwrap_or(f64::NEG_INFINITY);
    let high = max.unwrap_or(f64::INFINITY);
    if low > high {
        return Err(o.error(format!("`min` ({low}) is greater than `max` ({high})")));
    }
    if !(low..=high).contains(&default) {
        return Err(o.error(format!("the default {default} is outside {low}..{high}")));
    }

    let requested = a.host.overrides.get(&name).filter(|v| v.is_finite());
    let value = requested.map_or(default, |v| v.clamp(low, high));
    let def = ParamDef {
        name,
        default,
        value,
        min,
        max,
        step: o.number_in("step", f64::MIN_POSITIVE.., "greater than 0")?,
        unit: o.string("unit")?,
        description: o.string("description")?,
    };

    let mut assembly = a.host.assembly.borrow_mut();
    match assembly.params.iter().find(|p| p.name == def.name) {
        Some(p) if (p.default, p.value) == (default, value) => {}
        Some(p) => {
            let first = (p.default, p.min, p.max);
            return Err(o.error(format!(
                "already defined with (default, min, max) = {first:?}"
            )));
        }
        None => assembly.params.push(def),
    }
    Ok(Value::new_number(a.ctx.clone(), value))
}

fn cast_f32(o: &Opts<'_>, key: &str, value: f64) -> Result<f32> {
    let f = value as f32;
    if !f.is_finite() {
        return Err(o.error(format!(
            "`{key}` must be representable as a finite 32-bit float, got {value}"
        )));
    }
    Ok(f)
}

fn f32_opt(o: &Opts<'_>, key: &str) -> Result<Option<f32>> {
    o.number(key)?.map(|v| cast_f32(o, key, v)).transpose()
}

fn f32_positive(o: &Opts<'_>, key: &str) -> Result<Option<f32>> {
    o.number_in(
        key,
        f64::from(f32::MIN_POSITIVE)..=f64::from(f32::MAX),
        "greater than 0 and representable as a 32-bit float",
    )?
    .map(|v| cast_f32(o, key, v))
    .transpose()
}

fn f32_non_neg(o: &Opts<'_>, key: &str) -> Result<Option<f32>> {
    o.number_in(
        key,
        0.0..=f64::from(f32::MAX),
        ">= 0 and representable as a 32-bit float",
    )?
    .map(|v| cast_f32(o, key, v))
    .transpose()
}

fn f32_vec<const N: usize>(o: &Opts<'_>, key: &str) -> Result<Option<[f32; N]>> {
    let Some(values) = o.vector::<N>(key)? else {
        return Ok(None);
    };
    let mut out = [0.0f32; N];
    for (slot, v) in out.iter_mut().zip(values) {
        *slot = cast_f32(o, key, v)?;
    }
    Ok(Some(out))
}

fn f32_numbers(o: &Opts<'_>, key: &str) -> Result<Option<Vec<f32>>> {
    let Some(values) = o.numbers(key)? else {
        return Ok(None);
    };
    values
        .into_iter()
        .map(|v| cast_f32(o, key, v))
        .collect::<Result<Vec<_>>>()
        .map(Some)
}

fn to_f32<const N: usize>(v: [f64; N]) -> [f32; N] {
    v.map(|x| x as f32)
}

fn parse_hex_color(text: &str) -> Option<[f32; 4]> {
    let hex = text.strip_prefix('#')?;
    if !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    let long = match hex.len() {
        3 => hex.chars().flat_map(|c| [c, c]).collect(),
        6 | 8 => hex.to_string(),
        _ => return None,
    };
    let mut color = [1.0; 4];
    for (channel, pair) in color.iter_mut().zip(long.as_bytes().chunks(2)) {
        let pair = std::str::from_utf8(pair).ok()?;
        *channel = f32::from(u8::from_str_radix(pair, 16).ok()?) / 255.0;
    }
    Some(color)
}

/// Reads `#rgb`, `#rrggbb`, `#rrggbbaa`, `[r, g, b]` or `[r, g, b, a]`.
fn color(o: &Opts<'_>) -> Result<Option<[f32; 4]>> {
    let Some(value) = o.get("color")? else {
        return Ok(None);
    };
    let color = if value.is_string() {
        o.string("color")?.and_then(|s| parse_hex_color(&s))
    } else {
        o.numbers("color")?
            .filter(|c| (3..=4).contains(&c.len()) && c.iter().all(|x| (0.0..=1.0).contains(x)))
            .map(|c| to_f32([c[0], c[1], c[2], c.get(3).copied().unwrap_or(1.0)]))
    };
    match color {
        Some(c) => Ok(Some(c)),
        None => Err(o.error(
            "`color` must be a hex string such as \"#3b82f6\" or [r, g, b, a] with values from 0 to 1",
        )),
    }
}

/// Extracts convex hull point sets from a custom collider solid (either an existing
/// `CompoundConvex` solid or a single convex solid).
fn append_collider_solid(
    o: &Opts<'_>,
    label: &str,
    piece: &Solid,
    out: &mut Vec<Vec<[f32; 3]>>,
) -> Result<()> {
    if piece.is_empty() {
        return Err(o.error(format!("{label} is empty")));
    }
    match &piece.collider_hint {
        Some(ColliderHint::CompoundConvex(hulls)) => {
            if out.len().saturating_add(hulls.len()) > MAX_COLLIDER_HULLS {
                return Err(o.error(format!(
                    "`collider` exceeds the maximum of {MAX_COLLIDER_HULLS} convex pieces"
                )));
            }
            out.extend(hulls.iter().cloned());
            Ok(())
        }
        _ => {
            let Some(pts) = convex_hull_points(piece) else {
                return Err(o.error(format!(
                    "{label} is concave; pass an array of convex solids `[piece1, piece2, ...]` \
                     or a `union()` of convex solids"
                )));
            };
            if out.len().saturating_add(1) > MAX_COLLIDER_HULLS {
                return Err(o.error(format!(
                    "`collider` exceeds the maximum of {MAX_COLLIDER_HULLS} convex pieces"
                )));
            }
            out.push(pts);
            Ok(())
        }
    }
}

/// Collision shape for `mode` or custom collider solid(s), using the exact shape of the solid
/// where one is known.
fn collider_hint(o: &Opts<'_>, solid: &Solid) -> Result<ColliderHint> {
    let exact = solid.collider_hint.clone();
    let Some(value) = o.get("collider")? else {
        return Ok(match exact {
            Some(hint) => hint,
            None if solid.is_convex() => ColliderHint::ConvexHull,
            None => ColliderHint::AutoVhacd,
        });
    };
    if let Some(s) = value.as_string() {
        let mode = s.to_string()?;
        return match mode.as_str() {
            "auto" => Ok(match exact {
                Some(hint) => hint,
                None if solid.is_convex() => ColliderHint::ConvexHull,
                None => ColliderHint::AutoVhacd,
            }),
            "compound" => Ok(exact.unwrap_or(ColliderHint::AutoVhacd)),
            "convex" => Ok(ColliderHint::ConvexHull),
            "trimesh" => Ok(ColliderHint::TriMesh),
            other => Err(o.error(format!(
                "`collider` must be \"auto\", \"convex\", \"compound\", \"trimesh\", a \
                 convex/compound Solid, or an array of convex Solids; got {other:?}"
            ))),
        };
    }
    if let Some(piece) = value
        .as_object()
        .and_then(|obj| obj.as_class::<JsSolid>())
        .map(|s| s.borrow().solid.clone())
    {
        let mut hulls = Vec::new();
        append_collider_solid(o, "`collider` solid", &piece, &mut hulls)?;
        return Ok(ColliderHint::CompoundConvex(hulls));
    }
    if let Some(array) = value.as_array() {
        if array.is_empty() {
            return Err(o.error("`collider` array must not be empty"));
        }
        let mut hulls = Vec::new();
        for i in 0..array.len() {
            let item: Value = array.get(i)?;
            let piece = item
                .as_object()
                .and_then(|obj| obj.as_class::<JsSolid>())
                .map(|s| s.borrow().solid.clone())
                .ok_or_else(|| o.error(format!("`collider[{i}]` must be a Solid")))?;
            append_collider_solid(o, &format!("`collider[{i}]`"), &piece, &mut hulls)?;
        }
        return Ok(ColliderHint::CompoundConvex(hulls));
    }
    Err(o.error(
        "`collider` must be \"auto\", \"convex\", \"compound\", \"trimesh\", a convex/compound \
         Solid, or an array of convex Solids",
    ))
}

fn default_color(a: &Args<'_>, is_payload: bool) -> [f32; 4] {
    if is_payload {
        return PAYLOAD_COLOR;
    }
    let index = a.host.assembly.borrow().printable_parts().count();
    PART_COLORS[index % PART_COLORS.len()]
}

fn add_part<'js>(a: &Args<'js>, method: &str, is_payload: bool) -> Result<Value<'js>> {
    let name = a.string(0, "name")?;
    let solid = a.solid(1, "solid")?;
    let keys = &[
        "material",
        "infill",
        "color",
        "fixed",
        "mass_g",
        "at",
        "rot",
        "explode_dir",
        "print_up",
        "collider",
    ];
    let o = a.opts(2, &format!("{method}({name:?})"), keys)?;

    if name.is_empty() || name == GROUND {
        return Err(o.error(format!("the name must not be empty or {GROUND:?}")));
    }
    if solid.is_empty() {
        return Err(o.error(
            "the solid is empty; check that a .subtract() or .intersect() did not remove everything",
        ));
    }
    if a.host.assembly.borrow().part_by_name(&name).is_some() {
        return Err(o.error("a part with this name already exists"));
    }

    let material = parse_material(a, &o)?;
    let [rx, ry, rz] = o.vector("rot")?.unwrap_or_default();
    let rotation = DQuat::from_mat3(&rotation_xyz_deg(rx, ry, rz)).normalize();
    let infill = o.number_in(
        "infill",
        0.0..=1.0,
        "a fraction from 0 to 1 (0.25 means 25%)",
    )?;
    let mass_override_g = f32_positive(&o, "mass_g")?;
    let position = f32_vec(&o, "at")?.unwrap_or_default();
    let explode_dir = f32_vec(&o, "explode_dir")?;
    let print_up = o.direction("print_up")?;
    let part_color = color(&o)?.unwrap_or_else(|| default_color(a, is_payload));
    let fixed = o.boolean("fixed")?.unwrap_or(false);
    let hint = collider_hint(&o, &solid)?;
    if let ColliderHint::CompoundConvex(hulls) = &hint
        && hulls
            .iter()
            .flatten()
            .any(|p| !p.iter().all(|c| c.is_finite()))
    {
        return Err(o.error("collider coordinates overflow 32-bit float precision"));
    }

    a.host
        .check_assembly_triangles(&a.ctx, solid.manifold.num_tri())
        .map_err(|e| o.error(e))?;
    let mesh = solid.to_mesh().map_err(|e| o.error(e))?;
    let tri_count = mesh.indices.len();

    let mut part = Part {
        mesh,
        color: part_color,
        material,
        infill: infill.unwrap_or(DEFAULT_INFILL) as f32,
        mass_override_g,
        is_payload,
        fixed,
        initial_pose: Pose {
            position,
            rotation: rotation.as_quat().to_array(),
        },
        collider_hint: hint,
        explode_dir,
        print_up,
        stats: PartStats {
            gear: solid.gear.clone(),
            ..PartStats::default()
        },
        name,
    };
    part.recompute_stats();

    let mut assembly = a.host.assembly.borrow_mut();
    if assembly.part_by_name(&part.name).is_some() {
        return Err(o.error("a part with this name already exists"));
    }
    assembly.parts.push(part);
    a.host.add_assembly_triangles(tri_count);
    Ok(a.this.clone())
}

fn parse_material<'js>(a: &Args<'js>, o: &Opts<'js>) -> Result<Material> {
    let Some(val) = o.get("material")? else {
        return Ok(Material::default());
    };
    if let Some(s) = val.as_string() {
        let name = s.to_string()?;
        return Material::try_preset(&name).ok_or_else(|| {
            o.error(format!(
                "unknown material {name:?}; known materials: {}",
                Material::KNOWN_PRESETS.join(", ")
            ))
        });
    }
    if val.is_array() || !val.is_object() {
        return Err(o.error(
            "`material` must be a preset name (e.g. \"PLA\") or an object \
             `{ base?, name?, density_g_cm3?, friction?, restitution?, youngs_modulus_mpa?, \
             yield_strength_mpa?, layer_yield_ratio? }`",
        ));
    }
    let keys = &[
        "base",
        "name",
        "density_g_cm3",
        "friction",
        "restitution",
        "youngs_modulus_mpa",
        "yield_strength_mpa",
        "layer_yield_ratio",
    ];
    let mo = Opts::from_value(&a.ctx, "material".into(), Some(val), keys)?;
    let base_name = mo.string("base")?;
    let mut mat = match base_name.as_deref() {
        Some(base) => Material::try_preset(base).ok_or_else(|| {
            mo.error(format!(
                "unknown base material {base:?}; known materials: {}",
                Material::KNOWN_PRESETS.join(", ")
            ))
        })?,
        None => Material::default(),
    };
    let base_yield = mat.yield_strength_mpa();
    let base_ratio = mat.effective_layer_yield_ratio();
    let orig_name = mat.name.clone();

    if let Some(custom_name) = mo.string("name")? {
        if custom_name.trim().is_empty() {
            return Err(mo.error("`name` must not be empty"));
        }
        mat.name = custom_name;
    } else if base_name.is_none() {
        mat.name = "Custom".into();
    }
    if let Some(d) = f32_positive(&mo, "density_g_cm3")? {
        mat.density_g_cm3 = d;
    }
    if let Some(f) = f32_non_neg(&mo, "friction")? {
        mat.friction = f;
    }
    if let Some(r) = mo.number_in("restitution", 0.0..=1.0, "between 0 and 1")? {
        mat.restitution = r as f32;
    }
    if let Some(e) = f32_positive(&mo, "youngs_modulus_mpa")? {
        mat.youngs_modulus_mpa = e;
    }
    let yield_override = f32_positive(&mo, "yield_strength_mpa")?;
    let ratio_override = match f32_positive(&mo, "layer_yield_ratio")? {
        Some(r) if r > 1.0 => {
            return Err(mo.error(format!(
                "`layer_yield_ratio` must be in (0, 1], got {r}"
            )));
        }
        other => other,
    };
    let renamed = mat.name != orig_name;
    mat.yield_strength_mpa = yield_override.or_else(|| renamed.then_some(base_yield));
    mat.layer_yield_ratio = ratio_override.or_else(|| renamed.then_some(base_ratio));
    Ok(mat)
}

fn parse_gravity(o: &Opts<'_>) -> Result<(bool, Option<[f32; 3]>)> {
    let Some(val) = o.get("gravity")? else {
        return Ok((true, None));
    };
    if let Some(b) = val.as_bool() {
        return Ok((b, None));
    }
    if val.is_array() {
        let Some(v) = f32_vec(o, "gravity")? else {
            return Err(o.error("`gravity` must be a boolean or a 3-number vector [gx, gy, gz] in m/s^2"));
        };
        if v == [0.0; 3] {
            return Ok((false, None));
        }
        return Ok((true, Some(v)));
    }
    Err(o.error("`gravity` must be a boolean or a 3-number vector [gx, gy, gz] in m/s^2"))
}

fn add_joint<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let keys = &[
        "name",
        "kind",
        "parent",
        "child",
        "anchor",
        "axis",
        "limits",
        "motor_velocity",
        "motor_max_force",
        "gear_ratio",
        "contacts",
        "stiffness",
        "damping",
        "rest_pos",
        "friction",
    ];
    let unnamed = a.opts(0, "joint()", keys)?;
    let name = unnamed.require("name", unnamed.string("name")?)?;
    let o = a.opts(0, &format!("joint({name:?})"), keys)?;
    let kind: JointKind = o.require("kind", o.choice("kind")?)?;
    let contacts = o.boolean("contacts")?.unwrap_or(false);
    if contacts
        && !matches!(
            kind,
            JointKind::Revolute | JointKind::Prismatic | JointKind::Spherical
        )
    {
        return Err(o.error(
            "`contacts: true` is only supported on \"revolute\", \"prismatic\", and \"spherical\" joints \
             (use `contact_mode: \"full_contact\"` for tooth contact on gears/racks)",
        ));
    }
    let motor_velocity = f32_opt(&o, "motor_velocity")?;
    let stiffness = f32_non_neg(&o, "stiffness")?;
    let damping = f32_non_neg(&o, "damping")?;
    let rest_pos = f32_opt(&o, "rest_pos")?;
    let friction = f32_non_neg(&o, "friction")?;
    let has_passive =
        stiffness.is_some() || damping.is_some() || rest_pos.is_some() || friction.is_some();
    if has_passive && !matches!(kind, JointKind::Revolute | JointKind::Prismatic) {
        return Err(o.error(
            "`stiffness`, `damping`, `rest_pos`, and `friction` are only supported on \
             \"revolute\" and \"prismatic\" joints",
        ));
    }
    if rest_pos.is_some() && !stiffness.is_some_and(|k| k > 0.0) {
        return Err(o.error("`rest_pos` requires `stiffness` > 0"));
    }
    if motor_velocity.is_some() && has_passive {
        return Err(o.error(
            "`motor_velocity` cannot be combined with `stiffness`, `damping`, `rest_pos`, or \
             `friction` on the same joint",
        ));
    }

    let mut anchor = f32_vec(&o, "anchor")?;
    let mut axis = o.direction("axis")?;
    // Couplings and welds act the same wherever they are anchored.
    if !matches!(
        kind,
        JointKind::Revolute | JointKind::Prismatic | JointKind::Spherical
    ) {
        anchor = anchor.or(Some([0.0; 3]));
    }
    if !matches!(kind, JointKind::Revolute | JointKind::Prismatic) {
        axis = axis.or(Some([0.0, 0.0, 1.0]));
    }
    let limits = f32_vec(&o, "limits")?;
    if let Some([low, high]) = limits.filter(|[low, high]| low > high) {
        return Err(o.error(format!("`limits` must be [min, max], got [{low}, {high}]")));
    }

    let joint = JointDef {
        kind,
        parent: o.require("parent", o.string("parent")?)?,
        child: o.require("child", o.string("child")?)?,
        anchor: o.require("anchor", anchor)?,
        axis: o.require("axis", axis)?,
        limits,
        motor_velocity,
        motor_max_force: f32_non_neg(&o, "motor_max_force")?,
        gear_ratio: f32_opt(&o, "gear_ratio")?,
        contacts,
        stiffness,
        damping,
        rest_pos,
        friction,
        name,
    };
    let mut assembly = a.host.assembly.borrow_mut();
    if assembly.joints.iter().any(|j| j.name == joint.name) {
        return Err(o.error("a joint with this name already exists"));
    }
    assembly.joints.push(joint);
    Ok(a.this.clone())
}

fn add_push(o: &Opts<'_>) -> Result<PushDef> {
    Ok(PushDef {
        target: o.require("target", o.string("target")?)?,
        point: f32_vec(o, "point")?,
        dir: o.require("dir", o.direction("dir")?)?,
        force_n: o.require("force_n", f32_opt(o, "force_n")?)?,
        start_s: f32_non_neg(o, "start_s")?.unwrap_or(0.0),
        duration_s: f32_positive(o, "duration_s")?.unwrap_or(DEFAULT_PUSH_DURATION_S as f32),
    })
}

fn add_expectation(o: &Opts<'_>) -> Result<MotionExpectation> {
    let part = o.require("part", o.string("part")?)?;
    if part.is_empty() {
        return Err(o.error("`part` must not be empty"));
    }
    let min_travel_mm = f32_non_neg(o, "min_travel_mm")?;
    let max_travel_mm = f32_non_neg(o, "max_travel_mm")?;
    let min_rotation_deg = f32_non_neg(o, "min_rotation_deg")?;
    let max_rotation_deg = f32_non_neg(o, "max_rotation_deg")?;
    let max_tilt_deg = f32_non_neg(o, "max_tilt_deg")?;
    if min_travel_mm.is_none()
        && max_travel_mm.is_none()
        && min_rotation_deg.is_none()
        && max_rotation_deg.is_none()
        && max_tilt_deg.is_none()
    {
        return Err(o.error(
            "at least one bound (`min_travel_mm`, `max_travel_mm`, `min_rotation_deg`, `max_rotation_deg`, `max_tilt_deg`) is required",
        ));
    }
    if let (Some(min), Some(max)) = (min_travel_mm, max_travel_mm)
        && min > max
    {
        return Err(o.error(format!(
            "`min_travel_mm` ({min}) is greater than `max_travel_mm` ({max})"
        )));
    }
    if let (Some(min), Some(max)) = (min_rotation_deg, max_rotation_deg)
        && min > max
    {
        return Err(o.error(format!(
            "`min_rotation_deg` ({min}) is greater than `max_rotation_deg` ({max})"
        )));
    }
    Ok(MotionExpectation {
        part,
        min_travel_mm,
        max_travel_mm,
        min_rotation_deg,
        max_rotation_deg,
        max_tilt_deg,
    })
}

fn parse_param_overrides<'js>(o: &Opts<'js>) -> Result<ParamOverrides> {
    let Some(val) = o.get("params")? else {
        return Ok(ParamOverrides::new());
    };
    let Some(obj) = val.into_object() else {
        return Err(o.error("`params` must be an object mapping parameter names to numbers"));
    };
    let mut map = ParamOverrides::new();
    for entry in obj.props::<String, Value>() {
        let (param_name, raw) = entry?;
        if param_name.trim().is_empty() {
            return Err(o.error("`params` keys must be non-empty parameter names"));
        }
        let Some(num) = raw.as_number().filter(|v| v.is_finite()) else {
            return Err(o.error(format!("`params[{param_name:?}]` must be a finite number")));
        };
        map.insert(param_name, num);
    }
    Ok(map)
}

fn add_overlap_allowance(o: &Opts<'_>) -> Result<OverlapAllowance> {
    let a = o.require("a", o.string("a")?)?;
    let b = o.require("b", o.string("b")?)?;
    if a.trim().is_empty() || b.trim().is_empty() {
        return Err(o.error("`a` and `b` must be non-empty part names"));
    }
    if a == b {
        return Err(o.error(format!("`a` and `b` are both {a:?}")));
    }
    let max_mm = o.require("max_mm", f32_non_neg(o, "max_mm")?)?;
    Ok(OverlapAllowance { a, b, max_mm })
}

fn add_test<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let name = a.string(0, "name")?;
    let keys = &[
        "duration_s",
        "dt_s",
        "gravity",
        "ground_plane",
        "ground_z_mm",
        "ground_friction",
        "pushes",
        "sweep_forces_n",
        "check_interference",
        "min_clearance_mm",
        "contact_mode",
        "fixed_parts",
        "motors",
        "params",
        "expect",
        "check",
        "allow_overlap",
        "clearance_samples",
    ];
    let o = a.opts(1, &format!("test({name:?})"), keys)?;
    let push_keys = &["target", "point", "dir", "force_n", "start_s", "duration_s"];
    let pushes = o.list("pushes", push_keys)?;
    let expect_keys = &[
        "part",
        "min_travel_mm",
        "max_travel_mm",
        "min_rotation_deg",
        "max_rotation_deg",
        "max_tilt_deg",
    ];
    let expect = o.list("expect", expect_keys)?;
    let overlap_keys = &["a", "b", "max_mm"];
    let allow_overlap_opts = o.list("allow_overlap", overlap_keys)?;
    let allow_overlap: Vec<OverlapAllowance> = allow_overlap_opts
        .iter()
        .map(add_overlap_allowance)
        .collect::<Result<_>>()?;
    let mut seen_pairs = HashSet::new();
    for entry in &allow_overlap {
        let pair = if entry.a <= entry.b {
            (entry.a.as_str(), entry.b.as_str())
        } else {
            (entry.b.as_str(), entry.a.as_str())
        };
        if !seen_pairs.insert(pair) {
            return Err(o.error(format!(
                "`allow_overlap` lists pair ({:?}, {:?}) more than once",
                entry.a, entry.b
            )));
        }
    }
    let clearance_samples = match o.count("clearance_samples")? {
        Some(n) if !(2..=2000).contains(&n) => {
            return Err(o.error(format!(
                "`clearance_samples` must be between 2 and 2000, got {n}"
            )));
        }
        Some(n) => Some(n as usize),
        None => None,
    };
    let check = o
        .function_source("check")?
        .map(|source| validate_sim_check(&source).map_err(|e| o.error(e)))
        .transpose()?;
    let params = parse_param_overrides(&o)?;
    let (gravity, gravity_mps2) = parse_gravity(&o)?;
    let d = SimTestDef::default();
    let test = SimTestDef {
        duration_s: f32_positive(&o, "duration_s")?.unwrap_or(d.duration_s),
        dt_s: f32_positive(&o, "dt_s")?.unwrap_or(d.dt_s),
        gravity,
        gravity_mps2,
        ground_plane: o.boolean("ground_plane")?.unwrap_or(d.ground_plane),
        ground_z_mm: f32_opt(&o, "ground_z_mm")?,
        ground_friction: f32_non_neg(&o, "ground_friction")?.unwrap_or(d.ground_friction),
        pushes: pushes.iter().map(add_push).collect::<Result<_>>()?,
        sweep_forces_n: f32_numbers(&o, "sweep_forces_n")?,
        check_interference: o
            .boolean("check_interference")?
            .unwrap_or(d.check_interference),
        min_clearance_mm: f32_non_neg(&o, "min_clearance_mm")?.unwrap_or(d.min_clearance_mm),
        contact_mode: o.choice("contact_mode")?.unwrap_or(d.contact_mode),
        fixed_parts: o.strings("fixed_parts")?.unwrap_or_default(),
        motors: o.boolean("motors")?,
        params,
        expect: expect.iter().map(add_expectation).collect::<Result<_>>()?,
        check,
        allow_overlap,
        clearance_samples,
        name,
    };
    let mut assembly = a.host.assembly.borrow_mut();
    if assembly.tests.iter().any(|t| t.name == test.name) {
        return Err(o.error("a test with this name already exists"));
    }
    assembly.tests.push(test);
    Ok(a.this.clone())
}

fn add_scene<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let name = a.string(0, "name")?;
    let keys = &[
        "description",
        "gravity",
        "ground_plane",
        "ground_z_mm",
        "ground_friction",
        "contact_mode",
        "fixed_parts",
        "motors",
        "params",
        "view",
    ];
    let o = a.opts(1, &format!("scene({name:?})"), keys)?;
    if name.trim().is_empty() {
        return Err(o.error("`name` must not be empty"));
    }
    let (gravity, gravity_mps2) = parse_gravity(&o)?;
    let d = PhysicsSceneDef::default();
    let scene = PhysicsSceneDef {
        description: o.string("description")?,
        gravity,
        gravity_mps2,
        ground_plane: o.boolean("ground_plane")?.unwrap_or(d.ground_plane),
        ground_z_mm: f32_opt(&o, "ground_z_mm")?,
        ground_friction: f32_non_neg(&o, "ground_friction")?.unwrap_or(d.ground_friction),
        contact_mode: o.choice("contact_mode")?.unwrap_or(d.contact_mode),
        fixed_parts: o.strings("fixed_parts")?.unwrap_or_default(),
        motors: o.boolean("motors")?.unwrap_or(d.motors),
        params: parse_param_overrides(&o)?,
        view: parse_step_view(a, &o)?,
        name,
    };
    let mut assembly = a.host.assembly.borrow_mut();
    if assembly.physics_scenes.iter().any(|s| s.name == scene.name) {
        return Err(o.error("a scene with this name already exists"));
    }
    assembly.physics_scenes.push(scene);
    Ok(a.this.clone())
}

fn add_bom<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let name = a.string(0, "name")?;
    let qty = a.count(1, "qty")?;
    let keys = &["spec", "notes"];
    let o = a.opts(2, &format!("bom({name:?})"), keys)?;
    if name.trim().is_empty() {
        return Err(o.error("`name` must not be empty"));
    }
    if qty < 1 {
        return Err(o.error(format!("`qty` must be a positive integer >= 1, got {qty}")));
    }
    let item = BomItem {
        name,
        qty,
        spec: o.string("spec")?,
        notes: o.string("notes")?,
    };
    a.host.assembly.borrow_mut().bom.push(item);
    Ok(a.this.clone())
}

fn parse_step_view<'js>(a: &Args<'js>, o: &Opts<'js>) -> Result<Option<StepCameraView>> {
    let Some(val) = o.get("view")? else {
        return Ok(None);
    };
    if let Some(s) = val.as_string() {
        let name = s.to_string()?.trim().to_ascii_lowercase();
        let valid = ["iso", "isometric", "front", "back", "rear", "left", "right", "side", "top", "bottom"];
        if !valid.contains(&name.as_str()) {
            return Err(o.error(format!(
                "`view` preset {name:?} is unknown; expected iso, front, back, left, right, top or bottom"
            )));
        }
        return Ok(Some(StepCameraView::Preset { name }));
    }
    let vo = Opts::from_value(
        &a.ctx,
        "step.view".into(),
        Some(val),
        &["yaw_deg", "pitch_deg", "eye", "target"],
    )?;
    if let (Some(yaw_deg), Some(pitch_deg)) = (f32_opt(&vo, "yaw_deg")?, f32_opt(&vo, "pitch_deg")?)
    {
        return Ok(Some(StepCameraView::Angles { yaw_deg, pitch_deg }));
    }
    if let (Some(eye), Some(target)) = (f32_vec(&vo, "eye")?, f32_vec(&vo, "target")?) {
        return Ok(Some(StepCameraView::LookAt { eye, target }));
    }
    Err(vo.error("`view` must be a preset string, `{ yaw_deg, pitch_deg }`, or `{ eye, target }`"))
}

fn parse_step_part_motion<'js>(
    a: &Args<'js>,
    o: &Opts<'js>,
) -> Result<BTreeMap<String, StepPartMotion>> {
    let Some(val) = o.get("part_motion")? else {
        return Ok(BTreeMap::new());
    };
    let Some(obj) = val.into_object() else {
        return Err(o.error("`part_motion` must be an object mapping part names to motion options"));
    };
    let mut map = BTreeMap::new();
    let motion_keys = &[
        "from_offset_mm",
        "to_offset_mm",
        "from_rot_deg",
        "to_rot_deg",
        "pivot_mm",
        "opacity",
    ];
    for entry in obj.props::<String, Value>() {
        let (part_name, motion_val) = entry?;
        if part_name.trim().is_empty() {
            return Err(o.error("`part_motion` keys must be non-empty part names"));
        }
        let mo = Opts::from_value(
            &a.ctx,
            format!("part_motion[{part_name:?}]"),
            Some(motion_val),
            motion_keys,
        )?;
        let opacity = mo
            .number_in("opacity", 0.0..=1.0, "between 0 and 1")?
            .map(|v| v as f32);
        map.insert(
            part_name,
            StepPartMotion {
                from_offset_mm: f32_vec(&mo, "from_offset_mm")?,
                to_offset_mm: f32_vec(&mo, "to_offset_mm")?,
                from_rot_deg: f32_vec(&mo, "from_rot_deg")?,
                to_rot_deg: f32_vec(&mo, "to_rot_deg")?,
                pivot_mm: f32_vec(&mo, "pivot_mm")?,
                opacity,
            },
        );
    }
    Ok(map)
}

fn add_step<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let title = a.string(0, "title")?;
    let keys = &[
        "parts",
        "instruction",
        "hardware",
        "slide_dir",
        "slide_mm",
        "rot_start_deg",
        "view",
        "part_motion",
    ];
    let o = a.opts(1, &format!("step({title:?})"), keys)?;
    if title.trim().is_empty() {
        return Err(o.error("`title` must not be empty"));
    }
    let instruction = o.require("instruction", o.string("instruction")?)?;
    if instruction.trim().is_empty() {
        return Err(o.error("`instruction` must not be empty"));
    }
    let parts = o.require("parts", o.strings("parts")?)?;
    for (i, part) in parts.iter().enumerate() {
        if part.trim().is_empty() {
            return Err(o.error(format!("`parts[{i}]` must not be empty")));
        }
    }
    let hardware = o.strings("hardware")?.unwrap_or_default();
    for (i, item) in hardware.iter().enumerate() {
        if item.trim().is_empty() {
            return Err(o.error(format!("`hardware[{i}]` must not be empty")));
        }
    }
    let slide_dir = f32_vec(&o, "slide_dir")?;
    let slide_mm = f32_non_neg(&o, "slide_mm")?;
    let rot_start_deg = f32_vec(&o, "rot_start_deg")?;
    let view = parse_step_view(a, &o)?;
    let part_motion = parse_step_part_motion(a, &o)?;
    let step = AssemblyStep {
        title,
        instruction,
        parts,
        hardware,
        slide_dir,
        slide_mm,
        rot_start_deg,
        view,
        part_motion,
    };
    a.host.assembly.borrow_mut().build_steps.push(step);
    Ok(a.this.clone())
}

fn add_stress<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let name = a.string(0, "name")?;
    let keys = &[
        "part",
        "force_n",
        "point_mm",
        "support",
        "layer_normal",
        "resolution",
        "min_safety_factor",
        "description",
        "ghost_parts",
        "hide_parts",
        "params",
    ];
    let o = a.opts(1, &format!("stress({name:?})"), keys)?;
    if name.trim().is_empty() {
        return Err(o.error("`name` must not be empty"));
    }
    let part = o.require("part", o.string("part")?)?;
    if part.trim().is_empty() {
        return Err(o.error("`part` must not be empty"));
    }
    let force_n = o.require("force_n", f32_vec(&o, "force_n")?)?;
    if force_n.iter().map(|v| f64::from(*v) * f64::from(*v)).sum::<f64>() <= 1e-12 {
        return Err(o.error("`force_n` must be a non-zero force vector"));
    }
    let point_mm = f32_vec(&o, "point_mm")?;
    let support: SupportMode = o.choice("support")?.unwrap_or_default();
    let layer_normal = o.direction("layer_normal")?;
    let resolution = o.choice::<StressResolution>("resolution")?.unwrap_or_default();
    let min_safety_factor = f32_positive(&o, "min_safety_factor")?;
    let description = o.string("description")?;
    let ghost_parts = o.strings("ghost_parts")?.unwrap_or_default();
    let hide_parts = o.strings("hide_parts")?.unwrap_or_default();
    let params = parse_param_overrides(&o)?;
    let case = StressCaseDef {
        name,
        description,
        load: LoadCase {
            part,
            force_n,
            point_mm,
            support,
            layer_normal,
            resolution,
            min_safety_factor,
        },
        ghost_parts,
        hide_parts,
        params,
    };
    let mut assembly = a.host.assembly.borrow_mut();
    if assembly.stress_cases.iter().any(|c| c.name == case.name) {
        return Err(o.error("a stress case with this name already exists"));
    }
    assembly.stress_cases.push(case);
    Ok(a.this.clone())
}

/// Resolves names between parts, joints and tests, which may be declared in any order.
pub fn finish(mut assembly: Assembly, overrides: &ParamOverrides) -> AnyResult<Assembly> {
    ensure!(
        !assembly.parts.is_empty(),
        "the script defined no parts; end it with assembly(\"name\").part(\"body\", solid)"
    );
    for name in overrides.keys() {
        if !assembly.params.iter().any(|p| &p.name == name) {
            tracing::warn!("ignoring override of unknown parameter {name:?}");
        }
    }

    let names: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
    let require_part = |user: String, role: &str, name: &str| {
        ensure!(
            names.contains(&name),
            "{user}: {role} {name:?} is not a part; parts: {}",
            names.join(", ")
        );
        Ok(())
    };
    for joint in &assembly.joints {
        let user = format!("joint({:?})", joint.name);
        if joint.parent != GROUND {
            require_part(user.clone(), "parent", &joint.parent)?;
        }
        require_part(user.clone(), "child", &joint.child)?;
        ensure!(
            joint.parent != joint.child,
            "{user}: parent and child are both {:?}",
            joint.child
        );
    }
    let param_names: Vec<&str> = assembly.params.iter().map(|p| p.name.as_str()).collect();
    let require_param = |user: String, name: &str| {
        ensure!(
            param_names.contains(&name),
            "{user}: params key {name:?} is not a declared param(); params: {}",
            param_names.join(", ")
        );
        Ok(())
    };
    for test in &assembly.tests {
        for push in &test.pushes {
            require_part(
                format!("test({:?})", test.name),
                "push target",
                &push.target,
            )?;
        }
        for part_name in &test.fixed_parts {
            require_part(format!("test({:?})", test.name), "fixed_parts", part_name)?;
        }
        for exp in &test.expect {
            require_part(format!("test({:?})", test.name), "expect part", &exp.part)?;
        }
        for entry in &test.allow_overlap {
            require_part(format!("test({:?})", test.name), "allow_overlap.a", &entry.a)?;
            require_part(format!("test({:?})", test.name), "allow_overlap.b", &entry.b)?;
        }
        for param_name in test.params.keys() {
            require_param(format!("test({:?})", test.name), param_name)?;
        }
    }
    for scene in &assembly.physics_scenes {
        for part_name in &scene.fixed_parts {
            require_part(format!("scene({:?})", scene.name), "fixed_parts", part_name)?;
        }
        for param_name in scene.params.keys() {
            require_param(format!("scene({:?})", scene.name), param_name)?;
        }
    }
    for step in &assembly.build_steps {
        for part_name in &step.parts {
            require_part(format!("step({:?})", step.title), "part", part_name)?;
        }
        for part_name in step.part_motion.keys() {
            require_part(format!("step({:?})", step.title), "part_motion part", part_name)?;
        }
    }
    for case in &assembly.stress_cases {
        require_part(format!("stress({:?})", case.name), "part", &case.load.part)?;
        for p in &case.ghost_parts {
            require_part(format!("stress({:?})", case.name), "ghost_parts", p)?;
        }
        for p in &case.hide_parts {
            require_part(format!("stress({:?})", case.name), "hide_parts", p)?;
        }
        for param_name in case.params.keys() {
            require_param(format!("stress({:?})", case.name), param_name)?;
        }
    }

    let teeth = |name: &str| {
        let gear = assembly.part_by_name(name)?.stats.gear.as_ref()?;
        Some(gear.teeth as f32)
    };
    let mut ratios = Vec::with_capacity(assembly.joints.len());
    for joint in &assembly.joints {
        let ratio = match (joint.kind, joint.gear_ratio) {
            (JointKind::Gear, None) => match (teeth(&joint.parent), teeth(&joint.child)) {
                (Some(parent), Some(child)) => Some(-parent / child),
                _ => bail!(
                    "joint({:?}): `gear_ratio` is required because parent and child are not both spurGear() parts",
                    joint.name
                ),
            },
            (JointKind::RackAndPinion, None) => bail!(
                "joint({:?}): `gear_ratio` is required (rack mm/s per pinion rad/s, the signed pitch radius)",
                joint.name
            ),
            (_, ratio) => ratio,
        };
        ratios.push(ratio);
    }
    for (joint, ratio) in assembly.joints.iter_mut().zip(ratios) {
        joint.gear_ratio = ratio;
    }
    Ok(assembly)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hex_colors() {
        assert_eq!(parse_hex_color("#ff0000"), Some([1.0, 0.0, 0.0, 1.0]));
        assert_eq!(parse_hex_color("#0f0"), Some([0.0, 1.0, 0.0, 1.0]));
        assert_eq!(parse_hex_color("#0000ff00"), Some([0.0, 0.0, 1.0, 0.0]));
        for bad in ["red", "#12345", "#gggggg", "#€€", "#+1+1+1", ""] {
            assert_eq!(parse_hex_color(bad), None, "{bad}");
        }
    }
}
