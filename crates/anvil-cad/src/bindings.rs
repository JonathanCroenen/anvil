//! Geometry functions and classes exposed to scripts.

use crate::args::{Args, Opts};
use crate::gears::{self, RackSpec, SpurGearSpec};
use crate::geom::{Bevel, ExtrudeOptions, Profile2D, Solid};
use crate::import;
use crate::runtime::{Host, HostRef, LiveProfileVertices, LiveTriangles};
use anyhow::ensure;
use glam::{DVec2, DVec3};
use manifold3d::JoinType;
use rquickjs::class::{JsClass, Readable, Trace, Tracer};
use rquickjs::function::{Constructor, Rest, This};
use rquickjs::object::Property;
use rquickjs::{Class, Ctx, Function, IntoJs, JsLifetime, Object, Result, Value};
use std::ops::Bound;
use std::rc::Rc;

/// Default `clearance` of gears and racks, a typical FDM fit.
const DEFAULT_GEAR_CLEARANCE_MM: f64 = 0.2;
const DEFAULT_PRESSURE_ANGLE_DEG: f64 = 20.0;

pub type NativeFn = for<'js> fn(&Args<'js>) -> Result<Value<'js>>;

/// A script function: its call signature, whose leading identifier is its name, and its body.
pub type Entry = (&'static str, NativeFn);

pub fn entry_name(signature: &'static str) -> &'static str {
    signature.split('(').next().unwrap_or(signature)
}

/// Defines `entries` as functions on `target`. `prefix` is prepended to names in errors.
pub fn define<'js>(
    target: &Object<'js>,
    host: &Rc<Host>,
    prefix: &str,
    entries: &'static [Entry],
) -> Result<()> {
    for &(usage, body) in entries {
        let key = entry_name(usage);
        let name: Rc<str> = format!("{prefix}{key}").into();
        let host = Rc::clone(host);
        let call = move |ctx: Ctx<'js>, this: This<Value<'js>>, values: Rest<Value<'js>>| {
            let args = Args {
                ctx,
                host: Rc::clone(&host),
                name: Rc::clone(&name),
                usage,
                this: this.0,
                values: values.0,
            };
            args.host.check_time(&args.ctx)?;
            body(&args)
        };
        target.set(
            key,
            Function::new(target.ctx().clone(), call)?.with_name(key)?,
        )?;
    }
    Ok(())
}

/// Implements the traits of a script class that owns no JavaScript values.
macro_rules! script_class {
    ($type:ty, $name:literal, $methods:expr) => {
        impl<'js> Trace<'js> for $type {
            fn trace<'a>(&self, _: Tracer<'a, 'js>) {}
        }

        // SAFETY: the type is 'static and holds no value tied to a JavaScript lifetime.
        unsafe impl<'js> JsLifetime<'js> for $type {
            type Changed<'to> = $type;
        }

        impl<'js> JsClass<'js> for $type {
            const NAME: &'static str = $name;
            type Mutable = Readable;

            fn prototype(ctx: &Ctx<'js>) -> Result<Option<Object<'js>>> {
                let host = ctx
                    .userdata::<HostRef>()
                    .expect("the host is stored before any script class is used");
                let prototype = Object::new(ctx.clone())?;
                define(&prototype, &host.0, concat!($name, "."), $methods)?;
                Ok(Some(prototype))
            }

            fn constructor(_: &Ctx<'js>) -> Result<Option<Constructor<'js>>> {
                Ok(None)
            }
        }
    };
}
pub(crate) use script_class;

pub struct JsSolid {
    pub solid: Solid,
    _live: LiveTriangles,
}
script_class!(JsSolid, "Solid", SOLID_METHODS);

pub struct JsProfile {
    pub profile: Profile2D,
    _live: LiveProfileVertices,
}
script_class!(JsProfile, "Profile2D", PROFILE_METHODS);

fn solid<'js>(a: &Args<'js>, solid: anyhow::Result<Solid>) -> Result<Value<'js>> {
    let evaluated = solid.and_then(|s| s.evaluate(&a.host.exec));
    a.host.check_time(&a.ctx)?;
    let solid = a.check(evaluated)?;
    let live = a.check(a.host.track_triangles(&a.ctx, solid.manifold.num_tri()))?;
    let solid = JsSolid { solid, _live: live };
    Class::instance(a.ctx.clone(), solid)?.into_js(&a.ctx)
}

fn profile<'js>(a: &Args<'js>, profile: anyhow::Result<Profile2D>) -> Result<Value<'js>> {
    let validated = profile.and_then(Profile2D::validate);
    a.host.check_time(&a.ctx)?;
    let profile = a.check(validated)?;
    let live = a.check(
        a.host
            .track_profile_vertices(&a.ctx, profile.section.num_vert()),
    )?;
    let profile = JsProfile {
        profile,
        _live: live,
    };
    Class::instance(a.ctx.clone(), profile)?.into_js(&a.ctx)
}

fn vec3(a: &Args<'_>, names: [&str; 3]) -> Result<DVec3> {
    Ok(DVec3::new(
        a.number(0, names[0])?,
        a.number(1, names[1])?,
        a.number(2, names[2])?,
    ))
}

/// Reads `{ centered: true }` or a plain boolean at `index`.
fn centered(a: &Args<'_>, index: usize) -> Result<bool> {
    if let Some(flag) = a.get(index).and_then(|v| v.as_bool()) {
        return Ok(flag);
    }
    let opts = a.opts(index, &format!("{}()", a.name), &["centered"])?;
    Ok(opts.boolean("centered")?.unwrap_or(false))
}

/// Applies `centered` to a solid that was built from the origin corner.
fn place(solid: anyhow::Result<Solid>, centered: bool) -> anyhow::Result<Solid> {
    if centered { solid?.center() } else { solid }
}

/// Reads the option form of `extrude()` at argument 1.
fn extrude_options(a: &Args<'_>) -> Result<ExtrudeOptions> {
    let keys = &[
        "chamfer",
        "chamferTop",
        "chamferBottom",
        "fillet",
        "filletTop",
        "filletBottom",
        "segs",
        "divisions",
        "twistDeg",
        "scaleTop",
    ];
    let o = a.opts(1, "Profile2D.extrude()", keys)?;
    if a.get(2).is_some() || a.get(3).is_some() {
        return Err(a.error("put `twistDeg` and `scaleTop` inside the options object"));
    }
    let scale_top = match o.get("scaleTop")? {
        Some(v) if v.is_array() => o.vector::<2>("scaleTop")?.map(DVec2::from),
        _ => o.number("scaleTop")?.map(DVec2::splat),
    };
    Ok(ExtrudeOptions {
        divisions: o.count("divisions")?,
        twist_deg: o.number("twistDeg")?.unwrap_or(0.0),
        scale_top: scale_top.unwrap_or(DVec2::ONE),
        top: bevel(&o, "Top")?,
        bottom: bevel(&o, "Bottom")?,
        segs: o.count("segs")?,
    })
}

/// Reads the bevel of one end. `end` is the suffix of the options that apply to that end only.
fn bevel(o: &Opts<'_>, end: &str) -> Result<Option<Bevel>> {
    let size = |kind: &str| -> Result<Option<f64>> {
        let positive = (Bound::Excluded(0.0), Bound::Unbounded);
        let both = o.number_in(kind, positive, "greater than 0")?;
        let one = o.number_in(&format!("{kind}{end}"), positive, "greater than 0")?;
        Ok(one.or(both))
    };
    match (size("chamfer")?, size("fillet")?) {
        (Some(_), Some(_)) => Err(o.error(format!(
            "`chamfer{end}` and `fillet{end}` cannot be combined on the same end (`chamfer` and `fillet` set both ends); give each end one of them, such as {{ filletTop: 1, chamferBottom: 0.5 }}"
        ))),
        (Some(c), None) => Ok(Some(Bevel::Chamfer(c))),
        (None, Some(r)) => Ok(Some(Bevel::Fillet(r))),
        (None, None) => Ok(None),
    }
}

pub const GLOBALS: &[Entry] = &[
    ("rect(w, h, { centered }?)", |a| {
        profile(
            a,
            Profile2D::rect(a.number(0, "w")?, a.number(1, "h")?, centered(a, 2)?),
        )
    }),
    ("circle(r, segs?)", |a| {
        profile(
            a,
            Profile2D::circle(a.number(0, "r")?, a.opt_count(1, "segs")?),
        )
    }),
    ("polygon([[x, y], ...])", |a| {
        profile(a, Profile2D::polygon(&a.points(0, "points")?))
    }),
    ("roundedRect(w, h, r, segs?)", |a| {
        let (w, h, r) = (a.number(0, "w")?, a.number(1, "h")?, a.number(2, "r")?);
        profile(a, Profile2D::rounded_rect(w, h, r, a.opt_count(3, "segs")?))
    }),
    ("regularPolygon(sides, r)", |a| {
        profile(
            a,
            Profile2D::regular_polygon(a.count(0, "sides")?, a.number(1, "r")?),
        )
    }),
    ("box(x, y, z, { centered }?)", |a| {
        let v = vec3(a, ["x", "y", "z"])?;
        solid(a, Solid::cuboid(v.x, v.y, v.z, centered(a, 3)?))
    }),
    ("cube(size, { centered }?)", |a| {
        let s = a.number(0, "size")?;
        solid(a, Solid::cuboid(s, s, s, centered(a, 1)?))
    }),
    ("roundedBox(x, y, z, r, segs?, { centered }?)", |a| {
        let v = vec3(a, ["x", "y", "z"])?;
        let r = a.number(3, "r")?;
        // `segs` may be left out in front of the options.
        let has_segs = a.get(4).is_none_or(|v| v.is_number());
        let segs = if has_segs {
            a.opt_count(4, "segs")?
        } else {
            None
        };
        let centered = centered(a, if has_segs { 5 } else { 4 })?;
        solid(
            a,
            place(Solid::rounded_box(v.x, v.y, v.z, r, segs), centered),
        )
    }),
    ("chamferedBox(x, y, z, chamfer, { centered }?)", |a| {
        let v = vec3(a, ["x", "y", "z"])?;
        let chamfer = a.number(3, "chamfer")?;
        solid(
            a,
            place(
                Solid::chamfered_box(v.x, v.y, v.z, chamfer),
                centered(a, 4)?,
            ),
        )
    }),
    ("cylinder(r, h, segs?, { centered }?)", |a| {
        let (r, h) = (a.number(0, "r")?, a.number(1, "h")?);
        let has_segs = a.get(2).is_none_or(|v| v.is_number());
        let segs = if has_segs {
            a.opt_count(2, "segs")?
        } else {
            None
        };
        let centered = centered(a, if has_segs { 3 } else { 2 })?;
        solid(a, place(Solid::cylinder(r, h, segs), centered))
    }),
    ("cone(rBottom, rTop, h, segs?)", |a| {
        let v = vec3(a, ["rBottom", "rTop", "h"])?;
        solid(a, Solid::cone(v.x, v.y, v.z, a.opt_count(3, "segs")?))
    }),
    ("sphere(r, segs?)", |a| {
        solid(a, Solid::sphere(a.number(0, "r")?, a.opt_count(1, "segs")?))
    }),
    ("torus(majorR, minorR, majorSegs?, minorSegs?)", |a| {
        let (major, minor) = (a.number(0, "majorR")?, a.number(1, "minorR")?);
        let (ns, ms) = (a.opt_count(2, "majorSegs")?, a.opt_count(3, "minorSegs")?);
        solid(a, Solid::torus(major, minor, ns, ms))
    }),
    ("hexNut(flatToFlat, height)", |a| {
        solid(
            a,
            Solid::hex_nut(a.number(0, "flatToFlat")?, a.number(1, "height")?),
        )
    }),
    ("countersunkHole(shaftR, headR, headH, totalH)", |a| {
        let v = vec3(a, ["shaftR", "headR", "headH"])?;
        solid(
            a,
            Solid::countersunk_hole(v.x, v.y, v.z, a.number(3, "totalH")?),
        )
    }),
    (
        "spurGear({ teeth, module, thickness, bore?, pressure_angle?, clearance?, helix_deg?, backlash? })",
        |a| {
            let keys = &[
                "teeth",
                "module",
                "thickness",
                "bore",
                "pressure_angle",
                "clearance",
                "helix_deg",
                "backlash",
            ];
            let o = a.opts(0, "spurGear()", keys)?;
            let spec = SpurGearSpec {
                teeth: o.require("teeth", o.count("teeth")?)?,
                module: o.require("module", o.number("module")?)?,
                thickness: o.require("thickness", o.number("thickness")?)?,
                bore: o.number("bore")?.unwrap_or(0.0),
                pressure_angle_deg: o
                    .number("pressure_angle")?
                    .unwrap_or(DEFAULT_PRESSURE_ANGLE_DEG),
                clearance: o.number("clearance")?.unwrap_or(DEFAULT_GEAR_CLEARANCE_MM),
                helix_deg: o.number("helix_deg")?.unwrap_or(0.0),
                backlash: o.number("backlash")?.unwrap_or(0.0),
            };
            solid(a, gears::spur_gear(&spec))
        },
    ),
    (
        "rack({ teeth, module, thickness, base_height?, pressure_angle?, clearance? })",
        |a| {
            let keys = &[
                "teeth",
                "module",
                "thickness",
                "base_height",
                "pressure_angle",
                "clearance",
            ];
            let o = a.opts(0, "rack()", keys)?;
            let module = o.require("module", o.number("module")?)?;
            let spec = RackSpec {
                teeth: o.require("teeth", o.count("teeth")?)?,
                module,
                thickness: o.require("thickness", o.number("thickness")?)?,
                base_height: o.number("base_height")?.unwrap_or(2.0 * module),
                pressure_angle_deg: o
                    .number("pressure_angle")?
                    .unwrap_or(DEFAULT_PRESSURE_ANGLE_DEG),
                clearance: o.number("clearance")?.unwrap_or(DEFAULT_GEAR_CLEARANCE_MM),
            };
            solid(a, gears::rack(&spec))
        },
    ),
    ("union(...solids)", |a| {
        solid(a, Ok(Solid::union_all(&a.solids()?)))
    }),
    ("hull(...solids)", |a| {
        solid(a, Ok(Solid::hull_all(&a.solids()?)))
    }),
    ("importStl(path, opts?)", |a| {
        let path = a.string(0, "path")?;
        let opts = import_options(a, "importStl")?;
        if !a.host.allow_file_imports {
            return Err(a.error("file imports are disabled in this sandbox"));
        }
        solid(a, import::import_stl(&path, &opts, &a.host.exec))
    }),
    ("import3mf(path, opts?)", |a| {
        let path = a.string(0, "path")?;
        let opts = import_options(a, "import3mf")?;
        if !a.host.allow_file_imports {
            return Err(a.error("file imports are disabled in this sandbox"));
        }
        solid(a, import::import_3mf(&path, &opts, &a.host.exec))
    }),
    ("import3mfParts(path, opts?)", |a| {
        let path = a.string(0, "path")?;
        let opts = import_options(a, "import3mfParts")?;
        if !a.host.allow_file_imports {
            return Err(a.error("file imports are disabled in this sandbox"));
        }
        let parts = import::import_3mf_parts(&path, &opts, &a.host.exec)
            .map_err(|e| a.error(e))?;
        let out = rquickjs::Array::new(a.ctx.clone())?;
        for (i, (name, part_solid)) in parts.into_iter().enumerate() {
            let entry = Object::new(a.ctx.clone())?;
            entry.set("name", name)?;
            entry.set("solid", solid(a, Ok(part_solid))?)?;
            out.set(i, entry)?;
        }
        out.into_js(&a.ctx)
    }),
];

pub const PROPS_METHODS: &[Entry] = &[
    ("phone()", |a| solid(a, prop_phone())),
    ("tablet()", |a| solid(a, prop_tablet())),
    ("sodaCan()", |a| solid(a, prop_soda_can())),
    ("aaBattery()", |a| solid(a, prop_aa_battery())),
    ("bearing608()", |a| solid(a, prop_bearing_608())),
    ("m3Bolt(length_mm?)", |a| {
        let length_mm = a.opt_number(0, "length_mm")?.unwrap_or(12.0);
        solid(a, prop_m3_bolt(length_mm))
    }),
    ("creditCard()", |a| solid(a, prop_credit_card())),
];

/// Installs the frozen, read-only `props` reference-solid namespace onto `globals`.
pub fn install_props<'js>(globals: &Object<'js>, host: &Rc<Host>) -> Result<()> {
    let ctx = globals.ctx();
    let props = Object::new(ctx.clone())?;
    define(&props, host, "props.", PROPS_METHODS)?;
    let object_ctor: Object = globals.get("Object")?;
    let freeze: Function = object_ctor.get("freeze")?;
    let _: Value = freeze.call((props.clone(),))?;
    globals.prop("props", Property::from(props).enumerable())
}

/// Smartphone reference slab (75 × 8.5 × 155 mm, rounded screen corners, centered on XY, Z >= 0).
fn prop_phone() -> anyhow::Result<Solid> {
    Profile2D::rounded_rect(75.0, 155.0, 8.0, None)?
        .extrude(8.5, None, 0.0, DVec2::ONE)?
        .rotate(90.0, 0.0, 0.0)
        .center_xy()?
        .place_on_z(0.0)
}

/// Tablet reference slab (180 × 7 × 250 mm, rounded screen corners, centered on XY, Z >= 0).
fn prop_tablet() -> anyhow::Result<Solid> {
    Profile2D::rounded_rect(180.0, 250.0, 10.0, None)?
        .extrude(7.0, None, 0.0, DVec2::ONE)?
        .rotate(90.0, 0.0, 0.0)
        .center_xy()?
        .place_on_z(0.0)
}

/// Standard 355 ml beverage can (Ø66 × 122 mm with tapered neck and recessed base, centered on XY, Z >= 0).
fn prop_soda_can() -> anyhow::Result<Solid> {
    Profile2D::polygon(&[
        [0.0, 0.0],
        [27.0, 0.0],
        [33.0, 7.0],
        [33.0, 106.0],
        [27.0, 122.0],
        [0.0, 122.0],
    ])?
    .revolve(None, 360.0)
}

/// AA cell (Ø14.5 × 50.5 mm including positive button terminal, centered on XY, Z >= 0).
fn prop_aa_battery() -> anyhow::Result<Solid> {
    let body = Solid::cylinder(7.25, 49.0, None)?;
    let terminal = Solid::cylinder(2.75, 2.0, None)?.translate(DVec3::new(0.0, 0.0, 48.5));
    Ok(Solid::union_all(&[body, terminal]))
}

/// Standard 608 bearing (OD 22 mm, ID 8 mm, height 7 mm, centered on XY, Z >= 0).
fn prop_bearing_608() -> anyhow::Result<Solid> {
    let outer = Profile2D::circle(11.0, None)?;
    let bore = Profile2D::circle(4.0, None)?;
    outer
        .subtract_all(&[bore])
        .extrude(7.0, None, 0.0, DVec2::ONE)
}

/// M3 socket head cap screw (shank Ø3 × `length_mm` + head Ø5.5 × 3 mm on top, centered on XY, Z >= 0).
fn prop_m3_bolt(length_mm: f64) -> anyhow::Result<Solid> {
    ensure!(
        length_mm.is_finite() && length_mm > 0.0,
        "`length_mm` must be greater than 0, got {length_mm}"
    );
    let shank = Solid::cylinder(1.5, length_mm + 0.5, None)?;
    let head = Solid::cylinder(2.75, 3.0, None)?.translate(DVec3::new(0.0, 0.0, length_mm));
    Ok(Solid::union_all(&[shank, head]))
}

fn import_options(a: &Args<'_>, name: &str) -> Result<import::ImportOptions> {
    let o = a.opts(1, name, &["scale", "weld_tol_mm"])?;
    let defaults = import::ImportOptions::default();
    let opts = import::ImportOptions {
        scale: o.number("scale")?.unwrap_or(defaults.scale),
        weld_tol_mm: o.number("weld_tol_mm")?.unwrap_or(defaults.weld_tol_mm),
    };
    opts.validate().map_err(|e| o.error(e))?;
    Ok(opts)
}

/// ISO/IEC 7810 ID-1 card (85.6 × 53.98 × 0.76 mm, 3.18 mm corner radius, centered on XY, Z >= 0).
fn prop_credit_card() -> anyhow::Result<Solid> {
    Solid::rounded_box(85.6, 53.98, 0.76, 3.18, None)?
        .center_xy()?
        .place_on_z(0.0)
}

fn union_with_this<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    let mut solids = vec![a.this_solid()?];
    solids.extend(a.solids()?);
    solid(a, Ok(Solid::union_all(&solids)))
}

fn subtract_from_this<'js>(a: &Args<'js>) -> Result<Value<'js>> {
    solid(a, Ok(a.this_solid()?.subtract_all(&a.solids()?)))
}

pub const SOLID_METHODS: &[Entry] = &[
    ("union(...others)", union_with_this),
    ("add(...others)", union_with_this),
    ("subtract(...others)", subtract_from_this),
    ("sub(...others)", subtract_from_this),
    ("intersect(other)", |a| {
        solid(a, Ok(a.this_solid()?.intersect(&a.solid(0, "other")?)))
    }),
    ("translate(x, y, z)", |a| {
        solid(a, Ok(a.this_solid()?.translate(vec3(a, ["x", "y", "z"])?)))
    }),
    ("rotate(rxDeg, ryDeg, rzDeg)", |a| {
        let r = vec3(a, ["rxDeg", "ryDeg", "rzDeg"])?;
        solid(a, Ok(a.this_solid()?.rotate(r.x, r.y, r.z)))
    }),
    ("scale(s) or scale(sx, sy, sz?)", |a| {
        let sx = a.number(0, "sx")?;
        let sy = a.opt_number(1, "sy")?;
        let sz = a.opt_number(2, "sz")?;
        let factors = match (sy, sz) {
            (None, None) => DVec3::splat(sx),
            (Some(sy), sz) => DVec3::new(sx, sy, sz.unwrap_or(1.0)),
            (None, Some(_)) => {
                // Report the standard argument error for the missing `sy`.
                let sy = a.number(1, "sy")?;
                DVec3::new(sx, sy, 1.0)
            }
        };
        solid(a, a.this_solid()?.scale(factors))
    }),
    ("mirror(nx, ny, nz)", |a| {
        solid(a, a.this_solid()?.mirror(vec3(a, ["nx", "ny", "nz"])?))
    }),
    ("hull()", |a| {
        solid(a, Ok(Solid::hull_all(&[a.this_solid()?])))
    }),
    ("center()", |a| solid(a, a.this_solid()?.center())),
    ("centerXY()", |a| solid(a, a.this_solid()?.center_xy())),
    ("placeOnZ(z?)", |a| {
        let z = a.opt_number(0, "z")?.unwrap_or(0.0);
        solid(a, a.this_solid()?.place_on_z(z))
    }),
    ("bounds()", |a| {
        let bounds = a.check(a.this_solid()?.bounds())?;
        let out = Object::new(a.ctx.clone())?;
        out.set("min", bounds.min.to_array().to_vec())?;
        out.set("max", bounds.max.to_array().to_vec())?;
        out.set("size", bounds.size().to_array().to_vec())?;
        out.set("center", bounds.center().to_array().to_vec())?;
        Ok(out.into_value())
    }),
    ("volume()", |a| {
        Ok(Value::new_number(a.ctx.clone(), a.this_solid()?.volume()))
    }),
];

pub const PROFILE_METHODS: &[Entry] = &[
    ("union(...others)", |a| {
        let mut profiles = vec![a.this_profile()?];
        profiles.extend(a.profiles()?);
        profile(a, Ok(Profile2D::union_all(&profiles)))
    }),
    ("subtract(...others)", |a| {
        profile(a, Ok(a.this_profile()?.subtract_all(&a.profiles()?)))
    }),
    ("intersect(...others)", |a| {
        let result = a
            .profiles()?
            .into_iter()
            .fold(a.this_profile()?, |acc, other| acc.intersect(&other));
        profile(a, Ok(result))
    }),
    ("offset(delta, joinType?)", |a| {
        let delta = a.number(0, "delta")?;
        let join = match a.opt_string(1, "joinType")?.as_deref() {
            None | Some("round") => JoinType::Round,
            Some("miter") => JoinType::Miter,
            Some("square") => JoinType::Square,
            Some("bevel") => JoinType::Bevel,
            Some(other) => {
                return Err(a.error(format!(
                    "`joinType` must be \"round\", \"miter\", \"square\" or \"bevel\", got {other:?}"
                )));
            }
        };
        profile(a, Ok(a.this_profile()?.offset(delta, join)))
    }),
    ("translate(x, y)", |a| {
        let (x, y) = (a.number(0, "x")?, a.number(1, "y")?);
        profile(a, Ok(a.this_profile()?.translate(x, y)))
    }),
    ("rotate(deg)", |a| {
        profile(a, Ok(a.this_profile()?.rotate(a.number(0, "deg")?)))
    }),
    ("scale(sx, sy?)", |a| {
        let sx = a.number(0, "sx")?;
        let sy = a.opt_number(1, "sy")?.unwrap_or(sx);
        profile(a, a.this_profile()?.scale(sx, sy))
    }),
    ("hull()", |a| profile(a, Ok(a.this_profile()?.hull()))),
    ("fillet(r, segs?)", |a| {
        let (r, segs) = (a.number(0, "r")?, a.opt_count(1, "segs")?);
        profile(a, a.this_profile()?.fillet(r, segs))
    }),
    ("chamfer(d)", |a| {
        profile(a, a.this_profile()?.chamfer(a.number(0, "d")?))
    }),
    (
        "extrude(height, nDivisions?, twistDeg?, scaleTop?) or extrude(height, { chamfer?, chamferTop?, chamferBottom?, fillet?, filletTop?, filletBottom?, segs?, divisions?, twistDeg?, scaleTop? })",
        |a| {
            let height = a.number(0, "height")?;
            if a.get(1).is_some_and(|v| v.is_object()) {
                let options = extrude_options(a)?;
                return solid(a, a.this_profile()?.extrude_with(height, &options));
            }
            let divisions = a.opt_count(1, "nDivisions")?;
            let twist = a.opt_number(2, "twistDeg")?.unwrap_or(0.0);
            let scale_top = match a.get(3) {
                Some(v) if v.is_array() => DVec2::from(a.vector::<2>(3, "scaleTop")?),
                _ => DVec2::splat(a.opt_number(3, "scaleTop")?.unwrap_or(1.0)),
            };
            solid(
                a,
                a.this_profile()?
                    .extrude(height, divisions, twist, scale_top),
            )
        },
    ),
    ("revolve(segs?, degrees?)", |a| {
        let segs = a.opt_count(0, "segs")?;
        let degrees = a.opt_number(1, "degrees")?.unwrap_or(360.0);
        solid(a, a.this_profile()?.revolve(segs, degrees))
    }),
];
