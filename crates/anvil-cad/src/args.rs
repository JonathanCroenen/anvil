//! Validation of JavaScript arguments and option objects, with messages a script author can act on.

use crate::assembly::JsAssembly;
use crate::bindings::{JsProfile, JsSolid};
use crate::check::function_source;
use crate::geom::{MAX_PROFILE_VERTICES, Profile2D, Solid};
use crate::runtime::Host;
use rquickjs::{Ctx, Error, Exception, Object, Result, Value};
use serde::de::DeserializeOwned;
use std::fmt::Display;
use std::rc::Rc;

pub fn throw(ctx: &Ctx<'_>, message: impl Display) -> Error {
    Exception::throw_message(ctx, &message.to_string())
}

/// `None` for `undefined` and `null`, which both mean "not given" for optional values.
fn given<'js>(value: Value<'js>) -> Option<Value<'js>> {
    (!value.is_undefined() && !value.is_null()).then_some(value)
}

fn describe(value: &Value<'_>) -> String {
    if let Some(n) = value.as_number() {
        return n.to_string();
    }
    if let Some(s) = value.as_string() {
        return format!("the string {:?}", s.to_string().unwrap_or_default());
    }
    if let Some(a) = value.as_array() {
        return format!("an array of length {}", a.len());
    }
    if value.is_function() {
        return "a function".into();
    }
    match value.as_object() {
        Some(o) if o.as_class::<JsSolid>().is_some() => "a Solid".into(),
        Some(o) if o.as_class::<JsProfile>().is_some() => {
            "a Profile2D (use .extrude() or .revolve() to make it a Solid)".into()
        }
        Some(o) if o.as_class::<JsAssembly>().is_some() => "an Assembly".into(),
        Some(_) => "an object".into(),
        None => value.type_name().into(),
    }
}

fn is_script_class(value: &Value<'_>) -> bool {
    value.as_object().is_some_and(|o| {
        o.as_class::<JsSolid>().is_some()
            || o.as_class::<JsProfile>().is_some()
            || o.as_class::<JsAssembly>().is_some()
    })
}

/// Outcome of a conversion, with the reason for a failure.
type Parsed<T> = std::result::Result<T, String>;

/// A value together with the text that identifies it in error messages.
struct Checked<'js> {
    label: String,
    value: Value<'js>,
}

impl<'js> Checked<'js> {
    fn expected(&self, what: &str) -> String {
        format!(
            "{} must be {what}, got {}",
            self.label,
            describe(&self.value)
        )
    }

    fn number(&self) -> Parsed<f64> {
        self.value
            .as_number()
            .filter(|n| n.is_finite())
            .ok_or_else(|| self.expected("a finite number"))
    }

    fn count(&self) -> Parsed<u32> {
        self.value
            .as_number()
            .filter(|n| n.fract() == 0.0 && (0.0..=f64::from(u32::MAX)).contains(n))
            .map(|n| n as u32)
            .ok_or_else(|| self.expected("a whole number >= 0 (use Math.round())"))
    }

    fn boolean(&self) -> Parsed<bool> {
        self.value
            .as_bool()
            .ok_or_else(|| self.expected("true or false"))
    }

    fn string(&self) -> Parsed<String> {
        self.value
            .as_string()
            .and_then(|s| s.to_string().ok())
            .ok_or_else(|| self.expected("a string"))
    }

    fn function_source(&self) -> Parsed<String> {
        match self.value.as_function() {
            Some(f) => function_source(f).map_err(|e| format!("{}: {e}", self.label)),
            None if self.value.is_string() => self.string(),
            None => Err(self.expected("a function or a string with its source")),
        }
    }

    fn numbers(&self) -> Parsed<Vec<f64>> {
        self.value
            .as_array()
            .and_then(|a| {
                a.iter::<Value>()
                    .map(|v| v.ok()?.as_number().filter(|n| n.is_finite()))
                    .collect()
            })
            .ok_or_else(|| self.expected("an array of finite numbers"))
    }

    fn strings(&self) -> Parsed<Vec<String>> {
        self.value
            .as_array()
            .and_then(|a| {
                a.iter::<Value>()
                    .map(|v| v.ok()?.as_string()?.to_string().ok())
                    .collect()
            })
            .ok_or_else(|| self.expected("an array of strings"))
    }

    fn vector<const N: usize>(&self) -> Parsed<[f64; N]> {
        self.numbers()
            .ok()
            .and_then(|v| v.try_into().ok())
            .ok_or_else(|| self.expected(&format!("an array of {N} finite numbers")))
    }
}

/// Arguments of one native function call.
pub struct Args<'js> {
    pub ctx: Ctx<'js>,
    pub host: Rc<Host>,
    /// Name shown in errors, such as `box` or `Solid.union`.
    pub name: Rc<str>,
    /// Call signature shown in errors.
    pub usage: &'static str,
    pub this: Value<'js>,
    pub values: Vec<Value<'js>>,
}

impl<'js> Args<'js> {
    pub fn error(&self, message: impl Display) -> Error {
        throw(
            &self.ctx,
            format!("{}(): {message}\nusage: {}", self.name, self.usage),
        )
    }

    /// Turns a geometry error into a JavaScript exception.
    pub fn check<T>(&self, result: anyhow::Result<T>) -> Result<T> {
        result.map_err(|e| self.error(e))
    }

    pub fn get(&self, index: usize) -> Option<Value<'js>> {
        self.values.get(index).cloned().and_then(given)
    }

    fn read<T>(
        &self,
        index: usize,
        name: &str,
        convert: impl Fn(&Checked<'js>) -> Parsed<T>,
    ) -> Result<T> {
        let value = self.values.get(index).cloned();
        convert(&Checked {
            label: format!("`{name}`"),
            value: value.unwrap_or_else(|| Value::new_undefined(self.ctx.clone())),
        })
        .map_err(|e| self.error(e))
    }

    fn read_opt<T>(
        &self,
        index: usize,
        name: &str,
        convert: impl Fn(&Checked<'js>) -> Parsed<T>,
    ) -> Result<Option<T>> {
        self.get(index)
            .map(|_| self.read(index, name, convert))
            .transpose()
    }

    pub fn number(&self, index: usize, name: &str) -> Result<f64> {
        self.read(index, name, Checked::number)
    }

    pub fn opt_number(&self, index: usize, name: &str) -> Result<Option<f64>> {
        self.read_opt(index, name, Checked::number)
    }

    pub fn count(&self, index: usize, name: &str) -> Result<u32> {
        self.read(index, name, Checked::count)
    }

    pub fn opt_count(&self, index: usize, name: &str) -> Result<Option<u32>> {
        self.read_opt(index, name, Checked::count)
    }

    pub fn string(&self, index: usize, name: &str) -> Result<String> {
        self.read(index, name, Checked::string)
    }

    pub fn opt_string(&self, index: usize, name: &str) -> Result<Option<String>> {
        self.read_opt(index, name, Checked::string)
    }

    pub fn vector<const N: usize>(&self, index: usize, name: &str) -> Result<[f64; N]> {
        self.read(index, name, Checked::vector)
    }

    /// List of 2D points.
    pub fn points(&self, index: usize, name: &str) -> Result<Vec<[f64; 2]>> {
        self.read(index, name, |v| {
            let points = v.value.as_array();
            let points = points.ok_or_else(|| v.expected("an array of [x, y] points"))?;
            if points.len() > MAX_PROFILE_VERTICES {
                return Err(format!(
                    "`{name}` may have at most {MAX_PROFILE_VERTICES} points, got {}",
                    points.len()
                ));
            }
            (0..points.len())
                .map(|i| {
                    let point = points.get(i).map_err(|e| e.to_string())?;
                    Checked {
                        label: format!("`{name}[{i}]`"),
                        value: point,
                    }
                    .vector()
                })
                .collect()
        })
    }

    fn solid_from(&self, label: String, value: Value<'js>) -> Result<Solid> {
        value
            .as_object()
            .and_then(|o| o.as_class::<JsSolid>())
            .map(|s| s.borrow().solid.clone())
            .ok_or_else(|| self.error(Checked { label, value }.expected("a Solid")))
    }

    fn profile_from(&self, label: String, value: Value<'js>) -> Result<Profile2D> {
        value
            .as_object()
            .and_then(|o| o.as_class::<JsProfile>())
            .map(|p| p.borrow().profile.clone())
            .ok_or_else(|| self.error(Checked { label, value }.expected("a Profile2D")))
    }

    pub fn this_solid(&self) -> Result<Solid> {
        self.solid_from("`this`".into(), self.this.clone())
    }

    pub fn this_profile(&self) -> Result<Profile2D> {
        self.profile_from("`this`".into(), self.this.clone())
    }

    pub fn solid(&self, index: usize, name: &str) -> Result<Solid> {
        let value = self.get(index);
        let value = value.unwrap_or_else(|| Value::new_undefined(self.ctx.clone()));
        self.solid_from(format!("`{name}`"), value)
    }

    /// All arguments, with arrays flattened by one level.
    fn operands<T>(&self, convert: impl Fn(String, Value<'js>) -> Result<T>) -> Result<Vec<T>> {
        let mut out = Vec::new();
        for (i, value) in self.values.iter().enumerate() {
            let label = format!("argument {}", i + 1);
            match value.as_array() {
                Some(items) => {
                    for (j, item) in items.iter::<Value>().enumerate() {
                        out.push(convert(format!("{label}[{j}]"), item?)?);
                    }
                }
                None => out.push(convert(label, value.clone())?),
            }
        }
        if out.is_empty() {
            return Err(self.error("expected at least one operand"));
        }
        Ok(out)
    }

    pub fn solids(&self) -> Result<Vec<Solid>> {
        self.operands(|label, v| self.solid_from(label, v))
    }

    pub fn profiles(&self) -> Result<Vec<Profile2D>> {
        self.operands(|label, v| self.profile_from(label, v))
    }

    /// Option object at `index`. `label` identifies it in errors.
    pub fn opts(&self, index: usize, label: &str, keys: &[&str]) -> Result<Opts<'js>> {
        Opts::new(&self.ctx, label.into(), self.get(index), keys)
    }
}

/// An option object whose keys have been checked against the supported ones.
pub struct Opts<'js> {
    ctx: Ctx<'js>,
    label: String,
    object: Option<Object<'js>>,
}

impl<'js> Opts<'js> {
    pub fn from_value(
        ctx: &Ctx<'js>,
        label: String,
        value: Option<Value<'js>>,
        keys: &[&str],
    ) -> Result<Self> {
        Self::new(ctx, label, value, keys)
    }

    fn new(
        ctx: &Ctx<'js>,
        label: String,
        value: Option<Value<'js>>,
        keys: &[&str],
    ) -> Result<Self> {
        let object = match value {
            Some(v) if v.is_array() || v.is_function() || !v.is_object() || is_script_class(&v) => {
                let got = describe(&v);
                return Err(throw(
                    ctx,
                    format!("{label}: expected an options object, got {got}"),
                ));
            }
            value => value.and_then(Value::into_object),
        };
        for key in object.iter().flat_map(|o| o.keys::<String>()) {
            let key = key?;
            if !keys.contains(&key.as_str()) {
                let keys = keys.join(", ");
                return Err(throw(
                    ctx,
                    format!("{label}: unknown option `{key}`; supported options: {keys}"),
                ));
            }
        }
        Ok(Self {
            ctx: ctx.clone(),
            label,
            object,
        })
    }

    pub fn error(&self, message: impl Display) -> Error {
        throw(&self.ctx, format!("{}: {message}", self.label))
    }

    pub fn require<T>(&self, key: &str, value: Option<T>) -> Result<T> {
        value.ok_or_else(|| self.error(format!("`{key}` is required")))
    }

    pub fn get(&self, key: &str) -> Result<Option<Value<'js>>> {
        match &self.object {
            Some(o) => Ok(given(o.get(key)?)),
            None => Ok(None),
        }
    }

    fn read<T>(
        &self,
        key: &str,
        convert: impl Fn(&Checked<'js>) -> Parsed<T>,
    ) -> Result<Option<T>> {
        self.get(key)?
            .map(|value| {
                convert(&Checked {
                    label: format!("`{key}`"),
                    value,
                })
                .map_err(|e| self.error(e))
            })
            .transpose()
    }

    pub fn number(&self, key: &str) -> Result<Option<f64>> {
        self.read(key, Checked::number)
    }

    /// Number that must lie in `range`, described as `expected` in the error.
    pub fn number_in(
        &self,
        key: &str,
        range: impl std::ops::RangeBounds<f64>,
        expected: &str,
    ) -> Result<Option<f64>> {
        match self.number(key)? {
            Some(n) if !range.contains(&n) => {
                Err(self.error(format!("`{key}` must be {expected}, got {n}")))
            }
            n => Ok(n),
        }
    }

    pub fn count(&self, key: &str) -> Result<Option<u32>> {
        self.read(key, Checked::count)
    }

    pub fn boolean(&self, key: &str) -> Result<Option<bool>> {
        self.read(key, Checked::boolean)
    }

    pub fn string(&self, key: &str) -> Result<Option<String>> {
        self.read(key, Checked::string)
    }

    /// Source text of a function that is given directly or as a string.
    pub fn function_source(&self, key: &str) -> Result<Option<String>> {
        self.read(key, Checked::function_source)
    }

    pub fn strings(&self, key: &str) -> Result<Option<Vec<String>>> {
        self.read(key, Checked::strings)
    }

    pub fn numbers(&self, key: &str) -> Result<Option<Vec<f64>>> {
        self.read(key, Checked::numbers)
    }

    pub fn vector<const N: usize>(&self, key: &str) -> Result<Option<[f64; N]>> {
        self.read(key, Checked::vector)
    }

    /// Direction vector, normalized.
    pub fn direction(&self, key: &str) -> Result<Option<[f32; 3]>> {
        match self.vector(key)?.map(glam::DVec3::from) {
            None => Ok(None),
            Some(v) => match v.try_normalize() {
                Some(unit) => Ok(Some(unit.as_vec3().to_array())),
                None => Err(self.error(format!("`{key}` must not be [0, 0, 0]"))),
            },
        }
    }

    /// Value of a string enum, using its serde names.
    pub fn choice<T: DeserializeOwned>(&self, key: &str) -> Result<Option<T>> {
        self.string(key)?
            .map(|s| {
                serde_json::from_value(serde_json::Value::String(s))
                    .map_err(|e| self.error(format!("`{key}`: {e}")))
            })
            .transpose()
    }

    /// List of nested option objects.
    pub fn list(&self, key: &str, keys: &[&str]) -> Result<Vec<Opts<'js>>> {
        let items = self.read(key, |v| {
            v.value
                .as_array()
                .cloned()
                .ok_or_else(|| v.expected("an array of objects"))
        })?;
        items
            .iter()
            .flat_map(|a| a.iter::<Value>())
            .enumerate()
            .map(|(i, item)| {
                let label = format!("{} {key}[{i}]", self.label);
                Opts::new(&self.ctx, label, Some(item?), keys)
            })
            .collect()
    }
}
