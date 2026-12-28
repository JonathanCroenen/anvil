//! Parsing and sandboxed evaluation of the `check(res, params)` predicate of a simulation test.
//!
//! A check is stored as source text and runs after the simulation, in a QuickJS context of its
//! own that holds nothing but the language built-ins and a silent `console`.

use crate::runtime::{SCRIPT_NAME, STACK_LIMIT_BYTES, error_text, script_location};
use anvil_core::{SimCheckInput, SimCheckOutcome};
use anyhow::{Result, anyhow, bail, ensure};
use rquickjs::context::EvalOptions;
use rquickjs::function::This;
use rquickjs::{
    Array, CatchResultExt, CaughtError, Context, Ctx, FromJs, Function, Object, Runtime, Value,
};
use serde::Serialize;
use std::time::{Duration, Instant};

const MEMORY_LIMIT_BYTES: usize = 16 * 1024 * 1024;
const VALIDATE_TIMEOUT: Duration = Duration::from_secs(1);
/// File name of the sandbox's own code in stack traces.
const PRELUDE_NAME: &str = "sandbox.js";
/// Lines that precede the check's source in each form it is evaluated in.
const WRAPPER_LINES: usize = 1;
const NATIVE_CODE: &str = "[native code]";
const EXPECTED: &str = "check must be a function such as `(res, params) => true`";
const REFERENCE_HINT: &str = "(check() runs in an isolated sandbox — read script parameters from the second argument `check(res, params)` instead of outer variables)";

const CONSOLE: &str =
    "globalThis.console = { log() {}, warn() {}, error() {}, info() {}, debug() {} };";

/// Recursively wraps the inputs of a check so that reading an unknown property or out-of-range
/// array index throws. A misspelled metric or `.z` access on a `[x, y, z]` vector would otherwise
/// read as `undefined`, and comparisons with it as `false`.
const STRICT_INPUTS: &str = r#"(res, params) => {
  const ident = /^[A-Za-z_$][A-Za-z0-9_$]*$/;
  const strict = (target, label) => {
    if (target === null || typeof target !== "object") {
      return target;
    }
    if (Array.isArray(target)) {
      for (let i = 0; i < target.length; i++) {
        target[i] = strict(target[i], `${label}[${i}]`);
      }
    } else {
      for (const key of Object.keys(target)) {
        const childLabel = label !== "res.parts" && ident.test(key)
          ? `${label}.${key}`
          : `${label}[${JSON.stringify(key)}]`;
        target[key] = strict(target[key], childLabel);
      }
    }
    return new Proxy(target, {
      get(target, prop, receiver) {
        if (typeof prop === "string" && !(prop in target) && prop !== "toJSON") {
          const valid = Array.isArray(target)
            ? (target.length > 0 ? `indices 0..${target.length - 1}` : "empty array")
            : (Object.keys(target).join(", ") || "none");
          throw new TypeError(`${label} has no property ${JSON.stringify(prop)}; valid properties: ${valid}`);
        }
        return Reflect.get(target, prop, receiver);
      },
    });
  };
  return [strict(res, "res"), strict(params, "params")];
}"#;

/// Checks that `src` is a single synchronous JavaScript function and returns it trimmed.
///
/// Arrow functions, `function` expressions and method shorthands (`check(res) { ... }`) are
/// accepted. The function is not called.
pub fn validate_sim_check(src: &str) -> Result<String> {
    let sandbox = Sandbox::new(VALIDATE_TIMEOUT)?;
    sandbox
        .context
        .with(|ctx| sandbox.compile(&ctx, src).map(drop))?;
    Ok(src.trim().into())
}

/// Calls the check `check_src` with the telemetry of a run and interprets its return value.
///
/// Errors mean that the check gave no verdict: it does not parse, threw, returned something
/// unusable or ran longer than `timeout`.
pub fn evaluate_sim_check(
    check_src: &str,
    input: &SimCheckInput,
    timeout: Duration,
) -> Result<SimCheckOutcome> {
    let sandbox = Sandbox::new(timeout)?;
    sandbox.context.with(|ctx| {
        let check = sandbox.compile(&ctx, check_src)?;
        let res = sandbox.json(&ctx, input)?;
        let params = sandbox.json(&ctx, &input.params)?;
        let (res, params): (Value, Value) = eval::<Function>(&ctx, PRELUDE_NAME, STRICT_INPUTS)
            .and_then(|wrap| wrap.call::<_, Array>((res, params)))
            .and_then(|views| Ok((views.get(0)?, views.get(1)?)))
            .catch(&ctx)
            .map_err(|e| sandbox.explain(check_src, &e))?;
        let returned = check
            .call((res, params))
            .catch(&ctx)
            .map_err(|e| sandbox.explain(check_src, &e))?;
        sandbox.outcome(&ctx, check_src, &returned)
    })
}

/// Source text of `function`, also when it has a `toString` of its own.
pub(crate) fn function_source<'js>(function: &Function<'js>) -> rquickjs::Result<String> {
    let to_string: Function = Function::prototype(function.ctx().clone()).get("toString")?;
    to_string.call((This(function.clone()),))
}

fn eval<'js, T: FromJs<'js>>(ctx: &Ctx<'js>, name: &str, source: &str) -> rquickjs::Result<T> {
    let mut options = EvalOptions::default();
    options.filename = Some(name.into());
    ctx.eval_with_options(source, options)
}

/// A QuickJS context without host access that is interrupted at its deadline.
struct Sandbox {
    context: Context,
    deadline: Instant,
    timeout: Duration,
}

impl Sandbox {
    fn new(timeout: Duration) -> Result<Self> {
        let deadline = Instant::now() + timeout;
        let runtime = Runtime::new()?;
        runtime.set_memory_limit(MEMORY_LIMIT_BYTES);
        runtime.set_max_stack_size(STACK_LIMIT_BYTES);
        runtime.set_interrupt_handler(Some(Box::new(move || Instant::now() >= deadline)));
        let context = Context::full(&runtime)?;
        context
            .with(|ctx| eval::<()>(&ctx, PRELUDE_NAME, CONSOLE))
            .map_err(|e| anyhow!("could not set up the check() sandbox: {e}"))?;
        Ok(Self {
            context,
            deadline,
            timeout,
        })
    }

    fn json<'js>(&self, ctx: &Ctx<'js>, value: &impl Serialize) -> Result<Value<'js>> {
        ctx.json_parse(serde_json::to_vec(value)?)
            .catch(ctx)
            .map_err(|e| self.explain("", &e))
    }

    /// Evaluates `src` to the function it defines, first as an expression (accepting optional
    /// trailing semicolons) and, if that does not parse, as the only method of an object literal.
    fn compile<'js>(&self, ctx: &Ctx<'js>, src: &str) -> Result<Function<'js>> {
        let src = src.trim();
        ensure!(!src.is_empty(), "{EXPECTED}, got empty source");

        let expr_attempt = match self.parse(ctx, src, &format!("(\n{src}\n)")) {
            Err(ParseError::Syntax { .. }) if src.ends_with(';') => {
                let stripped = src.trim_end_matches(';').trim_end();
                if stripped.is_empty() {
                    self.parse(ctx, src, &format!("(\n{src}\n)"))
                } else {
                    self.parse(ctx, stripped, &format!("(\n{stripped}\n)"))
                }
            }
            other => other,
        };

        let value = match expr_attempt {
            Err(ParseError::Syntax {
                line,
                column,
                error,
            }) => {
                let method = format!(
                    "(() => {{ const __o = {{\n{src}\n}}; const __k = Object.keys(__o); if (__k.length !== 1) throw new SyntaxError(\"check must be a single function\"); return __o[__k[0]]; }})()"
                );
                self.parse(ctx, src, &method).map_err(|e| match e {
                    // The form that parsed furthest is the one the author meant.
                    ParseError::Syntax {
                        line: l, column: c, ..
                    } if (l, c) <= (line, column) => error,
                    ParseError::Syntax { error, .. } | ParseError::Other(error) => error,
                })
            }
            Err(ParseError::Other(error)) => Err(error),
            Ok(value) => Ok(value),
        };
        let value = value.map_err(|e| {
            if src.contains(NATIVE_CODE) {
                anyhow!("{EXPECTED}, got a native or bound function")
            } else {
                e
            }
        })?;

        let Some(function) = value.as_function() else {
            bail!("{EXPECTED}, got {}", type_name(&value));
        };
        let (kind, source) = constructor_name(function)
            .and_then(|kind| Ok((kind, function_source(function)?)))
            .catch(ctx)
            .map_err(|e| self.explain(src, &e))?;
        ensure!(
            kind == "Function",
            "check must be a plain synchronous function, not async or a generator (got {kind})"
        );
        ensure!(
            !source.trim_start().starts_with("class"),
            "{EXPECTED}, got a class constructor"
        );
        ensure!(
            !source.contains(NATIVE_CODE),
            "{EXPECTED}, got a native or bound function"
        );
        Ok(function.clone())
    }

    fn parse<'js>(
        &self,
        ctx: &Ctx<'js>,
        src: &str,
        wrapped: &str,
    ) -> std::result::Result<Value<'js>, ParseError> {
        eval(ctx, SCRIPT_NAME, wrapped).catch(ctx).map_err(|e| {
            let error = self.explain(src, &e);
            let (message, stack) = error_text(&e);
            if message.starts_with("SyntaxError") && Instant::now() < self.deadline {
                let (line, column) = script_location(&stack).unwrap_or_default();
                ParseError::Syntax {
                    line,
                    column,
                    error: anyhow!("{EXPECTED}: {error}"),
                }
            } else {
                ParseError::Other(error)
            }
        })
    }

    /// Error for an exception that was thrown while the check `src` was parsed or run.
    fn explain(&self, src: &str, error: &CaughtError<'_>) -> anyhow::Error {
        // Formatting a thrown value can run its `toJSON()`, so the deadline is checked after it.
        let (mut message, stack) = error_text(error);
        if Instant::now() >= self.deadline {
            return anyhow!("timed out after {:.2} s", self.timeout.as_secs_f32());
        }
        let line = script_location(&stack).and_then(|(line, _)| line.checked_sub(WRAPPER_LINES));
        if let Some(line) = line.filter(|line| (1..=src.trim().lines().count()).contains(line)) {
            message.push_str(&format!(" (at line {line} of check)"));
        }
        if message.starts_with("ReferenceError") && message.contains("is not defined") {
            message.push(' ');
            message.push_str(REFERENCE_HINT);
        }
        anyhow!(message)
    }

    fn outcome<'js>(
        &self,
        ctx: &Ctx<'js>,
        src: &str,
        returned: &Value<'js>,
    ) -> Result<SimCheckOutcome> {
        if let Some(passed) = returned.as_bool() {
            return Ok(verdict(passed, Vec::new(), "check() returned false"));
        }
        if returned.is_string() {
            let reason = reason(returned).ok_or_else(|| {
                anyhow!("check() returned an empty string; return true to pass or a non-empty reason to fail")
            })?;
            return Ok(verdict(false, vec![reason], ""));
        }
        if let Some(items) = self.as_js_array(ctx, src, returned)? {
            let reasons = self.reasons(ctx, src, &items, "the array returned by check()")?;
            return Ok(verdict(reasons.is_empty(), reasons, ""));
        }
        let object = returned.as_object().filter(|_| !returned.is_function());
        let Some(object) = object else {
            bail!(
                "check() returned {}; return true to pass, false or a reason string to fail",
                type_name(returned)
            );
        };

        let field = |key: &str| {
            object
                .get::<_, Value>(key)
                .catch(ctx)
                .map_err(|e| self.explain(src, &e))
        };
        let passed = field("passed")?;
        let passed = passed.as_bool().ok_or_else(|| {
            anyhow!(
                "check() returned an object whose `passed` is {}; `passed` must be true or false",
                type_name(&passed)
            )
        })?;
        let keys: Vec<String> = eval::<Function>(ctx, PRELUDE_NAME, "Object.keys")
            .and_then(|f| f.call::<_, Vec<String>>((returned.clone(),)))
            .catch(ctx)
            .map_err(|e| self.explain(src, &e))?;
        for key in keys {
            ensure!(
                matches!(key.as_str(), "passed" | "message" | "messages"),
                "check() returned an object with unknown key {:?}; supported keys: passed, message, messages",
                key
            );
        }
        let mut reasons = Vec::new();
        let message = field("message")?;
        if is_given(&message) {
            reasons.push(self::reason(&message).ok_or_else(|| {
                anyhow!("`message` returned by check() must be a non-empty string")
            })?);
        }
        let messages = field("messages")?;
        if is_given(&messages) {
            let items = self.as_js_array(ctx, src, &messages)?.ok_or_else(|| {
                anyhow!(
                    "`messages` returned by check() must be an array of non-empty strings, got {}",
                    type_name(&messages)
                )
            })?;
            reasons.extend(self.reasons(ctx, src, &items, "`messages` returned by check()")?);
        }
        Ok(verdict(
            passed,
            reasons,
            "check() returned { passed: false }",
        ))
    }

    /// Treats both plain arrays and `Proxy`-wrapped arrays (such as `res.warnings`) as arrays.
    fn as_js_array<'js>(
        &self,
        ctx: &Ctx<'js>,
        src: &str,
        value: &Value<'js>,
    ) -> Result<Option<Object<'js>>> {
        if let Some(array) = value.as_array() {
            return Ok(Some(array.as_object().clone()));
        }
        let Some(obj) = value.as_object() else {
            return Ok(None);
        };
        let is_array = eval::<Function>(ctx, PRELUDE_NAME, "Array.isArray")
            .and_then(|f| f.call::<_, bool>((value.clone(),)))
            .catch(ctx)
            .map_err(|e| self.explain(src, &e))?;
        Ok(is_array.then(|| obj.clone()))
    }

    /// Failure reasons in an array (or proxied array) that may hold nothing but non-empty strings.
    fn reasons<'js>(
        &self,
        ctx: &Ctx<'js>,
        src: &str,
        items: &Object<'js>,
        label: &str,
    ) -> Result<Vec<String>> {
        let len: u32 = items
            .get("length")
            .catch(ctx)
            .map_err(|e| self.explain(src, &e))?;
        let mut out = Vec::with_capacity(len as usize);
        for i in 0..len {
            let item: Value = items.get(i).catch(ctx).map_err(|e| self.explain(src, &e))?;
            let text = reason(&item).ok_or_else(|| {
                let got = match item.is_string() {
                    true => "an empty string",
                    false => type_name(&item),
                };
                anyhow!("{label} must hold only non-empty strings, got {got} at index {i}")
            })?;
            out.push(text);
        }
        Ok(out)
    }
}

enum ParseError {
    Syntax {
        line: usize,
        column: Option<usize>,
        error: anyhow::Error,
    },
    Other(anyhow::Error),
}

fn constructor_name(function: &Object<'_>) -> rquickjs::Result<String> {
    function.get::<_, Object>("constructor")?.get("name")
}

/// Outcome whose messages are the reasons for a failure, or `default` if none were given.
fn verdict(passed: bool, reasons: Vec<String>, default: &str) -> SimCheckOutcome {
    let messages = match passed {
        true => Vec::new(),
        false if reasons.is_empty() => vec![default.into()],
        false => reasons,
    };
    SimCheckOutcome { passed, messages }
}

/// The trimmed text of a string value, unless it is blank.
fn reason(value: &Value<'_>) -> Option<String> {
    let text = value.as_string()?.to_string_lossy().ok()?;
    let text = text.trim();
    (!text.is_empty()).then(|| text.into())
}

fn is_given(value: &Value<'_>) -> bool {
    !value.is_undefined() && !value.is_null()
}

fn type_name(value: &Value<'_>) -> &'static str {
    if value.is_number() {
        "number"
    } else if value.is_function() {
        "function"
    } else {
        value.type_name()
    }
}
