//! Sandboxed evaluation of CAD scripts.
//!
//! Scripts run in a fresh QuickJS context without file, network or module access, under a memory
//! limit and a time limit that also covers geometry kernel work.

use crate::args::throw;
use crate::bindings::{self, define, entry_name};
use crate::{assembly, geom};
use anvil_core::{Assembly, ParamOverrides};
use anyhow::{Result, anyhow, bail, ensure};
use manifold3d::ExecutionContext;
use rquickjs::context::EvalOptions;
use rquickjs::function::Rest;
use rquickjs::{CatchResultExt, CaughtError, Context, Ctx, Function, JsLifetime, Object, Value};
use std::cell::{Cell, RefCell};
use std::fmt::Write;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::mpsc::{self, RecvTimeoutError};
use std::thread;
use std::time::Duration;

/// File name of the script in stack traces.
const SCRIPT_NAME: &str = "script.js";
/// Triangles that all live solids of a script may hold together, roughly 1 GB of kernel memory.
const MAX_LIVE_TRIANGLES: usize = 4 * geom::MAX_TRIANGLES;
const MAX_CONSOLE_LINES: usize = 20;
const STACK_LIMIT_BYTES: usize = 512 * 1024;

#[derive(Debug, Clone, Copy)]
pub struct EvalLimits {
    /// Memory available to JavaScript values. Geometry is limited by triangle count instead.
    pub memory_bytes: usize,
    pub timeout: Duration,
}

impl Default for EvalLimits {
    fn default() -> Self {
        Self {
            memory_bytes: 128 * 1024 * 1024,
            timeout: Duration::from_secs(10),
        }
    }
}

/// State shared by the native functions of one script run.
pub struct Host {
    /// Cancelled when the time limit is reached.
    pub exec: Arc<ExecutionContext>,
    pub overrides: ParamOverrides,
    pub assembly: RefCell<Assembly>,
    pub assembly_declared: Cell<bool>,
    live_triangles: Rc<Cell<usize>>,
    console: RefCell<Vec<String>>,
}

/// Gives class prototypes access to the host of their context.
pub struct HostRef(pub Rc<Host>);

// SAFETY: the type is 'static and holds no value tied to a JavaScript lifetime.
unsafe impl<'js> JsLifetime<'js> for HostRef {
    type Changed<'to> = HostRef;
}

/// Share of the live triangle budget, returned on drop.
pub struct LiveTriangles {
    count: usize,
    total: Rc<Cell<usize>>,
}

impl Drop for LiveTriangles {
    fn drop(&mut self) {
        self.total.set(self.total.get() - self.count);
    }
}

impl Host {
    pub fn check_time(&self, ctx: &Ctx<'_>) -> rquickjs::Result<()> {
        if self.exec.is_cancelled() {
            return Err(throw(ctx, "the script ran out of time"));
        }
        Ok(())
    }

    pub fn track_triangles(&self, count: usize) -> Result<LiveTriangles> {
        let total = self.live_triangles.get() + count;
        ensure!(
            total <= MAX_LIVE_TRIANGLES,
            "the script holds solids with {total} triangles in total (limit {MAX_LIVE_TRIANGLES}); lower the segment counts or keep fewer solids"
        );
        self.live_triangles.set(total);
        Ok(LiveTriangles {
            count,
            total: Rc::clone(&self.live_triangles),
        })
    }

    fn log(&self, line: String) {
        tracing::debug!(target: "anvil_cad::console", "{line}");
        let mut console = self.console.borrow_mut();
        if console.len() == MAX_CONSOLE_LINES {
            console.remove(0);
        }
        console.push(line);
    }
}

/// Runs a CAD script and returns the assembly it builds.
///
/// `overrides` replaces the defaults of the script's `param()` calls by name. Errors carry the
/// script line and a hint that is meant to be shown to the script's author.
pub fn evaluate_script(script: &str, overrides: &ParamOverrides) -> Result<Assembly> {
    evaluate_script_with_limits(script, overrides, &EvalLimits::default())
}

pub fn evaluate_script_with_limits(
    script: &str,
    overrides: &ParamOverrides,
    limits: &EvalLimits,
) -> Result<Assembly> {
    let exec = Arc::new(ExecutionContext::new());
    let (finished, waiting) = mpsc::channel::<()>();
    let result = thread::scope(|scope| {
        let watched = Arc::clone(&exec);
        let timeout = limits.timeout;
        scope.spawn(move || {
            if waiting.recv_timeout(timeout) == Err(RecvTimeoutError::Timeout) {
                watched.cancel();
            }
        });
        let result = run(script, overrides, limits, &exec);
        drop(finished);
        result
    });
    if exec.is_cancelled() {
        bail!(
            "script timed out after {:.1} s; look for an endless loop, lower segment counts, or union many solids with one union(...) call",
            limits.timeout.as_secs_f64()
        );
    }
    assembly::finish(result?, overrides)
}

fn run(
    script: &str,
    overrides: &ParamOverrides,
    limits: &EvalLimits,
    exec: &Arc<ExecutionContext>,
) -> Result<Assembly> {
    let host = Rc::new(Host {
        exec: Arc::clone(exec),
        overrides: overrides.clone(),
        assembly: RefCell::new(Assembly {
            name: "assembly".into(),
            ..Assembly::default()
        }),
        assembly_declared: Cell::new(false),
        live_triangles: Rc::default(),
        console: RefCell::default(),
    });

    let runtime = rquickjs::Runtime::new()?;
    runtime.set_memory_limit(limits.memory_bytes);
    runtime.set_max_stack_size(STACK_LIMIT_BYTES);
    let interrupt = Arc::clone(exec);
    runtime.set_interrupt_handler(Some(Box::new(move || interrupt.is_cancelled())));
    let context = Context::full(&runtime)?;

    context.with(|ctx| -> Result<()> {
        install(&ctx, &host).map_err(|e| anyhow!("could not set up the script runtime: {e}"))?;
        let mut options = EvalOptions::default();
        options.filename = Some(SCRIPT_NAME.into());
        ctx.eval_with_options::<Value, _>(script, options)
            .catch(&ctx)
            .map(drop)
            .map_err(|e| anyhow!(report(script, &e, &host.console.borrow(), limits)))
    })?;
    Ok(host.assembly.take())
}

fn install(ctx: &Ctx<'_>, host: &Rc<Host>) -> rquickjs::Result<()> {
    ctx.store_userdata(HostRef(Rc::clone(host)))?;
    let globals = ctx.globals();
    define(&globals, host, "", bindings::GLOBALS)?;
    define(&globals, host, "", assembly::GLOBALS)?;

    let console = Object::new(ctx.clone())?;
    for level in ["log", "info", "warn", "error", "debug"] {
        let host = Rc::clone(host);
        let write = move |values: Rest<Value<'_>>| {
            let words: Vec<String> = values.0.iter().map(display).collect();
            host.log(words.join(" "));
        };
        console.set(level, Function::new(ctx.clone(), write)?)?;
    }
    globals.set("console", console)
}

/// Text of a value as `console.log` shows it.
fn display(value: &Value<'_>) -> String {
    if let Some(s) = value.as_string() {
        return s.to_string().unwrap_or_default();
    }
    if let Some(n) = value.as_number() {
        return n.to_string();
    }
    let json = value.ctx().json_stringify(value.clone()).ok().flatten();
    json.and_then(|s| s.to_string().ok())
        .unwrap_or_else(|| value.type_name().into())
}

/// Error text with the message, stack trace, offending source line and recent console output.
fn report(
    script: &str,
    error: &CaughtError<'_>,
    console: &[String],
    limits: &EvalLimits,
) -> String {
    let (message, stack) = match error {
        CaughtError::Exception(e) => {
            let name: String = e.get("name").unwrap_or_default();
            let message = e.message().unwrap_or_default();
            let message = match name.as_str() {
                "" | "Error" => message,
                _ => format!("{name}: {message}"),
            };
            (message, e.stack().unwrap_or_default())
        }
        // The engine throws null when it has no memory left for an error object.
        CaughtError::Value(v) if v.is_null() => ("out of memory".into(), String::new()),
        CaughtError::Value(v) => (format!("uncaught {}", display(v)), String::new()),
        CaughtError::Error(e) => (e.to_string(), String::new()),
    };

    let mut out = format!("script error: {message}");
    if message.contains("out of memory") {
        let limit = limits.memory_bytes / (1024 * 1024);
        let _ = write!(
            out,
            "\nhint: scripts may use {limit} MB of JavaScript memory"
        );
    }
    if let Some(name) = shadowed_builtin(&message) {
        let _ = write!(
            out,
            "\nhint: a variable named `{name}` hides the built-in {name}(); rename the variable"
        );
    }
    if let Some((line, column)) = script_location(&stack)
        && let Some(source) = script.lines().nth(line - 1)
    {
        let _ = write!(
            out,
            "\nat line {line}, column {column}:\n{line:>5} | {source}"
        );
    }
    let stack = stack.trim_end();
    if !stack.is_empty() {
        let _ = write!(out, "\nstack:\n{stack}");
    }
    if !console.is_empty() {
        let _ = write!(out, "\nconsole output:\n{}", console.join("\n"));
    }
    out
}

/// Line and column of the innermost script frame in a stack trace.
fn script_location(stack: &str) -> Option<(usize, usize)> {
    let position = stack.split(&format!("{SCRIPT_NAME}:")).nth(1)?;
    let mut numbers = position.split(|c: char| !c.is_ascii_digit());
    let line = numbers.next()?.parse().ok().filter(|&n| n > 0)?;
    Some((line, numbers.next()?.parse().ok()?))
}

/// The built-in whose name is used by a variable that is read before it is initialized.
fn shadowed_builtin(message: &str) -> Option<&'static str> {
    if !message.starts_with("ReferenceError") || !message.contains("initializ") {
        return None;
    }
    let mut words = message.split(|c: char| !c.is_alphanumeric() && c != '_');
    words.find_map(|word| {
        let builtins = bindings::GLOBALS.iter().chain(assembly::GLOBALS);
        builtins
            .map(|(usage, _)| entry_name(usage))
            .find(|name| *name == word)
    })
}
