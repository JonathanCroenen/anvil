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
pub(crate) const SCRIPT_NAME: &str = "script.js";
/// Triangles that all live solids and assembly parts of a script may hold together.
const MAX_LIVE_TRIANGLES: usize = 4 * geom::MAX_TRIANGLES;
/// Total 2D vertices that all live profiles of a script may hold together.
const MAX_LIVE_PROFILE_VERTICES: usize = 500_000;
const MAX_CONSOLE_LINES: usize = 20;
const MAX_CONSOLE_LINE_BYTES: usize = 2048;
const TRUNCATION_MARKER: &str = "... (truncated)";
pub(crate) const STACK_LIMIT_BYTES: usize = 512 * 1024;

#[derive(Debug, Clone, Copy)]
pub struct EvalLimits {
    /// Memory available to JavaScript values. Geometry is limited by triangle count instead.
    pub memory_bytes: usize,
    pub timeout: Duration,
    /// Whether `importStl()` and `import3mf()` may read local mesh files.
    pub allow_file_imports: bool,
}

impl Default for EvalLimits {
    fn default() -> Self {
        Self {
            memory_bytes: 128 * 1024 * 1024,
            timeout: Duration::from_secs(10),
            allow_file_imports: true,
        }
    }
}

/// State shared by the native functions of one script run.
pub struct Host {
    /// Cancelled when the time limit is reached.
    pub exec: Arc<ExecutionContext>,
    pub allow_file_imports: bool,
    pub overrides: ParamOverrides,
    pub assembly: RefCell<Assembly>,
    pub assembly_declared: Cell<bool>,
    live_triangles: Rc<Cell<usize>>,
    assembly_triangles: Cell<usize>,
    live_profile_vertices: Rc<Cell<usize>>,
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
        self.total.set(self.total.get().saturating_sub(self.count));
    }
}

/// Share of the live 2D profile vertex budget, returned on drop.
pub struct LiveProfileVertices {
    count: usize,
    total: Rc<Cell<usize>>,
}

impl Drop for LiveProfileVertices {
    fn drop(&mut self) {
        self.total.set(self.total.get().saturating_sub(self.count));
    }
}

impl Host {
    pub fn check_time(&self, ctx: &Ctx<'_>) -> rquickjs::Result<()> {
        if self.exec.is_cancelled() {
            return Err(throw(ctx, "the script ran out of time"));
        }
        Ok(())
    }

    fn total_triangles(&self) -> usize {
        self.live_triangles
            .get()
            .saturating_add(self.assembly_triangles.get())
    }

    pub fn track_triangles(&self, ctx: &Ctx<'_>, count: usize) -> Result<LiveTriangles> {
        let mut total = self.total_triangles().saturating_add(count);
        if total > MAX_LIVE_TRIANGLES {
            ctx.run_gc();
            total = self.total_triangles().saturating_add(count);
        }
        ensure!(
            total <= MAX_LIVE_TRIANGLES,
            "the script holds solids with {total} triangles in total (limit {MAX_LIVE_TRIANGLES}); lower the segment counts or keep fewer solids"
        );
        self.live_triangles
            .set(self.live_triangles.get().saturating_add(count));
        Ok(LiveTriangles {
            count,
            total: Rc::clone(&self.live_triangles),
        })
    }

    pub fn check_assembly_triangles(&self, ctx: &Ctx<'_>, count: usize) -> Result<()> {
        let mut total = self.total_triangles().saturating_add(count);
        if total > MAX_LIVE_TRIANGLES {
            ctx.run_gc();
            total = self.total_triangles().saturating_add(count);
        }
        ensure!(
            total <= MAX_LIVE_TRIANGLES,
            "the assembly and live solids hold {total} triangles in total (limit {MAX_LIVE_TRIANGLES}); lower the segment counts or add fewer parts"
        );
        Ok(())
    }

    pub fn add_assembly_triangles(&self, count: usize) {
        self.assembly_triangles
            .set(self.assembly_triangles.get().saturating_add(count));
    }

    pub fn track_profile_vertices(
        &self,
        ctx: &Ctx<'_>,
        count: usize,
    ) -> Result<LiveProfileVertices> {
        let mut total = self.live_profile_vertices.get().saturating_add(count);
        if total > MAX_LIVE_PROFILE_VERTICES {
            ctx.run_gc();
            total = self.live_profile_vertices.get().saturating_add(count);
        }
        ensure!(
            total <= MAX_LIVE_PROFILE_VERTICES,
            "the script holds 2D profiles with {total} vertices in total (limit {MAX_LIVE_PROFILE_VERTICES}); lower segment counts or keep fewer profiles"
        );
        self.live_profile_vertices.set(total);
        Ok(LiveProfileVertices {
            count,
            total: Rc::clone(&self.live_profile_vertices),
        })
    }

    fn log(&self, line: String) {
        let line = truncate_line(line);
        tracing::debug!(target: "anvil_cad::console", "{line}");
        let mut console = self.console.borrow_mut();
        if console.len() == MAX_CONSOLE_LINES {
            console.remove(0);
        }
        console.push(line);
    }
}

fn truncate_line(mut line: String) -> String {
    if line.len() <= MAX_CONSOLE_LINE_BYTES {
        return line;
    }
    let mut end = MAX_CONSOLE_LINE_BYTES.saturating_sub(TRUNCATION_MARKER.len());
    while end > 0 && !line.is_char_boundary(end) {
        end -= 1;
    }
    line.truncate(end);
    line.push_str(TRUNCATION_MARKER);
    line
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
        allow_file_imports: limits.allow_file_imports,
        overrides: overrides.clone(),
        assembly: RefCell::new(Assembly {
            name: "assembly".into(),
            ..Assembly::default()
        }),
        assembly_declared: Cell::new(false),
        live_triangles: Rc::default(),
        assembly_triangles: Cell::new(0),
        live_profile_vertices: Rc::default(),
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
            .map_err(|e| anyhow!(report(script, &e, &host.console, limits)))
    })?;
    let mut assembly = host.assembly.take();
    assembly.console = host.console.take();
    Ok(assembly)
}

fn install(ctx: &Ctx<'_>, host: &Rc<Host>) -> rquickjs::Result<()> {
    ctx.store_userdata(HostRef(Rc::clone(host)))?;
    let globals = ctx.globals();
    define(&globals, host, "", bindings::GLOBALS)?;
    define(&globals, host, "", assembly::GLOBALS)?;
    bindings::install_props(&globals, host)?;

    let console = Object::new(ctx.clone())?;
    for level in ["log", "info", "warn", "error", "debug"] {
        let host = Rc::clone(host);
        let write = move |values: Rest<Value<'_>>| {
            let mut line = String::new();
            for (i, value) in values.0.iter().enumerate() {
                if i > 0 {
                    line.push(' ');
                }
                let word = display(value);
                if line.len() + word.len() > MAX_CONSOLE_LINE_BYTES {
                    let budget = MAX_CONSOLE_LINE_BYTES.saturating_sub(TRUNCATION_MARKER.len());
                    if line.len() < budget {
                        let mut take = (budget - line.len()).min(word.len());
                        while take > 0 && !word.is_char_boundary(take) {
                            take -= 1;
                        }
                        line.push_str(&word[..take]);
                    } else {
                        let mut cut = budget;
                        while cut > 0 && !line.is_char_boundary(cut) {
                            cut -= 1;
                        }
                        line.truncate(cut);
                    }
                    line.push_str(TRUNCATION_MARKER);
                    break;
                }
                line.push_str(&word);
            }
            host.log(line);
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
    let json = match value.ctx().json_stringify(value.clone()) {
        Ok(s) => s,
        Err(_) => {
            let _ = value.ctx().catch();
            None
        }
    };
    json.and_then(|s| s.to_string().ok())
        .unwrap_or_else(|| value.type_name().into())
}

/// Message and stack trace of a script error. The message starts with the name of the error's
/// class, unless that is plain `Error`.
pub(crate) fn error_text(error: &CaughtError<'_>) -> (String, String) {
    match error {
        CaughtError::Exception(e) => {
            let name: String = e.get("name").catch(e.ctx()).ok().unwrap_or_default();
            let message = e.message().unwrap_or_else(|| {
                let _ = e.ctx().catch();
                String::new()
            });
            let stack = e.stack().unwrap_or_else(|| {
                let _ = e.ctx().catch();
                String::new()
            });
            let message = match name.as_str() {
                "" | "Error" => message,
                _ => format!("{name}: {message}"),
            };
            (message, stack)
        }
        // The engine throws null when it has no memory left for an error object.
        CaughtError::Value(v) if v.is_null() => ("out of memory".into(), String::new()),
        CaughtError::Value(v) => (format!("uncaught {}", display(v)), String::new()),
        CaughtError::Error(e) => (e.to_string(), String::new()),
    }
}

/// Error text with the message, stack trace, offending source line and recent console output.
fn report(
    script: &str,
    error: &CaughtError<'_>,
    console: &RefCell<Vec<String>>,
    limits: &EvalLimits,
) -> String {
    // Evaluate all JS property/getter/toJSON formatting before borrowing `console`, because
    // custom getters or `toJSON()` methods on thrown values may invoke `console.log()`.
    let (message, stack) = error_text(error);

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
        match column {
            Some(col) => {
                let _ = write!(out, "\nat line {line}, column {col}:\n{line:>5} | {source}");
            }
            None => {
                let _ = write!(out, "\nat line {line}:\n{line:>5} | {source}");
            }
        }
    }
    let stack = stack.trim_end();
    if !stack.is_empty() {
        let _ = write!(out, "\nstack:\n{stack}");
    }
    let console = console.borrow();
    if !console.is_empty() {
        let _ = write!(out, "\nconsole output:\n{}", console.join("\n"));
    }
    out
}

/// Line and optional column of the innermost script frame in a stack trace.
pub(crate) fn script_location(stack: &str) -> Option<(usize, Option<usize>)> {
    let position = stack.split(&format!("{SCRIPT_NAME}:")).nth(1)?;
    let line_len = position.bytes().take_while(|b| b.is_ascii_digit()).count();
    let line = position[..line_len].parse().ok().filter(|&n| n > 0)?;
    let column = position[line_len..].strip_prefix(':').and_then(|rest| {
        let col_len = rest.bytes().take_while(|b| b.is_ascii_digit()).count();
        rest[..col_len].parse().ok()
    });
    Some((line, column))
}

/// The built-in whose name is used by a variable that is read before it is initialized.
fn shadowed_builtin(message: &str) -> Option<&'static str> {
    if !message.starts_with("ReferenceError") || !message.contains("initializ") {
        return None;
    }
    let mut words = message.split(|c: char| !c.is_alphanumeric() && c != '_');
    words.find_map(|word| {
        if word == "props" {
            return Some("props");
        }
        let builtins = bindings::GLOBALS.iter().chain(assembly::GLOBALS);
        builtins
            .map(|(usage, _)| entry_name(usage))
            .find(|name| *name == word)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn script_location_handles_optional_column() {
        assert_eq!(
            script_location("    at f (script.js:12:34)\n    at <eval> (script.js:20:1)"),
            Some((12, Some(34)))
        );
        assert_eq!(
            script_location("    at f (script.js:12)\n    at <eval> (script.js:20:1)"),
            Some((12, None))
        );
        assert_eq!(
            script_location("    at <eval> (script.js:7)"),
            Some((7, None))
        );
        assert_eq!(script_location("    at <eval> (script.js:0:5)"), None);
        assert_eq!(script_location("no script frame"), None);
    }

    #[test]
    fn truncate_line_caps_bytes_on_utf8_boundary() {
        let short = "hello".to_string();
        assert_eq!(truncate_line(short.clone()), short);

        let long = "é".repeat(MAX_CONSOLE_LINE_BYTES);
        let truncated = truncate_line(long);
        assert!(truncated.len() <= MAX_CONSOLE_LINE_BYTES);
        assert!(truncated.ends_with(TRUNCATION_MARKER));
    }
}
