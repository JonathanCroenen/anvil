//! Scripted parametric CAD: a sandboxed JavaScript runtime over the `manifold3d` kernel.
//!
//! [`evaluate_script`] turns a script into an [`anvil_core::Assembly`] of watertight, printable
//! parts with joints and simulation tests. [`scripting_api_reference`] documents the script API.

mod args;
mod assembly;
mod bindings;
pub mod gears;
pub mod geom;
mod import;
mod runtime;

pub use runtime::{EvalLimits, evaluate_script, evaluate_script_with_limits};

/// Reference of every function and method available to scripts, written for script authors.
pub fn scripting_api_reference() -> &'static str {
    include_str!("api_reference.md")
}
