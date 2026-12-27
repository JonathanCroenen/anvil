//! Scripted parametric CAD: a sandboxed JavaScript runtime over the `manifold3d` kernel.
//!
//! [`evaluate_script`] turns a script into an [`anvil_core::Assembly`] of watertight, printable
//! parts with joints and simulation tests. [`evaluate_sim_check`] runs the `check(res, params)`
//! predicate of such a test. [`scripting_api_reference`] documents the script API.

mod args;
mod assembly;
mod bindings;
mod check;
pub mod gears;
pub mod geom;
mod import;
mod runtime;

pub use check::{evaluate_sim_check, validate_sim_check};
pub use runtime::{EvalLimits, evaluate_script, evaluate_script_with_limits};

/// Reference of every function and method available to scripts, written for script authors.
pub fn scripting_api_reference() -> &'static str {
    include_str!("api_reference.md")
}
