//! Physics simulation, clearance measurement, structural stress and 3D-printability analysis for
//! Anvil assemblies.
//!
//! Every public type speaks `anvil-core` units: millimeters, Z-up, grams. Rapier runs in meters and
//! kilograms; the conversion lives in [`convert`] and never leaks out of this crate.

mod colliders;
mod convert;
mod drivetrain;
mod geometry;
pub mod measure;
pub mod physics;
pub mod printability;
pub mod stress;
mod topology;

#[cfg(test)]
mod test_meshes;

pub use measure::{check_clearances, measure_between_parts};
pub use physics::{
    LiveSim, SimCheckHook, SimRunOptions, run_live_stepper, run_live_stepper_with_motors,
    run_simulation, run_simulation_with_options, run_simulation_with_timeout,
};
pub use printability::{
    analyze_printability, analyze_printability_with_mode, analyze_printability_with_poses,
    compute_optimal_print_layout, compute_optimal_print_layout_for_bed,
    compute_overhang_severity_per_triangle, compute_print_export_poses, part_fits_bed,
};
pub use stress::analyze_stress;
