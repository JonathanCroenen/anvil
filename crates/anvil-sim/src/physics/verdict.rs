//! Decides whether a finished run passed, failed or merely completed.

use super::interference::ClearanceMonitor;
use super::report::{expectation_failures, jam_failures, motor_warnings};
use super::{Deadline, LiveSim};
use anvil_core::{ParamOverrides, PartMotionSummary, SimCheckInput, SimCheckOutcome, SimStatus};
use anyhow::{Result, bail};
use std::time::{Duration, Instant};

/// Evaluates the source of a `check()` function on the outcome of a run within a time limit.
pub type SimCheckHook<'a> =
    &'a dyn Fn(&str, &SimCheckInput, Duration) -> anyhow::Result<SimCheckOutcome>;

/// Longest time that a single `check()` may take.
const CHECK_TIMEOUT: Duration = Duration::from_secs(1);

/// The outcome of one run of a test: the test itself, or one force of its sweep.
pub(super) struct Run<'a> {
    pub sim: &'a LiveSim,
    pub monitor: &'a ClearanceMonitor,
    pub sweep_force_n: Option<f32>,
    pub parts: Vec<PartMotionSummary>,
    pub warnings: Vec<String>,
}

impl<'a> Run<'a> {
    pub fn finished(
        sim: &'a LiveSim,
        monitor: &'a ClearanceMonitor,
        sweep_force_n: Option<f32>,
    ) -> Self {
        let mut warnings = sim.plan.warnings.clone();
        // How far a motor got says nothing about its strength once the motion blew up.
        if !sim.has_diverged() {
            warnings.extend(motor_warnings(sim));
        }
        Self {
            sim,
            monitor,
            sweep_force_n,
            parts: sim.motion_summaries(),
            warnings,
        }
    }
}

/// What the runs of a test are judged with.
pub(super) struct Judge<'a> {
    pub params: &'a ParamOverrides,
    pub check_hook: Option<SimCheckHook<'a>>,
    pub deadline: Deadline,
}

impl Judge<'_> {
    /// The status of a run with the reasons for a failure, which are there exactly when it failed.
    pub fn evaluate_run_status(&self, run: &Run) -> Result<(SimStatus, Vec<String>)> {
        if run.sim.has_diverged() {
            // The motion ends early, so that assertions about it would mislead.
            let reason = "simulation diverged (non-finite rigid-body state)";
            return Ok((SimStatus::Failed, vec![reason.into()]));
        }
        let test = &run.sim.plan.test;
        let mut failures = jam_failures(run.monitor);
        failures.extend(expectation_failures(&test.expect, &run.parts));
        if let Some(source) = &test.check {
            failures.extend(self.check_failures(source, run)?);
        }
        let status = if !failures.is_empty() {
            SimStatus::Failed
        } else if !test.expect.is_empty() || test.check.is_some() {
            SimStatus::Passed
        } else {
            SimStatus::Completed
        };
        Ok((status, failures))
    }

    fn check_failures(&self, source: &str, run: &Run) -> Result<Vec<String>> {
        let test = &run.sim.plan.test;
        let Some(hook) = self.check_hook else {
            bail!("test '{}' has a check() but no hook to run it", test.name);
        };
        let mut timeout = CHECK_TIMEOUT;
        if let Some((limit, end)) = self.deadline {
            let remaining = end.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                bail!(
                    "simulation '{}' timed out after {:.1} s before its check(); \
                     raise timeout_s or shorten duration_s",
                    test.name,
                    limit.as_secs_f32()
                );
            }
            timeout = timeout.min(remaining);
        }
        let parts = run.parts.iter().map(|p| (p.name.clone(), p.clone()));
        let input = SimCheckInput {
            test_name: test.name.clone(),
            duration_s: test.duration_s,
            contact_mode: test.contact_mode,
            sweep_force_n: run.sweep_force_n,
            parts: parts.collect(),
            interference_events: run.monitor.events.clone(),
            min_observed_clearance_mm: run.monitor.min_clearance_mm(),
            pair_clearances: run.monitor.pair_clearances(),
            clearance_snapshots: run.monitor.sample_count,
            resolved: run.sim.plan.resolved.clone(),
            warnings: run.warnings.clone(),
            params: self.params.clone(),
        };
        Ok(match hook(source, &input, timeout) {
            Ok(outcome) if outcome.passed => Vec::new(),
            Ok(outcome) if outcome.messages.is_empty() => vec!["check() returned false".into()],
            Ok(outcome) => outcome.messages,
            Err(error) => vec![format!("check() error: {error:#}")],
        })
    }
}
