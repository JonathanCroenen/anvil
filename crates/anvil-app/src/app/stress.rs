//! Stress analysis of a single part, and its heatmap in the viewport.

use super::AnvilApp;
use anvil_core::{LoadCase, StressAnalysis, SupportMode};
use std::collections::BTreeMap;

/// Everything a stress analysis depends on.
#[derive(Debug, Clone, PartialEq)]
pub struct StressInputs {
    part: String,
    force_n: [f32; 3],
    support: SupportMode,
    /// [`AnvilApp::design_gen`] of the analyzed design.
    design_gen: u64,
}

/// A finished stress analysis and what it was computed from.
#[derive(Debug, Clone)]
pub struct StressRun {
    pub analysis: StressAnalysis,
    inputs: StressInputs,
}

impl AnvilApp {
    /// The part to analyze: the user's choice, or else the first printable part.
    pub(crate) fn stress_part(&self) -> Option<&str> {
        let chosen = self.stress_part_choice.as_deref();
        chosen
            .and_then(|name| self.assembly.part_by_name(name))
            .or_else(|| self.assembly.printable_parts().next())
            .or_else(|| self.assembly.parts.first())
            .map(|part| part.name.as_str())
    }

    fn stress_inputs(&self) -> Option<StressInputs> {
        Some(StressInputs {
            part: self.stress_part()?.to_owned(),
            force_n: self.stress_force_n,
            support: self.stress_support,
            design_gen: self.design_gen,
        })
    }

    pub(crate) fn run_stress_analysis(&mut self) {
        let Some(inputs) = self.stress_inputs() else {
            return;
        };
        let load = LoadCase {
            part: inputs.part.clone(),
            force_n: inputs.force_n,
            point_mm: None,
            support: inputs.support,
        };
        match anvil_sim::analyze_stress(&self.assembly, &load) {
            Ok(analysis) => {
                self.stress_run = Some(StressRun { analysis, inputs });
                self.stress_error = None;
            }
            Err(err) => {
                self.stress_run = None;
                self.stress_error = Some(format!("{err:#}"));
            }
        }
        self.sync_stress_heatmap();
    }

    /// Whether the design or the load case changed since the shown analysis was made.
    pub(crate) fn stress_outdated(&self) -> bool {
        self.stress_run
            .as_ref()
            .is_some_and(|run| self.stress_inputs().as_ref() != Some(&run.inputs))
    }

    /// Colors the analyzed part if the heatmap is on and the analysis is of the design on screen.
    pub(crate) fn sync_stress_heatmap(&mut self) {
        let active = self
            .stress_run
            .as_ref()
            .filter(|run| self.show_stress_heatmap && run.inputs.design_gen == self.design_gen);
        self.render_options.stress_heatmap = active.map(|run| {
            let severity = run.analysis.severity_per_triangle.clone();
            BTreeMap::from([(run.inputs.part.clone(), severity)])
        });
        self.render_options.stress_fields = active.and_then(|run| {
            run.analysis
                .stress_field
                .clone()
                .map(|field| BTreeMap::from([(run.inputs.part.clone(), field)]))
        });
    }

    /// Drops what was found for an older design. The report of another version of the same design
    /// stays, as outdated, to compare with.
    pub(super) fn reset_stress(&mut self, switched: bool) {
        self.stress_error = None;
        if switched {
            self.stress_run = None;
            self.stress_part_choice = None;
        }
        self.sync_stress_heatmap();
    }
}
