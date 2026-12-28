//! Curated & custom structural stress analysis for Stress mode, with per-part ghosting & isolation
//! so internal high-stress regions (like hinge knuckles) stay clearly visible inside assemblies.

use super::{AnvilApp, WorkspaceMode};
use crate::bridge::AgentStressEntry;
use crate::overlay::StressOverlay;
use anvil_core::{
    Assembly, LoadCase, ParamOverrides, StressAnalysis, StressCaseDef, StressResolution,
    SupportMode,
};
use anyhow::Result;
use glam::Vec3;
use std::collections::BTreeMap;
use std::sync::Arc;

const GHOST_OPACITY: f32 = 0.16;

/// How surrounding (non-analyzed) parts are rendered in Stress mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StressContextStyle {
    /// Non-analyzed parts rendered at full opacity (unless the load case ghosts/hides them).
    Solid,
    /// Non-analyzed parts rendered translucent (`16%`) so internal hotspots are clearly visible.
    #[default]
    Ghost,
    /// Non-analyzed parts hidden (`0%`) so only the stressed part is shown.
    Isolate,
}

impl StressContextStyle {
    pub fn label(self) -> &'static str {
        match self {
            Self::Solid => "Solid",
            Self::Ghost => "Ghost",
            Self::Isolate => "Isolate",
        }
    }
}

/// Everything a stress analysis depends on.
#[derive(Debug, Clone, PartialEq)]
pub struct StressInputs {
    pub part: String,
    pub force_n: [f32; 3],
    pub point_mm: Option<[f32; 3]>,
    pub support: SupportMode,
    pub layer_normal: Option<[f32; 3]>,
    pub min_safety_factor: Option<f32>,
    pub resolution: StressResolution,
    pub design_gen: u64,
    /// Overrides of the staged geometry that was analyzed; empty for the design itself.
    pub staged_params: ParamOverrides,
}

/// A finished stress analysis and what it was computed from.
#[derive(Debug, Clone)]
pub struct StressRun {
    pub label: String,
    pub description: Option<String>,
    pub from_agent: bool,
    pub ghost_parts: Vec<String>,
    pub hide_parts: Vec<String>,
    pub analysis: StressAnalysis,
    pub inputs: StressInputs,
}

/// One curated load case selectable with a single click in Stress mode.
#[derive(Debug, Clone)]
pub struct CuratedStressItem {
    pub label: String,
    pub description: Option<String>,
    pub from_agent: bool,
    pub ghost_parts: Vec<String>,
    pub hide_parts: Vec<String>,
    pub load: LoadCase,
    pub params: ParamOverrides,
    /// Name of the `.stress()` case in the script, if it is one.
    pub case_name: Option<String>,
    pub precomputed: Option<StressAnalysis>,
}

impl AnvilApp {
    /// The part to analyze in custom mode: the user's choice, or else the first printable part.
    pub(crate) fn stress_part(&self) -> Option<&str> {
        let assembly = self.display_assembly();
        let chosen = self.stress_part_choice.as_deref();
        chosen
            .and_then(|name| assembly.part_by_name(name))
            .or_else(|| assembly.printable_parts().next())
            .or_else(|| assembly.parts.first())
            .map(|part| part.name.as_str())
    }

    /// The load configured in the drawer, including any explicit `layer_normal` shown in the form.
    fn custom_load(&self) -> Option<LoadCase> {
        Some(LoadCase {
            part: self.stress_part()?.to_owned(),
            force_n: self.stress_force_n,
            point_mm: self.stress_point_mm,
            support: self.stress_support,
            layer_normal: self.stress_layer_normal,
            resolution: self.stress_resolution,
            min_safety_factor: self.stress_min_safety_factor,
        })
    }

    fn stress_inputs(&self, load: &LoadCase) -> StressInputs {
        StressInputs {
            part: load.part.clone(),
            force_n: load.force_n,
            point_mm: load.point_mm,
            support: load.support,
            layer_normal: load.layer_normal,
            min_safety_factor: load.min_safety_factor,
            resolution: load.resolution,
            design_gen: self.design_gen,
            staged_params: self.staged_params(),
        }
    }

    fn script_stress_item(&self, case: &StressCaseDef) -> CuratedStressItem {
        CuratedStressItem {
            label: humanize_case_name(&case.name),
            description: case.description.clone(),
            from_agent: false,
            ghost_parts: case.ghost_parts.clone(),
            hide_parts: case.hide_parts.clone(),
            load: case.load.clone(),
            params: case.params.clone(),
            case_name: Some(case.name.clone()),
            precomputed: None,
        }
    }

    /// Returns all curated stress views declared by MCP agents or the script.
    pub(crate) fn curated_stress_items(&self) -> Vec<CuratedStressItem> {
        let mut items = Vec::new();
        for entry in &self.agent_stress_results {
            items.push(CuratedStressItem {
                label: entry.label.clone(),
                description: Some("Prepared by MCP agent".into()),
                from_agent: true,
                ghost_parts: entry.ghost_parts.clone(),
                hide_parts: entry.hide_parts.clone(),
                load: entry.load.clone(),
                params: ParamOverrides::new(),
                case_name: None,
                precomputed: Some(entry.analysis.clone()),
            });
        }
        let cases = self.assembly.stress_cases.iter();
        items.extend(cases.map(|case| self.script_stress_item(case)));
        items
    }

    /// Ensures Stress mode displays an up-to-date heatmap for the active custom load or selected
    /// curated case, clearing the heatmap when neither is present.
    pub(crate) fn ensure_curated_stress_ready(&mut self) {
        let current_params = self
            .stress_run
            .as_ref()
            .filter(|run| {
                run.inputs.design_gen == self.design_gen
                    && run.inputs.resolution == self.stress_resolution
            })
            .map(|run| run.inputs.staged_params.clone());
        if let Some(params) = current_params
            && self.stage_for_case_params(&params).is_ok()
        {
            self.sync_stress_heatmap();
            return;
        }
        if self.stress_is_custom && self.custom_load().is_some() {
            self.run_stress_analysis();
            return;
        }
        let count = self.curated_stress_items().len();
        if count == 0 {
            self.stress_run = None;
            self.sync_stress_heatmap();
            return;
        }
        self.select_curated_stress(self.selected_stress_idx.min(count - 1));
    }

    /// Updates the stress analysis resolution and immediately refreshes the active stress view.
    pub(crate) fn set_stress_resolution(&mut self, resolution: StressResolution) {
        if self.stress_resolution == resolution {
            return;
        }
        self.stress_resolution = resolution;
        if self.mode == WorkspaceMode::Stress || self.stress_run.is_some() {
            let is_curated = !self.stress_is_custom
                && self.stress_run.as_ref().is_some_and(|run| {
                    self.curated_stress_items()
                        .get(self.selected_stress_idx)
                        .is_some_and(|item| item.label == run.label)
                });
            if is_curated {
                self.activate_curated_stress(self.selected_stress_idx, Some(resolution));
            } else if self.stress_run.is_some() || self.stress_is_custom {
                self.run_stress_analysis();
            } else if self.mode == WorkspaceMode::Stress {
                self.ensure_curated_stress_ready();
            }
        }
    }

    /// Activates curated stress item `idx`, honouring its declared resolution and staging any
    /// declared case `params`.
    pub(crate) fn select_curated_stress(&mut self, idx: usize) {
        self.activate_curated_stress(idx, None);
    }

    fn activate_curated_stress(
        &mut self,
        idx: usize,
        override_resolution: Option<StressResolution>,
    ) {
        let Some(item) = self.curated_stress_items().into_iter().nth(idx) else {
            return;
        };
        self.selected_stress_idx = idx;
        self.stress_is_custom = false;
        let (assembly, item) = match self.stage_curated_item(item) {
            Ok(staged) => staged,
            Err(err) => {
                self.stress_run = None;
                self.stress_error = Some(format!("{err:#}"));
                self.sync_stress_heatmap();
                return;
            }
        };

        let target_resolution = override_resolution.unwrap_or(item.load.resolution);
        self.stress_resolution = target_resolution;
        self.stress_part_choice = Some(item.load.part.clone());
        self.stress_force_n = item.load.force_n;
        self.stress_point_mm = item.load.point_mm;
        self.stress_layer_normal = item.load.layer_normal;
        self.stress_min_safety_factor = item.load.min_safety_factor;
        self.stress_support = item.load.support;
        self.show_stress_heatmap = true;
        self.stress_part_opacity.clear();

        let precomputed = item
            .precomputed
            .filter(|_| item.load.resolution == target_resolution);
        let load = LoadCase {
            resolution: target_resolution,
            ..item.load
        };
        let analysis = match precomputed {
            Some(analysis) => Ok(analysis),
            None => anvil_sim::analyze_stress(&assembly, &load),
        };
        self.show_stress_analysis(analysis.map(|analysis| StressRun {
            label: item.label,
            description: item.description,
            from_agent: item.from_agent,
            ghost_parts: item.ghost_parts,
            hide_parts: item.hide_parts,
            analysis,
            inputs: self.stress_inputs(&load),
        }));
    }

    /// Brings the geometry of `item` on screen. A script case is read again from staged geometry,
    /// as its load may follow the pose.
    fn stage_curated_item(
        &mut self,
        item: CuratedStressItem,
    ) -> Result<(Arc<Assembly>, CuratedStressItem)> {
        let assembly = self.stage_for_case_params(&item.params)?;
        let Some(name) = item
            .case_name
            .as_deref()
            .filter(|_| self.staged_assembly.is_some())
        else {
            return Ok((assembly, item));
        };
        let Some(case) = assembly.stress_case_by_name(name) else {
            self.set_staged_assembly(None);
            anyhow::bail!(
                "the script does not declare stress case `{name}` with the params of that case"
            );
        };
        let staged_item = self.script_stress_item(case);
        Ok((assembly, staged_item))
    }

    /// Runs the custom stress load configured in the Stress inspector drawer on the geometry on
    /// screen.
    pub(crate) fn run_stress_analysis(&mut self) {
        let Some(load) = self.custom_load() else {
            return;
        };
        self.stress_is_custom = true;
        let analysis = anvil_sim::analyze_stress(self.display_assembly(), &load);
        let newtons = Vec3::from(load.force_n).length();
        // A part that was faded to see another one is itself the subject now.
        if self.stress_run.as_ref().is_none_or(|run| run.inputs.part != load.part) {
            self.stress_part_opacity.remove(&load.part);
        }
        self.show_stress_analysis(analysis.map(|analysis| StressRun {
            label: format!("Custom: {} ({newtons:.1} N)", load.part),
            description: None,
            from_agent: false,
            ghost_parts: Vec::new(),
            hide_parts: Vec::new(),
            analysis,
            inputs: self.stress_inputs(&load),
        }));
    }

    fn show_stress_analysis(&mut self, outcome: Result<StressRun>) {
        (self.stress_run, self.stress_error) = match outcome {
            Ok(run) => (Some(run), None),
            Err(err) => (None, Some(format!("{err:#}"))),
        };
        self.sync_stress_heatmap();
    }

    /// Installs the cases pushed by MCP agents, which are listed before those of the script, and
    /// keeps the same script case selected.
    pub(super) fn replace_agent_stress_results(&mut self, results: Vec<AgentStressEntry>) {
        let script_idx = self
            .selected_stress_idx
            .checked_sub(self.agent_stress_results.len());
        self.agent_stress_results = results;
        let count = self.agent_stress_results.len();
        self.selected_stress_idx = match script_idx {
            Some(idx) => count + idx,
            None if self.selected_stress_idx < count => self.selected_stress_idx,
            None => 0,
        };
    }

    pub(crate) fn stress_outdated(&self) -> bool {
        self.stress_run
            .as_ref()
            .is_some_and(|run| run.inputs.design_gen != self.design_gen)
    }

    /// Colors the analyzed part and applies surrounding-part ghosting/isolation in Stress mode.
    pub(crate) fn sync_stress_heatmap(&mut self) {
        if self.mode != WorkspaceMode::Stress {
            self.render_options.stress_heatmap = None;
            self.render_options.stress_fields = None;
            return;
        }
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

        self.render_options.hidden_parts = self.user_hidden_parts.clone();
        // Compute per-part opacity overrides so internal high-stress parts are clearly visible!
        if let Some(run) = self
            .stress_run
            .as_ref()
            .filter(|r| r.inputs.design_gen == self.design_gen)
        {
            let assembly = self.display_assembly();
            let needs_payloads = assembly
                .part_by_name(&run.inputs.part)
                .is_some_and(|p| p.is_payload)
                || run.ghost_parts.iter().any(|name| {
                    assembly
                        .part_by_name(name)
                        .is_some_and(|p| p.is_payload)
                });
            let mut opacities = BTreeMap::new();
            let mut any_non_default = false;
            for part in &assembly.parts {
                let opacity = if let Some(&custom) = self.stress_part_opacity.get(&part.name) {
                    custom
                } else if part.name == run.inputs.part {
                    1.0
                } else if run.hide_parts.contains(&part.name) {
                    0.0
                } else if run.ghost_parts.contains(&part.name) {
                    GHOST_OPACITY
                } else {
                    match self.stress_context_style {
                        StressContextStyle::Solid => 1.0,
                        StressContextStyle::Ghost => GHOST_OPACITY,
                        StressContextStyle::Isolate => 0.0,
                    }
                };
                if opacity < 0.99 {
                    any_non_default = true;
                }
                opacities.insert(part.name.clone(), opacity);
            }
            self.render_options.show_payloads = needs_payloads;
            self.render_options.part_opacity_overrides = any_non_default.then_some(opacities);
        } else {
            self.render_options.part_opacity_overrides =
                (!self.stress_part_opacity.is_empty()).then(|| self.stress_part_opacity.clone());
        }
    }

    /// 3D force vector & support markers for the current Stress mode view.
    pub(super) fn stress_overlay(&self) -> Option<StressOverlay> {
        if self.mode != WorkspaceMode::Stress {
            return None;
        }
        let run = self
            .stress_run
            .as_ref()
            .filter(|r| r.inputs.design_gen == self.design_gen)?;
        let report = &run.analysis.report;
        Some(StressOverlay {
            load_point_mm: Vec3::from(report.load_point_mm),
            force_n: Vec3::from(report.force_n),
            support_point_mm: Vec3::from(report.support_point_mm),
            critical_point_mm: Vec3::from(report.critical_point_mm),
        })
    }

    /// Drops the stress results of the previous geometry. Stress mode analyzes the new one when its
    /// stage is applied.
    pub(super) fn reset_stress(&mut self, switched: bool) {
        self.stress_error = None;
        self.replace_agent_stress_results(Vec::new());
        if switched || self.stress_run.as_ref().is_some_and(|r| r.from_agent) {
            self.stress_run = None;
        }
        if switched {
            self.stress_part_choice = None;
            self.stress_point_mm = None;
            self.stress_layer_normal = None;
            self.stress_min_safety_factor = None;
            self.stress_is_custom = false;
            self.selected_stress_idx = 0;
            self.stress_part_opacity.clear();
        }
    }
}

fn humanize_case_name(name: &str) -> String {
    name.split(['_', '-'])
        .filter(|s| !s.is_empty())
        .map(|word| {
            let mut chars = word.chars();
            match chars.next() {
                Some(first) => format!("{}{}", first.to_ascii_uppercase(), chars.as_str()),
                None => String::new(),
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}
