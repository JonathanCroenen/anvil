//! Curated & custom structural stress analysis for Stress mode, with per-part ghosting & isolation
//! so internal high-stress regions (like hinge knuckles) stay clearly visible inside assemblies.

use super::{AnvilApp, WorkspaceMode};
use crate::overlay::StressOverlay;
use anvil_core::{LoadCase, ParamOverrides, StressAnalysis, StressResolution, SupportMode};
use glam::Vec3;
use std::collections::BTreeMap;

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

/// Everything a custom stress analysis depends on.
#[derive(Debug, Clone, PartialEq)]
pub struct StressInputs {
    pub part: String,
    pub force_n: [f32; 3],
    pub point_mm: Option<[f32; 3]>,
    pub support: SupportMode,
    pub layer_normal: Option<[f32; 3]>,
    pub resolution: StressResolution,
    pub design_gen: u64,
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
    pub precomputed: Option<StressAnalysis>,
}

impl AnvilApp {
    /// The part to analyze in custom mode: the user's choice, or else the first printable part.
    pub(crate) fn stress_part(&self) -> Option<&str> {
        let chosen = self.stress_part_choice.as_deref();
        chosen
            .and_then(|name| self.assembly.part_by_name(name))
            .or_else(|| self.assembly.printable_parts().next())
            .or_else(|| self.assembly.parts.first())
            .map(|part| part.name.as_str())
    }

    fn custom_stress_inputs(&self) -> Option<StressInputs> {
        Some(StressInputs {
            part: self.stress_part()?.to_owned(),
            force_n: self.stress_force_n,
            point_mm: self.stress_point_mm,
            support: self.stress_support,
            layer_normal: self.stress_layer_normal,
            resolution: self.stress_resolution,
            design_gen: self.design_gen,
        })
    }

    /// Returns all curated stress views available for the current design.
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
                precomputed: Some(entry.analysis.clone()),
            });
        }
        for case in &self.assembly.stress_cases {
            let mut load = case.load.clone();
            load.resolution = self.stress_resolution;
            items.push(CuratedStressItem {
                label: humanize_case_name(&case.name),
                description: case.description.clone(),
                from_agent: false,
                ghost_parts: case.ghost_parts.clone(),
                hide_parts: case.hide_parts.clone(),
                load,
                params: case.params.clone(),
                precomputed: None,
            });
        }
        if items.is_empty()
            && let Some(part) = self.stress_part()
        {
            items.push(CuratedStressItem {
                label: format!("{part} (10 N)"),
                description: Some(format!(
                    "Automatic 10 N bending load check on `{part}` with auto support"
                )),
                from_agent: false,
                ghost_parts: Vec::new(),
                hide_parts: Vec::new(),
                load: LoadCase {
                    part: part.to_owned(),
                    force_n: [0.0, -10.0, 0.0],
                    point_mm: None,
                    support: SupportMode::Auto,
                    layer_normal: None,
                    resolution: self.stress_resolution,
                },
                params: ParamOverrides::new(),
                precomputed: None,
            });
        }
        items
    }

    /// Ensures Stress mode always displays a ready, up-to-date curated FEA heatmap immediately.
    pub(crate) fn ensure_curated_stress_ready(&mut self) {
        self.ensure_curated_stress_ready_with_staging(true);
    }

    pub(crate) fn ensure_curated_stress_ready_with_staging(&mut self, stage_params: bool) {
        let items = self.curated_stress_items();
        if items.is_empty() {
            self.stress_run = None;
            self.sync_stress_heatmap();
            return;
        }
        let already_valid = self.stress_run.as_ref().is_some_and(|run| {
            run.inputs.design_gen == self.design_gen
                && run.inputs.resolution == self.stress_resolution
        });
        if already_valid {
            self.sync_stress_heatmap();
            return;
        }
        let idx = self.selected_stress_idx.min(items.len() - 1);
        self.select_curated_stress_inner(idx, stage_params);
    }

    /// Updates the stress analysis resolution and immediately refreshes the active stress view.
    pub(crate) fn set_stress_resolution(&mut self, resolution: StressResolution) {
        if self.stress_resolution == resolution {
            return;
        }
        self.stress_resolution = resolution;
        if self.mode == WorkspaceMode::Stress || self.stress_run.is_some() {
            let is_curated = self.stress_run.as_ref().is_some_and(|run| {
                self.curated_stress_items()
                    .get(self.selected_stress_idx)
                    .is_some_and(|item| item.label == run.label)
            });
            if is_curated {
                self.select_curated_stress(self.selected_stress_idx);
            } else if self.stress_run.is_some() {
                self.run_stress_analysis();
            } else if self.mode == WorkspaceMode::Stress {
                self.ensure_curated_stress_ready();
            }
        }
    }

    /// Activates curated stress item `idx`, staging any declared case `params` and computing FEA
    /// if not precomputed.
    pub(crate) fn select_curated_stress(&mut self, idx: usize) {
        self.select_curated_stress_inner(idx, true);
    }

    fn select_curated_stress_inner(&mut self, idx: usize, stage_params: bool) {
        let items = self.curated_stress_items();
        let Some(mut item) = items.get(idx).cloned() else {
            return;
        };

        let mut target_idx = idx;
        if stage_params
            && !self.staging_case_params
            && !item.from_agent
            && !item.params.is_empty()
            && !self.assembly.params_match(&item.params)
        {
            let script_case_idx = idx.saturating_sub(self.agent_stress_results.len());
            let case_params = item.params.clone();
            self.selected_stress_idx = script_case_idx;
            if let Err(err) = self.stage_case_params(&case_params) {
                self.stress_run = None;
                self.stress_error = Some(err);
                self.sync_stress_heatmap();
                return;
            }
            let refreshed = self.curated_stress_items();
            let Some(updated_item) = refreshed.get(script_case_idx).cloned() else {
                self.stress_run = None;
                self.sync_stress_heatmap();
                return;
            };
            target_idx = script_case_idx;
            item = updated_item;
        }

        self.selected_stress_idx = target_idx;
        self.stress_part_choice = Some(item.load.part.clone());
        self.stress_force_n = item.load.force_n;
        self.stress_point_mm = item.load.point_mm;
        self.stress_support = item.load.support;
        self.stress_layer_normal = item.load.layer_normal;
        self.show_stress_heatmap = true;
        self.stress_part_opacity.clear();

        let precomputed = item
            .precomputed
            .filter(|_| item.load.resolution == self.stress_resolution);
        item.load.resolution = self.stress_resolution;

        let inputs = StressInputs {
            part: item.load.part.clone(),
            force_n: item.load.force_n,
            point_mm: item.load.point_mm,
            support: item.load.support,
            layer_normal: item.load.layer_normal,
            resolution: self.stress_resolution,
            design_gen: self.design_gen,
        };
        if let Some(analysis) = precomputed {
            self.stress_run = Some(StressRun {
                label: item.label,
                description: item.description,
                from_agent: item.from_agent,
                ghost_parts: item.ghost_parts,
                hide_parts: item.hide_parts,
                analysis,
                inputs,
            });
            self.stress_error = None;
        } else {
            match anvil_sim::analyze_stress(&self.assembly, &item.load) {
                Ok(analysis) => {
                    self.stress_run = Some(StressRun {
                        label: item.label,
                        description: item.description,
                        from_agent: item.from_agent,
                        ghost_parts: item.ghost_parts,
                        hide_parts: item.hide_parts,
                        analysis,
                        inputs,
                    });
                    self.stress_error = None;
                }
                Err(err) => {
                    self.stress_run = None;
                    self.stress_error = Some(format!("{err:#}"));
                }
            }
        }
        self.sync_stress_heatmap();
    }

    /// Runs the custom stress load configured in the Stress inspector drawer.
    pub(crate) fn run_stress_analysis(&mut self) {
        let Some(inputs) = self.custom_stress_inputs() else {
            return;
        };
        let load = LoadCase {
            part: inputs.part.clone(),
            force_n: inputs.force_n,
            point_mm: inputs.point_mm,
            support: inputs.support,
            layer_normal: inputs.layer_normal,
            resolution: inputs.resolution,
        };
        match anvil_sim::analyze_stress(&self.assembly, &load) {
            Ok(analysis) => {
                let mag = Vec3::from(inputs.force_n).length();
                self.stress_run = Some(StressRun {
                    label: format!("Custom: {} ({mag:.1} N)", inputs.part),
                    description: None,
                    from_agent: false,
                    ghost_parts: Vec::new(),
                    hide_parts: Vec::new(),
                    analysis,
                    inputs,
                });
                self.stress_error = None;
            }
            Err(err) => {
                self.stress_run = None;
                self.stress_error = Some(format!("{err:#}"));
            }
        }
        self.sync_stress_heatmap();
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
            let needs_payloads = self
                .assembly
                .part_by_name(&run.inputs.part)
                .is_some_and(|p| p.is_payload)
                || run.ghost_parts.iter().any(|name| {
                    self.assembly
                        .part_by_name(name)
                        .is_some_and(|p| p.is_payload)
                });
            self.render_options.show_payloads = needs_payloads;
            let mut opacities = BTreeMap::new();
            let mut any_non_default = false;
            for part in &self.assembly.parts {
                if part.name == run.inputs.part {
                    opacities.insert(part.name.clone(), 1.0);
                    continue;
                }
                let opacity = if let Some(&custom) = self.stress_part_opacity.get(&part.name) {
                    custom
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
            self.render_options.part_opacity_overrides = any_non_default.then_some(opacities);
        } else {
            self.render_options.part_opacity_overrides = None;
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

    pub(super) fn reset_stress(&mut self, switched: bool) {
        self.stress_error = None;
        self.agent_stress_results.clear();
        if switched || self.stress_run.as_ref().is_some_and(|r| r.from_agent) {
            self.stress_run = None;
        }
        if switched {
            self.stress_part_choice = None;
            self.stress_point_mm = None;
            self.stress_layer_normal = None;
            self.selected_stress_idx = 0;
            self.stress_part_opacity.clear();
        }
        if self.mode == WorkspaceMode::Stress && !self.staging_case_params {
            self.ensure_curated_stress_ready_with_staging(switched);
        } else {
            self.sync_stress_heatmap();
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
