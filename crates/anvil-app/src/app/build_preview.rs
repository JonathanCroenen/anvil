//! Step-by-step preview of the assembly instructions in the viewport.

use super::AnvilApp;
use crate::panels::RightTab;
use anvil_core::AssemblyStep;
use std::collections::BTreeMap;

/// Opacity of parts that were installed in an earlier step.
const INSTALLED_OPACITY: f32 = 0.30;

impl AnvilApp {
    /// Shows a build step, or the last one if there are fewer.
    pub(crate) fn select_build_step(&mut self, step: usize) {
        let last = self
            .assembly
            .effective_build_steps()
            .len()
            .saturating_sub(1);
        self.build_step = step.min(last);
        self.sync_build_preview();
    }

    /// Makes the viewport match the selected build step while the preview is on and its controls are
    /// on screen. Otherwise parts look as usual.
    pub(crate) fn sync_build_preview(&mut self) {
        let in_view = self.right_panel_open && self.right_tab == RightTab::BuildIt;
        let steps = if self.build_preview && in_view {
            self.assembly.effective_build_steps()
        } else {
            Vec::new()
        };
        if steps.is_empty() {
            self.render_options.part_opacity_overrides = None;
            if let Some(part) = self.preview_highlight.take()
                && self.render_options.highlight_part.as_ref() == Some(&part)
            {
                self.render_options.highlight_part = None;
            }
            return;
        }

        self.render_options.part_opacity_overrides = Some(self.step_opacities(&steps));
        let highlight = match steps.get(self.build_step).map(|step| &step.parts[..]) {
            Some([only]) => Some(only.clone()),
            _ => None,
        };
        // Within a step, the user may highlight something else.
        if highlight != self.preview_highlight {
            self.render_options.highlight_part.clone_from(&highlight);
            self.preview_highlight = highlight;
        }
    }

    /// Opacity of every part in the selected step. Parts are invisible until a step installs them,
    /// and payloads stay so unless a step names them.
    fn step_opacities(&self, steps: &[AssemblyStep]) -> BTreeMap<String, f32> {
        let parts = self.assembly.parts.iter();
        let mut opacities: BTreeMap<_, _> = parts.map(|part| (part.name.clone(), 0.0)).collect();
        for (index, step) in steps.iter().enumerate().take(self.build_step + 1) {
            let opacity = if index == self.build_step {
                1.0
            } else {
                INSTALLED_OPACITY
            };
            opacities.extend(step.parts.iter().map(|part| (part.clone(), opacity)));
        }
        opacities
    }
}
