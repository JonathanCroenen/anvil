//! Build It tab: printed parts, hardware and step-by-step assembly instructions.

use super::{FileDialogState, MUTED, safe_stem};
use crate::app::AnvilApp;
use anvil_core::{Assembly, Part};
use eframe::egui::{self, RichText};

impl AnvilApp {
    pub(super) fn draw_build_tab(&mut self, ui: &mut egui::Ui) {
        let assembly = self.assembly.clone();
        egui::ScrollArea::vertical()
            .id_salt("build_scroll")
            .show(ui, |ui| {
                if ui.button("Export Build Guide (.md)").clicked() {
                    self.show_dialog(FileDialogState::ExportGuide {
                        path: format!("{}_build_guide.md", safe_stem(&assembly.name)),
                    });
                }
                ui.add_space(6.0);
                draw_printed_parts(ui, &assembly);
                ui.add_space(8.0);
                draw_hardware(ui, &assembly);
                ui.add_space(8.0);
                ui.separator();
                self.draw_build_steps(ui, &assembly);
            });
    }

    fn draw_build_steps(&mut self, ui: &mut egui::Ui, assembly: &Assembly) {
        let steps = assembly.effective_build_steps();
        ui.label(RichText::new("Step-by-Step Assembly").strong());
        let Some(step) = steps.get(self.build_step) else {
            ui.label(note("Nothing to assemble."));
            return;
        };
        ui.checkbox(&mut self.build_preview, "Step Preview")
            .on_hover_text("Show only the parts of this step, and faintly those installed before");
        ui.horizontal(|ui| {
            let (index, last) = (self.build_step, steps.len() - 1);
            if ui
                .add_enabled(index > 0, egui::Button::new("Prev"))
                .clicked()
            {
                self.select_build_step(index - 1);
            }
            ui.label(RichText::new(format!("Step {} of {}", index + 1, steps.len())).monospace());
            if ui
                .add_enabled(index < last, egui::Button::new("Next"))
                .clicked()
            {
                self.select_build_step(index + 1);
            }
        });
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(&step.title).strong());
            ui.label(&step.instruction);
            for (title, items) in [("Parts", &step.parts), ("Hardware", &step.hardware)] {
                if !items.is_empty() {
                    ui.add_space(4.0);
                    ui.label(RichText::new(title).small().strong());
                    for item in items {
                        ui.label(RichText::new(format!("- {item}")).small());
                    }
                }
            }
        });
    }
}

fn draw_printed_parts(ui: &mut egui::Ui, assembly: &Assembly) {
    let parts: Vec<&Part> = assembly.printable_parts().collect();
    let total_g: f32 = parts.iter().map(|part| part.stats.mass_g).sum();
    ui.label(RichText::new(format!("Printed Parts ({})", parts.len())).strong());
    ui.label(note(&format!("Total filament: {total_g:.1} g")));
    if parts.is_empty() {
        return;
    }
    table(
        ui,
        "printed_parts_grid",
        ["Part", "Material", "Size (mm)", "Mass"],
        |ui| {
            for part in parts {
                let [x, y, z] = part.stats.size_mm;
                ui.label(RichText::new(&part.name).small());
                ui.label(RichText::new(&part.material.name).small())
                    .on_hover_text(format!("{:.0}% infill", part.infill * 100.0));
                ui.label(RichText::new(format!("{x:.1} x {y:.1} x {z:.1}")).small());
                ui.label(RichText::new(format!("{:.1} g", part.stats.mass_g)).small());
                ui.end_row();
            }
        },
    );
}

fn draw_hardware(ui: &mut egui::Ui, assembly: &Assembly) {
    ui.label(RichText::new(format!("Hardware ({})", assembly.bom.len())).strong());
    if assembly.bom.is_empty() {
        ui.label(note("No hardware declared via .bom(...) in this script."));
        return;
    }
    table(
        ui,
        "hardware_grid",
        ["Qty", "Item", "Spec", "Notes"],
        |ui| {
            for item in &assembly.bom {
                ui.label(RichText::new(format!("{}x", item.qty)).small());
                ui.label(RichText::new(&item.name).small());
                for text in [&item.spec, &item.notes] {
                    ui.label(RichText::new(text.as_deref().unwrap_or("-")).small());
                }
                ui.end_row();
            }
        },
    );
}

/// Table that scrolls sideways when it is wider than the panel.
fn table(ui: &mut egui::Ui, id: &str, titles: [&str; 4], rows: impl FnOnce(&mut egui::Ui)) {
    egui::ScrollArea::horizontal().id_salt(id).show(ui, |ui| {
        egui::Grid::new(id)
            .striped(true)
            .spacing([10.0, 3.0])
            .show(ui, |ui| {
                for title in titles {
                    ui.label(RichText::new(title).small().strong());
                }
                ui.end_row();
                rows(ui);
            });
    });
}

fn note(text: &str) -> RichText {
    RichText::new(text).small().color(MUTED)
}
