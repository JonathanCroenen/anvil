//! Assembly mode collapsible drawer: printed parts BOM, hardware BOM, step outline & MD export.

use super::safe_stem;
use crate::app::AnvilApp;
use crate::theme::{
    ACCENT_HOVER, ACCENT_SURFACE, IconKind, TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY,
    primary_icon_button, section_label, status_pill, studio_card,
};
use anvil_core::{Assembly, Part};
use eframe::egui::{self, RichText};

impl AnvilApp {
    pub(super) fn draw_build_drawer(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let assembly = self.assembly.clone();
        egui::ScrollArea::vertical()
            .id_salt("build_scroll")
            .show(ui, |ui| {
                if primary_icon_button(ui, IconKind::Export, "Export Build Guide (.md)").clicked() {
                    let default_name = format!("{}_build_guide.md", safe_stem(&assembly.name));
                    self.open_native_guide_picker(&ctx, default_name);
                }

                ui.add_space(10.0);
                let steps = assembly.effective_build_steps();
                section_label(ui, &format!("Assembly Steps ({})", steps.len()));
                ui.add_space(4.0);
                for (idx, step) in steps.iter().enumerate() {
                    let active = idx == self.build_step;
                    studio_card(ui, |ui| {
                        ui.horizontal(|ui| {
                            status_pill(
                                ui,
                                &format!("{}", idx + 1),
                                if active { ACCENT_HOVER } else { TEXT_MUTED },
                                if active {
                                    ACCENT_SURFACE
                                } else {
                                    crate::theme::BG_PILL
                                },
                            );
                            if ui
                                .selectable_label(
                                    active,
                                    RichText::new(&step.title).color(if active {
                                        TEXT_PRIMARY
                                    } else {
                                        TEXT_SECONDARY
                                    }),
                                )
                                .clicked()
                            {
                                self.assembly_autoplay = false;
                                self.select_build_step(idx);
                            }
                        });
                    });
                    ui.add_space(4.0);
                }

                ui.add_space(8.0);
                draw_printed_parts(ui, &assembly);
                ui.add_space(8.0);
                draw_hardware(ui, &assembly);
            });
    }
}

fn draw_printed_parts(ui: &mut egui::Ui, assembly: &Assembly) {
    let parts: Vec<&Part> = assembly.printable_parts().collect();
    let total_g: f32 = parts.iter().map(|part| part.stats.mass_g).sum();
    section_label(ui, &format!("Printed Parts ({} · {total_g:.1} g)", parts.len()));
    ui.add_space(4.0);
    if parts.is_empty() {
        ui.label(RichText::new("No printable parts.").small().color(TEXT_MUTED));
        return;
    }
    studio_card(ui, |ui| {
        for part in parts {
            let [x, y, z] = part.stats.size_mm;
            ui.horizontal(|ui| {
                ui.label(RichText::new(&part.name).strong().small());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        RichText::new(format!("{:.1} g {}", part.stats.mass_g, part.material.name))
                            .small()
                            .color(TEXT_SECONDARY),
                    );
                });
            });
            ui.label(
                RichText::new(format!(
                    "{x:.1} × {y:.1} × {z:.1} mm  ·  {:.0}% infill",
                    part.infill * 100.0
                ))
                .small()
                .color(TEXT_MUTED),
            );
            ui.add_space(3.0);
        }
    });
}

fn draw_hardware(ui: &mut egui::Ui, assembly: &Assembly) {
    section_label(ui, &format!("Hardware BOM ({})", assembly.bom.len()));
    ui.add_space(4.0);
    if assembly.bom.is_empty() {
        ui.label(
            RichText::new("No hardware declared via .bom(...) in this script.")
                .small()
                .color(TEXT_MUTED),
        );
        return;
    }
    studio_card(ui, |ui| {
        for item in &assembly.bom {
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("{}x", item.qty)).strong().small());
                ui.label(RichText::new(&item.name).strong().small());
            });
            if let Some(spec) = &item.spec {
                ui.label(RichText::new(spec).small().color(TEXT_SECONDARY));
            }
            if let Some(notes) = &item.notes {
                ui.label(RichText::new(notes).small().color(TEXT_MUTED));
            }
            ui.add_space(4.0);
        }
    });
}
