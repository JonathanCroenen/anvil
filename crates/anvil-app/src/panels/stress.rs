//! Stress tab: load case, safety factors and heatmap of a single part.

use super::{AMBER, GREEN, MUTED, RED, draw_error_banner, draw_messages, draw_outdated_label};
use crate::app::AnvilApp;
use crate::strength::{Safety, format_safety_factor};
use anvil_core::{StressReport, SupportMode};
use eframe::egui::{self, Color32, RichText, Sense, Vec2};

const SUPPORTS: [SupportMode; 8] = [
    SupportMode::Auto,
    SupportMode::BedContact,
    SupportMode::MinX,
    SupportMode::MaxX,
    SupportMode::MinY,
    SupportMode::MaxY,
    SupportMode::MinZ,
    SupportMode::MaxZ,
];

/// Color scale of the heatmap in the viewport, evenly spaced from no stress to failure.
const HEATMAP_STOPS: [Color32; 5] = [
    Color32::from_rgb(46, 82, 158),
    Color32::from_rgb(31, 173, 199),
    Color32::from_rgb(166, 217, 56),
    Color32::from_rgb(245, 133, 26),
    Color32::from_rgb(235, 31, 31),
];

impl AnvilApp {
    pub(super) fn draw_stress_tab(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .id_salt("stress_scroll")
            .show(ui, |ui| {
                self.draw_load_case(ui);

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("Analyze Stress").clicked() {
                        self.run_stress_analysis();
                    }
                    if ui
                        .checkbox(&mut self.show_stress_heatmap, "Show Heatmap")
                        .changed()
                    {
                        self.sync_stress_heatmap();
                    }
                });
                draw_heatmap_legend(ui);

                if let Some(err) = &self.stress_error {
                    ui.add_space(6.0);
                    draw_error_banner(ui, err);
                }
                if let Some(run) = &self.stress_run {
                    ui.add_space(6.0);
                    ui.separator();
                    if self.stress_outdated() {
                        draw_outdated_label(
                            ui,
                            "OUTDATED: the design or load changed. Analyze again.",
                        );
                    }
                    draw_stress_report(ui, &run.analysis.report);
                }
            });
    }

    fn draw_load_case(&mut self, ui: &mut egui::Ui) {
        let assembly = self.assembly.clone();
        let selected = self.stress_part().unwrap_or("None").to_owned();
        egui::Grid::new("stress_load_grid")
            .num_columns(2)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                ui.label("Part:");
                egui::ComboBox::from_id_salt("stress_part_select")
                    .selected_text(&selected)
                    .show_ui(ui, |ui| {
                        for part in &assembly.parts {
                            let is_selected = part.name == selected;
                            if ui.selectable_label(is_selected, &part.name).clicked() {
                                self.stress_part_choice = Some(part.name.clone());
                            }
                        }
                    });
                ui.end_row();

                ui.label("Force (N):");
                ui.horizontal(|ui| {
                    for (force, axis) in self.stress_force_n.iter_mut().zip(["Fx", "Fy", "Fz"]) {
                        ui.add(
                            egui::DragValue::new(force)
                                .range(-10_000.0..=10_000.0)
                                .speed(0.5)
                                .max_decimals(2)
                                .prefix(format!("{axis} ")),
                        );
                    }
                });
                ui.end_row();

                ui.label("Support:");
                egui::ComboBox::from_id_salt("stress_support_select")
                    .selected_text(support_label(self.stress_support))
                    .show_ui(ui, |ui| {
                        for mode in SUPPORTS {
                            let label = support_label(mode);
                            ui.selectable_value(&mut self.stress_support, mode, label);
                        }
                    })
                    .response
                    .on_hover_text(
                        "Where the part is held. Auto: at its joint, or else its lowest face",
                    );
                ui.end_row();
            });
    }
}

fn draw_stress_report(ui: &mut egui::Ui, report: &StressReport) {
    ui.label(RichText::new(&report.part).strong());
    ui.label(
        RichText::new(format!(
            "{}, {:.0}% infill",
            report.material,
            report.infill * 100.0
        ))
        .small()
        .color(MUTED),
    );
    egui::Grid::new("stress_report_grid")
        .num_columns(2)
        .striped(true)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.label("Peak von Mises");
            ui.label(format!("{:.2} MPa", report.max_stress_mpa))
                .on_hover_text(format!(
                    "The part yields at {:.1} MPa",
                    report.effective_yield_mpa
                ));
            ui.end_row();

            ui.label("Peak Z-layer peel");
            ui.label(format!("{:.2} MPa", report.max_layer_peel_mpa))
                .on_hover_text(format!(
                    "The layers separate at {:.1} MPa",
                    report.effective_layer_yield_mpa
                ));
            ui.end_row();

            for (name, factor) in [
                ("XY safety factor", report.safety_factor),
                ("Layer safety factor", report.layer_safety_factor),
            ] {
                ui.label(name);
                ui.label(
                    RichText::new(format_safety_factor(factor))
                        .strong()
                        .color(safety_color(factor)),
                );
                ui.end_row();
            }

            let [x, y, z] = report.critical_point_mm;
            ui.label("Critical point");
            ui.label(format!("({x:.1}, {y:.1}, {z:.1}) mm"));
            ui.end_row();
        });
    draw_messages(ui, "Warnings", &report.warnings, AMBER);
}

fn draw_heatmap_legend(ui: &mut egui::Ui) {
    const HEIGHT: f32 = 10.0;
    let width = ui.available_width().min(280.0);
    let (rect, response) = ui.allocate_exact_size(Vec2::new(width, HEIGHT), Sense::hover());
    let mut scale = egui::Mesh::default();
    for (i, &color) in HEATMAP_STOPS.iter().enumerate() {
        let x = egui::lerp(rect.x_range(), i as f32 / (HEATMAP_STOPS.len() - 1) as f32);
        scale.colored_vertex(egui::pos2(x, rect.top()), color);
        scale.colored_vertex(egui::pos2(x, rect.bottom()), color);
        if i > 0 {
            let last = 2 * i as u32 + 1;
            scale.add_triangle(last - 3, last - 2, last - 1);
            scale.add_triangle(last - 2, last - 1, last);
        }
    }
    ui.painter().add(scale);
    response.on_hover_text("Share of the strength in use: 50% is a safety factor of 2");
    ui.allocate_ui(Vec2::new(width, 0.0), |ui| {
        ui.columns_const(|[low, middle, high]| {
            let label = |text: &str| RichText::new(text).small().color(MUTED);
            low.label(label("0%"));
            middle.vertical_centered(|ui| ui.label(label("50%")));
            high.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
                ui.label(label("100% (fails)"));
            });
        });
    });
}

pub(super) fn safety_color(factor: f32) -> Color32 {
    match Safety::of(factor) {
        Safety::Safe => GREEN,
        Safety::Marginal => AMBER,
        Safety::Failing => RED,
    }
}

fn support_label(mode: SupportMode) -> &'static str {
    match mode {
        SupportMode::Auto => "Auto",
        SupportMode::BedContact => "BedContact",
        SupportMode::MinX => "MinX",
        SupportMode::MaxX => "MaxX",
        SupportMode::MinY => "MinY",
        SupportMode::MaxY => "MaxY",
        SupportMode::MinZ => "MinZ",
        SupportMode::MaxZ => "MaxZ",
    }
}
