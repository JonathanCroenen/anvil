//! Stress mode collapsible drawer: curated list, custom load builder, and full FEA report.

use super::dock::draw_colorbar;
use super::{draw_error_banner, draw_messages, draw_outdated_label};
use crate::app::AnvilApp;
use crate::strength::{Safety, format_safety_factor};
use crate::theme::{
    ACCENT_HOVER, ACCENT_SURFACE, AMBER, GREEN, IconKind, RED, TEXT_MUTED, TEXT_SECONDARY,
    dock_toggle, primary_icon_button, section_label, status_pill, studio_card,
};
use anvil_core::{StressReport, StressResolution, SupportMode};
use eframe::egui::{self, RichText};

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

impl AnvilApp {
    pub(super) fn draw_stress_drawer(&mut self, ui: &mut egui::Ui) {
        let curated = self.curated_stress_items();
        egui::ScrollArea::vertical()
            .id_salt("stress_scroll")
            .show(ui, |ui| {
                section_label(ui, "Resolution");
                ui.add_space(4.0);
                studio_card(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;
                        for (res, label) in [
                            (StressResolution::Fast, "Fast"),
                            (StressResolution::Standard, "Standard"),
                            (StressResolution::Fine, "Fine"),
                        ] {
                            if dock_toggle(ui, self.stress_resolution == res, label)
                                .on_hover_text(resolution_hint(res))
                                .clicked()
                            {
                                self.set_stress_resolution(res);
                            }
                        }
                    });
                });
                ui.add_space(8.0);

                if !curated.is_empty() {
                    section_label(ui, "Prepared Load Cases");
                    ui.add_space(4.0);
                    for (idx, item) in curated.iter().enumerate() {
                        let selected = self
                            .stress_run
                            .as_ref()
                            .is_some_and(|r| r.label == item.label);
                        studio_card(ui, |ui| {
                            ui.horizontal(|ui| {
                                if ui
                                    .selectable_label(selected, RichText::new(&item.label).strong())
                                    .clicked()
                                {
                                    self.select_curated_stress(idx);
                                }
                                if item.from_agent {
                                    status_pill(ui, "Agent", ACCENT_HOVER, ACCENT_SURFACE);
                                }
                            });
                            if let Some(desc) = &item.description {
                                ui.label(RichText::new(desc).small().color(TEXT_MUTED));
                            }
                        });
                        ui.add_space(5.0);
                    }
                    ui.add_space(6.0);
                } else if self.stress_run.is_none() {
                    studio_card(ui, |ui| {
                        ui.label(
                            RichText::new(
                                "No prepared .stress() cases — configure a custom load below and click Analyze Stress.",
                            )
                            .small()
                            .color(TEXT_MUTED),
                        );
                    });
                    ui.add_space(6.0);
                }

                section_label(ui, "Custom Load");
                ui.add_space(4.0);
                studio_card(ui, |ui| {
                    self.draw_load_case(ui);
                    ui.add_space(8.0);
                    ui.horizontal(|ui| {
                        if primary_icon_button(ui, IconKind::Flame, "Analyze Stress").clicked() {
                            self.run_stress_analysis();
                        }
                        if ui
                            .checkbox(&mut self.show_stress_heatmap, "Heatmap")
                            .changed()
                        {
                            self.sync_stress_heatmap();
                        }
                    });
                    ui.add_space(6.0);
                    draw_colorbar(ui, 260.0);
                });

                if let Some(err) = &self.stress_error {
                    ui.add_space(6.0);
                    draw_error_banner(ui, err);
                }
                if let Some(run) = &self.stress_run {
                    ui.add_space(10.0);
                    section_label(ui, "Structural Report");
                    ui.add_space(4.0);
                    if self.stress_outdated() {
                        draw_outdated_label(ui, "OUTDATED: the design changed. Re-analyze.");
                        ui.add_space(4.0);
                    }
                    studio_card(ui, |ui| {
                        draw_stress_report(ui, &run.analysis.report);
                    });

                    // Per-part visibility overrides so users can ghost or hide specific parts
                    let analyzed_part = run.inputs.part.clone();
                    let other_parts: Vec<String> = self
                        .display_assembly()
                        .parts
                        .iter()
                        .filter(|p| p.name != analyzed_part)
                        .map(|p| p.name.clone())
                        .collect();
                    if !other_parts.is_empty() {
                        ui.add_space(10.0);
                        section_label(ui, "Surrounding Parts");
                        ui.add_space(4.0);
                        let mut changed = false;
                        studio_card(ui, |ui| {
                            for name in &other_parts {
                                let cur = self
                                    .render_options
                                    .part_opacity_overrides
                                    .as_ref()
                                    .and_then(|m| m.get(name).copied())
                                    .unwrap_or(1.0);
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(name).small());
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if ui
                                                .selectable_label(cur <= 0.01, "Hide")
                                                .clicked()
                                            {
                                                self.stress_part_opacity.insert(name.clone(), 0.0);
                                                changed = true;
                                            }
                                            if ui
                                                .selectable_label(
                                                    cur > 0.01 && cur < 0.9,
                                                    "Ghost",
                                                )
                                                .clicked()
                                            {
                                                self.stress_part_opacity
                                                    .insert(name.clone(), 0.16);
                                                changed = true;
                                            }
                                            if ui
                                                .selectable_label(cur >= 0.9, "Solid")
                                                .clicked()
                                            {
                                                self.stress_part_opacity.insert(name.clone(), 1.0);
                                                changed = true;
                                            }
                                        },
                                    );
                                });
                            }
                        });
                        if changed {
                            self.sync_stress_heatmap();
                        }
                    }
                }
            });
    }

    fn draw_load_case(&mut self, ui: &mut egui::Ui) {
        let assembly = self.display_assembly().clone();
        let selected = self.stress_part().unwrap_or("None").to_owned();
        egui::Grid::new("stress_load_grid")
            .num_columns(2)
            .spacing([10.0, 6.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Part").color(TEXT_SECONDARY));
                egui::ComboBox::from_id_salt("stress_part_select")
                    .selected_text(&selected)
                    .show_ui(ui, |ui| {
                        for part in &assembly.parts {
                            let is_selected = part.name == selected;
                            if ui.selectable_label(is_selected, &part.name).clicked() {
                                if !is_selected {
                                    self.stress_point_mm = None;
                                    self.stress_layer_normal = None;
                                }
                                self.stress_part_choice = Some(part.name.clone());
                            }
                        }
                    });
                ui.end_row();

                ui.label(RichText::new("Force (N)").color(TEXT_SECONDARY));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    for (force, axis) in self.stress_force_n.iter_mut().zip(["Fx", "Fy", "Fz"]) {
                        ui.add(
                            egui::DragValue::new(force)
                                .range(-10_000.0..=10_000.0)
                                .speed(0.5)
                                .max_decimals(1)
                                .prefix(format!("{axis} ")),
                        );
                    }
                });
                ui.end_row();

                ui.label(RichText::new("Support").color(TEXT_SECONDARY));
                egui::ComboBox::from_id_salt("stress_support_select")
                    .selected_text(support_label(self.stress_support))
                    .show_ui(ui, |ui| {
                        for mode in SUPPORTS {
                            ui.selectable_value(
                                &mut self.stress_support,
                                mode,
                                support_label(mode),
                            );
                        }
                    });
                ui.end_row();

                if let Some([px, py, pz]) = self.stress_point_mm {
                    ui.label(RichText::new("Load point").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("({px:.1}, {py:.1}, {pz:.1}) mm"))
                                .small()
                                .monospace()
                                .color(TEXT_SECONDARY),
                        );
                        if ui
                            .small_button("Auto")
                            .on_hover_text("Clear explicit load point and use automatic placement")
                            .clicked()
                        {
                            self.stress_point_mm = None;
                        }
                    });
                    ui.end_row();
                }

                if let Some([lx, ly, lz]) = self.stress_layer_normal {
                    ui.label(RichText::new("Layer up").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("({lx:.2}, {ly:.2}, {lz:.2})"))
                                .small()
                                .monospace()
                                .color(TEXT_SECONDARY),
                        );
                        if ui
                            .small_button("Auto")
                            .on_hover_text("Clear explicit layer direction and use the part's print_up")
                            .clicked()
                        {
                            self.stress_layer_normal = None;
                        }
                    });
                    ui.end_row();
                }

                if let Some(min_sf) = self.stress_min_safety_factor {
                    ui.label(RichText::new("Min SF").color(TEXT_SECONDARY));
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("{min_sf:.2}"))
                                .small()
                                .monospace()
                                .color(TEXT_SECONDARY),
                        );
                        if ui
                            .small_button("Default")
                            .on_hover_text("Clear custom safety factor threshold (default 1.5)")
                            .clicked()
                        {
                            self.stress_min_safety_factor = None;
                        }
                    });
                    ui.end_row();
                }
            });
    }
}

fn draw_stress_report(ui: &mut egui::Ui, report: &StressReport) {
    let [x, y, z] = report.critical_point_mm;
    let color = |safety| match safety {
        Safety::Safe => GREEN,
        Safety::Marginal | Safety::Unreliable => AMBER,
        Safety::Failing => RED,
    };

    egui::Grid::new("stress_metrics_grid")
        .num_columns(2)
        .spacing([10.0, 4.0])
        .show(ui, |ui| {
            ui.label(RichText::new("Verdict").small().color(TEXT_SECONDARY));
            let overall = Safety::of_report(report);
            ui.label(
                RichText::new(overall.badge())
                    .strong()
                    .color(color(overall)),
            );
            ui.end_row();

            ui.label(RichText::new("Safety factor").small().color(TEXT_SECONDARY));
            ui.label(
                RichText::new(format_safety_factor(report.safety_factor))
                    .strong()
                    .color(color(Safety::of_factor(report.safety_factor, report))),
            );
            ui.end_row();

            ui.label(RichText::new("Layer SF").small().color(TEXT_SECONDARY));
            ui.label(
                RichText::new(format_safety_factor(report.layer_safety_factor))
                    .strong()
                    .color(color(Safety::of_factor(report.layer_safety_factor, report))),
            );
            ui.end_row();

            ui.label(RichText::new("Peak stress").small().color(TEXT_SECONDARY));
            ui.label(
                RichText::new(format!(
                    "{:.2} / {:.1} MPa",
                    report.max_stress_mpa, report.effective_yield_mpa
                ))
                .small(),
            );
            ui.end_row();

            ui.label(RichText::new("Layer peel").small().color(TEXT_SECONDARY));
            ui.label(
                RichText::new(format!(
                    "{:.2} / {:.1} MPa",
                    report.max_layer_peel_mpa, report.effective_layer_yield_mpa
                ))
                .small(),
            );
            ui.end_row();

            if report.max_layer_shear_mpa > 0.01 {
                ui.label(RichText::new("Layer shear").small().color(TEXT_SECONDARY));
                ui.label(
                    RichText::new(format!("{:.2} MPa", report.max_layer_shear_mpa)).small(),
                );
                ui.end_row();
            }

            if let Some(deflection) = report.max_deflection_mm {
                ui.label(RichText::new("Deflection").small().color(TEXT_SECONDARY));
                ui.label(RichText::new(format!("{deflection:.2} mm")).small());
                ui.end_row();
            }

            if let (Some(p_cr), Some(sf)) = (report.buckling_load_n, report.buckling_safety_factor) {
                ui.label(RichText::new("Buckling").small().color(TEXT_SECONDARY));
                ui.label(
                    RichText::new(format!("{p_cr:.1} N (SF {})", format_safety_factor(sf)))
                        .small()
                        .color(color(Safety::of_factor(sf, report))),
                );
                ui.end_row();
            }

            if !report.support_source.is_empty() {
                ui.label(RichText::new("Support").small().color(TEXT_SECONDARY));
                ui.label(RichText::new(&report.support_source).small().monospace());
                ui.end_row();
            }

            ui.label(RichText::new("Critical point").small().color(TEXT_SECONDARY));
            ui.label(
                RichText::new(format!("({x:.1}, {y:.1}, {z:.1}) mm"))
                    .small()
                    .monospace(),
            );
            ui.end_row();
        });

    ui.add_space(6.0);
    ui.label(RichText::new(&report.summary).small().color(TEXT_MUTED));
    if !report.warnings.is_empty() {
        ui.add_space(6.0);
        draw_messages(ui, "Warnings", &report.warnings, AMBER);
    }
}

fn resolution_hint(res: StressResolution) -> &'static str {
    match res {
        StressResolution::Fast => "Quick coarse check with fewer slices and coarser display mesh",
        StressResolution::Standard => "Balanced accuracy and speed (default)",
        StressResolution::Fine => "Dense cross-sections and fine smooth heatmap mesh",
    }
}

fn support_label(mode: SupportMode) -> &'static str {
    match mode {
        SupportMode::Auto => "Auto",
        SupportMode::BedContact => "Bed contact",
        SupportMode::MinX => "Min X",
        SupportMode::MaxX => "Max X",
        SupportMode::MinY => "Min Y",
        SupportMode::MaxY => "Max Y",
        SupportMode::MinZ => "Min Z",
        SupportMode::MaxZ => "Max Z",
    }
}
