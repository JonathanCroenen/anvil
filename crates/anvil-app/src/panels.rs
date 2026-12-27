//! Top studio bar, contextual collapsible inspector drawer, floating viewport docks, and modals.

use crate::app::{AnvilApp, BridgeStatus, WorkspaceMode};
use crate::theme::{
    ACCENT, ACCENT_HOVER, ACCENT_SURFACE, AMBER, BG_CARD, BG_INPUT, BG_PILL, BORDER_SUBTLE, GREEN,
    GREEN_SURFACE, IconKind, RED, RED_SURFACE, TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY,
    dock_toggle, icon_pill_button, mode_tab, primary_button, section_label, status_pill,
    studio_card,
};
use anvil_core::{
    ContactMode, ExportFormat, ExportLayout, InterferenceEvent, ParamOverrides, Part,
};
use eframe::egui::{self, Color32, CornerRadius, Margin, RichText, Sense, Stroke, Vec2};
use std::collections::BTreeMap;
use std::path::PathBuf;

mod build;
mod dock;
mod stress;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CadDrawerTab {
    Parameters,
    Parts,
    Script,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionAxis {
    X,
    Y,
    Z,
}

impl SectionAxis {
    pub fn label(self) -> &'static str {
        match self {
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
        }
    }

    pub fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }

    pub fn unit_vec(self) -> [f32; 3] {
        match self {
            Self::X => [1.0, 0.0, 0.0],
            Self::Y => [0.0, 1.0, 0.0],
            Self::Z => [0.0, 0.0, 1.0],
        }
    }
}

#[derive(Debug, Clone)]
pub enum FileDialogState {
    OpenFile {
        path: String,
    },
    SaveFile {
        path: String,
    },
    Export {
        format: ExportFormat,
        path: String,
        include_payloads: bool,
        layout: ExportLayout,
    },
    ExportGuide {
        path: String,
    },
}

impl AnvilApp {
    /// Clean 3-zone top studio header bar: File/Examples | 5 Mode Tabs | Bridge & Drawer toggle.
    pub(crate) fn draw_top_toolbar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;

            // --- Left: Brand, File menu, Undo/Redo, Examples ---
            ui.label(
                RichText::new("ANVIL")
                    .strong()
                    .size(14.5)
                    .color(ACCENT_HOVER),
            );

            ui.menu_button(RichText::new("File ▾").size(12.5).color(TEXT_PRIMARY), |ui| {
                ui.set_min_width(170.0);
                if ui.button("Open .js...").clicked() {
                    let default_path = self
                        .current_file
                        .as_ref()
                        .map(|p| p.display().to_string())
                        .unwrap_or_else(|| "examples/phone_stand.js".into());
                    self.show_dialog(FileDialogState::OpenFile { path: default_path });
                    ui.close();
                }
                if ui.button("Save .js...").clicked() {
                    let default_path = self
                        .current_file
                        .as_ref()
                        .map(|p| p.display().to_string())
                        .unwrap_or_else(|| format!("{}.js", safe_stem(&self.assembly.name)));
                    self.show_dialog(FileDialogState::SaveFile { path: default_path });
                    ui.close();
                }
                ui.separator();
                if ui.button("Export STL...").clicked() {
                    self.show_dialog(FileDialogState::Export {
                        format: ExportFormat::Stl,
                        path: format!("{}.stl", safe_stem(&self.assembly.name)),
                        include_payloads: false,
                        layout: if self.mode == WorkspaceMode::Print {
                            ExportLayout::Print
                        } else {
                            ExportLayout::Assembled
                        },
                    });
                    ui.close();
                }
                if ui.button("Export 3MF...").clicked() {
                    self.show_dialog(FileDialogState::Export {
                        format: ExportFormat::ThreeMf,
                        path: format!("{}.3mf", safe_stem(&self.assembly.name)),
                        include_payloads: false,
                        layout: if self.mode == WorkspaceMode::Print {
                            ExportLayout::Print
                        } else {
                            ExportLayout::Assembled
                        },
                    });
                    ui.close();
                }
                ui.separator();
                if ui
                    .add_enabled(self.history.can_undo(), egui::Button::new("Undo  (Ctrl+Z)"))
                    .clicked()
                {
                    self.undo();
                    ui.close();
                }
                if ui
                    .add_enabled(
                        self.history.can_redo(),
                        egui::Button::new("Redo  (Ctrl+Shift+Z)"),
                    )
                    .clicked()
                {
                    self.redo();
                    ui.close();
                }
            });

            let current_label = self
                .active_example_id
                .and_then(|id| self.built_in_examples().iter().find(|e| e.id == id))
                .map_or_else(|| self.assembly.name.as_str(), |e| e.label);
            egui::ComboBox::from_id_salt("example_switcher")
                .selected_text(RichText::new(current_label).size(12.5))
                .width(168.0)
                .show_ui(ui, |ui| {
                    for ex in self.built_in_examples() {
                        let selected = self.active_example_id == Some(ex.id);
                        if ui.selectable_label(selected, ex.label).clicked() {
                            self.load_example(ex);
                        }
                    }
                });

            // --- Center: Dedicated 5-mode segmented tab bar ---
            let avail_w = ui.available_width();
            let tabs_w = 376.0;
            let right_w = 248.0;
            let lead_space = ((avail_w - tabs_w - right_w) * 0.5).max(8.0);
            ui.add_space(lead_space);

            egui::Frame::NONE
                .fill(BG_INPUT)
                .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                .corner_radius(CornerRadius::same(9))
                .inner_margin(Margin::same(3))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        for mode in WorkspaceMode::ALL {
                            if mode_tab(ui, self.mode == mode, mode.label()).clicked() {
                                self.set_mode(mode);
                            }
                        }
                    });
                });

            // --- Right: Subtle MCP bridge dot + contextual Inspector drawer toggle ---
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;

                let drawer_label = if self.drawer_open {
                    format!("{} ▸", self.mode.drawer_title())
                } else {
                    format!("◂ {}", self.mode.drawer_title())
                };
                let fill = if self.drawer_open {
                    ACCENT_SURFACE
                } else {
                    BG_PILL
                };
                let stroke = Stroke::new(
                    1.0,
                    if self.drawer_open {
                        ACCENT
                    } else {
                        BORDER_SUBTLE
                    },
                );
                let fg = if self.drawer_open {
                    ACCENT_HOVER
                } else {
                    TEXT_PRIMARY
                };
                if ui
                    .add(
                        egui::Button::new(RichText::new(drawer_label).size(12.0).color(fg))
                            .fill(fill)
                            .stroke(stroke)
                            .corner_radius(CornerRadius::same(7))
                            .min_size(Vec2::new(0.0, 28.0)),
                    )
                    .on_hover_text("Toggle collapsible inspector drawer")
                    .clicked()
                {
                    self.drawer_open = !self.drawer_open;
                }

                // MCP Follow toggle (ON by default): smoothly tracks agent's camera, mode, section, & visibility
                let follow_fill = if self.follow_mcp {
                    ACCENT_SURFACE
                } else {
                    BG_PILL
                };
                let follow_stroke = Stroke::new(
                    1.0,
                    if self.follow_mcp {
                        ACCENT
                    } else {
                        BORDER_SUBTLE
                    },
                );
                let follow_fg = if self.follow_mcp {
                    ACCENT_HOVER
                } else {
                    TEXT_MUTED
                };
                if ui
                    .add(
                        egui::Button::new(RichText::new("Follow").size(12.0).color(follow_fg))
                            .fill(follow_fill)
                            .stroke(follow_stroke)
                            .corner_radius(CornerRadius::same(7))
                            .min_size(Vec2::new(0.0, 28.0)),
                    )
                    .on_hover_text(if self.follow_mcp {
                        "Following MCP agent camera, mode, section plane & visibility (click to pause)"
                    } else {
                        "MCP Follow paused — click to automatically track the agent's viewport"
                    })
                    .clicked()
                {
                    self.follow_mcp = !self.follow_mcp;
                }

                self.draw_bridge_dot(ui);
            });
        });
    }

    fn draw_bridge_dot(&self, ui: &mut egui::Ui) {
        let (dot_color, tooltip) = match &self.bridge_status {
            BridgeStatus::Listening(port) => (
                GREEN,
                format!("MCP bridge active on 127.0.0.1:{port}"),
            ),
            BridgeStatus::Disabled => (TEXT_MUTED, "MCP bridge disabled (--no-bridge)".into()),
            BridgeStatus::Unavailable(reason) => (
                AMBER,
                format!("MCP bridge unavailable: {reason}"),
            ),
        };

        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 5.0;
            let (rect, resp) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
            ui.painter().circle_filled(rect.center(), 4.2, dot_color);
            resp.on_hover_text(&tooltip);

            if let (Some(event), Some(when)) = (&self.last_mcp_event, self.last_mcp_update)
                && when.elapsed().as_secs() < 12
            {
                status_pill(ui, &format!("MCP: {event}"), ACCENT_HOVER, ACCENT_SURFACE)
                    .on_hover_text(tooltip);
            }
        });
    }

    /// Contextual collapsible inspector drawer tailored to the active workspace mode.
    pub(crate) fn draw_inspector_drawer(&mut self, ui: &mut egui::Ui) {
        match self.mode {
            WorkspaceMode::Cad => self.draw_cad_drawer(ui),
            WorkspaceMode::Print => self.draw_print_drawer(ui),
            WorkspaceMode::Physics => self.draw_physics_drawer(ui),
            WorkspaceMode::Stress => self.draw_stress_drawer(ui),
            WorkspaceMode::Assembly => self.draw_build_drawer(ui),
        }
    }

    // -----------------------------------------------------------------------------------------
    // CAD Mode Drawer (Parameters | Parts | Script)
    // -----------------------------------------------------------------------------------------

    fn draw_cad_drawer(&mut self, ui: &mut egui::Ui) {
        egui::Frame::NONE
            .fill(BG_INPUT)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(3))
            .show(ui, |ui| {
                ui.columns(3, |cols| {
                    let tabs = [
                        (CadDrawerTab::Parameters, "Parameters".to_owned()),
                        (
                            CadDrawerTab::Parts,
                            format!("Parts ({})", self.assembly.parts.len()),
                        ),
                        (CadDrawerTab::Script, "Script".to_owned()),
                    ];
                    for (col, (tab, title)) in cols.iter_mut().zip(tabs) {
                        let active = self.cad_drawer_tab == tab;
                        let fill = if active { BG_CARD } else { Color32::TRANSPARENT };
                        let fg = if active { TEXT_PRIMARY } else { TEXT_MUTED };
                        if col
                            .add_sized(
                                Vec2::new(col.available_width(), 24.0),
                                egui::Button::new(RichText::new(title).size(12.0).color(fg))
                                    .fill(fill)
                                    .stroke(Stroke::NONE)
                                    .corner_radius(CornerRadius::same(6)),
                            )
                            .clicked()
                        {
                            self.cad_drawer_tab = tab;
                        }
                    }
                });
            });
        ui.add_space(10.0);

        match self.cad_drawer_tab {
            CadDrawerTab::Parameters => self.draw_parameters_tab(ui),
            CadDrawerTab::Parts => self.draw_parts_tab(ui),
            CadDrawerTab::Script => self.draw_script_tab(ui),
        }
    }

    fn draw_parameters_tab(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            section_label(ui, &self.assembly.name);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(!self.params.is_empty(), egui::Button::new("Reset All"))
                    .clicked()
                {
                    self.edit_params(ParamOverrides::clear);
                }
            });
        });

        if let Some(err) = &self.eval_error {
            ui.add_space(4.0);
            draw_error_banner(ui, err);
        }

        if self.assembly.params.is_empty() {
            ui.add_space(10.0);
            ui.label(
                RichText::new("No parameters declared via param(...) in this script.")
                    .italics()
                    .color(TEXT_MUTED),
            );
            return;
        }

        let param_defs = self.assembly.params.clone();
        let mut edits: Vec<(&str, Option<f64>)> = Vec::new();
        let mut gesture: Option<&str> = None;
        let mut dragging = false;
        let typing = ui.ctx().text_edit_focused();

        ui.add_space(6.0);
        egui::ScrollArea::vertical()
            .id_salt("params_scroll")
            .show(ui, |ui| {
                for def in &param_defs {
                    let mut val = def.value;
                    let is_overridden = (val - def.default).abs() > 1e-9;

                    studio_card(ui, |ui| {
                        ui.horizontal(|ui| {
                            let label_text = if is_overridden {
                                RichText::new(&def.name).strong().color(ACCENT_HOVER)
                            } else {
                                RichText::new(&def.name).color(TEXT_PRIMARY)
                            };
                            let lbl = ui.label(label_text);
                            if let Some(desc) = &def.description {
                                lbl.on_hover_text(desc);
                            }
                            if let Some(unit) = &def.unit {
                                ui.label(RichText::new(unit).small().color(TEXT_MUTED));
                            }
                            if is_overridden {
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui.small_button("Reset").clicked() {
                                            edits.push((&def.name, None));
                                        }
                                    },
                                );
                            }
                        });

                        let response = if let (Some(min), Some(max)) = (def.min, def.max) {
                            let mut slider = egui::Slider::new(&mut val, min..=max)
                                .clamping(egui::SliderClamping::Edits);
                            if let Some(step) = def.step
                                && step > 0.0
                            {
                                slider = slider.step_by(step);
                            }
                            if let Some(unit) = &def.unit {
                                slider = slider.suffix(format!(" {unit}"));
                            }
                            ui.add(slider)
                        } else {
                            let mut drag = egui::DragValue::new(&mut val);
                            if let Some(step) = def.step
                                && step > 0.0
                            {
                                drag = drag.speed(step);
                            }
                            if let Some(unit) = &def.unit {
                                drag = drag.suffix(format!(" {unit}"));
                            }
                            ui.add(drag)
                        };

                        if let Some(desc) = &def.description {
                            response.clone().on_hover_text(desc);
                        }

                        dragging |= response.dragged();
                        if response.dragged()
                            || response.drag_stopped()
                            || (typing && response.changed())
                        {
                            gesture = Some(&def.name);
                        }
                        if response.changed() {
                            edits.push((&def.name, Some(val)));
                        }
                    });
                    ui.add_space(6.0);
                }

                // Compact Annotations list if any exist
                if !self.annotations.is_empty() {
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        section_label(ui, &format!("Annotations ({})", self.annotations.len()));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("Clear All").clicked() {
                                self.sync_annotations_to_bridge(Vec::clear);
                            }
                        });
                    });
                    ui.add_space(4.0);
                    let mut remove_id: Option<u64> = None;
                    for (idx, ann) in self.annotations.iter().enumerate() {
                        studio_card(ui, |ui| {
                            ui.horizontal(|ui| {
                                status_pill(ui, &format!("#{}", idx + 1), ACCENT_HOVER, ACCENT_SURFACE);
                                ui.label(RichText::new(&ann.text).size(12.0));
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui.small_button("x").clicked() {
                                            remove_id = Some(ann.id);
                                        }
                                    },
                                );
                            });
                        });
                        ui.add_space(4.0);
                    }
                    if let Some(id) = remove_id {
                        self.sync_annotations_to_bridge(|anns| anns.retain(|a| a.id != id));
                    }
                }
            });

        if !edits.is_empty() {
            self.edit_params_during(gesture, |params| {
                for &(name, value) in &edits {
                    match value {
                        Some(value) => params.insert(name.to_owned(), value),
                        None => params.remove(name),
                    };
                }
            });
        }
        if !(dragging || typing) {
            self.end_param_gesture();
        }
    }

    fn draw_script_tab(&mut self, ui: &mut egui::Ui) {
        let ctrl_enter = ui.input(|i| {
            (i.modifiers.ctrl || i.modifiers.command) && i.key_pressed(egui::Key::Enter)
        });

        ui.horizontal(|ui| {
            if primary_button(ui, "Evaluate").clicked() || ctrl_enter {
                self.evaluate_script_text();
            }
            ui.label(RichText::new("Ctrl+Enter").small().color(TEXT_MUTED));
        });

        if let Some(err) = &self.eval_error {
            ui.add_space(4.0);
            draw_error_banner(ui, err);
        }

        ui.add_space(6.0);
        egui::ScrollArea::both()
            .id_salt("script_editor_scroll")
            .show(ui, |ui| {
                ui.add(
                    egui::TextEdit::multiline(&mut self.script_editor)
                        .code_editor()
                        .desired_width(f32::INFINITY)
                        .desired_rows(32)
                        .lock_focus(true),
                );
            });
    }

    fn draw_parts_tab(&mut self, ui: &mut egui::Ui) {
        let assembly = self.assembly.clone();
        let printable: Vec<&Part> = assembly.parts.iter().filter(|p| !p.is_payload).collect();
        let payloads: Vec<&Part> = assembly.parts.iter().filter(|p| p.is_payload).collect();

        egui::ScrollArea::vertical()
            .id_salt("parts_scroll")
            .show(ui, |ui| {
                if !self.user_hidden_parts.is_empty() || !self.user_part_opacity.is_empty() {
                    studio_card(ui, |ui| {
                        ui.horizontal(|ui| {
                            let hidden_n = self.user_hidden_parts.len();
                            let faded_n = self.user_part_opacity.len();
                            let summary = match (hidden_n, faded_n) {
                                (h, 0) => format!("{h} hidden"),
                                (0, f) => format!("{f} translucent"),
                                (h, f) => format!("{h} hidden · {f} translucent"),
                            };
                            ui.label(RichText::new(summary).small().color(AMBER));
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.spacing_mut().item_spacing.x = 5.0;
                                    if !self.user_part_opacity.is_empty()
                                        && icon_pill_button(
                                            ui,
                                            IconKind::Reset,
                                            Some("Reset Opacity"),
                                            false,
                                            "Reset opacity of all parts to 100%",
                                        )
                                        .clicked()
                                    {
                                        self.reset_part_opacity();
                                    }
                                    if !self.user_hidden_parts.is_empty()
                                        && icon_pill_button(
                                            ui,
                                            IconKind::Eye,
                                            Some("Show All"),
                                            false,
                                            "Unhide all hidden parts",
                                        )
                                        .clicked()
                                    {
                                        self.show_all_parts();
                                    }
                                },
                            );
                        });
                    });
                    ui.add_space(6.0);
                }

                section_label(ui, &format!("Printable Parts ({})", printable.len()));
                ui.add_space(4.0);
                for part in printable {
                    self.draw_part_card(ui, part);
                    ui.add_space(5.0);
                }

                if !payloads.is_empty() {
                    ui.add_space(8.0);
                    section_label(ui, &format!("Payloads ({})", payloads.len()));
                    ui.add_space(4.0);
                    for part in payloads {
                        self.draw_part_card(ui, part);
                        ui.add_space(5.0);
                    }
                }

                if !assembly.joints.is_empty() {
                    ui.add_space(8.0);
                    section_label(ui, &format!("Joints ({})", assembly.joints.len()));
                    ui.add_space(4.0);
                    for joint in &assembly.joints {
                        studio_card(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&joint.name).strong());
                                status_pill(
                                    ui,
                                    &format!("{:?}", joint.kind),
                                    ACCENT_HOVER,
                                    ACCENT_SURFACE,
                                );
                            });
                            ui.label(
                                RichText::new(format!("{} -> {}", joint.parent, joint.child))
                                    .small()
                                    .color(TEXT_MUTED),
                            );
                            if let Some(vel) = joint.motor_velocity {
                                ui.label(
                                    RichText::new(format!("Motor: {vel:.2}"))
                                        .small()
                                        .color(GREEN),
                                );
                            }
                            if let Some(ratio) = joint.gear_ratio {
                                ui.label(
                                    RichText::new(format!("Ratio: {ratio:.3}"))
                                        .small()
                                        .color(AMBER),
                                );
                            }
                        });
                        ui.add_space(5.0);
                    }
                }
            });
    }

    fn draw_part_card(&mut self, ui: &mut egui::Ui, part: &Part) {
        let is_highlighted = self.render_options.highlight_part.as_deref() == Some(&part.name);
        let is_hidden = self.user_hidden_parts.contains(&part.name);
        let is_isolated = self.is_part_isolated(&part.name);
        let mut opacity_pct = (self.effective_part_opacity(&part.name) * 100.0).round() as u32;
        let border = if is_highlighted {
            Stroke::new(1.5, ACCENT)
        } else {
            Stroke::new(1.0, BORDER_SUBTLE)
        };

        let resp = egui::Frame::NONE
            .fill(BG_CARD)
            .stroke(border)
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(10))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    let swatch_color = Color32::from_rgb(
                        (part.color[0].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (part.color[1].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (part.color[2].clamp(0.0, 1.0) * 255.0).round() as u8,
                    );
                    let swatch_draw = if is_hidden {
                        swatch_color.gamma_multiply(0.35)
                    } else {
                        swatch_color
                    };
                    let (rect, _) = ui.allocate_exact_size(Vec2::splat(11.0), Sense::hover());
                    ui.painter()
                        .rect_filled(rect, CornerRadius::same(3), swatch_draw);

                    let name_text = if is_hidden {
                        RichText::new(&part.name).strong().color(TEXT_MUTED)
                    } else {
                        RichText::new(&part.name).strong()
                    };
                    let name_btn = ui.selectable_label(is_highlighted, name_text);
                    if name_btn.clicked() {
                        self.render_options.highlight_part = if is_highlighted {
                            None
                        } else {
                            Some(part.name.clone())
                        };
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (badge, fg, bg) = if part.stats.watertight {
                            ("WT", GREEN, GREEN_SURFACE)
                        } else {
                            ("OPEN", RED, RED_SURFACE)
                        };
                        status_pill(ui, badge, fg, bg);
                        if part.fixed {
                            ui.label(RichText::new("FIXED").small().color(TEXT_MUTED));
                        }
                    });
                });

                let s = part.stats.size_mm;
                ui.label(
                    RichText::new(format!(
                        "{:.1} g  ·  {:.1} × {:.1} × {:.1} mm  ·  {}",
                        part.stats.mass_g, s[0], s[1], s[2], part.material.name
                    ))
                    .small()
                    .color(TEXT_SECONDARY),
                );
                draw_collider_badge(ui, &part.stats.collider_kind);

                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 5.0;
                    if icon_pill_button(
                        ui,
                        if is_hidden {
                            IconKind::EyeOff
                        } else {
                            IconKind::Eye
                        },
                        None,
                        is_hidden,
                        if is_hidden {
                            "Show part in the 3D viewport"
                        } else {
                            "Hide part in the 3D viewport"
                        },
                    )
                    .clicked()
                    {
                        self.toggle_part_hidden(&part.name);
                    }
                    if self.assembly.parts.len() > 1
                        && icon_pill_button(
                            ui,
                            IconKind::Isolate,
                            None,
                            is_isolated,
                            if is_isolated {
                                "Show all parts"
                            } else {
                                "Isolate part (hide all others)"
                            },
                        )
                        .clicked()
                    {
                        self.isolate_part(&part.name);
                    }
                    if !is_hidden {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.spacing_mut().slider_width = 96.0;
                            if ui
                                .add(
                                    egui::Slider::new(&mut opacity_pct, 10..=100)
                                        .suffix("%")
                                        .clamping(egui::SliderClamping::Edits),
                                )
                                .on_hover_text("Part opacity in the 3D viewport")
                                .changed()
                            {
                                self.set_part_opacity(&part.name, opacity_pct as f32 / 100.0);
                            }
                        });
                    }
                });
            })
            .response;

        if resp.clicked() {
            self.render_options.highlight_part = if is_highlighted {
                None
            } else {
                Some(part.name.clone())
            };
        }
    }

    // -----------------------------------------------------------------------------------------
    // Print Mode Drawer (Settings & Per-Part Printability Report)
    // -----------------------------------------------------------------------------------------

    fn draw_print_drawer(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .id_salt("print_drawer_scroll")
            .show(ui, |ui| {
                section_label(ui, "Printer Settings");
                ui.add_space(4.0);
                let mut changed = false;
                studio_card(ui, |ui| {
                    egui::Grid::new("print_settings_grid")
                        .num_columns(2)
                        .spacing([10.0, 6.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("Nozzle").color(TEXT_SECONDARY));
                            changed |= ui
                                .add(
                                    egui::DragValue::new(&mut self.print_nozzle_mm)
                                        .range(0.1..=2.0)
                                        .speed(0.05)
                                        .suffix(" mm"),
                                )
                                .changed();
                            ui.end_row();

                            ui.label(RichText::new("Max overhang").color(TEXT_SECONDARY))
                                .on_hover_text(
                                    "Steepest unsupported angle measured from vertical (0° = vertical wall, 90° = horizontal ceiling)",
                                );
                            ui.horizontal(|ui| {
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut self.print_overhang_deg)
                                            .range(15.0..=85.0)
                                            .speed(1.0)
                                            .suffix("°"),
                                    )
                                    .changed();
                                ui.label(RichText::new("from vertical").small().color(TEXT_MUTED));
                            });
                            ui.end_row();

                            ui.label(RichText::new("Bed (mm)").color(TEXT_SECONDARY));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                for dim in &mut self.print_bed_mm {
                                    changed |= ui
                                        .add(egui::DragValue::new(dim).range(50.0..=1000.0).speed(5.0))
                                        .changed();
                                }
                            });
                            ui.end_row();
                        });
                });

                if changed {
                    self.refresh_print_plate();
                }

                ui.add_space(10.0);
                if let Some((report, _)) = self.print_report.clone() {
                    if self.print_report_outdated() {
                        draw_outdated_label(ui, "OUTDATED — refresh print analysis.");
                        ui.add_space(4.0);
                    }
                    section_label(ui, &format!("Parts on Bed ({})", report.parts.len()));
                    ui.add_space(4.0);

                    for part in &report.parts {
                        studio_card(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&part.name).strong());
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if part.watertight {
                                            status_pill(ui, "WT", GREEN, GREEN_SURFACE);
                                        } else {
                                            status_pill(ui, "OPEN", RED, RED_SURFACE);
                                        }
                                    },
                                );
                            });
                            let [x, y, z] = part.size_mm;
                            ui.label(
                                RichText::new(format!(
                                    "{x:.1} × {y:.1} × {z:.1} mm  ·  {:.1} g",
                                    part.mass_g
                                ))
                                .small()
                                .color(TEXT_SECONDARY),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Overhang {:.1}% ({:.1}% severe)  ·  Bed {:.0} mm²",
                                    part.overhang_percent,
                                    part.severe_overhang_percent,
                                    part.bed_contact_area_mm2
                                ))
                                .small()
                                .color(if part.severe_overhang_percent > 2.0 {
                                    AMBER
                                } else {
                                    TEXT_MUTED
                                }),
                            );
                            if let Some(wall) = part.min_wall_estimate_mm {
                                ui.label(
                                    RichText::new(format!("Min wall: {wall:.2} mm"))
                                        .small()
                                        .color(if wall < 2.0 * self.print_nozzle_mm {
                                            AMBER
                                        } else {
                                            GREEN
                                        }),
                                );
                            }
                            if !part.warnings.is_empty() {
                                ui.add_space(3.0);
                                for warn in &part.warnings {
                                    ui.label(RichText::new(format!("• {warn}")).small().color(AMBER));
                                }
                            }
                        });
                        ui.add_space(6.0);
                    }

                    if !report.warnings.is_empty() {
                        ui.add_space(4.0);
                        draw_messages(ui, "Bed Warnings", &report.warnings, AMBER);
                    }
                }
            });
    }

    // -----------------------------------------------------------------------------------------
    // Physics Mode Drawer (Live Setup, Solver, Telemetry & Verification Tests)
    // -----------------------------------------------------------------------------------------

    fn draw_physics_drawer(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        egui::ScrollArea::vertical()
            .id_salt("physics_drawer_scroll")
            .show(ui, |ui| {
                section_label(ui, "Simulation Setup");
                ui.add_space(4.0);
                studio_card(ui, |ui| {
                    ui.horizontal(|ui| {
                        if ui.button("Step 1/60s").clicked() {
                            self.step_live_sim();
                            ctx.request_repaint();
                        }
                        let t = self.live_sim.as_ref().map_or(0.0, |s| s.time_s());
                        ui.label(RichText::new(format!("t = {t:.2} s")).monospace().color(TEXT_MUTED));
                    });
                });

                ui.add_space(10.0);
                section_label(ui, "Solver");
                ui.add_space(4.0);
                studio_card(ui, |ui| {
                    let sim_test = self.current_sim_test();
                    egui::Grid::new("physics_solver_grid")
                        .num_columns(2)
                        .spacing([10.0, 7.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("Timestep").color(TEXT_SECONDARY));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                for (label, dt) in [
                                    ("1/240s", 1.0_f32 / 240.0),
                                    ("1/480s", 1.0_f32 / 480.0),
                                    ("1/960s", 1.0_f32 / 960.0),
                                ] {
                                    let active = (sim_test.dt_s - dt).abs() < 1e-5;
                                    if dock_toggle(ui, active, label)
                                        .on_hover_text("Physics solver integration step size")
                                        .clicked()
                                    {
                                        self.set_sim_dt(dt);
                                        ctx.request_repaint();
                                    }
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Gravity").color(TEXT_SECONDARY));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                for (label, enabled) in [("On", true), ("Off", false)] {
                                    if dock_toggle(ui, sim_test.gravity == enabled, label)
                                        .on_hover_text("Enable or disable -9.81 m/s² gravity")
                                        .clicked()
                                    {
                                        self.set_sim_gravity(enabled);
                                        ctx.request_repaint();
                                    }
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Ground Plane").color(TEXT_SECONDARY));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                for (label, enabled) in [("On", true), ("Off", false)] {
                                    if dock_toggle(ui, sim_test.ground_plane == enabled, label)
                                        .on_hover_text("Enable or disable the tabletop ground plane")
                                        .clicked()
                                    {
                                        self.set_sim_ground(enabled);
                                        ctx.request_repaint();
                                    }
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Contact").color(TEXT_SECONDARY));
                            let mut contact_mode = self.contact_mode();
                            egui::ComboBox::from_id_salt("contact_mode_select")
                                .selected_text(contact_mode_label(contact_mode))
                                .show_ui(ui, |ui| {
                                    for mode in [
                                        ContactMode::Hybrid,
                                        ContactMode::KinematicCoupled,
                                        ContactMode::FullContact,
                                    ] {
                                        ui.selectable_value(
                                            &mut contact_mode,
                                            mode,
                                            contact_mode_label(mode),
                                        );
                                    }
                                });
                            self.set_contact_mode(contact_mode);
                            ui.end_row();
                        });
                });

                if let Some(err) = &self.live_error {
                    ui.add_space(6.0);
                    draw_error_banner(ui, err);
                }

                if let Some(sim) = &self.live_sim {
                    ui.add_space(10.0);
                    section_label(ui, "Live Motion");
                    ui.add_space(4.0);
                    studio_card(ui, |ui| {
                        for part in &sim.motion_summaries() {
                            let color = if part.tipped { RED } else { TEXT_SECONDARY };
                            let tipped = if part.tipped { "  TIPPED" } else { "" };
                            ui.label(
                                RichText::new(format!(
                                    "{}: tilt {:.1}° · disp {:.1} mm · rot {:.0}°{tipped}",
                                    part.name,
                                    part.max_tilt_deg,
                                    part.max_displacement_mm,
                                    part.total_rotation_deg
                                ))
                                .small()
                                .color(color),
                            );
                        }
                    });
                }

                ui.add_space(10.0);
                section_label(ui, "Verification Tests");
                ui.add_space(4.0);
                self.draw_verification_tests(ui);
            });
    }

    /// Runs the `.test()` scenarios of the script, which check the design by themselves.
    fn draw_verification_tests(&mut self, ui: &mut egui::Ui) {
        studio_card(ui, |ui| {
            let test_names: Vec<String> =
                self.assembly.tests.iter().map(|t| t.name.clone()).collect();
            let Some(selected_name) = test_names.get(self.selected_test_idx) else {
                ui.label(
                    RichText::new("The script declares no `.test()`.")
                        .small()
                        .color(TEXT_MUTED),
                );
                return;
            };
            ui.horizontal(|ui| {
                ui.label(RichText::new("Test").color(TEXT_SECONDARY));
                egui::ComboBox::from_id_salt("physics_test_select")
                    .selected_text(selected_name)
                    .show_ui(ui, |ui| {
                        for (idx, name) in test_names.iter().enumerate() {
                            if ui
                                .selectable_label(self.selected_test_idx == idx, name)
                                .clicked()
                            {
                                self.select_test(idx);
                            }
                        }
                    });
            });
            ui.add_space(6.0);
            let running = self.sim_run.is_some();
            let label = if running {
                "Testing..."
            } else {
                "Run Verification Test"
            };
            if ui
                .add_enabled_ui(!running, |ui| primary_button(ui, label))
                .inner
                .on_hover_text("Run the full scripted physics test & tipping sweep")
                .clicked()
            {
                let ctx = ui.ctx().clone();
                self.start_background_sim_test(&ctx);
            }
        });

        if let Some(res) = self.sim_result.clone() {
            ui.add_space(6.0);
            studio_card(ui, |ui| {
                ui.horizontal(|ui| {
                    if res.passed {
                        status_pill(ui, "PASS", GREEN, GREEN_SURFACE);
                    } else {
                        status_pill(ui, "FAIL", RED, RED_SURFACE);
                    }
                    ui.label(RichText::new(&res.test_name).strong());
                });
                ui.add_space(4.0);
                ui.label(RichText::new(&res.summary).small().color(TEXT_SECONDARY));

                if !res.expectation_failures.is_empty() {
                    ui.add_space(4.0);
                    draw_messages(ui, "Expectation failures", &res.expectation_failures, RED);
                }
                if !res.warnings.is_empty() {
                    ui.add_space(4.0);
                    draw_messages(ui, "Warnings", &res.warnings, AMBER);
                }

                if !res.interference_events.is_empty() {
                    ui.add_space(4.0);
                    let mut closest: BTreeMap<_, &InterferenceEvent> = BTreeMap::new();
                    for event in &res.interference_events {
                        let pair = (&event.part_a, &event.part_b);
                        let worst = closest.entry(pair).or_insert(event);
                        if event.signed_distance_mm < worst.signed_distance_mm {
                            *worst = event;
                        }
                    }
                    let events: Vec<String> = closest
                        .iter()
                        .map(|((a, b), event)| {
                            let (gap, at) = (event.signed_distance_mm, event.time_s);
                            format!("{a} / {b}: {gap:.2} mm at {at:.2} s")
                        })
                        .collect();
                    draw_messages(ui, "Pairs too close", &events, AMBER);
                }

                if !res.tip_sweep.is_empty() {
                    ui.add_space(6.0);
                    egui::Grid::new("tip_sweep_grid")
                        .striped(true)
                        .spacing([10.0, 3.0])
                        .show(ui, |ui| {
                            for h in ["Force", "Result", "Tilt", "Disp"] {
                                ui.label(RichText::new(h).small().strong().color(TEXT_MUTED));
                            }
                            ui.end_row();
                            for entry in &res.tip_sweep {
                                ui.label(RichText::new(format!("{:.1} N", entry.force_n)).small());
                                let (lbl, col) = if entry.tipped {
                                    ("TIPPED", RED)
                                } else {
                                    ("Stable", GREEN)
                                };
                                ui.label(RichText::new(lbl).small().color(col));
                                ui.label(RichText::new(format!("{:.1}°", entry.max_tilt_deg)).small());
                                ui.label(
                                    RichText::new(format!("{:.1} mm", entry.max_displacement_mm))
                                        .small(),
                                );
                                ui.end_row();
                            }
                        });
                }
            });
        }
    }

    // -----------------------------------------------------------------------------------------
    // Modal File & Export Dialogs
    // -----------------------------------------------------------------------------------------

    pub(crate) fn draw_dialogs(&mut self, ctx: &egui::Context) {
        let Some(mut dialog) = self.dialog.take() else {
            return;
        };

        let mut keep_open = true;
        let mut action: Option<DialogAction> = None;

        let title = match &dialog {
            FileDialogState::OpenFile { .. } => "Open Script (.js)",
            FileDialogState::SaveFile { .. } => "Save Script (.js)",
            FileDialogState::Export { format, .. } => match format {
                ExportFormat::Stl => "Export Binary STL",
                ExportFormat::ThreeMf => "Export 3MF Assembly",
            },
            FileDialogState::ExportGuide { .. } => "Export Build Guide (.md)",
        };

        egui::Window::new(title)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.set_min_width(420.0);
                match &mut dialog {
                    FileDialogState::OpenFile { path } => {
                        ui.label(RichText::new("Script file path").small().color(TEXT_SECONDARY));
                        let resp = ui.add(
                            egui::TextEdit::singleline(path).desired_width(f32::INFINITY),
                        );
                        let enter =
                            resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                        ui.add_space(10.0);
                        ui.horizontal(|ui| {
                            if primary_button(ui, "Open").clicked() || enter {
                                action = Some(DialogAction::Open(PathBuf::from(path.trim())));
                            }
                            if ui.button("Cancel").clicked() {
                                keep_open = false;
                            }
                        });
                    }
                    FileDialogState::SaveFile { path } => {
                        ui.label(RichText::new("Destination path").small().color(TEXT_SECONDARY));
                        let resp = ui.add(
                            egui::TextEdit::singleline(path).desired_width(f32::INFINITY),
                        );
                        let enter =
                            resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                        ui.add_space(10.0);
                        ui.horizontal(|ui| {
                            if primary_button(ui, "Save").clicked() || enter {
                                action = Some(DialogAction::Save(PathBuf::from(path.trim())));
                            }
                            if ui.button("Cancel").clicked() {
                                keep_open = false;
                            }
                        });
                    }
                    FileDialogState::Export {
                        format,
                        path,
                        include_payloads,
                        layout,
                    } => {
                        ui.label(RichText::new("Output path").small().color(TEXT_SECONDARY));
                        let resp = ui.add(
                            egui::TextEdit::singleline(path).desired_width(f32::INFINITY),
                        );
                        let enter =
                            resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                        ui.add_space(6.0);
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("Layout:").color(TEXT_SECONDARY));
                            ui.selectable_value(layout, ExportLayout::Assembled, "Assembled");
                            ui.selectable_value(layout, ExportLayout::Print, "Print Plate");
                        });
                        ui.checkbox(include_payloads, "Include payload parts");
                        ui.add_space(10.0);
                        ui.horizontal(|ui| {
                            if primary_button(ui, "Export").clicked() || enter {
                                action = Some(DialogAction::Export {
                                    path: PathBuf::from(path.trim()),
                                    format: *format,
                                    include_payloads: *include_payloads,
                                    layout: *layout,
                                });
                            }
                            if ui.button("Cancel").clicked() {
                                keep_open = false;
                            }
                        });
                    }
                    FileDialogState::ExportGuide { path } => {
                        ui.label(RichText::new("Output Markdown path").small().color(TEXT_SECONDARY));
                        let resp = ui.add(
                            egui::TextEdit::singleline(path).desired_width(f32::INFINITY),
                        );
                        let enter =
                            resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                        ui.add_space(10.0);
                        ui.horizontal(|ui| {
                            if primary_button(ui, "Export").clicked() || enter {
                                action =
                                    Some(DialogAction::ExportGuide(PathBuf::from(path.trim())));
                            }
                            if ui.button("Cancel").clicked() {
                                keep_open = false;
                            }
                        });
                    }
                }
                if let Some(err) = &self.dialog_error {
                    ui.add_space(8.0);
                    draw_error_banner(ui, err);
                }
            });

        if let Some(act) = action {
            let outcome = self.execute_dialog_action(act);
            match outcome {
                Ok(msg) => {
                    self.set_status(msg, false);
                    self.dialog_error = None;
                    keep_open = false;
                }
                Err(err) => {
                    self.dialog_error = Some(err);
                    keep_open = true;
                }
            }
        }

        if keep_open {
            self.dialog = Some(dialog);
        } else {
            self.dialog_error = None;
        }
    }

    fn execute_dialog_action(&mut self, act: DialogAction) -> Result<String, String> {
        match act {
            DialogAction::Open(path) => self.open_script_file(&path),
            DialogAction::Save(path) => self.save_script_file(&path),
            DialogAction::Export {
                path,
                format,
                include_payloads,
                layout,
            } => self.export_to_path(&path, format, include_payloads, layout),
            DialogAction::ExportGuide(path) => self.export_build_guide(&path),
        }
    }

    #[cfg(test)]
    pub(crate) fn submit_dialog(&mut self, dialog: FileDialogState) {
        let act = match &dialog {
            FileDialogState::OpenFile { path } => DialogAction::Open(PathBuf::from(path.trim())),
            FileDialogState::SaveFile { path } => DialogAction::Save(PathBuf::from(path.trim())),
            FileDialogState::Export {
                format,
                path,
                include_payloads,
                layout,
            } => DialogAction::Export {
                path: PathBuf::from(path.trim()),
                format: *format,
                include_payloads: *include_payloads,
                layout: *layout,
            },
            FileDialogState::ExportGuide { path } => {
                DialogAction::ExportGuide(PathBuf::from(path.trim()))
            }
        };
        match self.execute_dialog_action(act) {
            Ok(msg) => {
                self.set_status(msg, false);
                self.dialog = None;
                self.dialog_error = None;
            }
            Err(err) => {
                self.dialog = Some(dialog);
                self.dialog_error = Some(err);
            }
        }
    }
}

enum DialogAction {
    Open(PathBuf),
    Save(PathBuf),
    Export {
        path: PathBuf,
        format: ExportFormat,
        include_payloads: bool,
        layout: ExportLayout,
    },
    ExportGuide(PathBuf),
}

pub(super) fn safe_stem(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if cleaned.is_empty() {
        "anvil_model".into()
    } else {
        cleaned
    }
}

fn contact_mode_label(mode: ContactMode) -> &'static str {
    match mode {
        ContactMode::Hybrid => "Hybrid",
        ContactMode::KinematicCoupled => "Kinematic",
        ContactMode::FullContact => "Full Contact",
    }
}

fn draw_collider_badge(ui: &mut egui::Ui, kind: &str) {
    let color = if kind == "compound_convex" {
        GREEN
    } else {
        TEXT_MUTED
    };
    let label = if kind.is_empty() { "unknown" } else { kind };
    ui.label(RichText::new(format!("Collider: {label}")).small().color(color));
}

pub(super) fn draw_error_banner(ui: &mut egui::Ui, err: &str) {
    egui::Frame::NONE
        .fill(RED_SURFACE)
        .stroke(Stroke::new(1.0, RED))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::same(8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(err).small().color(RED));
        });
}

pub(super) fn draw_outdated_label(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).small().strong().color(AMBER));
}

pub(super) fn draw_messages(ui: &mut egui::Ui, title: &str, items: &[String], color: Color32) {
    ui.label(
        RichText::new(format!("{title} ({}):", items.len()))
            .small()
            .strong()
            .color(color),
    );
    for message in items {
        ui.label(RichText::new(format!("• {message}")).small().color(color));
    }
}
