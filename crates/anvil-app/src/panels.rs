//! Toolbar, left/right side panels, and modal file/export dialogs for [`AnvilApp`].

use crate::app::{AnvilApp, BridgeStatus, PoseSource};
use crate::overlay::ViewportTool;
use anvil_core::{
    ContactMode, DEFAULT_PRINT_SPACING_MM, ExportFormat, ExportLayout, ParamOverrides, Part,
};
use anvil_render::ViewPreset;
use eframe::egui::{self, Color32, RichText, Sense, Vec2};
use glam::Vec3;
use std::path::PathBuf;

mod build;
mod stress;

const GREEN: Color32 = Color32::from_rgb(74, 222, 128);
const AMBER: Color32 = Color32::from_rgb(251, 191, 36);
const RED: Color32 = Color32::from_rgb(248, 113, 113);
const MUTED: Color32 = Color32::from_rgb(148, 163, 184);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeftTab {
    Parameters,
    Script,
    Parts,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RightTab {
    Physics,
    Printability,
    Stress,
    BuildIt,
    Tools,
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
    pub(crate) fn draw_top_toolbar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;

            // Brand + panel toggles
            ui.label(
                RichText::new("ANVIL")
                    .strong()
                    .size(15.0)
                    .color(Color32::from_rgb(96, 165, 250)),
            );
            ui.separator();

            ui.toggle_value(&mut self.left_panel_open, "Left")
                .on_hover_text("Toggle Parameters / Script / Parts panel");
            ui.toggle_value(&mut self.right_panel_open, "Right")
                .on_hover_text("Toggle Physics / Printability / Stress / Build It / Tools panel");
            ui.separator();

            if ui
                .add_enabled(self.history.can_undo(), egui::Button::new("Undo"))
                .on_hover_text("Undo the last change of the design (Ctrl+Z)")
                .clicked()
            {
                self.undo();
            }
            if ui
                .add_enabled(self.history.can_redo(), egui::Button::new("Redo"))
                .on_hover_text("Redo the change that was undone last (Ctrl+Shift+Z or Ctrl+Y)")
                .clicked()
            {
                self.redo();
            }
            ui.separator();

            // Built-in examples switcher
            let current_label = self
                .active_example_id
                .and_then(|id| self.built_in_examples().iter().find(|e| e.id == id))
                .map_or("Custom", |e| e.label);
            egui::ComboBox::from_id_salt("example_switcher")
                .selected_text(format!("Example: {current_label}"))
                .width(155.0)
                .show_ui(ui, |ui| {
                    for ex in self.built_in_examples() {
                        let selected = self.active_example_id == Some(ex.id);
                        if ui.selectable_label(selected, ex.label).clicked() {
                            self.load_example(ex);
                        }
                    }
                });

            // Open / Save / Export buttons
            if ui.button("Open .js").clicked() {
                let default_path = self
                    .current_file
                    .as_ref()
                    .map(|p| p.display().to_string())
                    .unwrap_or_else(|| "examples/phone_stand.js".into());
                self.show_dialog(FileDialogState::OpenFile { path: default_path });
            }
            if ui.button("Save .js").clicked() {
                let default_path = self
                    .current_file
                    .as_ref()
                    .map(|p| p.display().to_string())
                    .unwrap_or_else(|| format!("{}.js", safe_stem(&self.assembly.name)));
                self.show_dialog(FileDialogState::SaveFile { path: default_path });
            }
            if ui.button("Export STL").clicked() {
                self.show_dialog(FileDialogState::Export {
                    format: ExportFormat::Stl,
                    path: format!("{}.stl", safe_stem(&self.assembly.name)),
                    include_payloads: false,
                    layout: ExportLayout::Assembled,
                });
            }
            if ui.button("Export 3MF").clicked() {
                self.show_dialog(FileDialogState::Export {
                    format: ExportFormat::ThreeMf,
                    path: format!("{}.3mf", safe_stem(&self.assembly.name)),
                    include_payloads: false,
                    layout: ExportLayout::Assembled,
                });
            }

            ui.separator();

            // Camera presets
            for (preset, label) in [
                (ViewPreset::Iso, "Iso"),
                (ViewPreset::Front, "Front"),
                (ViewPreset::Right, "Right"),
                (ViewPreset::Top, "Top"),
                (ViewPreset::Bottom, "Bottom"),
            ] {
                if ui
                    .selectable_label(self.active_view_label == label, label)
                    .clicked()
                {
                    self.set_camera_preset(preset, label);
                }
            }
            if ui.button("Fit").on_hover_text("Fit assembly to view").clicked() {
                self.fit_camera();
            }
            ui.toggle_value(&mut self.camera.orthographic, "Ortho")
                .on_hover_text("Orthographic (parallel) projection instead of perspective");

            ui.separator();

            // Display controls
            ui.toggle_value(&mut self.render_options.show_grid, "Grid");
            ui.toggle_value(&mut self.render_options.show_payloads, "Payloads");
            if ui
                .toggle_value(&mut self.render_options.overhang_heatmap, "Heatmap")
                .on_hover_text("Highlight overhanging faces (view from below)")
                .changed()
            {
                self.render_options.overhang_angle_deg = self.print_overhang_deg;
            }

            // A slider does not wrap on its own, and belongs on the same row as its label.
            let explode_width = 60.0 + ui.spacing().slider_width;
            if ui.available_size_before_wrap().x < explode_width {
                ui.end_row();
            }
            ui.label("Explode");
            ui.add(
                egui::Slider::new(&mut self.render_options.explode_factor, 0.0..=1.0)
                    .show_value(false)
                    .max_decimals(2),
            );

            // Section plane controls
            if ui
                .toggle_value(&mut self.section_enabled, "Section")
                .changed()
            {
                if self.section_enabled {
                    self.section_offset =
                        Self::default_section_offset(&self.assembly, self.section_axis);
                }
                self.sync_section_plane();
            }
            if self.section_enabled {
                for axis in [SectionAxis::X, SectionAxis::Y, SectionAxis::Z] {
                    if ui
                        .selectable_label(self.section_axis == axis, axis.label())
                        .clicked()
                    {
                        self.section_axis = axis;
                        self.section_offset = Self::default_section_offset(&self.assembly, axis);
                        self.sync_section_plane();
                    }
                }
                let range = self.section_offset_range();
                if ui
                    .add(
                        egui::Slider::new(&mut self.section_offset, range)
                            .suffix(" mm")
                            .max_decimals(1),
                    )
                    .changed()
                {
                    self.sync_section_plane();
                }
            }

            ui.separator();

            // Bridge status indicator
            self.draw_bridge_badge(ui);
        });
    }

    fn draw_bridge_badge(&self, ui: &mut egui::Ui) {
        let (dot_color, text, tooltip) = match &self.bridge_status {
            BridgeStatus::Listening(port) => (
                Color32::from_rgb(34, 197, 94),
                format!("Bridge :{port}"),
                format!("MCP HTTP bridge listening on http://127.0.0.1:{port}"),
            ),
            BridgeStatus::Disabled => (
                Color32::from_rgb(100, 116, 139),
                "Bridge off".into(),
                "Started with --no-bridge".into(),
            ),
            BridgeStatus::Unavailable(reason) => (
                Color32::from_rgb(245, 158, 11),
                "Bridge unavailable".into(),
                format!("Bridge could not bind: {reason}"),
            ),
        };

        ui.horizontal(|ui| {
            let (rect, _) = ui.allocate_exact_size(Vec2::splat(9.0), Sense::hover());
            ui.painter().circle_filled(rect.center(), 4.0, dot_color);
            ui.label(RichText::new(text).small().color(Color32::from_rgb(203, 213, 225)))
                .on_hover_text(tooltip);

            if let (Some(event), Some(when)) = (&self.last_mcp_event, self.last_mcp_update) {
                let secs = when.elapsed().as_secs();
                let freshness = if secs < 60 {
                    format!("{secs}s ago")
                } else {
                    format!("{}m ago", secs / 60)
                };
                let badge_color = if secs < 8 {
                    Color32::from_rgb(96, 165, 250)
                } else {
                    Color32::from_rgb(148, 163, 184)
                };
                ui.label(
                    RichText::new(format!("MCP: {event} ({freshness})"))
                        .small()
                        .color(badge_color),
                );
            }
        });
    }

    pub(crate) fn draw_left_panel(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.left_tab, LeftTab::Parameters, "Parameters");
            ui.selectable_value(&mut self.left_tab, LeftTab::Script, "Script");
            ui.selectable_value(
                &mut self.left_tab,
                LeftTab::Parts,
                format!("Parts ({})", self.assembly.parts.len()),
            );
        });
        ui.separator();

        match self.left_tab {
            LeftTab::Parameters => self.draw_parameters_tab(ui),
            LeftTab::Script => self.draw_script_tab(ui),
            LeftTab::Parts => self.draw_parts_tab(ui),
        }
    }

    fn draw_parameters_tab(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(RichText::new(&self.assembly.name).strong());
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
            draw_error_banner(ui, err);
        }

        if self.assembly.params.is_empty() {
            ui.add_space(8.0);
            ui.label(
                RichText::new("No parameters declared via param(...) in this script.")
                    .italics()
                    .color(Color32::from_rgb(148, 163, 184)),
            );
            return;
        }

        let param_defs = self.assembly.params.clone();
        let mut edits: Vec<(&str, Option<f64>)> = Vec::new();
        // The parameter whose value is being dragged or typed.
        let mut gesture: Option<&str> = None;
        let mut dragging = false;
        let typing = ui.ctx().text_edit_focused();

        egui::ScrollArea::vertical()
            .id_salt("params_scroll")
            .show(ui, |ui| {
                for def in &param_defs {
                    let mut val = def.value;
                    let is_overridden = (val - def.default).abs() > 1e-9;

                    ui.horizontal(|ui| {
                        let label_text = if is_overridden {
                            RichText::new(&def.name)
                                .strong()
                                .color(Color32::from_rgb(96, 165, 250))
                        } else {
                            RichText::new(&def.name)
                        };
                        let lbl = ui.label(label_text);
                        if let Some(desc) = &def.description {
                            lbl.on_hover_text(desc);
                        }
                        if let Some(unit) = &def.unit {
                            ui.label(
                                RichText::new(format!("({unit})"))
                                    .small()
                                    .color(Color32::from_rgb(148, 163, 184)),
                            );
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
                        // A value off the step grid stays as it is until the user edits it.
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
                    ui.add_space(4.0);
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
            if ui.button("Evaluate (Ctrl+Enter)").clicked() || ctrl_enter {
                self.evaluate_script_text();
            }
            if let Some(path) = &self.current_file {
                ui.label(
                    RichText::new(path.file_name().unwrap_or_default().to_string_lossy())
                        .small()
                        .color(Color32::from_rgb(148, 163, 184)),
                );
            }
        });

        if let Some(err) = &self.eval_error {
            draw_error_banner(ui, err);
        }

        ui.add_space(4.0);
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
                ui.label(
                    RichText::new(format!("Printable Parts ({})", printable.len()))
                        .strong()
                        .color(Color32::from_rgb(203, 213, 225)),
                );
                if printable.is_empty() {
                    ui.label(
                        RichText::new("None")
                            .italics()
                            .color(Color32::from_rgb(148, 163, 184)),
                    );
                }
                for part in printable {
                    self.draw_part_card(ui, part);
                }

                if !payloads.is_empty() {
                    ui.add_space(8.0);
                    ui.label(
                        RichText::new(format!("Payloads ({})", payloads.len()))
                            .strong()
                            .color(Color32::from_rgb(203, 213, 225)),
                    );
                    for part in payloads {
                        self.draw_part_card(ui, part);
                    }
                }

                if !assembly.joints.is_empty() {
                    ui.add_space(10.0);
                    ui.separator();
                    ui.label(
                        RichText::new(format!("Joints ({})", assembly.joints.len()))
                            .strong()
                            .color(Color32::from_rgb(203, 213, 225)),
                    );
                    for joint in &assembly.joints {
                        egui::Frame::group(ui.style()).show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&joint.name).strong());
                                ui.label(
                                    RichText::new(format!("{:?}", joint.kind))
                                        .small()
                                        .color(Color32::from_rgb(96, 165, 250)),
                                );
                            });
                            ui.label(
                                RichText::new(format!("{} -> {}", joint.parent, joint.child))
                                    .small()
                                    .color(Color32::from_rgb(148, 163, 184)),
                            );
                            if let Some(vel) = joint.motor_velocity {
                                ui.label(
                                    RichText::new(format!("Motor: {vel:.2}"))
                                        .small()
                                        .color(Color32::from_rgb(134, 239, 172)),
                                );
                            }
                            if let Some(ratio) = joint.gear_ratio {
                                ui.label(
                                    RichText::new(format!("Gear ratio: {ratio:.3}"))
                                        .small()
                                        .color(Color32::from_rgb(251, 191, 36)),
                                );
                            }
                        });
                    }
                }
            });
    }

    fn draw_part_card(&mut self, ui: &mut egui::Ui, part: &Part) {
        let is_highlighted = self.render_options.highlight_part.as_deref() == Some(&part.name);
        let border = if is_highlighted {
            egui::Stroke::new(1.5, Color32::from_rgb(96, 165, 250))
        } else {
            ui.visuals().widgets.noninteractive.bg_stroke
        };

        let frame = egui::Frame::group(ui.style()).stroke(border);
        let resp = frame
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    let swatch_color = Color32::from_rgb(
                        (part.color[0].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (part.color[1].clamp(0.0, 1.0) * 255.0).round() as u8,
                        (part.color[2].clamp(0.0, 1.0) * 255.0).round() as u8,
                    );
                    let (rect, _) = ui.allocate_exact_size(Vec2::splat(12.0), Sense::hover());
                    ui.painter().rect_filled(rect, 2.0, swatch_color);

                    let name_btn = ui.selectable_label(is_highlighted, RichText::new(&part.name).strong());
                    if name_btn.clicked() {
                        self.render_options.highlight_part = if is_highlighted {
                            None
                        } else {
                            Some(part.name.clone())
                        };
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (badge, color) = if part.stats.watertight {
                            ("WT", Color32::from_rgb(74, 222, 128))
                        } else {
                            ("OPEN", Color32::from_rgb(248, 113, 113))
                        };
                        ui.label(RichText::new(badge).small().strong().color(color))
                            .on_hover_text(if part.stats.watertight {
                                "Watertight manifold mesh"
                            } else {
                                "Mesh is not watertight"
                            });
                        if part.fixed {
                            ui.label(
                                RichText::new("FIXED")
                                    .small()
                                    .color(Color32::from_rgb(148, 163, 184)),
                            );
                        }
                    });
                });

                draw_collider_badge(ui, &part.stats.collider_kind);

                let s = part.stats.size_mm;
                ui.label(
                    RichText::new(format!(
                        "{:.1} g  |  {:.1} x {:.1} x {:.1} mm  |  {}",
                        part.stats.mass_g, s[0], s[1], s[2], part.material.name
                    ))
                    .small()
                    .color(Color32::from_rgb(148, 163, 184)),
                );

                if let Some(gear) = &part.stats.gear {
                    ui.label(
                        RichText::new(format!(
                            "Gear: Z={}, m={:.2} mm, pitch R={:.1} mm",
                            gear.teeth, gear.module_mm, gear.pitch_radius_mm
                        ))
                        .small()
                        .color(Color32::from_rgb(251, 191, 36)),
                    );
                }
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

    pub(crate) fn draw_right_panel(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.right_tab, RightTab::Physics, "Physics");
            ui.selectable_value(&mut self.right_tab, RightTab::Printability, "Printability");
            ui.selectable_value(&mut self.right_tab, RightTab::Stress, "Stress");
            ui.selectable_value(&mut self.right_tab, RightTab::BuildIt, "Build It");
            ui.selectable_value(&mut self.right_tab, RightTab::Tools, "Tools");
        });
        ui.separator();

        match self.right_tab {
            RightTab::Physics => self.draw_physics_tab(ui),
            RightTab::Printability => self.draw_printability_tab(ui),
            RightTab::Stress => self.draw_stress_tab(ui),
            RightTab::BuildIt => self.draw_build_tab(ui),
            RightTab::Tools => self.draw_tools_tab(ui),
        }
    }

    fn draw_physics_tab(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        egui::ScrollArea::vertical()
            .id_salt("physics_scroll")
            .show(ui, |ui| {
                // Test selector
                let test_names: Vec<String> = if self.assembly.tests.is_empty() {
                    vec!["default".into()]
                } else {
                    self.assembly.tests.iter().map(|t| t.name.clone()).collect()
                };
                let selected_name = test_names
                    .get(self.selected_test_idx)
                    .cloned()
                    .unwrap_or_else(|| "default".into());

                ui.horizontal(|ui| {
                    ui.label("Test:");
                    egui::ComboBox::from_id_salt("physics_test_select")
                        .selected_text(&selected_name)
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

                // ContactMode selector
                let mut contact_mode = self.contact_mode();
                ui.horizontal(|ui| {
                    ui.label("Contact:");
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
                });
                self.set_contact_mode(contact_mode);

                ui.add_space(6.0);
                ui.separator();

                // Live simulation section
                ui.label(RichText::new("Live Simulation").strong());
                ui.horizontal(|ui| {
                    let play_label = if self.live_playing { "Pause" } else { "Play" };
                    if ui.button(play_label).clicked() {
                        if self.live_playing {
                            self.live_playing = false;
                        } else {
                            self.play_live_sim();
                            ctx.request_repaint();
                        }
                    }
                    if ui.button("Step").clicked() {
                        self.step_live_sim();
                    }
                    if ui.button("Reset").clicked() {
                        self.reset_live_sim();
                    }
                    let t = self.live_sim.as_ref().map_or(0.0, |s| s.time_s());
                    ui.label(
                        RichText::new(format!("t = {t:.2} s"))
                            .monospace()
                            .color(Color32::from_rgb(148, 163, 184)),
                    );
                });

                if let Some(err) = &self.live_error {
                    draw_error_banner(ui, err);
                }

                if let Some(sim) = &self.live_sim {
                    let summaries = sim.motion_summaries();
                    for part in &summaries {
                        let color = if part.tipped {
                            Color32::from_rgb(248, 113, 113)
                        } else {
                            Color32::from_rgb(203, 213, 225)
                        };
                        let tipped = if part.tipped { " TIPPED" } else { "" };
                        ui.label(
                            RichText::new(format!(
                                "{}: tilt {:.1} deg, disp {:.1} mm, rot {:.0} deg{tipped}",
                                part.name,
                                part.max_tilt_deg,
                                part.max_displacement_mm,
                                part.total_rotation_deg
                            ))
                            .small()
                            .color(color),
                        );
                    }
                }

                ui.add_space(8.0);
                ui.separator();

                // Full Test & Tip Sweep
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Full Test & Tip Sweep").strong());
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let running = self.sim_run.is_some();
                        let btn_text = if running {
                            "Running..."
                        } else {
                            "Run Test"
                        };
                        if ui
                            .add_enabled(!running, egui::Button::new(btn_text))
                            .clicked()
                        {
                            self.start_background_sim_test(&ctx);
                        }
                    });
                });

                if let Some(res) = self.sim_result.clone() {
                    ui.add_space(4.0);
                    let (badge, color) = if res.passed {
                        ("PASS", Color32::from_rgb(74, 222, 128))
                    } else {
                        ("FAIL", Color32::from_rgb(248, 113, 113))
                    };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(badge).strong().color(color));
                        ui.label(
                            RichText::new(format!(
                                "{} ({:.2}s, {})",
                                res.test_name,
                                res.duration_s,
                                contact_mode_label(res.contact_mode)
                            ))
                            .small(),
                        );
                    });
                    ui.label(RichText::new(&res.summary).small());
                    draw_messages(
                        ui,
                        "Expectation Failures",
                        &res.expectation_failures,
                        Color32::from_rgb(248, 113, 113),
                    );
                    draw_messages(
                        ui,
                        "Warnings",
                        &res.warnings,
                        Color32::from_rgb(251, 191, 36),
                    );

                    if let Some(min_c) = res.min_observed_clearance_mm {
                        ui.label(
                            RichText::new(format!("Min clearance: {min_c:.3} mm"))
                                .small()
                                .color(Color32::from_rgb(148, 163, 184)),
                        );
                    }

                    // Keyframe scrubber
                    if !res.keyframes.is_empty() {
                        ui.add_space(6.0);
                        ui.label(RichText::new("Keyframe Playback").strong());
                        let last_idx = res.keyframes.len() - 1;
                        let mut idx = self.keyframe_idx.min(last_idx);
                        let kf_time = res.keyframes[idx].time_s;

                        ui.horizontal(|ui| {
                            let label = if self.playback_playing {
                                "Pause"
                            } else {
                                "Play"
                            };
                            if ui.button(label).clicked() {
                                self.playback_playing = !self.playback_playing;
                                if self.playback_playing {
                                    self.live_playing = false;
                                    self.pose_source = PoseSource::Keyframe;
                                    ctx.request_repaint();
                                }
                            }
                            if ui.button("Design Pose").clicked() {
                                self.playback_playing = false;
                                self.live_playing = false;
                                self.pose_source = PoseSource::Design;
                                self.render_options.pose_overrides = None;
                            }
                            ui.label(
                                RichText::new(format!("t = {kf_time:.2} s ({}/{})", idx + 1, res.keyframes.len()))
                                    .small()
                                    .monospace(),
                            );
                        });
                        if ui
                            .add(egui::Slider::new(&mut idx, 0..=last_idx).show_value(false))
                            .changed()
                        {
                            self.playback_playing = false;
                            self.select_keyframe(idx);
                        }
                    }

                    // Tip sweep table
                    if !res.tip_sweep.is_empty() {
                        ui.add_space(6.0);
                        ui.label(RichText::new("Tip Sweep").strong());
                        egui::Grid::new("tip_sweep_grid")
                            .striped(true)
                            .spacing([12.0, 3.0])
                            .show(ui, |ui| {
                                ui.label(RichText::new("Force").small().strong());
                                ui.label(RichText::new("State").small().strong());
                                ui.label(RichText::new("Max Tilt").small().strong());
                                ui.end_row();
                                for entry in &res.tip_sweep {
                                    ui.label(format!("{:.1} N", entry.force_n));
                                    let (st, col) = if entry.tipped {
                                        ("Tipped", Color32::from_rgb(248, 113, 113))
                                    } else {
                                        ("Stable", Color32::from_rgb(74, 222, 128))
                                    };
                                    ui.label(RichText::new(st).color(col));
                                    ui.label(format!("{:.1} deg", entry.max_tilt_deg));
                                    ui.end_row();
                                }
                            });
                    }

                    // Interference events
                    if !res.interference_events.is_empty() {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new(format!(
                                "Interference Events ({})",
                                res.interference_events.len()
                            ))
                            .strong()
                            .color(Color32::from_rgb(251, 191, 36)),
                        );
                        for ev in res.interference_events.iter().take(12) {
                            ui.label(
                                RichText::new(format!(
                                    "t={:.2}s: {} <-> {} ({:.3} mm)",
                                    ev.time_s, ev.part_a, ev.part_b, ev.signed_distance_mm
                                ))
                                .small()
                                .color(Color32::from_rgb(253, 186, 116)),
                            );
                        }
                    }
                }
            });
    }

    fn draw_printability_tab(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .id_salt("printability_scroll")
            .show(ui, |ui| {
                egui::Grid::new("print_settings_grid")
                    .num_columns(2)
                    .spacing([8.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Nozzle (mm):");
                        ui.add(
                            egui::DragValue::new(&mut self.print_nozzle_mm)
                                .range(0.1..=2.0)
                                .speed(0.05)
                                .suffix(" mm"),
                        );
                        ui.end_row();

                        ui.label("Overhang limit:");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.print_overhang_deg)
                                    .range(15.0..=80.0)
                                    .speed(1.0)
                                    .suffix(" deg"),
                            )
                            .changed()
                        {
                            self.render_options.overhang_angle_deg = self.print_overhang_deg;
                        }
                        ui.end_row();

                        ui.label("Min clearance:");
                        ui.add(
                            egui::DragValue::new(&mut self.print_clearance_mm)
                                .range(0.0..=2.0)
                                .speed(0.05)
                                .suffix(" mm"),
                        );
                        ui.end_row();

                        ui.label("Bed X/Y/Z (mm):");
                        ui.horizontal(|ui| {
                            for dim in &mut self.print_bed_mm {
                                ui.add(
                                    egui::DragValue::new(dim)
                                        .range(50.0..=1000.0)
                                        .speed(5.0),
                                );
                            }
                        });
                        ui.end_row();
                    });

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("Analyze").clicked() {
                        self.run_printability_analysis();
                    }
                    if ui
                        .checkbox(
                            &mut self.render_options.overhang_heatmap,
                            "Show Overhang Heatmap",
                        )
                        .changed()
                    {
                        self.render_options.overhang_angle_deg = self.print_overhang_deg;
                    }
                });

                let outdated = self.print_report_outdated();
                if let Some((report, _)) = &self.print_report {
                    ui.add_space(6.0);
                    ui.separator();
                    if outdated {
                        draw_outdated_label(
                            ui,
                            "OUTDATED: the design or settings changed. Analyze again.",
                        );
                    }

                    let (bed_text, bed_color) = if report.fits_bed {
                        ("FITS BED", Color32::from_rgb(74, 222, 128))
                    } else {
                        ("EXCEEDS BED", Color32::from_rgb(248, 113, 113))
                    };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(bed_text).strong().color(bed_color));
                        ui.label(
                            RichText::new(format!("Total filament: {:.1} g", report.total_filament_g))
                                .small(),
                        );
                    });

                    ui.add_space(4.0);
                    for part in &report.parts {
                        egui::Frame::group(ui.style()).show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&part.name).strong());
                                if part.floating_parts {
                                    ui.label(
                                        RichText::new("FLOATING")
                                            .small()
                                            .strong()
                                            .color(Color32::from_rgb(248, 113, 113)),
                                    );
                                }
                            });
                            let wall = part
                                .min_wall_estimate_mm
                                .map_or_else(|| "n/a".into(), |w| format!("{w:.2} mm"));
                            ui.label(
                                RichText::new(format!(
                                    "Overhang: {:.1}% (severe {:.1}%)",
                                    part.overhang_percent, part.severe_overhang_percent
                                ))
                                .small(),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Min wall: {wall}  |  Bed contact: {:.0} mm^2",
                                    part.bed_contact_area_mm2
                                ))
                                .small()
                                .color(Color32::from_rgb(148, 163, 184)),
                            );
                            for w in &part.warnings {
                                ui.label(
                                    RichText::new(format!("! {w}"))
                                        .small()
                                        .color(Color32::from_rgb(251, 191, 36)),
                                );
                            }
                        });
                    }

                    if !report.clearances.is_empty() {
                        ui.add_space(6.0);
                        ui.label(RichText::new("Clearances").strong());
                        egui::Grid::new("clearances_grid")
                            .striped(true)
                            .spacing([8.0, 3.0])
                            .show(ui, |ui| {
                                ui.label(RichText::new("Pair").small().strong());
                                ui.label(RichText::new("Gap").small().strong());
                                ui.label(RichText::new("Status").small().strong());
                                ui.end_row();
                                for c in &report.clearances {
                                    ui.label(format!("{} / {}", c.part_a, c.part_b));
                                    ui.label(format!("{:.2} mm", c.signed_distance_mm));
                                    let col = if c.status == "ok" {
                                        Color32::from_rgb(74, 222, 128)
                                    } else {
                                        Color32::from_rgb(248, 113, 113)
                                    };
                                    ui.label(RichText::new(&c.status).color(col));
                                    ui.end_row();
                                }
                            });
                    }

                    if !report.warnings.is_empty() {
                        ui.add_space(6.0);
                        ui.label(RichText::new("Assembly Warnings").strong());
                        for w in &report.warnings {
                            ui.label(
                                RichText::new(format!("! {w}"))
                                    .small()
                                    .color(Color32::from_rgb(251, 191, 36)),
                            );
                        }
                    }
                }
            });
    }

    fn draw_tools_tab(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Viewport Tool").strong());
        ui.horizontal_wrapped(|ui| {
            for tool in [
                ViewportTool::Inspect,
                ViewportTool::Measure,
                ViewportTool::Annotate,
                ViewportTool::Poke,
                ViewportTool::Grab,
            ] {
                ui.selectable_value(&mut self.active_tool, tool, tool.label());
            }
        });
        ui.label(
            RichText::new(self.active_tool.hint())
                .small()
                .color(Color32::from_rgb(148, 163, 184)),
        );
        ui.separator();

        egui::ScrollArea::vertical()
            .id_salt("tools_scroll")
            .show(ui, |ui| match self.active_tool {
                ViewportTool::Inspect => self.draw_inspect_tool_ui(ui),
                ViewportTool::Measure => self.draw_measure_tool_ui(ui),
                ViewportTool::Annotate => self.draw_annotate_tool_ui(ui),
                ViewportTool::Poke => self.draw_poke_tool_ui(ui),
                ViewportTool::Grab => self.draw_grab_tool_ui(ui),
            });
    }

    fn draw_inspect_tool_ui(&mut self, ui: &mut egui::Ui) {
        if let Some(hit) = &self.inspect_hit {
            ui.label(RichText::new(format!("Part: {}", hit.part_name)).strong());
            ui.label(format!(
                "Point: ({:.2}, {:.2}, {:.2}) mm",
                hit.point_mm[0], hit.point_mm[1], hit.point_mm[2]
            ));
            ui.label(format!(
                "Normal: ({:.3}, {:.3}, {:.3})",
                hit.normal[0], hit.normal[1], hit.normal[2]
            ));
            if ui.button("Clear Highlight").clicked() {
                self.inspect_hit = None;
                self.render_options.highlight_part = None;
            }
        } else {
            ui.label(
                RichText::new("Click any surface in the 3D viewport to inspect it.")
                    .italics()
                    .color(Color32::from_rgb(148, 163, 184)),
            );
        }
    }

    fn draw_measure_tool_ui(&mut self, ui: &mut egui::Ui) {
        if let Some(a) = &self.measure_a {
            ui.label(format!(
                "Point A ({}): ({:.2}, {:.2}, {:.2}) mm",
                a.part_name, a.point_mm[0], a.point_mm[1], a.point_mm[2]
            ));
        } else {
            ui.label("Point A: click first surface point");
        }

        if let Some(b) = &self.measure_b {
            ui.label(format!(
                "Point B ({}): ({:.2}, {:.2}, {:.2}) mm",
                b.part_name, b.point_mm[0], b.point_mm[1], b.point_mm[2]
            ));
        } else if self.measure_a.is_some() {
            ui.label("Point B: click second surface point");
        }

        if let (Some(a), Some(b)) = (&self.measure_a, &self.measure_b) {
            let va = Vec3::from(a.point_mm);
            let vb = Vec3::from(b.point_mm);
            let delta = vb - va;
            let dist = delta.length();
            ui.add_space(4.0);
            ui.label(
                RichText::new(format!("Distance: {dist:.3} mm"))
                    .strong()
                    .color(Color32::from_rgb(251, 191, 36)),
            );
            ui.label(
                RichText::new(format!(
                    "dX: {:.2} mm  |  dY: {:.2} mm  |  dZ: {:.2} mm",
                    delta.x, delta.y, delta.z
                ))
                .small()
                .monospace(),
            );
        }

        if self.measure_a.is_some() || self.measure_b.is_some() {
            ui.add_space(4.0);
            if ui.button("Clear").clicked() {
                self.measure_a = None;
                self.measure_b = None;
            }
        }
    }

    fn draw_annotate_tool_ui(&mut self, ui: &mut egui::Ui) {
        if let Some(hit) = &self.pending_annotation {
            ui.label(
                RichText::new(format!(
                    "Pending pin on `{}` at ({:.1}, {:.1}, {:.1}) mm",
                    hit.part_name, hit.point_mm[0], hit.point_mm[1], hit.point_mm[2]
                ))
                .small()
                .color(Color32::from_rgb(52, 211, 153)),
            );
            let resp = ui.add(
                egui::TextEdit::singleline(&mut self.annotation_draft)
                    .hint_text("Type a note for MCP / reviewers...")
                    .desired_width(f32::INFINITY),
            );
            let submitted = resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            ui.horizontal(|ui| {
                let can_add = !self.annotation_draft.trim().is_empty();
                if ui.add_enabled(can_add, egui::Button::new("Add Pin")).clicked()
                    || (submitted && can_add)
                {
                    self.add_annotation_from_draft();
                }
                if ui.button("Cancel").clicked() {
                    self.pending_annotation = None;
                    self.annotation_draft.clear();
                }
            });
            ui.separator();
        } else {
            ui.label(
                RichText::new("Click a 3D surface to pick a pin location.")
                    .italics()
                    .color(Color32::from_rgb(148, 163, 184)),
            );
        }

        let mut clear_all = false;
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("Pins ({})", self.annotations.len())).strong());
            if !self.annotations.is_empty() {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("Clear All").clicked() {
                        clear_all = true;
                    }
                });
            }
        });

        let mut delete_id: Option<u64> = None;
        for (idx, ann) in self.annotations.iter().enumerate() {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("#{}", idx + 1))
                            .strong()
                            .color(Color32::from_rgb(96, 165, 250)),
                    );
                    if let Some(part) = &ann.part {
                        ui.label(RichText::new(part).small().strong());
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("Delete").clicked() {
                            delete_id = Some(ann.id);
                        }
                    });
                });
                ui.label(&ann.text);
                ui.label(
                    RichText::new(format!(
                        "({:.1}, {:.1}, {:.1}) mm",
                        ann.point_mm[0], ann.point_mm[1], ann.point_mm[2]
                    ))
                    .small()
                    .color(Color32::from_rgb(148, 163, 184)),
                );
            });
        }
        if clear_all {
            self.sync_annotations_to_bridge(Vec::clear);
        } else if let Some(id) = delete_id {
            self.sync_annotations_to_bridge(|annotations| annotations.retain(|a| a.id != id));
        }
    }

    fn draw_poke_tool_ui(&mut self, ui: &mut egui::Ui) {
        ui.label("Poke Force:");
        ui.add(
            egui::Slider::new(&mut self.poke_force_n, 0.2..=25.0)
                .suffix(" N")
                .max_decimals(1),
        );
        ui.label(
            RichText::new("Clicking any dynamic part starts live physics and pushes inward.")
                .small()
                .color(Color32::from_rgb(148, 163, 184)),
        );
        if let Some(msg) = &self.last_poke_feedback {
            ui.add_space(4.0);
            ui.label(RichText::new(msg).small().color(Color32::from_rgb(134, 239, 172)));
        }
        self.draw_reset_physics_button(ui);
    }

    fn draw_grab_tool_ui(&mut self, ui: &mut egui::Ui) {
        ui.label(
            RichText::new(
                "Dragging a dynamic part starts live physics and pulls the part along by a \
                 spring. Dragging anything else turns the view.",
            )
            .small()
            .color(MUTED),
        );
        if let Some(grab) = &self.active_grab {
            ui.add_space(4.0);
            ui.label(RichText::new(format!("Holding `{}`", grab.part)).small().color(GREEN));
        }
        self.draw_reset_physics_button(ui);
    }

    fn draw_reset_physics_button(&mut self, ui: &mut egui::Ui) {
        if self.live_sim.is_some() {
            ui.add_space(4.0);
            if ui.button("Reset Physics").clicked() {
                self.reset_live_sim();
            }
        }
    }

    pub(crate) fn draw_dialogs(&mut self, ctx: &egui::Context) {
        let Some(mut dialog) = self.dialog.take() else {
            return;
        };
        let mut keep_open = true;
        let mut action: Option<DialogAction> = None;
        let error = self.dialog_error.as_deref();

        match &mut dialog {
            FileDialogState::OpenFile { path } => {
                egui::Window::new("Open Script (.js)")
                    .collapsible(false)
                    .resizable(false)
                    .open(&mut keep_open)
                    .show(ctx, |ui| {
                        ui.label("Path to `.js` script:");
                        ui.add(egui::TextEdit::singleline(path).desired_width(360.0));
                        draw_dialog_error(ui, error);
                        ui.horizontal(|ui| {
                            if ui.button("Open").clicked() {
                                action = Some(DialogAction::Submit);
                            }
                            if ui.button("Cancel").clicked() {
                                action = Some(DialogAction::Close);
                            }
                        });
                    });
            }
            FileDialogState::SaveFile { path } => {
                egui::Window::new("Save Script (.js)")
                    .collapsible(false)
                    .resizable(false)
                    .open(&mut keep_open)
                    .show(ctx, |ui| {
                        ui.label("Destination `.js` path:");
                        ui.add(egui::TextEdit::singleline(path).desired_width(360.0));
                        draw_dialog_error(ui, error);
                        ui.horizontal(|ui| {
                            if ui.button("Save").clicked() {
                                action = Some(DialogAction::Submit);
                            }
                            if ui.button("Cancel").clicked() {
                                action = Some(DialogAction::Close);
                            }
                        });
                    });
            }
            FileDialogState::Export {
                format,
                path,
                include_payloads,
                layout,
            } => {
                let title = match format {
                    ExportFormat::Stl => "Export Binary STL",
                    ExportFormat::ThreeMf => "Export 3MF Archive",
                };
                egui::Window::new(title)
                    .collapsible(false)
                    .resizable(false)
                    .open(&mut keep_open)
                    .show(ctx, |ui| {
                        ui.label("Output path:");
                        ui.add(egui::TextEdit::singleline(path).desired_width(360.0));
                        ui.checkbox(include_payloads, "Include non-printable payloads");
                        ui.horizontal(|ui| {
                            ui.label("Layout:");
                            ui.selectable_value(layout, ExportLayout::Assembled, "Assembled")
                                .on_hover_text("Parts where the design has them");
                            ui.selectable_value(layout, ExportLayout::Print, "Print Plate")
                                .on_hover_text(format!(
                                    "Parts side by side on the bed, {DEFAULT_PRINT_SPACING_MM} mm apart"
                                ));
                        });
                        draw_dialog_error(ui, error);
                        ui.horizontal(|ui| {
                            if ui.button("Export").clicked() {
                                action = Some(DialogAction::Submit);
                            }
                            if ui.button("Cancel").clicked() {
                                action = Some(DialogAction::Close);
                            }
                        });
                    });
            }
            FileDialogState::ExportGuide { path } => {
                egui::Window::new("Export Build Guide (Markdown)")
                    .collapsible(false)
                    .resizable(false)
                    .open(&mut keep_open)
                    .show(ctx, |ui| {
                        ui.label("Output `.md` path:");
                        ui.add(egui::TextEdit::singleline(path).desired_width(360.0));
                        draw_dialog_error(ui, error);
                        ui.horizontal(|ui| {
                            if ui.button("Export").clicked() {
                                action = Some(DialogAction::Submit);
                            }
                            if ui.button("Cancel").clicked() {
                                action = Some(DialogAction::Close);
                            }
                        });
                    });
            }
        }

        match action {
            Some(DialogAction::Submit) => self.submit_dialog(dialog),
            None if keep_open => self.dialog = Some(dialog),
            Some(DialogAction::Close) | None => {}
        }
    }

    /// Performs the action of a dialog. On failure the dialog stays open with what was entered.
    pub(crate) fn submit_dialog(&mut self, dialog: FileDialogState) {
        let result = match &dialog {
            FileDialogState::OpenFile { path } => self.open_script_file(&user_path(path)),
            FileDialogState::SaveFile { path } => self.save_script_file(&user_path(path)),
            FileDialogState::Export {
                format,
                path,
                include_payloads,
                layout,
            } => self.export_to_path(&user_path(path), *format, *include_payloads, *layout),
            FileDialogState::ExportGuide { path } => self.export_build_guide(&user_path(path)),
        };
        match result {
            Ok(message) => self.set_status(message, false),
            Err(message) => {
                self.dialog = Some(dialog);
                self.dialog_error = Some(message);
            }
        }
    }
}

enum DialogAction {
    Submit,
    Close,
}

/// The path that a user typed, with `~` for their home directory.
fn user_path(typed: &str) -> PathBuf {
    expand_home(typed.trim(), std::env::home_dir())
}

fn expand_home(path: &str, home: Option<PathBuf>) -> PathBuf {
    match (path.strip_prefix('~'), home) {
        (Some(""), Some(home)) => home,
        (Some(rest), Some(home)) if rest.starts_with('/') => {
            home.join(rest.trim_start_matches('/'))
        }
        _ => PathBuf::from(path),
    }
}

fn draw_dialog_error(ui: &mut egui::Ui, error: Option<&str>) {
    if let Some(error) = error {
        draw_error_banner(ui, error);
    }
}

/// Warns that a report was made from another design or other settings than the current ones.
fn draw_outdated_label(ui: &mut egui::Ui, message: &str) {
    ui.label(RichText::new(message).small().strong().color(AMBER));
}

/// Lists messages under a title, or nothing if there are none.
fn draw_messages(ui: &mut egui::Ui, title: &str, messages: &[String], color: Color32) {
    if messages.is_empty() {
        return;
    }
    ui.add_space(4.0);
    ui.label(
        RichText::new(format!("{title} ({})", messages.len()))
            .strong()
            .color(color),
    );
    for message in messages {
        ui.label(RichText::new(format!("! {message}")).small().color(color));
    }
}

/// Shows which shape stands in for a part in the physics simulation.
fn draw_collider_badge(ui: &mut egui::Ui, kind: &str) {
    if kind.is_empty() {
        return;
    }
    let meaning = match kind {
        "compound_convex" => {
            "Convex pieces made by the script, such as the hub and teeth of a gear"
        }
        "auto_vhacd" | "trimesh" => {
            "The mesh itself if the part is fixed, or else convex pieces that approximate it"
        }
        "convex_hull" => "Convex hull of the part, which fills its holes and gaps",
        _ => "Simple shape in place of the mesh",
    };
    let color = if kind == "compound_convex" {
        Color32::from_rgb(74, 222, 128)
    } else {
        Color32::from_rgb(203, 213, 225)
    };
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Collider")
                .small()
                .color(Color32::from_rgb(148, 163, 184)),
        );
        ui.label(
            RichText::new(kind)
                .small()
                .monospace()
                .color(color)
                .background_color(Color32::from_rgb(31, 39, 53)),
        )
        .on_hover_text(meaning);
    });
}

fn contact_mode_label(mode: ContactMode) -> &'static str {
    match mode {
        ContactMode::Hybrid => "Hybrid",
        ContactMode::KinematicCoupled => "KinematicCoupled",
        ContactMode::FullContact => "FullContact",
    }
}

fn safe_stem(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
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

fn draw_error_banner(ui: &mut egui::Ui, message: &str) {
    egui::Frame::group(ui.style())
        .fill(Color32::from_rgba_unmultiplied(127, 29, 29, 140))
        .stroke(egui::Stroke::new(1.0, Color32::from_rgb(248, 113, 113)))
        .show(ui, |ui| {
            ui.label(
                RichText::new(message)
                    .small()
                    .color(Color32::from_rgb(254, 202, 202)),
            );
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_paths_expand_the_home_directory() {
        let home = || Some(PathBuf::from("/home/me"));
        let expand = |path: &str| expand_home(path, home());
        assert_eq!(expand("~/cad/a.js"), PathBuf::from("/home/me/cad/a.js"));
        assert_eq!(expand("~//a.js"), PathBuf::from("/home/me/a.js"));
        assert_eq!(expand("~"), PathBuf::from("/home/me"));
        assert_eq!(expand("/tmp/~/a.js"), PathBuf::from("/tmp/~/a.js"));
        assert_eq!(expand("a~.js"), PathBuf::from("a~.js"));
        assert_eq!(expand("~other/a.js"), PathBuf::from("~other/a.js"));
        assert_eq!(expand_home("~/a.js", None), PathBuf::from("~/a.js"));
    }
}
