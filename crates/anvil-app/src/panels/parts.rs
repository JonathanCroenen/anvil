//! Collapsible left sidebar that lists every part in all workspace modes.

use crate::app::{AnvilApp, WorkspaceMode};
use crate::theme::{
    ACCENT, ACCENT_HOVER, ACCENT_SURFACE, AMBER, AMBER_SURFACE, BG_CARD, BG_PILL, BORDER_STRONG,
    BORDER_SUBTLE, GREEN, GREEN_SURFACE, IconKind, RED, RED_SURFACE, TEXT_MUTED, TEXT_PRIMARY,
    TEXT_SECONDARY, colored_icon_button, compact_pill, icon_pill_button, section_label,
    status_pill, studio_card,
};
use anvil_core::{JointDef, Part};
use eframe::egui::{
    self, Align, Color32, CornerRadius, Layout, Margin, RichText, Sense, Stroke, StrokeKind, Vec2,
};
use std::sync::Arc;

/// Opacity presets of a part card, in percent.
const OPACITY_PRESETS: [u32; 3] = [100, 50, 20];

impl AnvilApp {
    /// Parts held by the user's anchors on screen. Only live physics has anchors.
    fn shown_anchor_count(&self) -> usize {
        if self.mode == WorkspaceMode::Physics {
            self.anchored_part_count()
        } else {
            0
        }
    }

    /// Top-bar button for the sidebar. It turns amber and counts the parts that are hidden or
    /// anchored, so that they can be found while the sidebar is closed. A `narrow` top bar only has
    /// room for their sum.
    pub(super) fn draw_parts_toggle(&mut self, ui: &mut egui::Ui, narrow: bool) {
        let hidden = self.user_hidden_parts.len();
        let anchored = self.shown_anchor_count();
        let status = [(hidden, "hidden"), (anchored, "anchored")]
            .into_iter()
            .filter(|&(count, _)| count > 0)
            .map(|(count, what)| format!("{count} {what}"))
            .collect::<Vec<_>>()
            .join(" · ");

        let open = self.parts_sidebar_open;
        let (fill, border, fg) = match (status.is_empty(), open) {
            (false, _) => (AMBER_SURFACE, AMBER.gamma_multiply(0.55), AMBER),
            (true, true) => (ACCENT_SURFACE, ACCENT, ACCENT_HOVER),
            (true, false) => (BG_PILL, BORDER_SUBTLE, TEXT_PRIMARY),
        };
        let label = if status.is_empty() {
            "Parts".to_owned()
        } else if narrow {
            format!("Parts · {}", hidden + anchored)
        } else {
            format!("Parts · {status}")
        };
        let hint = if open {
            "Close the parts sidebar"
        } else {
            "List all parts to show, hide, fade or anchor them"
        };
        let clicked = colored_icon_button(
            ui,
            IconKind::SidebarLeft,
            &label,
            fill,
            border,
            fg,
            CornerRadius::same(7),
            28.0,
        )
        .on_hover_text(format!("{status}\n{hint}").trim_start())
        .clicked();
        if clicked {
            self.parts_sidebar_open = !open;
        }
    }

    /// Draws the contents of the sidebar and returns whether the user closed it.
    pub(crate) fn draw_parts_sidebar(&mut self, ui: &mut egui::Ui) -> bool {
        let assembly = Arc::clone(self.display_assembly());
        let mut close = false;
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(format!("Parts ({})", assembly.parts.len()))
                    .size(14.0)
                    .strong(),
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                close = ui
                    .add(egui::Button::new(RichText::new("×").size(15.0)).frame(false))
                    .on_hover_text("Close the parts sidebar")
                    .clicked();
            });
        });
        self.draw_parts_quick_actions(ui);
        ui.add_space(8.0);

        let (payloads, printed): (Vec<&Part>, Vec<&Part>) =
            assembly.parts.iter().partition(|part| part.is_payload);
        egui::ScrollArea::vertical()
            .id_salt("parts_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                section_label(ui, &format!("Printed Parts ({})", printed.len()));
                ui.add_space(4.0);
                for part in printed {
                    self.draw_part_card(ui, part);
                    ui.add_space(5.0);
                }

                if !payloads.is_empty() {
                    ui.add_space(8.0);
                    section_label(ui, &format!("Payloads ({})", payloads.len()));
                    if !self.render_options.show_payloads {
                        ui.label(
                            RichText::new("Not drawn in this view")
                                .small()
                                .color(TEXT_MUTED),
                        )
                        .on_hover_text(
                            "Right-click empty space in the viewport to show the payloads",
                        );
                    }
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
                        draw_joint_card(ui, joint);
                        ui.add_space(5.0);
                    }
                }
            });
        close
    }

    /// Buttons that undo what the user changed about all parts at once.
    fn draw_parts_quick_actions(&mut self, ui: &mut egui::Ui) {
        let any_hidden = !self.user_hidden_parts.is_empty();
        let any_faded = self.has_opacity_overrides();
        let any_anchored = self.shown_anchor_count() > 0;
        if !(any_hidden || any_faded || any_anchored) {
            return;
        }
        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::splat(5.0);
            let mut action = |icon, label, hint| {
                icon_pill_button(ui, icon, Some(label), false, hint).clicked()
            };
            if any_hidden && action(IconKind::Eye, "Show All", "Show all hidden parts") {
                self.show_all_parts();
            }
            if any_faded
                && action(
                    IconKind::Reset,
                    "Reset Opacity",
                    "Undo your opacity changes to all parts",
                )
            {
                self.reset_part_opacity();
            }
            if any_anchored
                && action(
                    IconKind::Pin,
                    "Release Anchors",
                    "Let all anchored parts move again",
                )
            {
                self.unpin_all_live_parts();
            }
        });
    }

    fn draw_part_card(&mut self, ui: &mut egui::Ui, part: &Part) {
        let pinned = self.render_options.highlight_part.as_deref() == Some(&part.name);
        let hidden = self.user_hidden_parts.contains(&part.name);

        let mut prepared = egui::Frame::NONE
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(9))
            .begin(ui);

        let control_interacted = {
            let ui = &mut prepared.content_ui;
            ui.set_width(ui.available_width());
            self.draw_part_title(ui, part, pinned, hidden);
            let size = part.stats.size_mm;
            ui.label(
                RichText::new(format!(
                    "{:.1} g  ·  {:.1} × {:.1} × {:.1} mm  ·  {}",
                    part.stats.mass_g, size[0], size[1], size[2], part.material.name
                ))
                .small()
                .color(if hidden { TEXT_MUTED } else { TEXT_SECONDARY }),
            );
            draw_collider_badge(ui, &part.stats.collider_kind);
            ui.add_space(2.0);
            self.draw_part_controls(ui, part, hidden)
        };

        let card_rect = prepared.allocate_space(ui).rect;
        let overlay_blocking =
            egui::Popup::is_any_open(ui.ctx()) || self.dialog.is_some() || self.context_menu.is_some();
        let card_hovered = !overlay_blocking && ui.rect_contains_pointer(card_rect);

        if card_hovered {
            self.sidebar_hover_part = Some(part.name.clone());
            if !control_interacted {
                ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
                if ui.input(|i| i.pointer.primary_clicked()) {
                    self.render_options.highlight_part = (!pinned).then(|| part.name.clone());
                }
            }
        }

        let is_pinned_now = self.render_options.highlight_part.as_deref() == Some(&part.name);
        prepared.frame.fill = if card_hovered { BG_PILL } else { BG_CARD };
        prepared.frame.stroke = if is_pinned_now {
            Stroke::new(1.5, ACCENT)
        } else if card_hovered {
            Stroke::new(1.2, ACCENT_HOVER.gamma_multiply(0.85))
        } else {
            Stroke::new(1.0, BORDER_SUBTLE)
        };
        prepared.paint(ui);
    }

    /// Color swatch, name and badges. Clicking anywhere on the card toggles the part highlight.
    fn draw_part_title(
        &mut self,
        ui: &mut egui::Ui,
        part: &Part,
        highlighted: bool,
        hidden: bool,
    ) {
        ui.horizontal(|ui| {
            let [r, g, b] =
                [0, 1, 2].map(|i| (part.color[i].clamp(0.0, 1.0) * 255.0).round() as u8);
            let mut swatch = Color32::from_rgb(r, g, b);
            let mut name = RichText::new(&part.name).strong();
            if hidden {
                swatch = swatch.gamma_multiply(0.35);
                name = name.color(TEXT_MUTED).strikethrough();
            } else if highlighted {
                name = name.color(ACCENT_HOVER);
            } else {
                name = name.color(TEXT_PRIMARY);
            }
            let (rect, _) = ui.allocate_exact_size(Vec2::splat(11.0), Sense::hover());
            ui.painter().rect(
                rect,
                CornerRadius::same(3),
                swatch,
                Stroke::new(1.0, BORDER_STRONG),
                StrokeKind::Inside,
            );

            // The badges take their room first, and the name is cut off in what is left.
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                if part.stats.watertight {
                    status_pill(ui, "WT", GREEN, GREEN_SURFACE)
                        .on_hover_text("Watertight: the mesh is closed and prints cleanly");
                } else {
                    status_pill(ui, "OPEN", RED, RED_SURFACE)
                        .on_hover_text("The mesh is not watertight");
                }
                let fixed = if self.mode == WorkspaceMode::Physics {
                    self.is_fixed_by_script(&part.name)
                } else {
                    part.fixed
                };
                if fixed {
                    ui.label(RichText::new("FIXED").small().color(TEXT_MUTED))
                        .on_hover_text("The script holds this part in place");
                }
                ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                    ui.add(egui::Label::new(name).truncate());
                });
            });
        });
    }

    /// Draws the per-part visibility, isolation, anchor, and opacity buttons.
    /// Returns `true` if the pointer is hovering or clicking one of those inner controls.
    fn draw_part_controls(&mut self, ui: &mut egui::Ui, part: &Part, hidden: bool) -> bool {
        let mut interacted = false;
        let opacity = self.effective_part_opacity(&part.name);
        // Assembly mode only draws the parts that the steps so far have added.
        let not_in_step = self.mode == WorkspaceMode::Assembly && opacity <= 0.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 5.0;
            let (icon, hint) = if hidden {
                (IconKind::EyeOff, "Show part in the 3D viewport")
            } else {
                (IconKind::Eye, "Hide part in the 3D viewport")
            };
            let eye = icon_pill_button(ui, icon, None, hidden, hint);
            interacted |= eye.hovered() || eye.clicked();
            if eye.clicked() {
                self.toggle_part_hidden(&part.name);
            }
            if self.display_assembly().parts.len() > 1 {
                let isolated = self.is_part_isolated(&part.name);
                let hint = if isolated {
                    "Show all parts"
                } else {
                    "Isolate part (hide all others)"
                };
                let iso = icon_pill_button(ui, IconKind::Isolate, None, isolated, hint);
                interacted |= iso.hovered() || iso.clicked();
                if iso.clicked() {
                    self.isolate_part(&part.name);
                }
            }
            if self.mode == WorkspaceMode::Physics && !self.is_fixed_by_script(&part.name) {
                let anchored = self.is_anchored(&part.name);
                let hint = if anchored {
                    "Release anchor: let this part move again"
                } else {
                    "Anchor in space: hold this part while you move the others"
                };
                let pin = icon_pill_button(ui, IconKind::Pin, None, anchored, hint);
                interacted |= pin.hovered() || pin.clicked();
                if pin.clicked() {
                    self.toggle_live_pin(&part.name);
                }
            }
            if !hidden {
                let text = if not_in_step {
                    "Not in this step".to_owned()
                } else {
                    format!("Opacity {:.0}%", opacity * 100.0)
                };
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(RichText::new(text).size(10.5).color(TEXT_MUTED));
                });
            }
        });
        if hidden || not_in_step {
            return interacted;
        }
        ui.horizontal(|ui| {
            let gap = 4.0;
            ui.spacing_mut().item_spacing.x = gap;
            let count = OPACITY_PRESETS.len() as f32;
            let width = (ui.available_width() - gap * (count - 1.0)) / count;
            for preset in OPACITY_PRESETS {
                let active = (opacity * 100.0 - preset as f32).abs() < 0.5;
                let pill = compact_pill(ui, active, &format!("{preset}%"), width);
                interacted |= pill.hovered() || pill.clicked();
                if pill.clicked() {
                    self.set_part_opacity(&part.name, preset as f32 / 100.0);
                }
            }
        });
        interacted
    }
}

fn draw_joint_card(ui: &mut egui::Ui, joint: &JointDef) {
    studio_card(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(&joint.name).strong());
            status_pill(
                ui,
                &format!("{:?}", joint.kind),
                ACCENT_HOVER,
                ACCENT_SURFACE,
            );
        });
        let mut line = |text: String, color| ui.label(RichText::new(text).small().color(color));
        line(format!("{} -> {}", joint.parent, joint.child), TEXT_MUTED);
        if let Some(velocity) = joint.motor_velocity {
            line(format!("Motor: {velocity:.2}"), GREEN);
        }
        if let Some(ratio) = joint.gear_ratio {
            line(format!("Ratio: {ratio:.3}"), AMBER);
        }
    });
}

fn draw_collider_badge(ui: &mut egui::Ui, kind: &str) {
    let (color, hint) = match kind {
        "compound_convex" => (
            GREEN,
            "Exact convex pieces from the script: accurate, stable contacts",
        ),
        "convex_hull" => (TEXT_MUTED, "One convex hull: holes and recesses are filled"),
        "auto_vhacd" => (
            TEXT_MUTED,
            "Convex pieces approximated from the mesh: fine details may be lost",
        ),
        _ => (TEXT_MUTED, "The shape that collides in physics"),
    };
    let label = if kind.is_empty() { "unknown" } else { kind };
    ui.label(RichText::new(format!("Collider: {label}")).small().color(color))
        .on_hover_text(hint);
}
