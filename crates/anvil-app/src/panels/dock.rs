//! Mode-specific floating viewport docks and overlay cards.
//!
//! Each workspace mode surfaces only its core controls cleanly inside the viewport so the 3D scene
//! stays front-and-center and secondary details stay tucked inside the collapsible drawer.

use super::{contact_mode_label, safe_stem};
use crate::app::{AnvilApp, PoseSource, StressContextStyle, WorkspaceMode};
use crate::overlay::{ViewportTool, bottom_dock_id};
use crate::strength::{Safety, format_safety_factor};
use crate::theme::{
    ACCENT_HOVER, ACCENT_SURFACE, AMBER, AMBER_SURFACE, BORDER_SUBTLE, GREEN, GREEN_SURFACE,
    IconKind, RED, RED_SURFACE, TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY, colored_icon_button,
    dock_divider, dock_icon_toggle, dock_toggle, floating_card_frame, floating_dock_frame,
    icon_menu_row, icon_pill_button, primary_icon_button, sim_status_badge, status_pill,
};
use anvil_core::{ExportFormat, ExportLayout};
use eframe::egui::{self, Align2, Color32, CornerRadius, Pos2, Rect, RichText, Stroke, Vec2};

const HEATMAP_STOPS: [Color32; 5] = [
    Color32::from_rgb(46, 82, 158),
    Color32::from_rgb(31, 173, 199),
    Color32::from_rgb(166, 217, 56),
    Color32::from_rgb(245, 133, 26),
    Color32::from_rgb(235, 31, 31),
];

impl AnvilApp {
    /// Renders mode-specific floating viewport controls over `viewport_rect`.
    pub(crate) fn draw_viewport_docks(&mut self, ctx: &egui::Context, viewport_rect: Rect) {
        if viewport_rect.width() < 260.0 || viewport_rect.height() < 180.0 {
            return;
        }

        // Top-left mode summary card (Stress legend / Print summary / Physics scene / Annotation input popup)
        match self.mode {
            WorkspaceMode::Stress => self.draw_stress_floating_card(ctx, viewport_rect),
            WorkspaceMode::Print => self.draw_print_floating_badge(ctx, viewport_rect),
            WorkspaceMode::Physics => self.draw_physics_floating_badge(ctx, viewport_rect),
            WorkspaceMode::Cad if self.pending_annotation.is_some() => {
                self.draw_annotation_composer(ctx, viewport_rect);
            }
            _ => {}
        }

        // Bottom-center primary floating action dock tailored to the active mode
        let bottom_anchor = Pos2::new(viewport_rect.center().x, viewport_rect.bottom() - 14.0);
        egui::Area::new(bottom_dock_id())
            .order(egui::Order::Foreground)
            .fade_in(false)
            .pivot(Align2::CENTER_BOTTOM)
            .fixed_pos(bottom_anchor)
            .interactable(true)
            .show(ctx, |ui| match self.mode {
                WorkspaceMode::Cad => self.draw_cad_dock(ui),
                WorkspaceMode::Print => self.draw_print_dock(ui),
                WorkspaceMode::Physics => self.draw_physics_dock(ui),
                WorkspaceMode::Stress => self.draw_stress_dock(ui),
                WorkspaceMode::Assembly => self.draw_assembly_step_card(ui, viewport_rect.width()),
            });
    }

    // -----------------------------------------------------------------------------------------
    // 1. CAD mode floating dock
    // -----------------------------------------------------------------------------------------

    fn draw_cad_dock(&mut self, ui: &mut egui::Ui) {
        floating_dock_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;

                for (tool, icon) in [
                    (ViewportTool::Inspect, IconKind::Cursor),
                    (ViewportTool::Measure, IconKind::Ruler),
                    (ViewportTool::Annotate, IconKind::Annotate),
                ] {
                    if dock_icon_toggle(ui, icon, self.active_tool == tool, tool.label())
                        .on_hover_text(tool.hint())
                        .clicked()
                    {
                        self.active_tool = tool;
                    }
                }

                if self.active_tool == ViewportTool::Measure
                    && (self.measure_a.is_some() || self.measure_b.is_some())
                    && dock_icon_toggle(ui, IconKind::Clear, false, "Clear").clicked()
                {
                    self.measure_a = None;
                    self.measure_b = None;
                }

                dock_divider(ui);

                if dock_icon_toggle(ui, IconKind::Section, self.section_enabled, "Section")
                    .on_hover_text("Toggle interactive 3D section cut gizmo in the viewport")
                    .clicked()
                {
                    self.section_enabled = !self.section_enabled;
                    if self.section_enabled {
                        self.section_offset =
                            Self::default_section_offset(&self.assembly, self.section_axis);
                    }
                    self.sync_section_plane();
                }

                dock_divider(ui);

                ui.label(RichText::new("Explode").size(11.5).color(TEXT_SECONDARY));
                ui.add(
                    egui::Slider::new(&mut self.render_options.explode_factor, 0.0..=1.0)
                        .show_value(false)
                        .max_decimals(2),
                );

                dock_divider(ui);

                if dock_icon_toggle(
                    ui,
                    IconKind::Cube,
                    self.render_options.show_payloads,
                    "Payloads",
                )
                .on_hover_text("Show or hide reference payload objects")
                .clicked()
                {
                    self.render_options.show_payloads = !self.render_options.show_payloads;
                }
                if dock_icon_toggle(ui, IconKind::Grid, self.render_options.show_grid, "Grid")
                    .on_hover_text("Toggle build grid")
                    .clicked()
                {
                    self.render_options.show_grid = !self.render_options.show_grid;
                }
            });
        });
    }

    fn draw_annotation_composer(&mut self, ctx: &egui::Context, viewport_rect: Rect) {
        let Some(hit) = self.pending_annotation.clone() else {
            return;
        };
        let pos = Pos2::new(viewport_rect.left() + 14.0, viewport_rect.top() + 14.0);
        egui::Area::new(egui::Id::unique("anvil_annotation_composer"))
            .order(egui::Order::Foreground)
            .fade_in(false)
            .fixed_pos(pos)
            .interactable(true)
            .show(ctx, |ui| {
                floating_card_frame().show(ui, |ui| {
                    ui.set_max_width(300.0);
                    let [x, y, z] = hit.point_mm;
                    ui.label(
                        RichText::new(format!(
                            "Pin note on {} ({x:.1}, {y:.1}, {z:.1} mm)",
                            hit.part_name
                        ))
                        .size(12.0)
                        .strong()
                        .color(GREEN),
                    );
                    ui.add_space(4.0);
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut self.annotation_draft)
                            .hint_text("Describe change for MCP agent...")
                            .desired_width(270.0),
                    );
                    let enter = resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if primary_icon_button(ui, IconKind::Pin, "Add Pin").clicked() || enter {
                            self.add_annotation_from_draft();
                        }
                        if dock_icon_toggle(ui, IconKind::Clear, false, "Cancel").clicked() {
                            self.pending_annotation = None;
                            self.annotation_draft.clear();
                        }
                    });
                });
            });
    }

    // -----------------------------------------------------------------------------------------
    // 2. Print mode floating dock & top-left summary pill
    // -----------------------------------------------------------------------------------------

    fn draw_print_floating_badge(&mut self, ctx: &egui::Context, viewport_rect: Rect) {
        let Some((report, _)) = &self.print_report else {
            return;
        };
        if report.parts.is_empty() {
            return;
        }
        let pos = Pos2::new(viewport_rect.left() + 14.0, viewport_rect.top() + 14.0);
        let fits = report.fits_bed;
        let bed = self.print_bed_mm;
        let filament = report.total_filament_g;
        let max_oh = report
            .parts
            .iter()
            .map(|p| p.overhang_percent)
            .fold(0.0_f32, f32::max);
        let warn_count = report.warnings.len()
            + report.parts.iter().map(|p| p.warnings.len()).sum::<usize>();

        let mut open_print_drawer = false;
        egui::Area::new(egui::Id::unique("anvil_print_badge"))
            .order(egui::Order::Foreground)
            .fade_in(false)
            .fixed_pos(pos)
            .interactable(true)
            .show(ctx, |ui| {
                floating_card_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        if fits {
                            status_pill(
                                ui,
                                &format!("FITS {:.0}x{:.0} mm", bed[0], bed[1]),
                                GREEN,
                                GREEN_SURFACE,
                            );
                        } else if status_pill(ui, "EXCEEDS BED", RED, RED_SURFACE)
                            .interact(egui::Sense::click())
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text("Click to open Print Details")
                            .clicked()
                        {
                            open_print_drawer = true;
                        }
                        ui.label(
                            RichText::new(format!("{filament:.1} g"))
                                .size(12.0)
                                .strong()
                                .color(TEXT_PRIMARY),
                        );
                        ui.label(
                            RichText::new(format!("Max overhang {max_oh:.1}%"))
                                .size(11.5)
                                .color(if max_oh > 5.0 { AMBER } else { TEXT_SECONDARY }),
                        )
                        .on_hover_text(format!(
                            "Percent of surface area steeper than {:.0}° from vertical",
                            self.print_overhang_deg
                        ));
                        if warn_count > 0
                            && status_pill(
                                ui,
                                &format!(
                                    "{warn_count} note{}",
                                    if warn_count == 1 { "" } else { "s" }
                                ),
                                AMBER,
                                AMBER_SURFACE,
                            )
                            .interact(egui::Sense::click())
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text("Click to inspect printability notes")
                            .clicked()
                        {
                            open_print_drawer = true;
                        }
                    });
                });
            });
        if open_print_drawer {
            self.drawer_open = true;
        }
    }

    fn draw_print_dock(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        floating_dock_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;

                if dock_icon_toggle(
                    ui,
                    IconKind::Flame,
                    self.print_show_heatmap,
                    "Overhang Heatmap",
                )
                .on_hover_text("Highlight faces steeper than the overhang angle threshold")
                .clicked()
                {
                    self.print_show_heatmap = !self.print_show_heatmap;
                    self.render_options.overhang_heatmap = self.print_show_heatmap;
                }

                if dock_icon_toggle(
                    ui,
                    IconKind::AutoOrient,
                    self.print_auto_orient,
                    "Auto-Orient",
                )
                .on_hover_text(
                    "Automatically lay each part flat on the face with minimal overhangs",
                )
                .clicked()
                {
                    self.print_auto_orient = !self.print_auto_orient;
                    self.refresh_print_plate();
                }

                if self.assembly.parts.is_empty() {
                    return;
                }
                dock_divider(ui);

                if primary_icon_button(ui, IconKind::Export, "Export STL").clicked() {
                    let default_name = format!("{}_print.stl", safe_stem(&self.assembly.name));
                    self.open_native_export_picker(
                        &ctx,
                        ExportFormat::Stl,
                        false,
                        ExportLayout::Print,
                        default_name,
                    );
                }
                if dock_icon_toggle(ui, IconKind::Export, false, "Export 3MF").clicked() {
                    let default_name = format!("{}_print.3mf", safe_stem(&self.assembly.name));
                    self.open_native_export_picker(
                        &ctx,
                        ExportFormat::ThreeMf,
                        false,
                        ExportLayout::Print,
                        default_name,
                    );
                }
            });
        });
    }

    // -----------------------------------------------------------------------------------------
    // 3. Physics mode floating dock (Scenes | Grab / Impulse | Play/Pause / Reset / Motors | Anchors)
    //    & top-left scene card
    // -----------------------------------------------------------------------------------------

    /// Tells what to do in the scene that live physics plays.
    fn draw_physics_floating_badge(&self, ctx: &egui::Context, viewport_rect: Rect) {
        if self.pose_source == PoseSource::Keyframe {
            return;
        }
        let Some(scene) = self.physics_scene() else {
            return;
        };
        let Some(description) = &scene.description else {
            return;
        };
        let mut setup = contact_mode_label(self.contact_mode()).to_owned();
        if self.has_motorized_joints() {
            setup += if self.live_motors_enabled {
                " · Motors on"
            } else {
                " · Motors off"
            };
        }
        let pos = Pos2::new(viewport_rect.left() + 14.0, viewport_rect.top() + 14.0);
        egui::Area::new(egui::Id::unique("anvil_physics_badge"))
            .order(egui::Order::Foreground)
            .fade_in(false)
            .fixed_pos(pos)
            .interactable(false)
            .show(ctx, |ui| {
                floating_card_frame().show(ui, |ui| {
                    ui.set_max_width(290.0);
                    ui.label(
                        RichText::new(&scene.name)
                            .size(13.0)
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.label(RichText::new(description).size(11.5).color(TEXT_SECONDARY));
                    ui.add_space(6.0);
                    status_pill(ui, &setup, ACCENT_HOVER, ACCENT_SURFACE);
                });
            });
    }

    fn draw_physics_dock(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        floating_dock_frame().show(ui, |ui| {
            ui.vertical_centered(|ui| {
                // Optional compact keyframe scrubber right above the main controls when a test result is loaded
                if let Some(res) = self.sim_result.clone()
                    && !res.keyframes.is_empty()
                {
                    ui.horizontal(|ui| {
                        let (badge, fg, bg) = sim_status_badge(res.status);
                        status_pill(ui, badge, fg, bg);
                        let play_lbl = if self.playback_playing { "Pause" } else { "Replay" };
                        if ui.small_button(play_lbl).clicked() {
                            self.playback_playing = !self.playback_playing;
                            if self.playback_playing {
                                self.live_playing = false;
                                ctx.request_repaint();
                            }
                        }
                        let max_idx = res.keyframes.len() - 1;
                        let mut idx = self.keyframe_idx.min(max_idx);
                        if ui
                            .add(egui::Slider::new(&mut idx, 0..=max_idx).show_value(false))
                            .changed()
                        {
                            self.playback_playing = false;
                            self.select_keyframe(idx);
                        }
                        let t = res.keyframes[idx].time_s;
                        ui.label(
                            RichText::new(format!("{t:.2}s"))
                                .monospace()
                                .size(11.0)
                                .color(TEXT_SECONDARY),
                        );
                    });
                    ui.add_space(4.0);
                }

                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;

                    let scenes = self.assembly.physics_scenes.iter();
                    let scenes: Vec<_> = scenes
                        .map(|scene| (scene.name.clone(), scene.description.clone()))
                        .collect();
                    for (idx, (name, description)) in scenes.iter().enumerate() {
                        let active = self.selected_scene_idx == idx
                            && self.pose_source != PoseSource::Keyframe;
                        if dock_toggle(ui, active, name)
                            .on_hover_text(
                                description
                                    .as_deref()
                                    .unwrap_or("Start this physics scene from the beginning"),
                            )
                            .clicked()
                        {
                            self.select_physics_scene(idx);
                            ctx.request_repaint();
                        }
                    }
                    if !scenes.is_empty() {
                        dock_divider(ui);
                    }

                    if !self.current_sim_test().has_gravity() {
                        if amber_pill_button(ui, "Zero-G")
                            .on_hover_text("Gravity is off — click to enable gravity")
                            .clicked()
                        {
                            self.set_sim_gravity(true);
                            ctx.request_repaint();
                        }
                        dock_divider(ui);
                    }

                    if dock_icon_toggle(ui, IconKind::Hand, self.active_tool == ViewportTool::Grab, "Grab")
                        .on_hover_text("Drag any movable part live on the table (Shift+drag orbits)")
                        .clicked()
                    {
                        self.active_tool = ViewportTool::Grab;
                    }
                    if dock_icon_toggle(
                        ui,
                        IconKind::Bolt,
                        self.active_tool == ViewportTool::Poke,
                        "Impulse",
                    )
                    .on_hover_text("Click any movable part to apply a crisp impulse")
                    .clicked()
                    {
                        self.active_tool = ViewportTool::Poke;
                    }
                    if self.active_tool == ViewportTool::Poke {
                        ui.add(
                            egui::DragValue::new(&mut self.poke_force_n)
                                .range(0.01..=f32::MAX)
                                .speed(0.5)
                                .max_decimals(1)
                                .suffix(" N"),
                        )
                        .on_hover_text("Impulse force magnitude (drag or click to type any value)");
                    }

                    dock_divider(ui);

                    let (play_icon, play_label) = if self.live_playing {
                        (IconKind::Pause, "Pause")
                    } else {
                        (IconKind::Play, "Play")
                    };
                    if dock_icon_toggle(ui, play_icon, self.live_playing, play_label).clicked() {
                        if self.live_playing {
                            self.live_playing = false;
                        } else {
                            self.play_live_sim();
                            ctx.request_repaint();
                        }
                    }

                    if primary_icon_button(ui, IconKind::Reset, "Reset")
                        .on_hover_text("Reset all parts to their starting positions on the table")
                        .clicked()
                    {
                        self.reset_live_sim();
                        ctx.request_repaint();
                    }

                    if self.has_motorized_joints() {
                        let motor_lbl = if self.live_motors_enabled {
                            "Motors: On"
                        } else {
                            "Motors: Off"
                        };
                        if dock_icon_toggle(
                            ui,
                            IconKind::Cog,
                            self.live_motors_enabled,
                            motor_lbl,
                        )
                        .on_hover_text(
                            "Turn motors off to spin gears & linkages freely by hand; turn on to run scripted motors",
                        )
                        .clicked()
                        {
                            self.set_live_motors_enabled(!self.live_motors_enabled);
                            ctx.request_repaint();
                        }
                    }

                    let anchored = self.anchored_part_count();
                    if anchored > 0 {
                        dock_divider(ui);
                        if amber_icon_pill_button(
                            ui,
                            IconKind::Anchor,
                            &format!("{anchored} anchored"),
                        )
                        .on_hover_text("Click to release all anchored parts")
                        .clicked()
                        {
                            self.unpin_all_live_parts();
                            ctx.request_repaint();
                        }
                    }
                });
            });
        });
    }

    // -----------------------------------------------------------------------------------------
    // 4. Stress mode floating legend card & curated load selector dock
    // -----------------------------------------------------------------------------------------

    fn draw_stress_floating_card(&mut self, ctx: &egui::Context, viewport_rect: Rect) {
        let pos = Pos2::new(viewport_rect.left() + 14.0, viewport_rect.top() + 14.0);
        let Some(run) = &self.stress_run else {
            if let Some(err) = &self.stress_error {
                egui::Area::new(egui::Id::unique("anvil_stress_legend_card"))
                    .order(egui::Order::Foreground)
                    .fade_in(false)
                    .fixed_pos(pos)
                    .interactable(false)
                    .show(ctx, |ui| {
                        floating_card_frame().show(ui, |ui| {
                            ui.set_max_width(310.0);
                            status_pill(ui, "Stress Error", RED, RED_SURFACE);
                            ui.add_space(4.0);
                            ui.label(RichText::new(err).size(11.5).color(RED));
                        });
                    });
            }
            return;
        };
        let report = &run.analysis.report;

        egui::Area::new(egui::Id::unique("anvil_stress_legend_card"))
            .order(egui::Order::Foreground)
            .fade_in(false)
            .fixed_pos(pos)
            .interactable(false)
            .show(ctx, |ui| {
                floating_card_frame().show(ui, |ui| {
                    ui.set_max_width(290.0);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(&run.label)
                                .size(13.0)
                                .strong()
                                .color(TEXT_PRIMARY),
                        );
                        if run.from_agent {
                            status_pill(ui, "Agent", ACCENT_HOVER, ACCENT_SURFACE);
                        }
                    });
                    if let Some(desc) = &run.description {
                        ui.label(RichText::new(desc).size(11.5).color(TEXT_SECONDARY));
                    }
                    ui.add_space(6.0);

                    let overall = Safety::of_report(report);
                    let (ov_fg, ov_bg) = safety_colors(overall);
                    let (sf_fg, sf_bg) =
                        safety_colors(Safety::of_factor(report.safety_factor, report));
                    let (lsf_fg, lsf_bg) =
                        safety_colors(Safety::of_factor(report.layer_safety_factor, report));
                    ui.horizontal_wrapped(|ui| {
                        status_pill(ui, overall.badge(), ov_fg, ov_bg);
                        status_pill(
                            ui,
                            &format!("SF {}", format_safety_factor(report.safety_factor)),
                            sf_fg,
                            sf_bg,
                        );
                        status_pill(
                            ui,
                            &format!(
                                "Layer SF {}",
                                format_safety_factor(report.layer_safety_factor)
                            ),
                            lsf_fg,
                            lsf_bg,
                        );
                        if let Some(bsf) = report.buckling_safety_factor {
                            let (b_fg, b_bg) = safety_colors(Safety::of_factor(bsf, report));
                            status_pill(
                                ui,
                                &format!("Buckling SF {}", format_safety_factor(bsf)),
                                b_fg,
                                b_bg,
                            );
                        }
                    });
                    ui.add_space(4.0);
                    let mut detail = format!(
                        "Peak {:.1} / {:.1} MPa  ·  Layer {:.1} / {:.1} MPa",
                        report.max_stress_mpa,
                        report.effective_yield_mpa,
                        report.max_layer_peel_mpa,
                        report.effective_layer_yield_mpa
                    );
                    if report.max_layer_shear_mpa > 0.01 {
                        detail.push_str(&format!("  ·  Shear {:.1} MPa", report.max_layer_shear_mpa));
                    }
                    if let Some(d) = report.max_deflection_mm {
                        detail.push_str(&format!("  ·  Defl {d:.2} mm"));
                    }
                    ui.label(
                        RichText::new(detail)
                            .size(11.0)
                            .monospace()
                            .color(TEXT_SECONDARY),
                    );
                    ui.add_space(6.0);
                    draw_colorbar(ui, 250.0);
                });
            });
    }

    fn draw_stress_dock(&mut self, ui: &mut egui::Ui) {
        let items = self.curated_stress_items();
        floating_dock_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;

                for (idx, item) in items.iter().enumerate() {
                    let active = self.selected_stress_idx == idx
                        && self
                            .stress_run
                            .as_ref()
                            .is_some_and(|r| r.label == item.label);
                    let title = if item.from_agent {
                        format!("★ {}", item.label)
                    } else {
                        item.label.clone()
                    };
                    if dock_toggle(ui, active, &title)
                        .on_hover_text(
                            item.description
                                .as_deref()
                                .unwrap_or("Show this curated FEA stress load case"),
                        )
                        .clicked()
                    {
                        self.select_curated_stress(idx);
                    }
                }

                if !items.is_empty() {
                    dock_divider(ui);
                }

                if dock_icon_toggle(ui, IconKind::Flame, self.show_stress_heatmap, "Heatmap")
                    .clicked()
                {
                    self.show_stress_heatmap = !self.show_stress_heatmap;
                    self.sync_stress_heatmap();
                }

                if self.display_assembly().parts.len() > 1 {
                    dock_divider(ui);
                    for (style, icon) in [
                        (StressContextStyle::Solid, IconKind::Solid),
                        (StressContextStyle::Ghost, IconKind::Ghost),
                        (StressContextStyle::Isolate, IconKind::Isolate),
                    ] {
                        if dock_icon_toggle(
                            ui,
                            icon,
                            self.stress_context_style == style,
                            style.label(),
                        )
                        .on_hover_text(match style {
                            StressContextStyle::Solid => "Show surrounding parts solid",
                            StressContextStyle::Ghost => {
                                "Make surrounding parts translucent so internal stress stays visible"
                            }
                            StressContextStyle::Isolate => {
                                "Hide surrounding parts to isolate the stressed part"
                            }
                        })
                        .clicked()
                        {
                            self.stress_context_style = style;
                            self.stress_part_opacity.clear();
                            self.sync_stress_heatmap();
                        }
                    }
                }

                if dock_icon_toggle(ui, IconKind::Sliders, self.drawer_open, "Custom Load...")
                    .on_hover_text("Open custom force vector & support settings")
                    .clicked()
                {
                    self.drawer_open = !self.drawer_open;
                }
            });
        });
    }

    // -----------------------------------------------------------------------------------------
    // 5. Assembly mode floating interactive step card
    // -----------------------------------------------------------------------------------------

    fn draw_assembly_step_card(&mut self, ui: &mut egui::Ui, viewport_width: f32) {
        let steps = self.assembly.effective_build_steps();
        floating_card_frame().show(ui, |ui| {
            let max_w = (viewport_width - 80.0).clamp(320.0, 560.0);
            ui.set_max_width(max_w);

            let Some(step) = steps.get(self.build_step) else {
                ui.label(RichText::new("No printable parts to assemble.").color(TEXT_MUTED));
                return;
            };

            ui.horizontal(|ui| {
                status_pill(
                    ui,
                    &format!("STEP {} / {}", self.build_step + 1, steps.len()),
                    ACCENT_HOVER,
                    ACCENT_SURFACE,
                );
                ui.label(
                    RichText::new(&step.title)
                        .size(14.0)
                        .strong()
                        .color(TEXT_PRIMARY),
                );
            });

            ui.add_space(4.0);
            ui.label(
                RichText::new(&step.instruction)
                    .size(12.5)
                    .color(TEXT_SECONDARY),
            );

            if !step.hardware.is_empty() {
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    for hw in &step.hardware {
                        status_pill(ui, hw, AMBER, AMBER_SURFACE);
                    }
                });
            }

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let idx = self.build_step;
                let last = steps.len().saturating_sub(1);

                if ui
                    .add_enabled_ui(idx > 0, |ui| {
                        dock_icon_toggle(ui, IconKind::Prev, false, "Prev")
                    })
                    .inner
                    .clicked()
                {
                    self.assembly_autoplay = false;
                    self.select_build_step(idx - 1);
                }

                if dock_icon_toggle(ui, IconKind::Reset, false, "Replay")
                    .on_hover_text("Replay this step's slide-in animation")
                    .clicked()
                {
                    self.replay_build_step();
                }

                let (play_icon, play_lbl) = if self.assembly_autoplay {
                    (IconKind::Pause, "Pause")
                } else {
                    (IconKind::Play, "Play All")
                };
                if dock_icon_toggle(ui, play_icon, self.assembly_autoplay, play_lbl)
                    .on_hover_text("Animate through all assembly steps automatically")
                    .clicked()
                {
                    self.toggle_assembly_autoplay();
                }

                if ui
                    .add_enabled_ui(idx < last, |ui| {
                        primary_icon_button(ui, IconKind::Next, "Next")
                    })
                    .inner
                    .clicked()
                {
                    self.assembly_autoplay = false;
                    self.select_build_step(idx + 1);
                }
            });
        });
    }
}

/// Clickable amber pill for a condition that a click ends.
fn amber_pill_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.add(
        egui::Button::new(RichText::new(label).size(12.0).strong().color(AMBER))
            .fill(AMBER_SURFACE)
            .stroke(Stroke::new(1.0, AMBER))
            .corner_radius(CornerRadius::same(99))
            .min_size(Vec2::new(0.0, 26.0)),
    )
}

/// Clickable amber pill with a leading vector icon.
fn amber_icon_pill_button(ui: &mut egui::Ui, icon: IconKind, label: &str) -> egui::Response {
    colored_icon_button(
        ui,
        icon,
        label,
        AMBER_SURFACE,
        AMBER,
        AMBER,
        CornerRadius::same(99),
        26.0,
    )
}

fn safety_colors(safety: Safety) -> (Color32, Color32) {
    match safety {
        Safety::Safe => (GREEN, GREEN_SURFACE),
        Safety::Marginal | Safety::Unreliable => (AMBER, AMBER_SURFACE),
        Safety::Failing => (RED, RED_SURFACE),
    }
}

pub(crate) fn draw_colorbar(ui: &mut egui::Ui, width: f32) {
    let width = width.min(ui.available_width().max(80.0));
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, 10.0), egui::Sense::hover());
    let mut mesh = egui::Mesh::default();
    let intervals = (HEATMAP_STOPS.len() - 1) as f32;
    for (index, &color) in HEATMAP_STOPS.iter().enumerate() {
        let x = egui::lerp(rect.x_range(), index as f32 / intervals);
        mesh.colored_vertex(Pos2::new(x, rect.top()), color);
        mesh.colored_vertex(Pos2::new(x, rect.bottom()), color);
        if index > 0 {
            let base = (index as u32 - 1) * 2;
            mesh.add_triangle(base, base + 2, base + 1);
            mesh.add_triangle(base + 1, base + 2, base + 3);
        }
    }
    ui.painter().add(egui::Shape::mesh(mesh));
    ui.painter().rect_stroke(
        rect,
        CornerRadius::same(3),
        Stroke::new(1.0, BORDER_SUBTLE),
        egui::StrokeKind::Inside,
    );
    ui.horizontal(|ui| {
        ui.label(RichText::new("0%").size(10.0).color(TEXT_MUTED));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(RichText::new("100% yield").size(10.0).color(TEXT_MUTED));
        });
    });
}

impl AnvilApp {
    /// Draws the right-click part visibility & opacity context menu anchored in the 3D viewport.
    pub(crate) fn draw_viewport_context_menu(
        &mut self,
        ctx: &egui::Context,
        viewport_rect: Rect,
    ) {
        let Some(menu) = self.context_menu.clone() else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.context_menu = None;
            return;
        }

        // Keep the floating menu safely inside the viewport bounds.
        let menu_w = 248.0;
        let anchor_part = menu
            .part
            .as_deref()
            .filter(|name| self.mode == WorkspaceMode::Physics && !self.is_fixed_by_script(name));
        let any_anchored =
            self.mode == WorkspaceMode::Physics && self.anchored_part_count() > 0;
        let anchor_rows = usize::from(anchor_part.is_some()) + usize::from(any_anchored);
        let menu_h = 240.0 + 32.0 * anchor_rows as f32;
        let clamped_pos = Pos2::new(
            menu.pos.x.clamp(
                viewport_rect.left() + 8.0,
                (viewport_rect.right() - menu_w - 8.0).max(viewport_rect.left() + 8.0),
            ),
            menu.pos.y.clamp(
                viewport_rect.top() + 8.0,
                (viewport_rect.bottom() - menu_h - 8.0).max(viewport_rect.top() + 8.0),
            ),
        );

        let mut close_menu = false;
        let area_resp = egui::Area::new(egui::Id::unique("anvil_viewport_context_menu"))
            .order(egui::Order::Foreground)
            .fade_in(false)
            .fixed_pos(clamped_pos)
            .interactable(true)
            .show(ctx, |ui| {
                floating_card_frame().show(ui, |ui| {
                    ui.set_width(menu_w);
                    ui.spacing_mut().item_spacing.y = 6.0;

                    if let Some(part_name) = &menu.part {
                        let part_color = self.display_assembly().part_by_name(part_name).map(|p| {
                            Color32::from_rgb(
                                (p.color[0].clamp(0.0, 1.0) * 255.0).round() as u8,
                                (p.color[1].clamp(0.0, 1.0) * 255.0).round() as u8,
                                (p.color[2].clamp(0.0, 1.0) * 255.0).round() as u8,
                            )
                        });
                        ui.horizontal(|ui| {
                            if let Some(col) = part_color {
                                let (rect, _) =
                                    ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                                ui.painter().rect_filled(rect, CornerRadius::same(3), col);
                            }
                            ui.label(
                                RichText::new(part_name)
                                    .size(13.0)
                                    .strong()
                                    .color(TEXT_PRIMARY),
                            );
                        });
                        ui.separator();

                        // Crisp horizontal outlined icon-button bar for primary part actions.
                        let isolated = self.is_part_isolated(part_name);
                        let highlighted =
                            self.render_options.highlight_part.as_deref() == Some(part_name.as_str());
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 5.0;
                            if icon_pill_button(
                                ui,
                                IconKind::EyeOff,
                                Some("Hide"),
                                false,
                                "Hide this part in the 3D viewport",
                            )
                            .clicked()
                            {
                                self.set_part_hidden(part_name, true);
                                close_menu = true;
                            }
                            if self.display_assembly().parts.len() > 1
                                && icon_pill_button(
                                    ui,
                                    IconKind::Isolate,
                                    Some(if isolated { "All" } else { "Isolate" }),
                                    isolated,
                                    if isolated {
                                        "Restore visibility of all parts"
                                    } else {
                                        "Hide all other parts"
                                    },
                                )
                                .clicked()
                            {
                                self.isolate_part(part_name);
                                close_menu = true;
                            }
                            if icon_pill_button(
                                ui,
                                IconKind::Highlight,
                                Some("Highlight"),
                                highlighted,
                                if highlighted {
                                    "Clear part highlight"
                                } else {
                                    "Highlight this part"
                                },
                            )
                            .clicked()
                            {
                                self.render_options.highlight_part = if highlighted {
                                    None
                                } else {
                                    Some(part_name.clone())
                                };
                                close_menu = true;
                            }
                        });

                        if anchor_part.is_some() {
                            let anchored = self.is_anchored(part_name);
                            let (label, hint) = if anchored {
                                ("Release Anchor", "Let this part move again")
                            } else {
                                (
                                    "Anchor in Space",
                                    "Hold this part where it is while you move the others",
                                )
                            };
                            if icon_menu_row(ui, IconKind::Anchor, label, anchored)
                                .on_hover_text(hint)
                                .clicked()
                            {
                                self.toggle_live_pin(part_name);
                                close_menu = true;
                            }
                        }

                        let mut opacity_pct =
                            (self.effective_part_opacity(part_name) * 100.0).round() as u32;
                        ui.add_space(2.0);
                        ui.label(RichText::new("Opacity").size(11.0).color(TEXT_MUTED));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 5.0;
                            for (label, pct) in [("100%", 100_u32), ("50%", 50), ("20%", 20)] {
                                let active = opacity_pct.abs_diff(pct) <= 3;
                                if dock_toggle(ui, active, label).clicked() {
                                    self.set_part_opacity(part_name, pct as f32 / 100.0);
                                    opacity_pct = pct;
                                }
                            }
                        });
                        ui.spacing_mut().slider_width = menu_w - 58.0;
                        if ui
                            .add(
                                egui::Slider::new(&mut opacity_pct, 10..=100)
                                    .suffix("%")
                                    .clamping(egui::SliderClamping::Edits),
                            )
                            .changed()
                        {
                            self.set_part_opacity(part_name, opacity_pct as f32 / 100.0);
                        }
                    } else {
                        ui.label(
                            RichText::new("Viewport")
                                .size(12.5)
                                .strong()
                                .color(TEXT_SECONDARY),
                        );
                        ui.separator();
                        if icon_menu_row(ui, IconKind::Fit, "Fit View", false).clicked() {
                            self.fit_camera();
                            close_menu = true;
                        }
                        if icon_menu_row(
                            ui,
                            if self.render_options.show_grid {
                                IconKind::EyeOff
                            } else {
                                IconKind::Eye
                            },
                            if self.render_options.show_grid {
                                "Hide Grid"
                            } else {
                                "Show Grid"
                            },
                            self.render_options.show_grid,
                        )
                        .clicked()
                        {
                            self.render_options.show_grid = !self.render_options.show_grid;
                            close_menu = true;
                        }
                        if icon_menu_row(
                            ui,
                            if self.render_options.show_payloads {
                                IconKind::EyeOff
                            } else {
                                IconKind::Eye
                            },
                            if self.render_options.show_payloads {
                                "Hide Payloads"
                            } else {
                                "Show Payloads"
                            },
                            self.render_options.show_payloads,
                        )
                        .clicked()
                        {
                            self.render_options.show_payloads = !self.render_options.show_payloads;
                            close_menu = true;
                        }
                    }

                    if any_anchored
                        && icon_menu_row(ui, IconKind::Reset, "Release All Anchors", false).clicked()
                    {
                        self.unpin_all_live_parts();
                        close_menu = true;
                    }

                    if !self.user_hidden_parts.is_empty() {
                        ui.separator();
                        let hidden_list: Vec<String> =
                            self.user_hidden_parts.iter().cloned().collect();
                        if icon_menu_row(
                            ui,
                            IconKind::Eye,
                            &format!("Show All Parts ({} hidden)", hidden_list.len()),
                            false,
                        )
                        .clicked()
                        {
                            self.show_all_parts();
                            close_menu = true;
                        }
                        for name in hidden_list.iter().take(5) {
                            if icon_menu_row(ui, IconKind::Eye, &format!("Unhide {name}"), false)
                                .clicked()
                            {
                                self.set_part_hidden(name, false);
                                close_menu = true;
                            }
                        }
                    }
                    if self.has_opacity_overrides()
                        && icon_menu_row(ui, IconKind::Reset, "Reset All Opacity", false).clicked()
                    {
                        self.reset_part_opacity();
                        close_menu = true;
                    }
                });
            });

        // Close if the user clicked anywhere outside the menu.
        let clicked_outside = ctx.input(|i| {
            (i.pointer.primary_pressed() || i.pointer.secondary_pressed())
                && i.pointer
                    .interact_pos()
                    .is_some_and(|p| !area_resp.response.rect.contains(p))
        });
        if close_menu || clicked_outside {
            self.context_menu = None;
        }
    }
}
