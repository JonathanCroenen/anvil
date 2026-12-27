//! Card in the middle of the viewport while no design is loaded.

use crate::app::{AnvilApp, BridgeStatus};
use crate::theme::{
    AMBER, GREEN, TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY, dock_toggle, floating_card_frame,
    primary_button,
};
use eframe::egui::{self, Align2, Color32, Margin, Rect, RichText, Sense, Vec2};

/// Bundled examples with a button on the card.
const CARD_EXAMPLES: [&str; 2] = ["phone_stand", "meshing_gears"];
const CARD_WIDTH: f32 = 440.0;

impl AnvilApp {
    /// Says what the empty window waits for, and offers a file or an example instead.
    pub(crate) fn draw_waiting_card(&mut self, ctx: &egui::Context, viewport_rect: Rect) {
        // The file dialog takes the same place.
        if !self.is_waiting_for_design() || self.dialog.is_some() {
            return;
        }
        let (dot_color, status) = self.waiting_status();
        let margin = 20;
        let max_width = viewport_rect.width() - 2.0 * f32::from(margin) - 16.0;

        egui::Area::new(egui::Id::unique("anvil_waiting_card"))
            .order(egui::Order::Middle)
            .fade_in(false)
            .pivot(Align2::CENTER_CENTER)
            .fixed_pos(viewport_rect.center())
            .show(ctx, |ui| {
                let frame = floating_card_frame().inner_margin(Margin::same(margin));
                frame.show(ui, |ui| {
                    ui.set_width(CARD_WIDTH.min(max_width));
                    ui.label(
                        RichText::new("Anvil CAD Studio")
                            .size(19.0)
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.horizontal_top(|ui| {
                        let (dot, _) = ui.allocate_exact_size(Vec2::new(8.0, 16.0), Sense::hover());
                        ui.painter().circle_filled(dot.center(), 4.0, dot_color);
                        ui.add(
                            egui::Label::new(RichText::new(status).size(13.0).color(TEXT_SECONDARY))
                                .wrap(),
                        );
                    });
                    ui.add_space(12.0);
                    ui.horizontal_wrapped(|ui| {
                        if primary_button(ui, "Open .js File…").clicked() {
                            self.show_open_dialog();
                        }
                        ui.add_space(6.0);
                        ui.label(RichText::new("Load Example").size(12.0).color(TEXT_MUTED));
                        let examples = self.built_in_examples().iter();
                        for example in examples.filter(|e| CARD_EXAMPLES.contains(&e.id)) {
                            if dock_toggle(ui, false, example.label).clicked() {
                                self.load_example(example);
                            }
                        }
                    });
                });
            });
    }

    fn waiting_status(&self) -> (Color32, String) {
        match &self.bridge_status {
            BridgeStatus::Listening(port) if self.launched_by_mcp => {
                (GREEN, format!("Waiting for agent design on port {port}…"))
            }
            BridgeStatus::Listening(port) => {
                (GREEN, format!("Ready for an MCP agent on port {port}"))
            }
            BridgeStatus::Disabled => {
                (TEXT_MUTED, "MCP bridge disabled (--no-bridge)".to_owned())
            }
            BridgeStatus::Unavailable(reason) => {
                (AMBER, format!("MCP bridge unavailable: {reason}"))
            }
        }
    }
}
