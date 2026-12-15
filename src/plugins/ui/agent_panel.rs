use super::{AQUA, DIM, GOLD, RichText, Ui, egui};
use crate::agent::Action;
use bevy::prelude::*;

/// The local decision is consumed in First, before the next possible tick.
#[derive(Resource, Default)]
pub struct AgentPanel {
    pub endpoint: String,
    pub connected: bool,
    pub approved: bool,
    pub just_released: bool,
    pub decision: Option<bool>,
    pub activity: &'static str,
    pub goal_m: Option<f32>,
    pub last_action: Option<Action>,
}

impl AgentPanel {
    pub(super) fn show(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let color = if self.connected { AQUA } else { DIM };
            ui.label(RichText::new("MCP").monospace().strong().color(color));
            ui.label(RichText::new(&self.endpoint).monospace());
        });
        if self.approved {
            ui.horizontal(|ui| {
                ui.label(RichText::new(self.activity).color(AQUA));
                if let Some(distance) = self.goal_m {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.monospace(format!("Goal {distance:.1} m"));
                    });
                }
            });
            if let Some(action) = self.last_action {
                ui.monospace(format!(
                    "Throttle {:+.2}   Turn {:+.2}",
                    action.throttle, action.turn
                ));
            }
            if ui
                .add_sized(
                    [ui.available_width(), 28.],
                    egui::Button::new("Take back control"),
                )
                .clicked()
            {
                self.decision = Some(false);
            }
        } else if self.connected {
            ui.label(
                RichText::new("A local agent wants to drive, reset and capture this window.")
                    .color(GOLD),
            );
            ui.horizontal(|ui| {
                if ui
                    .add_sized([144., 28.], egui::Button::new("Allow control"))
                    .clicked()
                {
                    self.decision = Some(true);
                }
                if ui.button("Decline").clicked() {
                    self.decision = Some(false);
                }
            });
        } else {
            ui.label(RichText::new("Waiting for a local agent").color(DIM));
        }
        ui.separator();
    }
}
