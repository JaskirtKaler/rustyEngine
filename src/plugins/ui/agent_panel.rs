use super::{AQUA, DIM, GOLD, RichText, Ui, egui};
use crate::agent::{Action, session::Profile};
use bevy::prelude::*;

/// The local decision is consumed in First, before the next possible tick.
#[derive(Resource, Default)]
pub struct AgentPanel {
    pub endpoint: String,
    pub connected: bool,
    pub sensors_only: bool,
    pub profile: Option<Profile>,
    pub last_stop: Option<(u64, u64)>,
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
            if let Some(profile) = self.profile {
                ui.label(
                    RichText::new(match profile {
                        Profile::Developer => "Developer",
                        Profile::SensorsOnly => "Sensors only",
                    })
                    .strong()
                    .color(color),
                );
            }
        });
        if self.approved {
            ui.horizontal(|ui| {
                ui.label(RichText::new(self.activity).color(AQUA));
                if let Some(distance) = self.goal_m {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.monospace(format!("Cue {distance:.1} m")).on_hover_text(
                            "Length of the navigation cue in the rover's right and forward axes. Tilting can shorten it. Arrival uses horizontal distance.",
                        );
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
                RichText::new(match self.profile {
                    Some(Profile::Developer) => {
                        "Allow reset, drive, seed, task data, camera and window captures?"
                    }
                    _ => "Allow reset, drive, LiDAR and rover camera only?",
                })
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
            ui.checkbox(&mut self.sensors_only, "Limit new agents to sensors only")
                .on_hover_text("Restrict every new connection to LiDAR and the rover camera. Reset and driving still require approval.");
            if let Some((tick, progress)) = self.last_stop {
                ui.label(
                    RichText::new(format!("Stopped at #{tick} · {progress} ticks in action"))
                        .color(DIM),
                );
            }
            ui.label(RichText::new("Waiting for a local agent").color(DIM));
        }
        ui.separator();
    }
}
