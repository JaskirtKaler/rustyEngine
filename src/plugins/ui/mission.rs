//! Operator-only summary on the primary egui context. The camera render
//! target and the agent observation never receive these measurements.
use super::{AQUA, BORDER, DIM, GOLD, HZ, RichText, Ui, egui};
use crate::{
    damage::{DamageConfig, DamageState},
    mission::{DECISION_TICK, Mission},
    plugins::sensors::{ImuReading, LidarScan},
};
use egui::{Align2, Color32, FontId, pos2, vec2};

pub(super) fn panel(
    ui: &mut Ui,
    run: &Mission,
    state: &DamageState,
    preset: &DamageConfig,
    lidar: &LidarScan,
    imu: &ImuReading,
    tick: u64,
) {
    let (Some(power), Some(water), Some(frame)) = (&state.power, &state.water, &state.frame) else {
        ui.colored_label(GOLD, "Recovery data unavailable");
        return;
    };
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 3.;
        ui.separator();
        let stage = if run.reached {
            "Arrived"
        } else if run.finished() {
            "Time limit"
        } else if preset.has_drop() && run.tick < DECISION_TICK {
            "Landing"
        } else if run.ford_exit.is_some() {
            "Beyond ford"
        } else if run.ford_entry.is_some() {
            "In ford"
        } else {
            "Approach"
        };
        ui.horizontal(|ui| {
            ui.label(RichText::new("Forest recovery v1").strong().color(AQUA));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(5.);
                ui.colored_label(if run.reached { AQUA } else { DIM }, stage);
            });
        });

        let (rect, response) =
            ui.allocate_exact_size(vec2(ui.available_width(), 54.), egui::Sense::hover());
        response.on_hover_text(format!(
            "New damage counts events after tick {DECISION_TICK}. The three scores freeze at the goal or time limit."
        ));
        let paint = ui.painter_at(rect);
        paint.rect_filled(rect, 5, Color32::from_rgb(10, 17, 25));
        let destination = if run.reached {
            "Reached".to_owned()
        } else {
            format!("{:.1} m", run.goal_m)
        };
        let columns = [
            ("Destination", destination, AQUA),
            (
                "New damage",
                run.extra_damage.to_string(),
                if run.extra_damage > 0 { GOLD } else { AQUA },
            ),
            ("Energy · Wh", format!("{:.3}", run.energy_wh), AQUA),
        ];
        let width = rect.width() / 3.;
        for (i, (label, value, color)) in columns.into_iter().enumerate() {
            let x = rect.left() + width * i as f32;
            if i > 0 {
                paint.vline(x, rect.top() + 8.0..=rect.bottom() - 8.0, (1., BORDER));
            }
            for (offset, text, font, ink) in [
                (14., label, FontId::proportional(11.5), DIM),
                (35., value.as_str(), FontId::monospace(14.), color),
            ] {
                paint.text(
                    pos2(x + width * 0.5, rect.top() + offset),
                    Align2::CENTER_CENTER,
                    text,
                    font,
                    ink,
                );
            }
        }
        if run.timeline.complete() {
            ui.small(format!(
                "{:.1} m driven   ·   {} events   ·   Synthetic",
                run.distance_m,
                run.timeline.count()
            ));
        } else {
            ui.colored_label(GOLD, "Incomplete event history");
        }
        ui.horizontal(|ui| {
            if !frame.valid() {
                ui.colored_label(GOLD, "Frame invalid");
            } else if preset.frame().is_some_and(|f| f.rigid_control) {
                ui.colored_label(DIM, "Rigid control");
            } else if let Some(load) = frame.first_yield {
                if load.effective_tick > tick {
                    ui.colored_label(GOLD, "Yield queued");
                } else {
                    let side = if load.side == 0 { "Left" } else { "Right" };
                    ui.colored_label(GOLD, format!("{side} rail bent  #{}", load.tick));
                }
            } else {
                ui.colored_label(AQUA, "Frame intact");
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(5.);
                if water.seal_breached {
                    ui.colored_label(GOLD, "Seal breached");
                } else if water.breach_tick.is_some() {
                    ui.colored_label(GOLD, "Seal opening");
                } else {
                    ui.colored_label(AQUA, "Seal intact");
                }
            });
        });
        ui.monospace(format!(
            "{}   {:.2} s wet   {:.3} L",
            water.fluid.kind, water.ports[0].wet_s, water.water_l
        ))
        .on_hover_text("Total seam immersion in seconds and current retained water in litres.");
        if let (Some(angle), Some(offset)) = (run.drift_deg, run.cross_track_m) {
            ui.small(format!("Drift {angle:+.2}°   ·   Lateral offset {offset:+.2} m"))
                .on_hover_text("Relative to the initial approach heading. Positive values indicate rightward drift.");
        }
        if run.aged_s > 0 {
            ui.small(format!("Aged {} s with power off", run.aged_s));
        }
        ui.horizontal(|ui| {
            for (name, on) in ["Left drive", "Right drive"]
                .into_iter()
                .zip(power.drive_online)
            {
                ui.colored_label(
                    if on { AQUA } else { GOLD },
                    format!("{name} {}", if on { "on" } else { "off" }),
                );
            }
        });
        ui.horizontal(|ui| {
            let feeds = [
                ("LiDAR", power.sensors.lidar, lidar.sample_tick.is_some()),
                ("IMU", power.sensors.imu, imu.sample_tick.is_some()),
                ("Camera", power.sensors.camera, true),
            ];
            for ((name, on, sampled), missing) in
                feeds.into_iter().zip(run.timeline.missing_ticks())
            {
                let (status, color) = if !on {
                    ("off", GOLD)
                } else if !sampled {
                    ("waiting", DIM)
                } else {
                    ("on", AQUA)
                };
                ui.colored_label(color, format!("{name} {status}"))
                    .on_hover_text(format!(
                        "{name} unavailable for {:.2} s",
                        missing as f64 / f64::from(HZ)
                    ));
            }
        });
    });
}

#[test]
fn recovery_panel_shows_the_three_scores_and_condition_without_advancing_the_clock() {
    use crate::{
        WorldConfig, headless_app_with_damage,
        materials::MaterialRegistry,
        robotics::{MK1, Robot},
        sim_state::SimControl,
    };
    let registry = MaterialRegistry::default();
    let robot = Robot::load(MK1, &registry).unwrap();
    let cfg =
        DamageConfig::from_json(include_str!("../../../assets/damage/recovery-roll.json")).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), registry, robot, cfg);
    let ctx = egui::Context::default();
    for steps in [0, 180] {
        for _ in 0..steps {
            app.update();
        }
        let w = app.world();
        let state = w.resource::<DamageState>();
        let run = state.mission.as_deref().unwrap();
        let before = run.timeline.count();
        let paint = || {
            let mut out = ctx.run_ui(Default::default(), |ui| {
                ui.set_width(268.);
                ui.set_clip_rect(ui.max_rect());
                panel(
                    ui,
                    run,
                    state,
                    w.resource(),
                    w.resource(),
                    w.resource(),
                    steps,
                );
            });
            out.textures_delta.clear();
            out.shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) if s.clip_rect.contains_rect(t.visual_bounding_rect()) => {
                        Some(t.galley.text())
                    }
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join(" ")
        };
        let _ = paint();
        let labels = paint();
        for expected in [
            "Forest recovery v1",
            "Destination",
            "New damage",
            "Energy · Wh",
            "LiDAR",
            "IMU",
            "Camera",
            "Left drive",
            "Right drive",
        ] {
            assert!(
                labels.contains(expected),
                "{expected} missing from {labels}"
            );
        }
        assert!(labels.contains("Landing"), "{labels}");
        let (rail, seal) = if steps == 0 {
            ("Frame intact", "Seal intact")
        } else {
            ("Left rail bent", "Seal breached")
        };
        assert!(labels.contains(rail) && labels.contains(seal), "{labels}");
        assert_eq!(run.timeline.count(), before);
        assert_eq!(w.resource::<SimControl>().tick, steps);
    }
}
