//! Read only the last completed F07 tick. The inspector does not advance
//! motor cooling, count a reversal or paint into a rover camera image.
use super::{AQUA, BORDER, DIM, GOLD, HZ, Ui, egui, section};
use crate::endurance::EnduranceState;
use egui::{Align2, Color32, FontId, pos2, vec2};

const SLOT: [&str; 4] = ["FL", "FR", "RL", "RR"];

pub(super) fn panel(ui: &mut Ui, state: &EnduranceState) {
    section(ui, "F07   /   ENDURANCE");
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 4.;
        if !state.valid() {
            ui.colored_label(GOLD, "Invalid endurance history");
        }
        ui.horizontal(|ui| {
            let seconds = state.elapsed_ticks as f64 / f64::from(HZ);
            ui.strong(format!("Synthetic trial   ·   {seconds:.2} s"));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let n = state.failures.len();
                let noun = if n == 1 { "failure" } else { "failures" };
                ui.colored_label(if n == 0 { DIM } else { GOLD }, format!("{n} {noun}"));
            });
        });
        let heat: f64 = state.wheels.iter().map(|w| w.motor.heat_w).sum();
        let work: f64 = state.wheels.iter().map(|w| w.wear.friction_work_j).sum();
        ui.monospace(format!(
            "Heat {heat:.0} W  ·  Slip work {} J",
            reading(work)
        ));
        if let Some(f) = state.failures.last() {
            ui.colored_label(
                GOLD,
                format!("{} · motor cut at #{}", f.part_id, f.effective_tick),
            );
        }
        readings(ui, state);
    });
}

// Keep tiny wear and fatigue increments distinguishable from a fresh part.
fn reading(value: f64) -> String {
    if value == 0. {
        "0".into()
    } else if (0.01..10000.).contains(&value) {
        format!("{value:.2}")
    } else {
        format!("{value:.1e}")
    }
}

fn readings(ui: &mut Ui, state: &EnduranceState) {
    let (rect, response) =
        ui.allocate_exact_size(vec2(ui.available_width(), 178.), egui::Sense::hover());
    response.on_hover_text(
        "Each motor recovers full torque at 55 °C. Tread loss and bearing wear persist.\nThe joint and rail with the highest Miner damage show counted cycles and current signed stress.",
    );
    let paint = ui.painter_at(rect);
    paint.rect_filled(rect, 5, Color32::from_rgb(10, 17, 25));
    let left = rect.left() + 9.;
    let right = rect.right() - 9.;
    let cell = |x, y, text: &str, color| {
        let anchor = if x == left {
            Align2::LEFT_CENTER
        } else {
            Align2::RIGHT_CENTER
        };
        paint.text(pos2(x, y), anchor, text, FontId::monospace(11.), color);
    };
    let head = rect.top() + 13.;
    let columns = [left, right - 198., right - 123., right - 62., right];
    for (x, label) in columns
        .into_iter()
        .zip(["Motor", "°C", "Torque cap", "Loss µm", "Bearing"])
    {
        cell(x, head, label, DIM);
    }
    paint.hline(left..=right, head + 11., (1., BORDER));
    for (row, wheel) in state.wheels.iter().enumerate() {
        let y = head + 23. + 20. * row as f32;
        let fraction = state.drive_fraction(row);
        let color = if fraction < 1. { GOLD } else { AQUA };
        cell(left, y, SLOT[row], DIM);
        cell(
            columns[1],
            y,
            &format!("{:.1}", wheel.motor.temperature_c),
            color,
        );
        cell(columns[2], y, &format!("{:.1}%", fraction * 100.), color);
        cell(
            columns[3],
            y,
            &reading(wheel.wear.tread_loss_mm * 1000.),
            DIM,
        );
        cell(right, y, &reading(wheel.wear.bearing_wear), DIM);
    }

    let head = head + 106.;
    let columns = [left, right - 128., right - 64., right];
    for (x, label) in columns
        .into_iter()
        .zip(["Peak fatigue", "Cycles", "MPa", "Miner D"])
    {
        cell(x, head, label, DIM);
    }
    paint.hline(left..=right, head + 11., (1., BORDER));
    let joints = state.wheels.each_ref().map(|w| &w.joint);
    let rails = state.rails.each_ref();
    for (row, (part, names, group)) in [
        ("joint", SLOT.as_slice(), joints.as_slice()),
        ("rail", ["L", "R"].as_slice(), rails.as_slice()),
    ]
    .into_iter()
    .enumerate()
    {
        let (name, f) = names
            .iter()
            .zip(group)
            .rev() // Keep the first slot on a tie.
            .max_by(|(_, a), (_, b)| a.damage.total_cmp(&b.damage))
            .unwrap();
        let y = head + 23. + 20. * row as f32;
        cell(left, y, &format!("{name} {part}"), DIM);
        cell(columns[1], y, &format!("{:.1}", f.cycles), DIM);
        cell(columns[2], y, &format!("{:+.1}", f.last_pa / 1e6), DIM);
        cell(
            right,
            y,
            &reading(f.damage),
            if f.damage >= 1. { GOLD } else { AQUA },
        );
    }
}

#[test]
fn mk1_forest_inspector_paints_the_same_histories_without_advancing_them() {
    use crate::{
        WorldConfig,
        damage::{DamageConfig, DamageState},
        headless_app_with_damage,
        materials::MaterialRegistry,
        plugins::robot::DriveInput,
        robotics::{MK1, Robot},
    };

    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let preset =
        DamageConfig::from_json(include_str!("../../../assets/damage/f07-endurance.json")).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, preset);
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..240 {
        app.update();
    }
    let s = app
        .world()
        .resource::<DamageState>()
        .endurance
        .as_deref()
        .unwrap();
    assert_eq!(s.elapsed_ticks, 240);
    assert!(s.wheels[0].wear.tread_loss_mm > 0.);
    let before = serde_json::to_vec(s).unwrap();
    let ctx = egui::Context::default();
    let paint = || {
        let mut output = ctx.run_ui(Default::default(), |ui| {
            ui.set_width(268.);
            panel(ui, s);
        });
        output.textures_delta.clear();
        output.shapes
    };
    let _ = paint();
    let shapes = paint();
    let labels = shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(t) if shape.clip_rect.contains_rect(t.visual_bounding_rect()) => {
                Some(t.galley.text())
            }
            _ => None,
        })
        .collect::<Vec<_>>()
        .join(" ");
    for title in [
        "F07",
        "Synthetic trial",
        "2.00 s",
        "failures",
        "Heat",
        "Slip work",
        "FL",
        "FR",
        "RL",
        "RR",
        "°C",
        "Torque cap",
        "Loss µm",
        "Bearing",
        "joint",
        "rail",
        "Cycles",
        "MPa",
        "Miner D",
    ] {
        assert!(labels.contains(title), "{title} missing from {labels}");
    }
    assert!(labels.contains(&reading(s.wheels[0].wear.tread_loss_mm * 1000.)));
    assert_eq!(serde_json::to_vec(s).unwrap(), before);
}
