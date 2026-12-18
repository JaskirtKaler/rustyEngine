//! Operator-only view of the power and protection state for the last tick.
//! Drawing it never samples a sensor or advances the battery clock.
use super::{AQUA, BORDER, DIM, GOLD, HZ, Ui, egui, section};
use crate::{damage::DamageState, electrical::PowerState};
use egui::{Align2, Color32, FontId, pos2, vec2};

// Preserve tiny positive readings during the final fraction of a Wh.
fn reading(value: f64, decimals: usize) -> String {
    if (value > 0. && value < 10_f64.powi(-(decimals as i32))) || value >= 10_000. {
        format!("{value:.1e}")
    } else {
        format!("{value:.decimals$}")
    }
}

pub(super) fn panel(ui: &mut Ui, p: &PowerState, damage: &DamageState) {
    section(ui, "E08   /   ELECTRICAL   ·   SYNTHETIC");
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 4.;
        let charge = (p.remaining_wh / p.capacity_wh).clamp(0., 1.);
        let color = if charge <= 0.1 { GOLD } else { AQUA };
        ui.horizontal(|ui| {
            let label = if charge > 0. && charge < 0.001 {
                "Battery <0.1%".to_owned()
            } else {
                format!("Battery {:.1}%", charge * 100.)
            };
            ui.colored_label(color, label);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.monospace(format!(
                    "{} / {} Wh",
                    reading(p.remaining_wh, 2),
                    reading(p.capacity_wh, 2)
                ));
            });
        });
        ui.add(
            egui::ProgressBar::new(charge as f32)
                .fill(color)
                .desired_height(5.),
        );
        ui.monospace(format!(
            "{:.1} V   {} W   {} Wh used",
            p.voltage_v,
            reading(p.battery_w, 0),
            reading(p.used_wh, 3)
        ))
        .on_hover_text(format!(
            "{:.2} A mean draw this tick · {:.0} W peak this run",
            p.current_a, p.peak_w,
        ));

        ui.horizontal(|ui| {
            status(ui, "Left drive", p.drive_online[0]);
            status(ui, "Right drive", p.drive_online[1]);
        });
        ui.horizontal(|ui| {
            status(ui, "LiDAR", p.sensors.lidar);
            status(ui, "IMU", p.sensors.imu);
            status(ui, "Camera", p.sensors.camera);
        });
        if let Some(w) = damage.water.as_deref() {
            let pins = if w.connector_protected {
                "covered"
            } else if w.ports[2].wet {
                "wet"
            } else if w.ports[2].film_s > 0. {
                "drying"
            } else {
                "dry"
            };
            let seal = if w.seal_breached { "open" } else { "sealed" };
            ui.small(format!(
                "Pins {pins}   ·   Housing {seal}   ·   {:.3} L",
                w.water_l
            ));
        }
        if let Some(tick) = p.depleted_tick {
            ui.colored_label(GOLD, format!("Battery depleted at #{tick}"));
        }
        let protection = &p.protection;
        if let Some(tick) = protection.left_latch_tick {
            ui.colored_label(GOLD, format!("Flooded · left drive latched off  #{tick}"));
        }
        if protection.lidar_trip {
            ui.colored_label(GOLD, "Wet connector · LiDAR off until dry");
        }
        if protection.lidar_gap_ticks > 0 {
            let seconds = protection.lidar_gap_ticks as f64 / f64::from(HZ);
            ui.small(format!("Total LiDAR outage from water   {seconds:.2} s"));
        }
        motors(ui, p, damage);
    });
}

fn status(ui: &mut Ui, name: &str, online: bool) {
    let (label, color) = if online { ("on", AQUA) } else { ("off", GOLD) };
    ui.colored_label(color, format!("{name} {label}"));
}

fn motors(ui: &mut Ui, p: &PowerState, damage: &DamageState) {
    let (rect, response) =
        ui.allocate_exact_size(vec2(ui.available_width(), 108.), egui::Sense::hover());
    response.on_hover_text(
        "Requested and delivered torque in N·m. Positive drives forward. Heat is the motor loss in watts. Gold marks a reduced output or a disconnected drive.",
    );
    let paint = ui.painter_at(rect);
    paint.rect_filled(rect, 5, Color32::from_rgb(10, 17, 25));
    let left = rect.left() + 9.;
    let right = rect.right() - 9.;
    let columns = [left, right - 158., right - 96., right - 43., right];
    let cell = |i: usize, y: f32, text: &str, color| {
        let anchor = if i == 0 {
            Align2::LEFT_CENTER
        } else {
            Align2::RIGHT_CENTER
        };
        paint.text(
            pos2(columns[i], y),
            anchor,
            text,
            FontId::monospace(11.),
            color,
        );
    };
    let head = rect.top() + 13.;
    for (i, label) in ["Motor", "Req N·m", "Out N·m", "Heat W", "°C"]
        .into_iter()
        .enumerate()
    {
        cell(i, head, label, DIM);
    }
    paint.hline(left..=right, head + 11., (1., BORDER));
    for (i, name) in ["FL", "FR", "RL", "RR"].into_iter().enumerate() {
        let motor = &p.motors[i];
        let y = head + 23. + 20. * i as f32;
        let limited =
            !p.drive_online[i % 2] || motor.delivered_nm.abs() + 0.05 < motor.requested_nm.abs();
        let temperature = damage.endurance.as_ref().map_or_else(
            || "—".to_owned(),
            |e| format!("{:.1}", e.wheels[i].motor.temperature_c),
        );
        cell(0, y, name, DIM);
        cell(1, y, &format!("{:+.1}", motor.requested_nm), DIM);
        cell(
            2,
            y,
            &format!("{:+.1}", motor.delivered_nm),
            if limited { GOLD } else { AQUA },
        );
        cell(3, y, &reading(motor.loss_w, 1), DIM);
        cell(4, y, &temperature, DIM);
    }
}

#[test]
fn mk1_electrical_inspector_is_read_only_and_shows_offline_branches() {
    use crate::{
        WorldConfig,
        damage::DamageConfig,
        headless_app_with_damage,
        materials::MaterialRegistry,
        plugins::robot::DriveInput,
        robotics::{MK1, Robot},
    };
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let preset =
        DamageConfig::from_json(include_str!("../../../assets/damage/e08-wet.json")).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, preset);
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..240 {
        app.update();
    }
    let damage = app.world().resource::<DamageState>();
    let p = damage.power.as_deref().unwrap();
    assert!(p.used_wh > 0.);
    let before = p.clone();
    let ctx = egui::Context::default();
    let labels = |power: &PowerState| {
        let mut output = ctx.run_ui(Default::default(), |ui| {
            ui.set_width(268.);
            ui.set_clip_rect(ui.max_rect());
            panel(ui, power, damage);
        });
        output.textures_delta.clear();
        output
            .shapes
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
    let _ = labels(p);
    let live = labels(p);
    for expected in [
        "E08",
        "Battery",
        "Wh used",
        "Left drive on",
        "Right drive on",
        "LiDAR on",
        "IMU on",
        "Camera on",
        "Pins",
        "Housing",
        "Req N·m",
        "Out N·m",
        "Heat W",
        "°C",
        "FL",
        "FR",
        "RL",
        "RR",
    ] {
        assert!(live.contains(expected), "{expected} missing from {live}");
    }
    assert!(live.contains(&format!("{} Wh used", reading(p.used_wh, 3))));
    assert_eq!(*p, before);
    let mut off = before;
    off.drive_online[0] = false;
    off.protection.left_latched = true;
    off.protection.left_latch_tick = Some(121);
    off.sensors.lidar = false;
    off.protection.lidar_trip = true;
    off.protection.lidar_gap_ticks = 120;
    let fault = labels(&off);
    for expected in [
        "Left drive off",
        "Right drive on",
        "LiDAR off",
        "IMU on",
        "Camera on",
        "latched off  #121",
        "until dry",
        "1.00 s",
    ] {
        assert!(fault.contains(expected), "{expected} missing from {fault}");
    }
    off.sensors.imu = false;
    off.sensors.camera = false;
    off.depleted_tick = Some(240);
    off.remaining_wh = 0.;
    off.drive_online = [false; 2];
    let empty = labels(&off);
    for expected in ["IMU off", "Camera off", "Battery depleted at #240"] {
        assert!(empty.contains(expected), "{expected} missing from {empty}");
    }
}
