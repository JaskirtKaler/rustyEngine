//! The C06 panel paints only the operator's egui context. A read of this
//! panel must never sample a port or advance the exposure clock.
use super::{AQUA, BORDER, DIM, GOLD, RichText, Ui, egui, section};
use crate::degradation::{CAPACITY_L, WaterState};
use egui::{Align2, Color32, FontId, pos2, vec2};

pub(super) fn profile(ui: &mut Ui, state: &WaterState) {
    let f = state.fluid;
    ui.small(format!(
        "{}   {:.1} kg/m³   Cd {:.2}",
        f.kind, f.density_kg_m3, f.drag
    ));
    ui.small(format!(
        "Salt {:.1} g/kg   ·   Chloride {:.1} g/kg",
        f.salinity_g_kg, f.chloride_g_kg
    ));
}

pub(super) fn panel(ui: &mut Ui, s: &WaterState) {
    section(ui, "C06   /   WATER EXPOSURE");
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 4.;
        if !s.valid {
            ui.colored_label(GOLD, "Invalid trial · outside the water model");
        }
        let f = s.fluid;
        ui.horizontal(|ui| {
            ui.strong(format!("{}   {:.1} °C", f.kind, f.temperature_c));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if s.seal_breached {
                    let label = s.breach_tick.map_or_else(
                        || "Seal breached".to_owned(),
                        |tick| format!("Seal breached  #{tick}"),
                    );
                    ui.colored_label(GOLD, label);
                } else if let Some(tick) = s.breach_tick {
                    ui.colored_label(GOLD, format!("Seal opening  #{tick}"));
                } else {
                    ui.colored_label(AQUA, "Seal intact");
                }
            });
        });
        ui.small(format!(
            "{:.1} kg/m³   ·   {:.1} g/kg salt   ·   {:.2} S/m",
            f.density_kg_m3, f.salinity_g_kg, f.conductivity_s_m
        ))
        .on_hover_text(f.source);
        ui.monospace(format!(
            "Retained  {:.3} L / {CAPACITY_L:.0} L   {:.3} kg",
            s.water_l, s.water_kg
        ));
        ui.add(
            egui::ProgressBar::new((s.water_l / CAPACITY_L) as f32)
                .fill(AQUA)
                .desired_height(5.),
        );
        egui::Grid::new("water loads")
            .spacing([9., 2.])
            .show(ui, |ui| {
                for (label, value, label2, value2) in [
                    (
                        "Lift",
                        format!("{:.1} N", s.lift_n),
                        "Drag",
                        format!("{:.1} N", s.drag_n),
                    ),
                    (
                        "Displaced",
                        format!("{:.2} L", s.displaced_l),
                        "Wheels",
                        format!("{:.0} N", s.wheel_support_n),
                    ),
                ] {
                    ui.colored_label(DIM, label);
                    ui.monospace(value);
                    ui.colored_label(DIM, label2);
                    ui.monospace(value2);
                    ui.end_row();
                }
            });
        ports(ui, s);
        ui.label(
            RichText::new("Synthetic exposure index · no strength loss")
                .small()
                .color(DIM),
        );
        let guard = if s.connector_protected {
            "protected"
        } else {
            "unprotected"
        };
        ui.small(format!("Coating · {:?}", s.coating));
        let power = if s.powered { "powered" } else { "off" };
        ui.small(format!("Connector {guard}   ·   {power}"));
        if s.fault_input {
            ui.colored_label(GOLD, "Electrical fault input active");
        }
    });
}

// Keep columns stable across the first wetting and subsequent drying.
// Tiny residue values remain visible without a false reading of zero.
fn reading(value: f64) -> String {
    if value == 0. {
        "0".into()
    } else if !(0.01..10000.).contains(&value) {
        format!("{value:.1e}")
    } else if value < 10. {
        format!("{value:.2}")
    } else {
        format!("{value:.1}")
    }
}

fn ports(ui: &mut Ui, s: &WaterState) {
    let (rect, response) =
        ui.allocate_exact_size(vec2(ui.available_width(), 89.), egui::Sense::hover());
    response.on_hover_text(
        "Depth at each opening · total seconds immersed · chloride residue in mg · exposure index. Aqua marks an immersed opening.",
    );
    let paint = ui.painter_at(rect);
    paint.rect_filled(rect, 5, Color32::from_rgb(10, 17, 25));
    let x = rect.left() + 9.;
    let right = rect.right() - 9.;
    let columns = [right - 164., right - 111., right - 54., right];
    let cell = |at, anchor, text: &str, color| {
        paint.text(at, anchor, text, FontId::monospace(11.), color);
    };
    let head = rect.top() + 12.;
    cell(pos2(x, head), Align2::LEFT_CENTER, "Port", DIM);
    for (column, title) in columns.into_iter().zip(["mm", "Wet s", "Cl mg", "Index"]) {
        cell(pos2(column, head), Align2::RIGHT_CENTER, title, DIM);
    }
    paint.hline(x..=right, head + 11., (1., BORDER));
    for (row, port) in s.ports.iter().enumerate() {
        let y = head + 22. + 20. * row as f32;
        let color = if port.wet { AQUA } else { DIM };
        let name = ["Seam", "Vent", "Connector"][row];
        cell(pos2(x, y), Align2::LEFT_CENTER, name, color);
        let readings = [
            f64::from(port.depth_m) * 1000.,
            port.wet_s,
            port.residue_g * 1000.,
            port.exposure_index,
        ];
        for (column, value) in columns.into_iter().zip(readings) {
            cell(
                pos2(column, y),
                Align2::RIGHT_CENTER,
                &reading(value),
                color,
            );
        }
    }
}

#[test]
fn mk1_ford_panel_shows_the_selected_water_and_port_readings() {
    use super::{Telemetry, show_materials};
    use crate::{
        WorldConfig,
        damage::{DamageConfig, DamageState},
        headless_app_with_damage,
        materials::MaterialRegistry,
        plugins::{forest_view::VisualChunks, robot::DriveInput},
        robotics::{MK1, Robot},
        sim_state::{SimConfig, SimControl},
    };
    use bevy::{ecs::system::RunSystemOnce, prelude::*};

    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let preset =
        DamageConfig::from_json(include_str!("../../../assets/damage/c06-seawater.json")).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, preset);
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..1800 {
        app.update();
        let water = app
            .world()
            .resource::<DamageState>()
            .water
            .as_ref()
            .unwrap();
        if water.ports[0].wet_s > 0.05 && water.water_l > 0. {
            break;
        }
    }
    let world = app.world_mut();
    world.init_resource::<VisualChunks>();
    world.spawn((
        bevy_egui::PrimaryEguiContext,
        Camera::default(),
        Transform::IDENTITY,
    ));
    world
        .run_system_once(
            |data: Telemetry, config: Res<SimConfig>, clock: Res<SimControl>| {
                let s = data.damage.water.as_deref().unwrap();
                assert!(s.ports[0].wet && s.water_l > 0., "tick {}", clock.tick);
                let ctx = egui::Context::default();
                let paint = || {
                    let mut output = ctx.run_ui(default(), |ui| {
                        ui.set_width(294.);
                        panel(ui, s);
                        show_materials(ui, &data, &config);
                    });
                    output.textures_delta.clear();
                    output
                };
                let _ = paint();
                let output = paint();
                let labels = output
                    .shapes
                    .iter()
                    .filter_map(|shape| match &shape.shape {
                        egui::Shape::Text(text)
                            if shape.clip_rect.contains_rect(text.visual_bounding_rect()) =>
                        {
                            Some(text.galley.text())
                        }
                        _ => None,
                    })
                    .collect::<Vec<_>>();
                let joined = labels.join(" ");
                for label in [
                    "C06",
                    "Seal breached",
                    "seawater",
                    "1025.0 kg/m³",
                    "5.00 S/m",
                    "Chloride 19.0 g/kg",
                    "Retained",
                    "Seam",
                    "Vent",
                    "Connector",
                    "Cl mg",
                    "Synthetic exposure index",
                    "Wheels",
                    "Drag",
                ] {
                    assert!(joined.contains(label), "{label} missing from {joined}");
                }
                assert!(joined.contains(&format!("{:.3} L", s.water_l)));
                assert!(!labels.iter().any(|s| s.starts_with("freshwater")));
            },
        )
        .unwrap();
}
