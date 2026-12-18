//! Viewer-only inspector. Controls enqueue simulation changes for the next frame.
use super::{
    contacts::TireContacts,
    forest_view::{ViewSettings, VisualChunks},
    robot::{DriveTelemetry, Rover, Wheel},
    sensors::{ImuReading, LidarScan, MAX_RANGE, RAY_COUNT},
    streaming::{GroundChunk, PhysicsChunks},
};
use crate::{
    damage::{DamageConfig, DamageState, Effect},
    materials::{MaterialId, MaterialRegistry, SCHEMA_VERSION},
    sim_state::{HZ, SimConfig, SimControl, SurfaceType},
    world::{Environment, WorldConfig},
};
#[cfg(feature = "agent-viewer")]
pub mod agent_panel;
mod electrical;
mod endurance;
mod forest_map;
mod frame;
mod mission;
mod water;
use bevy::{ecs::system::SystemParam, prelude::*};
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass, egui};
use bevy_rapier3d::prelude::{DebugRenderContext, Velocity};
use egui::{Color32, RichText, Slider, Ui};

const AQUA: Color32 = Color32::from_rgb(93, 225, 211);
const DIM: Color32 = Color32::from_rgb(162, 180, 197);
const PANEL: Color32 = Color32::from_rgb(20, 28, 38);
const BORDER: Color32 = Color32::from_rgb(56, 72, 89);
const GOLD: Color32 = Color32::from_rgb(255, 183, 80);

pub struct InspectorUiPlugin;

impl Plugin for InspectorUiPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(EguiPlugin::default())
            .add_systems(Update, crate::damage::fixture::draw_target)
            .add_systems(EguiPrimaryContextPass, inspector);
    }
}

#[derive(SystemParam)]
struct Telemetry<'w, 's> {
    chassis: Single<
        'w,
        's,
        (
            &'static Transform,
            &'static Velocity,
            &'static DriveTelemetry,
        ),
        With<Rover>,
    >,
    wheels: Query<
        'w,
        's,
        (&'static Transform, &'static Wheel, &'static TireContacts),
        Without<crate::damage::Detached>,
    >,
    damage: Res<'w, DamageState>,
    preset: Res<'w, DamageConfig>,
    materials: Res<'w, MaterialRegistry>,
    robot: Res<'w, crate::robotics::Robot>,
    lidar: Res<'w, LidarScan>,
    imu: Res<'w, ImuReading>,
    world: Res<'w, WorldConfig>,
    physics: Res<'w, PhysicsChunks>,
    visuals: Res<'w, VisualChunks>,
    ground: Query<'w, 's, &'static GroundChunk>,
    camera: Single<'w, 's, &'static Transform, With<bevy_egui::PrimaryEguiContext>>,
    desktop: Query<'w, 's, &'static Camera, With<bevy_egui::PrimaryEguiContext>>,
}

/// Keep all tuning controls reachable on smaller displays via vertical scroll.
fn inspector(
    mut contexts: EguiContexts,
    mut control: ResMut<SimControl>,
    mut config: ResMut<SimConfig>,
    mut wireframes: ResMut<DebugRenderContext>,
    (mut view, mut overlay): (ResMut<ViewSettings>, Local<frame::Overlay>),
    telemetry: Telemetry,
    #[cfg(feature = "agent-viewer")] mut panel: Option<ResMut<agent_panel::AgentPanel>>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let forest = telemetry.world.environment == Environment::Forest;
    #[cfg(feature = "agent-viewer")]
    let controlled = panel.as_ref().is_some_and(|panel| panel.approved);
    #[cfg(not(feature = "agent-viewer"))]
    let controlled = false;
    let panel_height = (ctx.content_rect().height() - 68.).max(100.);
    egui::Window::new("Rover inspector")
        .anchor(egui::Align2::LEFT_TOP, [16., 16.])
        .title_bar(false)
        .resizable(false)
        .default_width(294.0)
        .default_height(panel_height)
        .max_height(panel_height)
        .vscroll(true)
        .frame(egui::Frame::new().inner_margin(16).fill(PANEL)
            .corner_radius(12).stroke((1.0, BORDER)))
        .show(ctx, |ui| {
            ui.set_width(294.0);
            ui.spacing_mut().item_spacing = egui::vec2(8., 7.);
            ui.spacing_mut().slider_width = 125.;
            ui.visuals_mut().override_text_color = Some(Color32::from_rgb(223, 233, 242));
            ui.visuals_mut().selection.bg_fill = Color32::from_rgb(41, 130, 138);
            ui.visuals_mut().widgets.inactive.weak_bg_fill = BORDER;
            ui.horizontal(|ui| {
                ui.label(RichText::new("Rover lab").size(23.).strong());
                let (status, color) = if controlled { ("AGENT", AQUA) } else if control.paused { ("PAUSED", GOLD) } else { ("RUNNING", AQUA) };
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(status).monospace().color(color).strong());
                });
            });
            ui.label(RichText::new(format!("T + {:07.2} s     {} Hz     #{:06}",
                control.tick as f64 / HZ as f64, HZ, control.tick)).monospace().color(DIM));
            #[cfg(feature = "agent-viewer")]
            if let Some(panel) = panel.as_deref_mut() {
                panel.show(ui);
            }
            if !controlled { playback(ui, &mut control); }
            if telemetry.preset.enabled() {
                if let Some(run) = telemetry.damage.mission.as_deref() {
                    mission::panel(ui, run, &telemetry.damage, &telemetry.preset, &telemetry.lidar, &telemetry.imu, control.tick);
                    ui.collapsing("Frame and wheel alignment", |ui| {
                        frame::panel(ui, &telemetry, &mut overlay, control.tick);
                    });
                }
                condition_panels(ui, &telemetry.damage);
                if telemetry.damage.mission.is_none() && telemetry.preset.frame().is_some() {
                    frame::panel(ui, &telemetry, &mut overlay, control.tick);
                }
                show_damage(ui, &telemetry, control.tick);
            }
            let camera_on = telemetry.damage.power.as_ref().is_none_or(|p| p.sensors.camera);
            let camera_label = if camera_on { "Rover camera  [V]" } else { "Rover camera  ·  Offline" };
            ui.add_enabled(camera_on, egui::Checkbox::new(&mut view.first_person, camera_label));
            if forest {
                section(ui, "EARTH   /   TEMPERATE FOREST");
                forest_controls(ui, &mut view, &telemetry);
            }
            egui::CollapsingHeader::new("Physical materials")
                .default_open(true)
                .show(ui, |ui| show_materials(ui, &telemetry, &config));
            section(ui, "ROVER TELEMETRY");
            show_telemetry(ui, &telemetry);
            if !controlled {
                section(ui, "ENVIRONMENT");
                environment(ui, &mut config, forest, telemetry.damage.water.as_deref());
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.checkbox(&mut control.debug, "Sensors & axles").on_hover_text("Red +X hinge and right, green +Y up, blue −Z forward");
                ui.checkbox(&mut wireframes.enabled, "Colliders");
            });
            let help = if view.first_person && controlled {
                "V  Return to orbit     Esc  Take back control"
            } else if view.first_person {
                "WASD  Drive     Shift  Half steer     V  Return to orbit"
            } else if controlled {
                "F  Recenter    Esc  Take back control\nLeft drag  Pan     Right drag  Orbit     Scroll  Zoom"
            } else {
                "WASD  Drive     Shift  Half steer     F  Recenter\nLeft drag  Pan     Right drag  Orbit     Scroll  Zoom"
            };
            ui.label(RichText::new(help)
                .color(DIM).size(12.));
        });
    if overlay.enabled && !view.first_person && telemetry.damage.frame.is_some() {
        frame::project(ctx, &telemetry);
    }
    if forest
        && view.map
        && !view.first_person
        && ctx.content_rect().width() > 680.
        && ctx.content_rect().height() > 390.
    {
        forest_map::show(ctx, &telemetry, view.full);
    }
    Ok(())
}

fn condition_panels(ui: &mut Ui, state: &DamageState) {
    if let Some(power) = state.power.as_deref() {
        if state.mission.is_some() {
            ui.collapsing("Battery and motor output", |ui| {
                electrical::panel(ui, power, state);
            });
        } else {
            electrical::panel(ui, power, state);
        }
    }
    if let Some(e) = state.endurance.as_deref() {
        if state.power.is_some() {
            ui.collapsing("Motor temperature and wear", |ui| {
                ui.small("These torque caps apply before electrical limits.");
                endurance::panel(ui, e);
            });
        } else {
            endurance::panel(ui, e);
        }
    }
    if let Some(w) = state.water.as_deref() {
        if state.power.is_some() {
            ui.collapsing("Water exposure", |ui| water::panel(ui, w));
        } else {
            water::panel(ui, w);
        }
    }
}

fn show_damage(ui: &mut Ui, data: &Telemetry, tick: u64) {
    let state = &data.damage;
    if let Some(forest) = data.preset.forest() {
        let edits = &state.edits;
        section(ui, "W04   /   FOREST IMPACTS");
        if tick == 0 && forest.fixture.is_some() {
            ui.small("Drive straight to test the fixtures. Reset restores them.");
        }
        ui.monospace(format!(
            "{} changed   ·   {}/{} moving",
            edits.changes().len(),
            edits.moving(),
            crate::obstacles::MAX_MOVING
        ));
        if edits.saturated > 0 {
            ui.colored_label(
                GOLD,
                format!("Budget full on {} hits · kept fixed", edits.saturated),
            );
        }
        for e in state
            .events()
            .iter()
            .rev()
            .filter(|e| e.obstacle.is_some())
            .take(2)
        {
            let decision = e.obstacle.unwrap();
            ui.colored_label(
                GOLD,
                format!(
                    "#{}  {}  ·  {:?}",
                    e.tick,
                    e.material.id(),
                    decision.response
                ),
            );
        }
    } else if data.preset.frame().is_none()
        && state.water.is_none()
        && state.endurance.is_none()
        && state.power.is_none()
    {
        section(ui, "D03   /   SYNTHETIC LIMITS");
    }
    if let Some(label) = data.preset.drop_label() {
        ui.colored_label(GOLD, label);
        if tick == 0 {
            ui.small("Reset repeats this landing with an intact rover.");
        }
    }
    ui.monospace(format!(
        "{} wheels attached   ·   {:.1} kg",
        4 - state.detached_count(),
        state.attached_mass(&data.robot)
    ));
    for change in state.transitions() {
        let effect = match change.effect {
            Effect::Detach => "Wheel detached".to_owned(),
            Effect::Disconnect => "Motor off".to_owned(),
            Effect::Bracket {
                lidar_failed,
                lidar_yaw_deg,
                camera_yaw_deg,
            } => {
                let lidar = if lidar_failed {
                    "offline".into()
                } else {
                    format!("{lidar_yaw_deg:+.0}°")
                };
                format!("LiDAR {lidar}  ·  Camera {camera_yaw_deg:+.0}°")
            }
        };
        let queued = if change.effective_tick > tick {
            "Queued · "
        } else {
            ""
        };
        ui.colored_label(
            GOLD,
            format!(
                "{}   ·   hit #{}   ·   active #{}",
                change.part.label(),
                change.impact_tick,
                change.effective_tick
            ),
        );
        ui.monospace(format!("{queued}{effect}"));
        let metric = if matches!(change.effect, Effect::Bracket { .. }) {
            "Contact"
        } else {
            "Mount"
        };
        ui.label(format!(
            "{metric} {:.2} N·s  /  {:.2} N·s limit",
            change.measured_ns, change.limit_ns
        ));
    }
    ui.collapsing(
        format!("Impact history  ({})", state.events().len()),
        |ui| {
            if ui.button("Copy JSON report").clicked() {
                let report = state.report(
                    &data.preset,
                    &data.world,
                    &data.robot,
                    &data.materials,
                    tick,
                );
                ui.ctx().copy_text(report.to_string());
            }
            ui.small("Uncalibrated fixture · contact and mount impulses in N·s");
            for e in state.events().iter().rev() {
                ui.label(format!(
                    "#{}.{}   {}   ·   {}",
                    e.tick,
                    e.substep,
                    e.part.label(),
                    e.material.id()
                ))
                .on_hover_text(format!("{:?} at {:.2?} m", e.other, e.point_m));
                if let Some(d) = e.obstacle {
                    ui.small(format!(
                        "{:?}  ·  {:.1} kg  ·  {:?}",
                        d.profile.support, d.profile.mass_kg, d.response
                    ));
                    if let Some(limit) = d.profile.limit_ns {
                        ui.small(format!("Release threshold {limit:.2} N·s"));
                    }
                    if let crate::damage::Object::Obstacle { tile_x, tile_z, id } = e.other {
                        ui.monospace(format!("ID {id}"));
                        let home = crate::world::ChunkCoord {
                            x: tile_x,
                            z: tile_z,
                        };
                        let now = state
                            .edits
                            .get(crate::obstacles::ObstacleKey { home, id })
                            .map_or(home, |c| c.current_tile());
                        ui.small(format!(
                            "Home ({tile_x}, {tile_z})   ·   Now ({}, {})",
                            now.x, now.z
                        ));
                    }
                }
                let mount = e
                    .mount_impulse_ns
                    .map_or_else(|| "—".into(), |v| format!("{v:.2}"));
                ui.monospace(format!(
                    "Contact {:.2}   Mount {mount}",
                    e.normal_impulse_ns
                ));
            }
        },
    );
}

fn forest_controls(ui: &mut Ui, view: &mut ViewSettings, data: &Telemetry) {
    ui.monospace(format!(
        "Seed {}   ·   v{}",
        data.world.seed, data.world.version
    ));
    ui.horizontal(|ui| {
        ui.add_enabled(
            !view.first_person,
            egui::Checkbox::new(&mut view.map, "Overhead map"),
        );
        ui.checkbox(&mut view.diagnostics, "Diagnostics");
    });
    ui.collapsing("View distances", |ui| {
        ui.add(
            Slider::new(&mut view.full, 5.0..=50.)
                .suffix(" m")
                .text("Full detail"),
        );
        ui.add(
            Slider::new(&mut view.medium, view.full..=140.)
                .suffix(" m")
                .text("Medium"),
        );
        ui.add(
            Slider::new(&mut view.distance, view.medium.max(50.)..=250.)
                .suffix(" m")
                .text("Draw distance"),
        );
    });
    if view.diagnostics {
        let p = &data.physics;
        let v = &data.visuals;
        let [near, mid, far] = v.levels;
        ui.monospace(format!(
            "Physics   {} tiles · {} colliders\nVisual    {near} / {mid} / {far}   ·   {} meshes\nUploads   {} now · {} waiting\nJobs      0   ·   tile max {:.2} ms",
            p.len(), p.colliders(), v.mesh_count(), v.uploaded, v.pending, p.max_generation.as_secs_f64() * 1000.));
    }
}

fn section(ui: &mut Ui, title: &str) {
    ui.separator();
    ui.label(RichText::new(title).color(AQUA).strong().size(11.5));
}

fn playback(ui: &mut Ui, control: &mut SimControl) {
    ui.horizontal(|ui| {
        let label = if control.paused { "Play" } else { "Pause" };
        let play = egui::Button::new(RichText::new(label).strong().color(PANEL)).fill(AQUA);
        if ui.add_sized([86., 29.], play).clicked() {
            control.paused = !control.paused;
        }
        if ui
            .add_sized([74., 29.], egui::Button::new("Step"))
            .clicked()
        {
            control.step_requested = true;
        }
        if ui
            .add_sized([116., 29.], egui::Button::new("Reset episode"))
            .clicked()
        {
            control.reset_requested = true;
        }
    });
    ui.add(
        Slider::new(&mut control.time_scale, 0.25..=10.0)
            .step_by(0.25)
            .suffix("×")
            .text("Time scale"),
    );
}

fn xyz(v: Vec3) -> String {
    format!("{:6.2} {:6.2} {:6.2}", v.x, v.y, v.z)
}

/// Show the solver result separately from the bed under each tire. A wheel
/// can be airborne, or have several contacts even with only one bed sample.
fn show_materials(ui: &mut Ui, data: &Telemetry, config: &SimConfig) {
    let registry = &data.materials;
    if data.robot.imported() {
        ui.colored_label(
            AQUA,
            format!(
                "{}   ·   {:.1} kg   ·   GLB",
                data.robot.id(),
                data.damage.attached_mass(&data.robot)
            ),
        );
    }
    ui.small(format!(
        "{}  ·  schema {SCHEMA_VERSION}  ·  hull {}",
        registry.preset(),
        data.robot.hull_material.id()
    ));
    let mut wheels: Vec<_> = data.wheels.iter().collect();
    wheels.sort_by_key(|(_, w, _)| (w.axle_z > 0., w.side > 0.));
    let mut sources = std::collections::BTreeSet::new();
    let mut fluids = std::collections::BTreeSet::new();
    egui::Grid::new("tire contacts")
        .spacing([9., 3.])
        .show(ui, |ui| {
            for label in ["", MaterialId::TireRubber.id(), "Grip μ", "Depth"] {
                ui.colored_label(DIM, label);
            }
            ui.end_row();
            for (pose, wheel, contacts) in wheels {
                let pos = pose.translation;
                let patch = data.world.sample(pos.x, pos.z);
                if let Some(fluid) = patch.fluid {
                    fluids.insert(fluid.material);
                }
                let index = usize::from(wheel.axle_z > 0.) * 2 + usize::from(wheel.side > 0.);
                ui.monospace(["FL", "FR", "RL", "RR"][index]);
                if contacts.pairs.is_empty() {
                    ui.label("No contact");
                    ui.label("—");
                }
                let mut previous = None;
                for c in &contacts.pairs {
                    let key = (c.solid, c.condition, c.grip);
                    if previous == Some(key) {
                        continue;
                    }
                    if previous.is_some() {
                        ui.label("");
                        ui.end_row();
                        ui.label("");
                    }
                    previous = Some(key);
                    let source = registry.tire_source(c.solid, c.condition);
                    sources.insert(source);
                    ui.label(format!("{} · {:?}", c.solid.id(), c.condition))
                        .on_hover_text(source);
                    ui.monospace(format!("{:.3}", c.grip));
                }
                ui.monospace(format!("{:.3} m", patch.fluid_depth()));
                ui.end_row();
            }
        });
    if let Some(state) = data.damage.water.as_deref() {
        // World samples define the waterline. C06 selects the liquid independently.
        water::profile(ui, state);
        sources.insert(state.fluid.source);
    } else {
        for id in fluids {
            let (density, drag) = super::physics_modules::fluid_parameters(registry, config, id);
            ui.small(format!("{}   {density:.0} kg/m³   Cd {drag:.2}", id.id()));
            sources.insert(registry.fluid_source(id));
        }
    }
    for source in sources {
        ui.small(format!("Source · {source}"));
    }
    let defaults = MaterialRegistry::reference();
    if data.damage.water.is_none()
        && (config.water_density != defaults.fluid_density(MaterialId::Freshwater)
            || config.water_drag != defaults.fluid_drag(MaterialId::Freshwater))
    {
        ui.small("Water overrides · environment controls");
    }
    if [config.asphalt_grip, config.mud_grip, config.ice_grip]
        .iter()
        .any(|&s| s != 1.)
    {
        ui.small(format!(
            "Grip scales · asphalt {:.2}×  mud {:.2}×  ice {:.2}×",
            config.asphalt_grip, config.mud_grip, config.ice_grip
        ));
    }
}

/// Report wheel patches in front-left, front-right, rear-left, rear-right order.
fn show_telemetry(ui: &mut Ui, data: &Telemetry) {
    let (pose, velocity, drive) = *data.chassis;
    let power = data.damage.power.as_deref();
    let mut patches = std::array::from_fn::<_, 4, _>(|_| "Detached".to_owned());
    for (pose, wheel, _) in &data.wheels {
        let i = usize::from(wheel.axle_z > 0.0) * 2 + usize::from(wheel.side > 0.0);
        let patch = data.world.sample(pose.translation.x, pose.translation.z);
        patches[i] = if patch.water.is_some() && patch.material != SurfaceType::Water {
            format!("Wet {:?}", patch.material)
        } else {
            format!("{:?}", patch.material)
        };
    }
    egui::Grid::new("telemetry")
        .spacing([10., 5.])
        .show(ui, |ui| {
            for (label, value) in [
                (
                    "Drive / turn",
                    format!(
                        "{:+.2} m/s  {:+.0}°/s",
                        drive.forward_speed,
                        drive.yaw_rate.to_degrees()
                    ),
                ),
                (
                    "Grade / load",
                    format!(
                        "{:+.0}%   {}/{} tires",
                        100. * drive.grade,
                        drive.loaded_wheels,
                        4 - data.damage.detached_count()
                    ),
                ),
                ("Position  m", xyz(pose.translation)),
                ("Velocity  m/s", xyz(velocity.linear)),
                ("Front  L / R", format!("{} / {}", patches[0], patches[1])),
                ("Rear   L / R", format!("{} / {}", patches[2], patches[3])),
                (
                    "LiDAR  m",
                    if power.is_some_and(|p| !p.sensors.lidar) {
                        "Offline".into()
                    } else if power.is_some() && data.lidar.sample_tick.is_none() {
                        "Awaiting scan".into()
                    } else {
                        data.lidar.min_max().map_or_else(
                            || "No returns".into(),
                            |(lo, hi)| format!("{lo:.2} min   {hi:.2} max"),
                        )
                    },
                ),
            ] {
                ui.colored_label(DIM, label);
                ui.monospace(value);
                ui.end_row();
            }
        });
    if drive.water_depth > 0. {
        ui.horizontal(|ui| {
            ui.colored_label(DIM, "Water depth");
            ui.monospace(format!("{:.2} m", drive.water_depth));
            if drive.loaded_wheels == 0 {
                ui.colored_label(GOLD, "No tire traction");
            }
        });
    }
    // A bar per azimuth. Dropouts leave gaps and a full-height bar is 30 m.
    let (rect, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 38.), egui::Sense::hover());
    ui.painter()
        .rect_filled(rect, 4, Color32::from_rgb(11, 18, 26));
    let width = (rect.width() - 8.) / RAY_COUNT as f32;
    for (i, distance) in data.lidar.distances.iter().enumerate() {
        if let Some(d) = distance {
            let h = (d / MAX_RANGE * (rect.height() - 8.)).max(1.);
            let p = rect.left_bottom() + egui::vec2(6. + i as f32 * width, -4. - h);
            let bar = egui::Rect::from_min_size(p, egui::vec2(width - 4., h));
            ui.painter()
                .rect_filled(bar, 2, if *d < 2.0 { GOLD } else { AQUA });
        }
    }
    ui.collapsing("Inertial sensors", |ui| {
        if power.is_some_and(|p| !p.sensors.imu) {
            ui.colored_label(GOLD, "IMU offline");
            return;
        }
        if power.is_some() && data.imu.sample_tick.is_none() {
            ui.label("Awaiting IMU sample");
            return;
        }
        ui.monospace(format!(
            "m/s²   {}\nrad/s  {}",
            xyz(data.imu.acceleration),
            xyz(data.imu.angular_velocity)
        ));
    });
}

fn environment(
    ui: &mut Ui,
    cfg: &mut SimConfig,
    forest: bool,
    water: Option<&crate::degradation::WaterState>,
) {
    ui.add(Slider::new(&mut cfg.gravity, 0.0..=25.0).text("Gravity  m/s²"));
    ui.add(
        Slider::new(&mut cfg.lidar_noise, 0.0..=0.5)
            .fixed_decimals(3)
            .text("LiDAR σ  m"),
    );
    ui.collapsing("Surface friction", |ui| {
        for (label, multiplier) in [
            ("Asphalt", &mut cfg.asphalt_grip),
            ("Mud", &mut cfg.mud_grip),
            ("Ice", &mut cfg.ice_grip),
        ] {
            if forest && label != "Mud" {
                continue;
            }
            ui.add(Slider::new(multiplier, 0.0..=3.0).suffix("×").text(label));
        }
    });
    ui.collapsing("Wind and water", |ui| {
        let Vec3 { x, y, z } = &mut cfg.wind;
        for (axis, value) in [("X", x), ("Y", y), ("Z", z)] {
            ui.add(Slider::new(value, -20.0..=20.0).text(format!("Wind {axis}  m/s")));
        }
        if let Some(state) = water {
            ui.small("C06 preset controls the water profile.");
            water::profile(ui, state);
        } else {
            ui.add(Slider::new(&mut cfg.water_density, 0.0..=1500.0).text("Density  kg/m³"));
            ui.add(Slider::new(&mut cfg.water_drag, 0.0..=3.0).text("Drag Cd"));
        }
    });
    ui.collapsing("Sensor sampling", |ui| {
        ui.add(Slider::new(&mut cfg.lidar_period, 1..=HZ).text("LiDAR ticks"));
        ui.add(Slider::new(&mut cfg.dropout, 0.0..=1.0).text("Dropout"));
        ui.add(Slider::new(&mut cfg.imu_period, 1..=HZ).text("IMU ticks"));
        ui.add(Slider::new(&mut cfg.imu_noise, 0.0..=0.5).text("IMU σ"));
        ui.add(Slider::new(&mut cfg.imu_drift, -0.1..=0.1).text("Drift  rad/s²"));
    });
}
