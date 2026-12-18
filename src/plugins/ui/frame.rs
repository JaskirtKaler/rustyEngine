//! B05 operator display. Paint in the primary egui context, so the sensor
//! target never receives a diagnostic line or a simulator-only measurement.
use super::{AQUA, DIM, GOLD, PANEL, Telemetry, section};
use crate::{
    frame::FrameState,
    materials::MaterialId,
    robotics::{Robot, view::RAIL_STATIONS},
};
use bevy::prelude::*;
use bevy_egui::egui::{self, Align2, Color32, FontId, Shape, Ui, pos2, vec2};

const HOT: Color32 = Color32::from_rgb(255, 125, 111);
const ORIGINAL: Color32 = Color32::from_rgb(203, 214, 226);
const SIDE: [&str; 2] = ["Left", "Right"];

pub(super) struct Overlay {
    pub enabled: bool,
}

impl Default for Overlay {
    fn default() -> Self {
        Self { enabled: true }
    }
}

pub(super) fn panel(ui: &mut Ui, data: &Telemetry, overlay: &mut Overlay, tick: u64) {
    let Some(config) = data.preset.frame() else {
        return;
    };
    section(ui, "B05   /   FRAME BENDING");
    let grade = match config.material {
        MaterialId::Aluminum6061T6 => "6061-T6",
        MaterialId::Steel => "A36",
        _ => "Unsupported",
    };
    ui.horizontal(|ui| {
        ui.monospace(format!("{grade}   ·   {} mm", config.wall_mm));
        ui.checkbox(&mut overlay.enabled, "Frame overlay")
            .on_hover_text("Show the frame and impact path on the orbit camera.");
    });
    let Some(frame) = &data.damage.frame else {
        ui.colored_label(HOT, "Frame data unavailable");
        return;
    };
    if frame.rejected > 0 {
        ui.colored_label(
            HOT,
            format!("Invalid trial   ·   {} rejected", frame.rejected),
        );
        if let Some(reason) = frame.last_rejection() {
            ui.small(reason);
        }
    }
    if let Some(load) = frame.first_yield.or(frame.peak) {
        let side = SIDE[load.side];
        let status = if config.rigid_control {
            "Rigid control"
        } else if frame.first_yield.is_none() {
            "Peak elastic load"
        } else if load.effective_tick > tick {
            "Yield queued"
        } else {
            "First yield"
        };
        ui.colored_label(
            GOLD,
            format!("{status}   ·   {side} rail   ·   #{}", load.tick),
        );
        let mut station = format!(
            "{}  ·  {:.0} mm from front",
            load.part.label(),
            load.at_m * 1000.
        );
        if frame.first_yield.is_some() {
            station.push_str(&format!("  ·  active #{}", load.effective_tick));
        }
        ui.small(station);
        egui::Grid::new("beam result")
            .spacing([10., 3.])
            .show(ui, |ui| {
                for (label, value) in [
                    ("Measured impulse", format!("{:.2} N·s", load.impulse_ns)),
                    (
                        "Estimated rail load",
                        format!("{:+.1} kN", load.force_n / 1000.),
                    ),
                    (
                        "Calculated stress",
                        format!("{:.1} MPa", load.stress_pa.abs() / 1e6),
                    ),
                    ("Synthetic yield", format!("{:.1} MPa", load.yield_pa / 1e6)),
                    (
                        "Loaded deflection",
                        format!("{:+.2} mm", load.deflection_m * 1000.),
                    ),
                    (
                        if config.rigid_control {
                            "Predicted angle"
                        } else {
                            "Residual angle"
                        },
                        format!("{:+.2}°", load.residual_angle_rad.to_degrees()),
                    ),
                ] {
                    ui.colored_label(DIM, label);
                    ui.monospace(value);
                    ui.end_row();
                }
            });
    } else {
        ui.small("Waiting for a supported impact");
    }
    diagram(ui, data, frame);
    ui.horizontal(|ui| {
        for (color, label) in [
            (ORIGINAL, "Original"),
            (AQUA, "Residual"),
            (GOLD, "Load"),
            (HOT, "Shifted mount"),
        ] {
            ui.label(egui::RichText::new(label).color(color).small());
        }
    });
}

// In the body axes the two rails run from −Z (front) to +Z (rear).
// Magnify the Y component only in the graph. The desktop projection and
// actual model always use the committed physical geometry at 1:1.
fn diagram(ui: &mut Ui, data: &Telemetry, frame: &FrameState) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 106.), egui::Sense::hover());
    let paint = ui.painter_at(rect);
    paint.rect_filled(rect, 5, Color32::from_rgb(10, 17, 25));
    let x = |z: f32| egui::lerp((rect.left() + 28.)..=(rect.right() - 13.), (z + 0.7) / 1.4);
    let samples = [0, 1].map(|side| RAIL_STATIONS.map(|z| frame.offset_m(side, z)));
    let peak = samples.iter().flatten().map(|v| v.abs()).fold(0., f32::max);
    let scale = (x(0.7) - x(-0.7)) / 1.4;
    let gain = (16. / peak.max(1e-6) / scale).min(20.);
    let label = |point, anchor, text: &str| {
        paint.text(point, anchor, text, FontId::monospace(11.), DIM);
    };
    let top = rect.top() + 12.;
    label(pos2(x(-0.7), top), Align2::LEFT_CENTER, "FRONT");
    label(pos2(x(0.7), top), Align2::RIGHT_CENTER, "REAR");
    label(
        pos2(rect.center().x, top),
        Align2::CENTER_CENTER,
        &format!("Y ×{gain:.1}"),
    );
    for (side, offsets) in samples.into_iter().enumerate() {
        let y = rect.top() + 43. + side as f32 * 40.;
        label(
            pos2(rect.left() + 13., y),
            Align2::CENTER_CENTER,
            ["L", "R"][side],
        );
        let points: Vec<_> = RAIL_STATIONS
            .into_iter()
            .zip(offsets)
            .map(|(z, offset)| pos2(x(z), y - offset * scale * gain))
            .collect();
        paint.add(Shape::line(points, (3., AQUA)));
        paint.extend(Shape::dashed_line(
            &[pos2(x(-0.7), y), pos2(x(0.7), y)],
            (1., ORIGINAL),
            5.,
            4.,
        ));
        for slot in [side, side + 2] {
            let z = data.robot.anchors[slot].z;
            let center = pos2(x(z), y - frame.offset_m(side, z) * scale * gain);
            let color = if shifted(frame, &data.robot, slot) {
                HOT
            } else {
                ORIGINAL
            };
            paint.circle(center, 3.5, PANEL, (1.8, color));
        }
        if let Some(load) = frame
            .first_yield
            .or(frame.peak)
            .filter(|hit| hit.side == side)
        {
            let z = load.at_m as f32 - 0.7;
            let end = pos2(x(z), y - frame.offset_m(side, z) * scale * gain);
            let arrow = vec2(0., -14. * load.force_n.signum() as f32);
            paint.arrow(end - arrow, arrow, (2., GOLD));
        }
    }
}

fn shifted(frame: &FrameState, robot: &Robot, slot: usize) -> bool {
    let anchor = frame.anchor(robot, slot);
    !anchor.translation.abs_diff_eq(robot.anchors[slot], 1e-6)
        || !anchor.right().abs_diff_eq(Vec3::X, 1e-6)
}

/// Project using the current camera transform, including during a paused
/// orbit capture. Egui points account for the window's logical display scale.
pub(super) fn project(ctx: &egui::Context, data: &Telemetry) {
    let (Ok(camera), Some(centers), Some(frame)) = (
        data.desktop.single(),
        data.robot.frame_centers(),
        data.damage.frame.as_ref(),
    ) else {
        return;
    };
    let view = GlobalTransform::from(**data.camera);
    let rect = ctx.content_rect();
    let screen = |local: Vec3| {
        let ndc = camera.world_to_ndc(&view, data.chassis.0.transform_point(local))?;
        (ndc.is_finite() && (0.0..=1.0).contains(&ndc.z))
            .then(|| rect.center() + vec2(ndc.x * rect.width(), -ndc.y * rect.height()) * 0.5)
    };
    let paint = ctx.layer_painter(egui::LayerId::background());
    let line = |a, b, color| {
        if let (Some(a), Some(b)) = (screen(a), screen(b)) {
            paint.line_segment([a, b], (3.5, PANEL));
            paint.line_segment([a, b], (1.6, color));
        }
    };
    let at = |side: usize, z: f32| centers[side] + Vec3::new(0., frame.offset_m(side, z), z);
    for z in [-0.54, 0.54] {
        line(at(0, z), at(1, z), AQUA);
    }
    for (side, center) in centers.into_iter().enumerate() {
        for pair in RAIL_STATIONS.windows(2) {
            line(at(side, pair[0]), at(side, pair[1]), AQUA);
        }
        if let (Some(front), Some(rear)) = (
            screen(center - Vec3::Z * 0.7),
            screen(center + Vec3::Z * 0.7),
        ) {
            paint.extend(Shape::dashed_line(&[front, rear], (1., ORIGINAL), 4., 4.));
        }
    }
    for (slot, nominal) in data.robot.anchors.into_iter().enumerate() {
        let hinge = frame.anchor(&data.robot, slot);
        let color = if shifted(frame, &data.robot, slot) {
            HOT
        } else {
            ORIGINAL
        };
        line(at(slot % 2, nominal.z), hinge.translation, color);
        if let Some(p) = screen(hinge.translation) {
            if data.damage.is_detached(slot) {
                for d in [vec2(3., 3.), vec2(3., -3.)] {
                    paint.line_segment([p - d, p + d], (2., HOT));
                }
            } else {
                paint.circle(p, 3., PANEL, (1.8, color));
            }
        }
    }
    for nominal in [data.robot.camera, data.robot.lidar, data.robot.imu] {
        let mount = frame.mount(nominal);
        if mount != nominal
            && let Some(p) = screen(mount.translation)
        {
            line(nominal.translation, mount.translation, HOT);
            paint.circle_stroke(p, 3., (1.6, HOT));
        }
    }
    if let Some(load) = frame.first_yield.or(frame.peak) {
        let point = Vec3::from_array(load.point_local_m);
        let z = load.at_m as f32 - 0.7;
        // Follow the same contact → lug → crossmember → end supports
        // path as the load reducer. Keep the opposite crossmember visible.
        let t = (load.lug_x_m as f32 - centers[0].x) / (centers[1].x - centers[0].x);
        let lug = at(0, z).lerp(at(1, z), t);
        line(point, lug, GOLD);
        line(at(0, z), at(1, z), GOLD);
        for end in [-0.7, 0.7] {
            line(at(load.side, z), at(load.side, end), GOLD);
        }
        if let Some(p) = screen(point) {
            paint.circle(p, 4., GOLD, (1., PANEL));
            if let Some(tip) = screen(point + Vec3::Y * (load.force_n.signum() as f32) * 0.28) {
                paint.arrow(p, tip - p, (2., GOLD));
            }
        }
    }
}

#[test]
fn mk1_rollover_shows_the_load_and_bends_the_imported_rails_on_the_effective_tick() {
    use crate::{
        CoreSimPlugin, WorldConfig,
        damage::{DamageConfig, DamageState},
        materials::MaterialRegistry,
        plugins::{forest_view::VisualChunks, robot::Rover},
        robotics::{MK1, view::RobotModelPlugin},
        sim_state::SimControl,
    };
    use bevy::{ecs::system::RunSystemOnce, time::TimeUpdateStrategy};

    let mut app = App::new();
    let robot = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    let centers = robot.frame_centers().unwrap();
    let config =
        DamageConfig::from_json(include_str!("../../../assets/damage/b05-roll.json")).unwrap();
    app.insert_resource(WorldConfig::forest(12345))
        .insert_resource(config)
        .insert_resource(robot)
        .init_resource::<Assets<Mesh>>()
        .init_resource::<Assets<StandardMaterial>>()
        .init_resource::<VisualChunks>()
        .add_plugins((
            MinimalPlugins,
            TransformPlugin,
            CoreSimPlugin,
            RobotModelPlugin,
        ))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.finish();
    app.cleanup();
    app.update();

    let check_segments = |w: &mut World, bent: bool| {
        let mut meshes = w.query::<(&Mesh3d, &Transform)>();
        let frame = w.resource::<DamageState>().frame.as_ref().unwrap();
        let mut count = 0;
        let mut peak = 0_f32;
        let mut mesh = None;
        for (handle, segment) in meshes.iter(w).filter(|(_, t)| t.scale.z < 0.20) {
            // The 16 rail sections share one Blender mesh, including across resets.
            assert_eq!(handle.id(), *mesh.get_or_insert(handle.id()));
            let side = usize::from(segment.translation.x > 0.);
            for z in [-0.70, 0.70] {
                let end = segment.transform_point(Vec3::Z * z);
                let expected = frame.offset_m(side, end.z);
                assert!((end.x - centers[side].x).abs() < 1e-5);
                assert!((end.y - expected).abs() < 1e-5);
                peak = peak.max(end.y.abs());
            }
            count += 1;
        }
        assert_eq!(count, 2 * (RAIL_STATIONS.len() - 1));
        assert_eq!(bent, peak > 1e-5);
        mesh.unwrap()
    };
    let mesh = check_segments(app.world_mut(), false);
    for _ in 0..240 {
        app.update();
        if app
            .world()
            .resource::<DamageState>()
            .frame
            .as_ref()
            .unwrap()
            .first_yield
            .is_some()
        {
            break;
        }
    }
    let load = app
        .world()
        .resource::<DamageState>()
        .frame
        .as_ref()
        .unwrap()
        .first_yield
        .unwrap();
    assert_eq!(app.world().resource::<SimControl>().tick, load.tick);
    assert_eq!(mesh, check_segments(app.world_mut(), false));
    app.update();
    assert_eq!(
        app.world().resource::<SimControl>().tick,
        load.effective_tick
    );
    assert_eq!(mesh, check_segments(app.world_mut(), true));

    let w = app.world_mut();
    let origin = w
        .query_filtered::<&Transform, With<Rover>>()
        .single(w)
        .unwrap()
        .translation;
    let mut camera = Camera::default();
    camera.computed.clip_from_view = Projection::default().get_clip_from_view();
    w.spawn((
        bevy_egui::PrimaryEguiContext,
        camera,
        Transform::from_translation(origin + Vec3::new(2., 3., 4.)).looking_at(origin, Vec3::Y),
    ));
    w.run_system_once(move |data: Telemetry| {
        let ctx = egui::Context::default();
        let paint = || {
            let mut output = ctx.run_ui(default(), |ui| {
                ui.set_width(294.);
                panel(ui, &data, &mut Overlay::default(), load.effective_tick);
                project(ui.ctx(), &data);
            });
            output.textures_delta.clear();
            output.shapes
        };
        let _ = paint();
        let out = paint();
        let labels = out
            .iter()
            .filter_map(|s| match &s.shape {
                Shape::Text(t) => Some(t.galley.text()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join(" ");
        for text in [
            "First yield",
            "Measured impulse",
            "Calculated stress",
            "Synthetic yield",
            "N·s",
            "MPa",
            "Residual angle",
        ] {
            assert!(labels.contains(text), "{labels}");
        }
        assert!(
            out.iter()
                .any(|s| matches!(&s.shape, Shape::Circle(c) if c.stroke.color==HOT))
        );
        assert!(
            out.iter()
                .any(|s| matches!(&s.shape, Shape::Circle(c) if c.fill==GOLD))
        );
    })
    .unwrap();
    w.resource_mut::<SimControl>().reset_requested = true;
    app.update();
    assert_eq!(mesh, check_segments(app.world_mut(), false));
}
