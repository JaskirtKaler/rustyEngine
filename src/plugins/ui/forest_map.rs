//! North-up map of the physical tiles around the rover. Drawing the last
//! scan here never requests additional tiles or a new Rapier query.
use super::{AQUA, BORDER, DIM, GOLD, PANEL, Telemetry};
use crate::{
    materials::MaterialId,
    obstacles::{Change, patch, profile},
    sim_state::SurfaceType,
    world::{ObstacleKind, SIZE, Vertex},
};
use bevy::prelude::*;
use bevy_egui::egui::{self, Color32, RichText, Shape, Stroke, vec2};
use std::f32::consts::TAU;

const CAMERA: Color32 = Color32::from_rgb(255, 143, 72);
const SCAN: Color32 = Color32::from_rgb(213, 192, 255);
const WIDTH: f32 = 272.;
const SCALE: f32 = 4.; // pixels per metre

fn tint(v: Vertex, patch: Option<MaterialId>) -> Color32 {
    match patch {
        Some(MaterialId::Grass) => return Color32::from_rgb(23, 93, 68),
        Some(MaterialId::Gravel) => return Color32::from_rgb(155, 144, 124),
        Some(MaterialId::Mud) => return Color32::from_rgb(82, 62, 42),
        _ => {}
    }
    if v.water > v.height {
        return Color32::from_rgb(13, 105, 139);
    }
    let green = (57. + 2. * v.height + 22. * v.normal.z).clamp(32., 96.) as u8;
    match v.material {
        SurfaceType::Dirt => Color32::from_rgb(122, 98, 51),
        SurfaceType::Mud => Color32::from_rgb(82, 62, 42),
        _ => Color32::from_rgb(34, green, 42),
    }
}

fn stone(material: MaterialId) -> Color32 {
    if material == MaterialId::Sandstone {
        Color32::from_rgb(211, 143, 87)
    } else {
        Color32::GRAY
    }
}

/// Project released objects once, independently of either tile's residency.
/// The trunk line follows the actual cylinder axis as the tree tips over.
fn changed_symbol(change: &Change, center: egui::Pos2) -> Shape {
    let object = &change.obstacle;
    if object.kind == ObstacleKind::Boulder {
        let r = (object.radius * SCALE).max(1.8);
        return Shape::Vec(vec![
            Shape::circle_filled(center, r, stone(change.profile.material)),
            Shape::circle_stroke(center, r + 1., (1., GOLD)),
        ]);
    }
    let axis = change.pose.rotation * Vec3::Y * (object.height * 0.5 * SCALE);
    let offset = vec2(axis.x, axis.z);
    Shape::Vec(vec![
        Shape::line_segment(
            [center - offset, center + offset],
            ((2. * object.radius * SCALE).max(1.5), GOLD),
        ),
        Shape::circle_filled(
            center + offset,
            (object.height * 0.48).max(2.),
            Color32::LIGHT_GREEN,
        ),
    ])
}

pub(super) fn show(ctx: &egui::Context, data: &Telemetry, full: f32) {
    egui::Window::new("Forest valley")
        .anchor(egui::Align2::RIGHT_TOP, [-16., 16.])
        .title_bar(false)
        .resizable(false)
        .frame(
            egui::Frame::new()
                .inner_margin(12)
                .fill(PANEL)
                .corner_radius(12)
                .stroke((1.0, BORDER)),
        )
        .show(ctx, |ui| {
            ui.set_width(WIDTH);
            let rover = data.chassis.0;
            let f = rover.forward();
            let heading = f.x.atan2(-f.z).to_degrees().round().rem_euclid(360.) as u16;
            ui.horizontal(|ui| {
                ui.label(RichText::new("Forest valley").strong().size(16.));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        RichText::new(format!("{heading:03}°"))
                            .monospace()
                            .color(SCAN),
                    )
                    .on_hover_text("Rover heading clockwise from north");
                    ui.colored_label(DIM, "North up    68 m");
                });
            });
            let (rect, _) = ui.allocate_exact_size(vec2(WIDTH, WIDTH), egui::Sense::hover());
            let paint = ui.painter_at(rect);
            paint.rect_filled(rect, 4, PANEL);
            let origin = rover.translation.xz();
            let project = |p: Vec2| {
                let d = (p - origin) * SCALE;
                rect.center() + vec2(d.x, d.y)
            };
            let mut terrain = egui::Mesh::default();
            let mut symbols = Vec::new();
            let forest = data.preset.forest();
            for tile in &data.ground {
                let chunk = &tile.0;
                let start = chunk.coord.origin();
                if chunk.coord.distance_squared(origin) > 2. * 35_f32.powi(2) {
                    continue;
                }
                let n = SIZE as usize;
                let base = terrain.vertices.len() as u32;
                let row = n as u32 + 1;
                for x in 0..=n {
                    for z in 0..=n {
                        let point = start + Vec2::new(x as f32, z as f32);
                        let bed = forest.and_then(|f| patch(f, point)).map(|(m, _)| m);
                        terrain.colored_vertex(project(point), tint(chunk.vertex(x, z), bed));
                    }
                }
                for x in 0..row - 1 {
                    for z in 0..row - 1 {
                        let i = base + x * row + z;
                        terrain.add_triangle(i, i + 1, i + row);
                        terrain.add_triangle(i + row, i + 1, i + row + 1);
                    }
                }
                for prop in &chunk.obstacles {
                    let p = project(start + prop.base.xz());
                    if !rect.contains(p) {
                        continue;
                    }
                    symbols.push(if prop.kind == ObstacleKind::Boulder {
                        let material = forest.map_or(MaterialId::Granite, |f| {
                            profile(f, &data.world, prop).material
                        });
                        Shape::circle_filled(p, (prop.radius * SCALE).max(1.8), stone(material))
                    } else {
                        let color = if prop.kind == ObstacleKind::Fir {
                            Color32::from_rgb(106, 192, 163)
                        } else {
                            Color32::from_rgb(64, 145, 100)
                        };
                        let r = prop.height * 0.48;
                        Shape::convex_polygon(
                            vec![p - vec2(0., r), p + vec2(r * 0.8, r), p + vec2(-r * 0.8, r)],
                            color,
                            Stroke::NONE,
                        )
                    });
                }
            }
            for change in data.damage.edits.changes() {
                let center = project(change.pose.translation.xz());
                if rect
                    .expand(change.obstacle.height * SCALE * 0.5)
                    .contains(center)
                {
                    symbols.push(changed_symbol(change, center));
                }
            }
            paint.add(Shape::mesh(terrain));
            paint.extend(symbols);
            let camera = project(data.camera.translation.xz());
            let ring = |angle: f32| camera + vec2(angle.cos(), angle.sin()) * full * SCALE;
            for i in 0..40 {
                let angle = i as f32 * TAU / 40.;
                paint.line_segment([ring(angle), ring(angle + TAU / 70.)], (1.6, CAMERA));
            }
            paint.circle(camera, 5., PANEL, (2.5, CAMERA));
            for (start, end, hit) in data.lidar.beams() {
                let p = project(end.xz());
                paint.line_segment(
                    [project(start.xz()), p],
                    (if hit { 1.6 } else { 0.8 }, SCAN),
                );
                if hit {
                    paint.circle(p, 2.6, SCAN, (1., PANEL));
                }
            }
            let p = rect.center();
            let goal_color = data
                .damage
                .mission
                .as_ref()
                .map(|run| if run.reached { AQUA } else { GOLD });
            if let Some(color) = goal_color {
                let goal = project(crate::mission::GOAL_XZ);
                let radius = crate::mission::RADIUS_M * SCALE;
                if rect.shrink(radius).contains(goal) {
                    paint.circle_stroke(goal, radius, (4., PANEL));
                    paint.circle_stroke(goal, radius, (2., color));
                } else {
                    let d = goal - p;
                    let tip = p + d * ((WIDTH * 0.5 - 4.) / d.x.abs().max(d.y.abs()));
                    let v = d.normalized() * 17.;
                    paint.arrow(tip - v, v, (4., PANEL));
                    paint.arrow(tip - v, v, (2., color));
                }
            }
            let d = vec2(f.x, f.z).normalized();
            let side = vec2(-d.y, d.x);
            paint.add(Shape::convex_polygon(
                vec![p + d * 9., p - d * 6. + side * 6., p - d * 6. - side * 6.],
                SCAN,
                (1.5, PANEL),
            ));
            ui.horizontal(|ui| {
                ui.colored_label(CAMERA, format!("Camera  {full:.0} m"));
                let power = data.damage.power.as_deref();
                if power.is_some_and(|p| !p.sensors.lidar) {
                    ui.colored_label(GOLD, "LiDAR offline");
                } else if power.is_some() && data.lidar.sample_tick.is_none() {
                    ui.colored_label(DIM, "Awaiting scan");
                } else {
                    ui.colored_label(
                        SCAN,
                        format!(
                            "LiDAR  {} returns",
                            data.lidar.beams().filter(|b| b.2).count()
                        ),
                    );
                }
                if let Some(color) = goal_color {
                    ui.colored_label(color, "Goal");
                }
            });
        });
}

#[test]
fn map_tracks_both_impacts_while_the_camera_is_elsewhere() {
    use crate::{
        plugins::{
            forest_view::{VisualChunks, w04::viewer},
            robot::DriveInput,
        },
        sim_state::SimControl,
    };
    use bevy::ecs::system::RunSystemOnce;
    let (mut app, camera) = viewer();
    app.world_mut().entity_mut(camera).insert((
        bevy_egui::PrimaryEguiContext,
        Transform::from_xyz(384., 8., 0.),
    ));
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    app.world_mut().resource_mut::<SimControl>().paused = false;
    for _ in 0..300 {
        app.update();
    }
    assert_eq!(app.world().resource::<VisualChunks>().changed_count(), 0);
    app.world_mut()
        .run_system_once(|data: Telemetry| {
            let ctx = egui::Context::default();
            let paint = || {
                let mut output = ctx.run_ui(default(), |ui| show(ui.ctx(), &data, 25.));
                output.textures_delta.clear(); // No GPU texture manager in this test.
                output.shapes
            };
            let _ = paint(); // Window sizing pass.
            let mut markers = Vec::new();
            for clipped in paint() {
                let Shape::Vec(parts) = clipped.shape else {
                    continue;
                };
                let center = match &parts[..] {
                    [Shape::Circle(stone), Shape::Circle(_)] => stone.center,
                    [Shape::LineSegment { points, .. }, Shape::Circle(_)] => {
                        points[0].lerp(points[1], 0.5)
                    }
                    _ => continue,
                };
                let d = (center - clipped.clip_rect.center()) / SCALE;
                markers.push(data.chassis.0.translation.xz() + Vec2::new(d.x, d.y));
            }
            assert_eq!(data.damage.edits.changes().len(), 2);
            assert_eq!(markers.len(), 2);
            for (change, marker) in data.damage.edits.changes().zip(markers) {
                assert!(marker.distance(change.pose.translation.xz()) < 0.02);
                assert!(
                    data.ground.iter().all(|tile| !tile
                        .0
                        .obstacles
                        .iter()
                        .any(|o| o.id == change.key.id))
                );
            }
        })
        .unwrap();
}
