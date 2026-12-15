//! North-up map of the physical tiles around the rover. Drawing the last
//! scan here never requests additional tiles or a new Rapier query.
use super::{BORDER, DIM, PANEL, Telemetry};
use crate::{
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

fn tint(v: Vertex) -> Color32 {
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
                        let p = project(start + Vec2::new(x as f32, z as f32));
                        terrain.colored_vertex(p, tint(chunk.vertex(x, z)));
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
                        Shape::circle_filled(p, (prop.radius * SCALE).max(1.8), Color32::GRAY)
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
            let d = vec2(f.x, f.z).normalized();
            let side = vec2(-d.y, d.x);
            paint.add(Shape::convex_polygon(
                vec![p + d * 9., p - d * 6. + side * 6., p - d * 6. - side * 6.],
                SCAN,
                (1.5, PANEL),
            ));
            ui.horizontal(|ui| {
                ui.colored_label(CAMERA, format!("Camera  {full:.0} m"));
                ui.colored_label(
                    SCAN,
                    format!(
                        "LiDAR  {} returns",
                        data.lidar.beams().filter(|b| b.2).count()
                    ),
                );
            });
        });
}
