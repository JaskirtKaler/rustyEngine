//! Software first-person camera for headless training in the static forest.
//! The viewer and this sensor share the mounted pose, optics and seeded
//! geometry. CPU rendering uses simpler foliage, flat light and opaque water.
//! Only RGB pixels leave the sensor. No depth, segmentation or world position.
use crate::{
    WorldConfig,
    damage::DamageState,
    plugins::robot::Rover,
    robotics::Robot,
    sim_state::SurfaceType,
    world::{ChunkCoord, ChunkData, Environment, ObstacleKind, SIZE, mix},
};
use bevy::prelude::{Mat3, Transform, Vec2, Vec3, Vec3Swizzles, With, World};
use std::collections::BTreeMap;

pub const WIDTH: usize = 128;
pub const HEIGHT: usize = 72;
pub const FOV_Y: f32 = 64_f32.to_radians();
pub const NEAR: f32 = 0.05;
const FAR: f32 = 36.;
const SKY: Vec3 = Vec3::new(185., 215., 222.);

/// The post-physics mount includes chassis roll, grade and any bracket motion.
pub fn pose(rover: &Transform, robot: &Robot, damage: &DamageState) -> Transform {
    *rover * damage.camera(robot)
}

pub struct Camera {
    config: WorldConfig,
    tiles: BTreeMap<ChunkCoord, Vec<Patch>>,
}

impl Camera {
    pub fn new(config: &WorldConfig) -> Self {
        Self {
            config: *config,
            tiles: BTreeMap::new(),
        }
    }

    /// Sample the same completed tick as the caller's LiDAR scan. A lost
    /// camera feed never returns cached pixels from a previous frame.
    pub fn capture(&mut self, world: &mut World) -> Option<Vec<u8>> {
        let config = *world.resource::<WorldConfig>();
        if config.environment != Environment::Forest {
            return None;
        }
        let body = *world
            .query_filtered::<&Transform, With<Rover>>()
            .single(world)
            .ok()?;
        let damage = world.resource::<DamageState>();
        if damage.power.as_ref().is_some_and(|p| !p.sensors.camera) {
            return None;
        }
        if config != self.config {
            *self = Self::new(&config);
        }
        Some(self.render(pose(&body, world.resource(), damage)))
    }

    fn render(&mut self, eye: Transform) -> Vec<u8> {
        let mut image = Raster::new(eye);
        let at = ChunkCoord::at(eye.translation.xz());
        // The far plane corners are <59 m from the lens. Keep at most
        // 5 × 5 chunks even for long drives and large discontinuous resets.
        self.tiles
            .retain(|coord, _| coord.x.abs_diff(at.x) <= 2 && coord.z.abs_diff(at.z) <= 2);
        for x in at.x - 2..=at.x + 2 {
            for z in at.z - 2..=at.z + 2 {
                let coord = ChunkCoord { x, z };
                let center = coord.center();
                if !image.visible(Vec3::new(center.x, 8., center.y), 33.)
                    || !self.config.contains(coord)
                {
                    continue;
                }
                let tile = self
                    .tiles
                    .entry(coord)
                    .or_insert_with(|| patches(self.config.chunk(coord).unwrap()));
                for patch in tile.iter() {
                    if image.visible(patch.center, patch.radius) {
                        for triangle in &patch.faces {
                            image.draw(*triangle);
                        }
                    }
                }
            }
        }
        image.rgb
    }
}

#[derive(Clone, Copy)]
struct Vertex {
    p: Vec3,
    rgb: Vec3,
}

struct Patch {
    faces: Vec<[Vertex; 3]>,
    center: Vec3,
    radius: f32,
}

impl Patch {
    fn new(faces: Vec<[Vertex; 3]>) -> Self {
        let (mut low, mut high) = (Vec3::MAX, Vec3::MIN);
        for v in faces.iter().flatten() {
            low = low.min(v.p);
            high = high.max(v.p);
        }
        Self {
            faces,
            center: (low + high) * 0.5,
            radius: high.distance(low) * 0.5,
        }
    }
}

/// Match the one-metre heightfield lattice and its (0,1)–(1,0) diagonal.
/// Wet triangles share the same projected depth test as the bed.
fn patches(tile: ChunkData) -> Vec<Patch> {
    let origin = tile.coord.origin();
    let mut result = Vec::new();
    let stride = SIZE as usize + 1;
    let mut ground = Vec::with_capacity(tile.vertices.len());
    for (k, v) in tile.vertices.iter().enumerate() {
        let x = origin.x + (k / stride) as f32;
        let z = origin.y + (k % stride) as f32;
        let base = match v.material {
            SurfaceType::Dirt => Vec3::new(228., 203., 165.),
            SurfaceType::Mud => Vec3::new(188., 155., 125.),
            _ => Vec3::new(170., 205., 135.),
        };
        let gain = 1. + 0.15 * v.normal.x + 0.08 * v.normal.z;
        ground.push(Vertex {
            p: Vec3::new(x, v.height, z),
            rgb: base * gain,
        });
    }
    for i in (0..stride - 1).step_by(4) {
        for j in (0..stride - 1).step_by(4) {
            let mut faces = Vec::with_capacity(32);
            for x in i..i + 4 {
                for z in j..j + 4 {
                    let a = x * stride + z;
                    let b = a + stride;
                    for face in [[a, a + 1, b], [b, a + 1, b + 1]] {
                        faces.push(face.map(|k| ground[k]));
                        if face
                            .iter()
                            .any(|&k| tile.vertices[k].water > tile.vertices[k].height)
                        {
                            faces.push(face.map(|k| {
                                let mut p = ground[k].p;
                                p.y = tile.vertices[k].water;
                                Vertex {
                                    p,
                                    rgb: Vec3::new(160., 207., 207.),
                                }
                            }));
                        }
                    }
                }
            }
            result.push(Patch::new(faces));
        }
    }
    for o in &tile.obstacles {
        let base = o.base + Vec3::new(origin.x, 0., origin.y);
        let (r, h) = (o.radius, o.height);
        let mut faces = Vec::new();
        let yaw = std::f32::consts::TAU * (mix(o.id) >> 40) as f32 / 16_777_216.;
        let ring: [Vec3; 6] = std::array::from_fn(|i| {
            let (s, c) = (yaw + i as f32 * std::f32::consts::FRAC_PI_3).sin_cos();
            Vec3::new(c, 0., s)
        });
        let mut layer = |y0: f32, y1: f32, r0: f32, r1: f32, color: Vec3| {
            for (i, &a) in ring.iter().enumerate() {
                let b = ring[(i + 1) % ring.len()];
                let rgb = color * (0.85 + 0.2 * a.x);
                let at = |y, r, d: Vec3| Vertex {
                    p: base + Vec3::Y * y + d * r,
                    rgb,
                };
                let p = at(y0, r0, a);
                let q = at(y0, r0, b);
                let t = at(y1, r1, a);
                faces.push([p, q, t]);
                if r1 > 0. {
                    faces.push([q, t, at(y1, r1, b)]);
                }
            }
        };
        if o.kind == ObstacleKind::Boulder {
            let gray = Vec3::new(118., 122., 125.);
            layer(-0.22, h * 0.48, r * 0.6, r, gray * 0.75);
            layer(h * 0.48, h * 0.87, r, r * 0.68, gray);
            layer(h * 0.87, h, r * 0.68, 0., gray * 1.2);
        } else {
            layer(-0.42, h * 0.60, r, r, Vec3::new(120., 85., 65.));
            let (start, width, color) = if o.kind == ObstacleKind::Fir {
                (0.26, 0.19, Vec3::new(90., 162., 146.))
            } else {
                (0.37, 0.225, Vec3::new(136., 180., 119.))
            };
            layer(h * start, h * 0.87, width * h, 0., color);
            layer(
                h * (0.5 + start * 0.5),
                h,
                width * h * 0.63,
                0.,
                color * 1.13,
            );
        }
        result.push(Patch::new(faces));
    }
    result
}

struct Raster {
    origin: Vec3,
    basis: Mat3,
    focal: f32,
    depth: Vec<f32>,
    rgb: Vec<u8>,
}

impl Raster {
    fn new(eye: Transform) -> Self {
        Self {
            origin: eye.translation,
            // Camera +Y points up and -Z forward. Raster coordinates
            // instead increase downwards with positive forward depth.
            basis: Mat3::from_diagonal(Vec3::new(1., -1., -1.))
                * Mat3::from_quat(eye.rotation.conjugate()),
            focal: 0.5 * HEIGHT as f32 / (FOV_Y * 0.5).tan(),
            depth: vec![1. / FAR; WIDTH * HEIGHT],
            rgb: SKY.to_array().map(|x| x as u8).repeat(WIDTH * HEIGHT),
        }
    }

    fn visible(&self, center: Vec3, r: f32) -> bool {
        let local = self.basis * (center - self.origin);
        let inside = |v: f32, n: usize| {
            let slope = n as f32 * 0.5 / self.focal;
            v.abs() <= slope * local.z + r * (1. + slope * slope).sqrt()
        };
        local.z + r >= NEAR
            && local.z - r <= FAR
            && inside(local.x, WIDTH)
            && inside(local.y, HEIGHT)
    }

    fn draw(&mut self, triangle: [Vertex; 3]) {
        let v = triangle.map(|v| Vertex {
            p: self.basis * (v.p - self.origin),
            ..v
        });
        if v.iter().all(|v| v.p.z >= NEAR) {
            self.fill(v);
        } else if v.iter().any(|v| v.p.z >= NEAR) {
            // Clip triangles crossing the lens before perspective division.
            let mut clipped = [v[0]; 4];
            let mut n = 0;
            for i in 0..3 {
                let (a, b) = (v[i], v[(i + 1) % 3]);
                if a.p.z >= NEAR {
                    clipped[n] = a;
                    n += 1;
                }
                if (a.p.z >= NEAR) != (b.p.z >= NEAR) {
                    let t = (NEAR - a.p.z) / (b.p.z - a.p.z);
                    clipped[n] = Vertex {
                        p: a.p.lerp(b.p, t),
                        rgb: a.rgb.lerp(b.rgb, t),
                    };
                    n += 1;
                }
            }
            for i in 2..n {
                self.fill([clipped[0], clipped[i - 1], clipped[i]]);
            }
        }
    }

    fn fill(&mut self, tri: [Vertex; 3]) {
        let center = Vec2::new(WIDTH as f32, HEIGHT as f32) * 0.5 - Vec2::splat(0.5);
        let [a, b, c] = tri.map(|v| center + v.p.truncate() * (self.focal / v.p.z));
        let lo = a.min(b).min(c).ceil().max(Vec2::ZERO).as_ivec2();
        let hi = a
            .max(b)
            .max(c)
            .floor()
            .min(Vec2::new(WIDTH as f32 - 1., HEIGHT as f32 - 1.))
            .as_ivec2();
        if lo.x > hi.x || lo.y > hi.y {
            return;
        }
        let area = (b - a).perp_dot(c - a);
        if area.abs() < 1e-7 {
            return;
        }
        let weights = Vec3::from_array(tri.map(|v| 1. / v.p.z));
        let inv = 1. / area;
        for y in lo.y..=hi.y {
            for x in lo.x..=hi.x {
                let p = Vec2::new(x as f32, y as f32) - a;
                let u = p.perp_dot(c - a) * inv;
                let v = (b - a).perp_dot(p) * inv;
                let w = 1. - u - v;
                if w.min(u).min(v) < -1e-5 {
                    continue;
                }
                let i = y as usize * WIDTH + x as usize;
                let bary = Vec3::new(w, u, v) * weights;
                let q = bary.element_sum();
                if q <= self.depth[i] {
                    continue;
                }
                self.depth[i] = q;
                let rgb = (tri[0].rgb * bary.x + tri[1].rgb * bary.y + tri[2].rgb * bary.z) / q;
                self.rgb[i * 3..i * 3 + 3].copy_from_slice(&rgb.to_array().map(|x| x as u8));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        damage::DamageConfig, headless_app_with_damage, materials::MaterialRegistry, robotics::MK1,
        sim_state::SimControl,
    };
    use bevy::prelude::Quat;

    fn pixel(image: &[u8], x: usize, y: usize) -> &[u8] {
        let i = (WIDTH * y + x) * 3;
        &image[i..i + 3]
    }

    #[test]
    fn perspective_resolves_occlusion_and_camera_roll() {
        let mut raster = Raster::new(Transform::IDENTITY);
        let panel = |x: f32, y: f32, d: f32, color: Vec3| {
            [
                Vec2::new(-0.25, -0.25),
                Vec2::new(0., 0.25),
                Vec2::new(0.25, -0.25),
            ]
            .map(|p| Vertex {
                p: Vec3::new(x + p.x, y + p.y, -d),
                rgb: color,
            })
        };
        // A small foreground triangle to the upper right of centre stays
        // visible even when its larger distant background is drawn later.
        let foreground = panel(0.25, 0.25, 1., Vec3::X * 255.);
        raster.draw(foreground);
        let background = foreground.map(|v| Vertex {
            p: v.p * 2.,
            rgb: Vec3::Y * 255.,
        });
        raster.draw(background);
        assert!(pixel(&raster.rgb, 78, 21)[0] > 250);
        let mut upside_down = Raster::new(Transform::from_rotation(Quat::from_rotation_z(
            std::f32::consts::PI,
        )));
        upside_down.draw(foreground);
        assert!(pixel(&upside_down.rgb, WIDTH - 79, HEIGHT - 22)[0] > 250);
        assert_eq!(pixel(&upside_down.rgb, 78, 21), &[185, 215, 222]);
    }

    #[test]
    fn forest_sensor_reads_a_repeatable_frame_and_clears_on_loss_of_power() {
        let cfg = WorldConfig::forest(12345);
        let registry = MaterialRegistry::default();
        let robot = Robot::load(MK1, &registry).unwrap();
        let mut camera = Camera::new(&cfg);
        let mut app = headless_app_with_damage(
            cfg,
            registry.clone(),
            robot.clone(),
            DamageConfig::default(),
        );
        let original = camera.capture(app.world_mut()).unwrap();
        assert_eq!(original.len(), 3 * WIDTH * HEIGHT);
        let road = pixel(&original, WIDTH / 2, HEIGHT - 1);
        assert!(road[0] > road[1] && road[1] > road[2]);
        assert_eq!(camera.capture(app.world_mut()).unwrap(), original);
        assert_eq!(app.world().resource::<SimControl>().tick, 0);
        let other = Transform::from_xyz(0., 2., -42.).with_rotation(Quat::from_rotation_x(-0.8));
        let ford = camera.render(other);
        let water = pixel(&ford, WIDTH / 2, HEIGHT / 2);
        assert!(water[0] < water[1] && water[0] < water[2]);
        camera.render(Transform::from_xyz(200., 5., -350.));
        assert!(camera.tiles.len() <= 25);
        assert_eq!(camera.capture(app.world_mut()).unwrap(), original);
        let empty =
            DamageConfig::from_json(include_str!("../assets/damage/e08-empty.json")).unwrap();
        let mut no_power = headless_app_with_damage(cfg, registry, robot, empty);
        assert!(camera.capture(no_power.world_mut()).is_none());
    }
}
