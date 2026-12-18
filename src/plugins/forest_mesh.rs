//! Chunk-local geometry. Only the viewer owns these meshes. Ground and water
//! share the source's cell diagonal and every detail level keeps all rim samples.

use crate::{
    materials::MaterialId,
    obstacles::{ForestConfig, patch, profile},
    sim_state::SurfaceType,
    world::{ChunkData, Obstacle, ObstacleKind, SIZE, Vertex, WorldConfig, mix},
};
use bevy::{
    asset::RenderAssetUsages, mesh::Indices, prelude::*, render::render_resource::PrimitiveTopology,
};
use std::f32::consts::TAU;

const N: usize = SIZE as usize;

/// One indexed ground mesh, one flat-shaded foliage/rock batch and one water
/// batch. Material tints are linear RGB. The material supplies water opacity.
pub(super) fn build(
    data: &ChunkData,
    lod: usize,
    world: &WorldConfig,
    forest: Option<&ForestConfig>,
) -> (Mesh, Option<Mesh>, Option<Mesh>) {
    let seed = world.key();
    let origin = data.coord.origin();
    let mut ground = Batch::default();
    let mut props = Batch::default();
    let mut water = Batch::default();
    let mut indices = Vec::new();
    let mut slots = [u32::MAX; (N + 1) * (N + 1)];
    let stride = [1, 4, 8][lod];
    for x in (0..N).step_by(stride) {
        for z in (0..N).step_by(stride) {
            tile(data, x, z, stride, forest, &mut indices, &mut water);
        }
    }
    // Remap just the referenced lattice vertices into a compact indexed mesh.
    for index in &mut indices {
        let i = *index as usize;
        if slots[i] == u32::MAX {
            let (x, z) = (i / (N + 1), i % (N + 1));
            let v = data.vertex(x, z);
            let p = Vec3::new(x as f32, v.height, z as f32);
            let hash = scatter(seed, data, x, z);
            let bed = forest
                .and_then(|f| patch(f, origin + p.xz()))
                .map(|(m, _)| m);
            let color = ground_color(v, bed) * (0.88 + 0.22 * unit(hash));
            slots[i] = ground.positions.len() as u32;
            ground.add(p, v.normal, color);
            if lod == 0
                && x < N
                && z < N
                && bed.map_or(v.material == SurfaceType::Grass, |m| m == MaterialId::Grass)
                && v.normal.y > 0.9
                && v.height > v.water
                && hash % 5 < 2
            {
                grass(&mut props, p, hash);
            }
        }
        *index = slots[i];
    }
    for obstacle in &data.obstacles {
        let material = forest.map_or_else(
            || obstacle.kind.material(),
            |f| profile(f, world, obstacle).material,
        );
        obstacle_mesh(&mut props, obstacle, lod, material, false);
    }
    (
        ground.mesh().with_inserted_indices(Indices::U32(indices)),
        props.optional(),
        water.optional(),
    )
}

/// A cosmetic stream in absolute coordinates. A shared edge gets the same
/// tint from either owner and vegetation never consumes obstacle random draws.
fn scatter(seed: u64, data: &ChunkData, x: usize, z: usize) -> u64 {
    let absolute =
        |chunk: i32, offset: usize| (i64::from(chunk) * i64::from(SIZE) + offset as i64) as u64;
    mix(seed
        ^ 0x4752_4153_5300_0001
        ^ mix(absolute(data.coord.x, x))
        ^ mix(absolute(data.coord.z, z)).rotate_left(31))
}

fn unit(h: u64) -> f32 {
    (h >> 40) as f32 / 16_777_216.0
}

fn ground_color(v: Vertex, patch: Option<MaterialId>) -> Vec3 {
    match patch {
        Some(MaterialId::Grass) => return Vec3::new(0.07, 0.18, 0.083),
        Some(MaterialId::Gravel) => return Vec3::new(0.35, 0.32, 0.27),
        Some(MaterialId::Mud) => return Vec3::new(0.16, 0.087, 0.04),
        _ => {}
    }
    if v.water > v.height {
        return Vec3::new(0.085, 0.137, 0.115);
    }
    match v.material {
        SurfaceType::Dirt => Vec3::new(0.41, 0.26, 0.12),
        SurfaceType::Mud => Vec3::new(0.16, 0.087, 0.04),
        _ => Vec3::new(0.14, 0.285, 0.074).lerp(
            Vec3::new(0.235, 0.225, 0.17),
            ((1. - v.normal.y) * 5.).min(1.),
        ),
    }
}

/// Coarse tiles use a fan, preserving every metre of every tile edge. This
/// also stitches interior transitions to the full grid on banks and steep faces.
fn tile(
    data: &ChunkData,
    x: usize,
    z: usize,
    size: usize,
    forest: Option<&ForestConfig>,
    indices: &mut Vec<u32>,
    water: &mut Batch,
) {
    let index = |x: usize, z: usize| (x * (N + 1) + z) as u32;
    let detailed = size == 1
        || (x..=x + size).any(|i| {
            (z..=z + size).any(|j| {
                let v = data.vertex(i, j);
                v.water > v.height
                    || v.normal.y < 0.965
                    || forest.is_some_and(|f| {
                        patch(f, data.coord.origin() + Vec2::new(i as f32, j as f32)).is_some()
                    })
            })
        });
    if detailed {
        for i in x..x + size {
            for j in z..z + size {
                let a = index(i, j);
                let b = index(i + 1, j);
                for face in [[a, a + 1, b], [b, a + 1, b + 1]] {
                    indices.extend(face);
                    if face.iter().any(|&k| {
                        let v = data.vertices[k as usize];
                        v.water > v.height
                    }) {
                        wet_triangle(data, face, water);
                    }
                }
            }
        }
    } else {
        let center = index(x + size / 2, z + size / 2);
        for k in 0..size {
            let i = x + k;
            let j = z + k;
            indices.extend([
                center,
                index(x, j),
                index(x, j + 1),
                center,
                index(i, z + size),
                index(i + 1, z + size),
                center,
                index(x + size, j + 1),
                index(x + size, j),
                center,
                index(i + 1, z),
                index(i, z),
            ]);
        }
    }
}

/// Clip a triangle against water depth > 0. The signed depth is affine on
/// that triangle. Always interpolate from wet to dry so both sides agree.
fn wet_triangle(data: &ChunkData, face: [u32; 3], water: &mut Batch) {
    let points = face.map(|k| {
        let i = k as usize;
        let v = data.vertices[i];
        (
            Vec3::new((i / (N + 1)) as f32, v.water, (i % (N + 1)) as f32),
            v.water - v.height,
        )
    });
    let mut ring = [(Vec3::ZERO, 0.); 4];
    let mut count = 0;
    for i in 0..3 {
        let a = points[i];
        let b = points[(i + 1) % 3];
        if a.1 > 0. {
            ring[count] = a;
            count += 1;
        }
        if (a.1 > 0.) != (b.1 > 0.) {
            let (wet, dry) = if a.1 > 0. { (a, b) } else { (b, a) };
            ring[count] = (wet.0.lerp(dry.0, wet.1 / (wet.1 - dry.1)), 0.);
            count += 1;
        }
    }
    for k in 2..count {
        let triangle = [ring[0], ring[k - 1], ring[k]];
        let [a, b, c] = triangle.map(|p| p.0);
        if let Some(normal) = (b - a).cross(c - a).try_normalize() {
            // Shared wet vertices have identical tints across chunks and LODs.
            for (point, depth) in triangle {
                let tint =
                    Vec3::new(0.085, 0.52, 0.50).lerp(Vec3::new(0.008, 0.15, 0.29), depth.min(1.));
                water.add(point, normal, tint);
            }
        }
    }
}

#[derive(Default)]
struct Batch {
    positions: Vec<[f32; 3]>,
    colors: Vec<[f32; 4]>,
    normals: Vec<[f32; 3]>,
}
impl Batch {
    fn add(&mut self, p: Vec3, normal: Vec3, rgb: Vec3) {
        self.positions.push(p.to_array());
        self.normals.push(normal.to_array());
        self.colors.push(rgb.extend(1.).to_array());
    }

    fn face(&mut self, a: Vec3, b: Vec3, c: Vec3, tint: Vec3) {
        if let Some(normal) = (b - a).cross(c - a).try_normalize() {
            for p in [a, b, c] {
                self.add(p, normal, tint);
            }
        }
    }

    fn mesh(self) -> Mesh {
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.colors)
    }

    fn optional(self) -> Option<Mesh> {
        (!self.positions.is_empty()).then(|| self.mesh())
    }

    /// Taper a regular polygon between two radii. A zero upper radius makes
    /// a cone, and a zero lower radius closes the underside of a crown.
    fn layer(
        &mut self,
        bottom: Vec3,
        radii: [f32; 2],
        height: f32,
        sides: usize,
        yaw: f32,
        color: Vec3,
    ) {
        let top = bottom + Vec3::Y * height;
        let point = |i| {
            let (s, c) = (yaw + TAU * (i % sides) as f32 / sides as f32).sin_cos();
            Vec3::new(c, 0., s)
        };
        let mut a = point(0);
        for i in 1..=sides {
            let b = point(i);
            let tint = color * (0.95 + 0.05 * (i % 3) as f32);
            let p = bottom + a * radii[0];
            let q = bottom + b * radii[0];
            let r = top + a * radii[1];
            if radii[0] > 0. {
                self.face(p, r, q, tint);
            }
            if radii[1] > 0. {
                self.face(q, r, top + b * radii[1], tint);
            }
            a = b;
        }
    }
}

/// Use the same local axis and center as the new Rapier cylinder or sphere.
/// A separated trunk exposes a cross section instead of a buried root.
pub(super) fn released(mut obstacle: Obstacle, material: MaterialId) -> Mesh {
    obstacle.base = Vec3::NEG_Y * (obstacle.height * 0.5);
    let mut batch = Batch::default();
    obstacle_mesh(&mut batch, &obstacle, 0, material, true);
    batch.mesh()
}

fn obstacle_mesh(
    batch: &mut Batch,
    o: &Obstacle,
    lod: usize,
    material: MaterialId,
    released: bool,
) {
    let h = o.height;
    let r = o.radius;
    let angle = TAU * unit(mix(o.id));
    let sides = [8, 6, 4][lod];
    let value = 0.8 + 0.38 * unit(mix(o.id ^ 0x73b7));
    if o.kind == ObstacleKind::Boulder {
        let rock = if material == MaterialId::Sandstone {
            Vec3::new(0.55, 0.27, 0.105)
        } else {
            Vec3::new(0.21, 0.226, 0.23)
        } * value;
        let embed = if released { 0. } else { 0.22 };
        batch.layer(
            o.base - Vec3::Y * embed,
            [if released { 0. } else { 0.6 * r }, r],
            0.48 * h + embed,
            sides,
            angle,
            rock * 0.72,
        );
        batch.layer(
            o.base + Vec3::Y * (0.48 * h),
            [r, r * 0.68],
            0.39 * h,
            sides,
            angle,
            rock,
        );
        batch.layer(
            o.base + Vec3::Y * (0.87 * h),
            [r * 0.68, 0.],
            0.13 * h,
            sides,
            angle,
            rock * 1.2,
        );
        return;
    }
    let fir = o.kind == ObstacleKind::Fir;
    let bark = Vec3::new(0.168, 0.083, 0.042) * value;
    let embed = if released { 0. } else { 0.42 };
    if released {
        batch.layer(
            o.base,
            [0., r],
            0.,
            sides,
            angle,
            Vec3::new(0.61, 0.36, 0.16),
        );
    }
    batch.layer(
        o.base - Vec3::Y * embed,
        [r, r],
        0.6 * h + embed,
        sides,
        angle,
        bark,
    );
    let (tint, width, start) = if fir {
        (Vec3::new(0.038, 0.21, 0.135), 0.19, 0.26)
    } else {
        (Vec3::new(0.10, 0.275, 0.095), 0.225, 0.37)
    };
    let layers = if fir { [4, 3, 2][lod] } else { [3, 2, 1][lod] };
    for i in 0..layers {
        let t = i as f32 / layers as f32;
        let y = (start + t * (1. - start)) * h;
        let radius = width * h * (1. - 0.74 * t);
        let base = o.base + Vec3::Y * y;
        let yaw = angle + t * 1.3;
        let color = tint * value * (0.73 + t * 0.78);
        let length = (h - y).min(2.1 * (1. - start) * h / layers as f32);
        batch.layer(base, [radius, 0.], length, sides, yaw, color);
        if lod < 2 {
            batch.layer(
                base - Vec3::Y * (0.08 * radius),
                [0., radius],
                0.08 * radius,
                sides,
                yaw,
                color * 0.52,
            );
        }
    }
}

/// A small asymmetric tuft on a dry grass lattice point. Only half-open
/// owner cells produce blades, so shared borders receive no duplicate grass.
fn grass(batch: &mut Batch, base: Vec3, seed: u64) {
    let tint = Vec3::new(0.24, 0.405, 0.086) * (0.68 + unit(mix(seed)) * 0.59);
    let yaw = TAU * unit(seed);
    for i in 0..3 {
        let (s, c) = (yaw + i as f32 * 2.1).sin_cos();
        let origin = base + Vec3::new(c * 0.065, -0.032, s * 0.065);
        let edge = Vec3::new(-s, 0., c) * 0.047;
        let tip = origin
            + Vec3::new(
                c * 0.08,
                0.14 + 0.13 * unit(seed.rotate_left(i * 15)),
                s * 0.08,
            );
        batch.face(origin - edge, origin + edge, tip, tint);
        batch.face(origin + edge, origin - edge, tip, tint);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::ChunkCoord;

    fn positions(mesh: &Mesh) -> &[[f32; 3]] {
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
            .unwrap()
            .as_float3()
            .unwrap()
    }

    #[test]
    fn moving_meshes_pivot_about_the_collider_center_without_buried_roots() {
        use crate::obstacles::{Fixture, MAPPING_VERSION, SAPLING_ID, STONE_ID, add_fixtures};
        let world = WorldConfig::forest(12345);
        let config = ForestConfig {
            mapping_version: MAPPING_VERSION,
            fixture: Some(Fixture::Demo),
        };
        let mut data = world.chunk(ChunkCoord::at(Vec2::ZERO)).unwrap();
        add_fixtures(&config, &world, &mut data);
        for id in [SAPLING_ID, STONE_ID] {
            let obstacle = *data.obstacles.iter().find(|o| o.id == id).unwrap();
            let mesh = released(obstacle, obstacle.kind.material());
            let points = positions(&mesh);
            let half = obstacle.height * 0.5;
            let bottom = points.iter().map(|p| p[1]).reduce(f32::min).unwrap();
            let top = points.iter().map(|p| p[1]).reduce(f32::max).unwrap();
            assert!((bottom + half).abs() < 1e-5 && (top - half).abs() < 1e-5);
            assert!(points.contains(&[0., -half, 0.]));
            assert!(
                points
                    .iter()
                    .any(|p| { Vec3::from(*p).distance(Vec3::Y * half) < 1e-5 })
            );
        }
    }

    /// Count the triangles' actual boundary segments as well as their vertices.
    /// A single coarse edge skipping a shared point would leave a T-junction.
    fn edge(mesh: &Mesh, axis: usize, at: f32) -> Vec<(f32, f32, [f32; 3])> {
        let points = positions(mesh);
        let normals = mesh
            .attribute(Mesh::ATTRIBUTE_NORMAL)
            .unwrap()
            .as_float3()
            .unwrap();
        let mut rim = Vec::new();
        let indices = mesh.indices().unwrap().iter().collect::<Vec<_>>();
        let mut segments = 0;
        for tri in indices.as_chunks::<3>().0 {
            let [a, b, c] = tri.map(|i| Vec3::from(points[i]));
            assert!((b - a).cross(c - a).y > 0.);
            for i in 0..3 {
                let (a, b) = (points[tri[i]], points[tri[(i + 1) % 3]]);
                if a[axis] == at && b[axis] == at {
                    assert_eq!((a[2 - axis] - b[2 - axis]).abs(), 1.);
                    segments += 1;
                }
            }
        }
        assert_eq!(segments, N);
        for (p, n) in points.iter().zip(normals) {
            if p[axis] == at {
                rim.push((p[2 - axis], p[1], *n));
            }
        }
        assert_eq!(rim.len(), N + 1);
        rim.sort_by(|a, b| a.0.total_cmp(&b.0));
        rim
    }

    #[test]
    fn mixed_detail_edges_match_across_both_axes() {
        let config = WorldConfig::forest(12345);
        let ground = |x, z, lod| {
            build(
                &config.chunk(ChunkCoord { x, z }).unwrap(),
                lod,
                &config,
                None,
            )
            .0
        };
        let near = ground(-1, -1, 0);
        let mid = ground(0, -1, 1);
        let far = ground(-1, 0, 2);
        assert_eq!(edge(&near, 0, SIZE as f32), edge(&mid, 0, 0.));
        assert_eq!(edge(&near, 2, SIZE as f32), edge(&far, 2, 0.));
        assert!(far.indices().unwrap().len() < near.indices().unwrap().len());
    }

    #[test]
    fn water_faces_follow_the_wet_part_of_the_collision_grid() {
        let config = WorldConfig::forest(12345);
        let data = config.chunk(ChunkCoord { x: 0, z: -2 }).unwrap();
        let origin = data.coord.origin();
        for lod in 0..=2 {
            let water = build(&data, lod, &config, None).2.unwrap();
            for tri in positions(&water).as_chunks::<3>().0 {
                let [a, b, c] = tri.map(Vec3::from);
                assert!((b - a).cross(c - a).y > 0.);
                let p = (a + b + c) / 3.;
                let sample = config.sample(p.x + origin.x, p.z + origin.y);
                assert!((p.y - sample.water.unwrap_or(sample.height)).abs() < 1e-5);
                assert!(p.y >= sample.height - 1e-5);
            }
        }
    }
}
