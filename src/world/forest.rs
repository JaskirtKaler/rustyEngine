//! Stateless forest source. Every lattice point is evaluated at its absolute
//! integer position. Only the finished geometry is relative to a chunk.
use super::*;

const LAKE_X: f64 = 48.0;
const FORD_Z: f64 = -42.0;
const MARKER: Vec2 = Vec2::new(8.6024, -0.25);
const CELL: i32 = 4; // metres per candidate, aligned to chunk boundaries

/// Feature tags keep the height, shoreline, canopy density and obstacle streams separate.
fn site(seed: u64, x: i64, z: i64) -> u64 {
    mix(mix(seed ^ x as u64) ^ z as u64)
}

fn unit(bits: u64) -> f64 {
    (bits >> 40) as f64 / 16_777_216.0
}

fn smooth(low: f64, high: f64, v: f64) -> f64 {
    let t = ((v - low) / (high - low)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn blend(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// Value noise with smooth derivatives at the lattice boundaries.
fn noise(seed: u64, x: f64, z: f64, period: f64) -> f64 {
    let (x, z) = (x / period, z / period);
    let (i, j) = (x.floor() as i64, z.floor() as i64);
    let u = smooth(0.0, 1.0, x - i as f64);
    let v = smooth(0.0, 1.0, z - j as f64);
    let row = |k| blend(unit(site(seed, i, k)), unit(site(seed, i + 1, k)), u);
    2.0 * blend(row(j), row(j + 1), v) - 1.0
}

/// Distance to either leg of the trail. The east spur overlooks the lake.
fn trail(x: f64, z: f64) -> f64 {
    let main = x.hypot(z - z.clamp(-128.0, 16.0));
    let spur = (x - x.clamp(0.0, LAKE_X)).hypot(z + 16.0);
    main.min(spur)
}

/// The channel descends towards +X, becoming level before meeting the lake.
/// A 12 m wide straight reach keeps both banks and wheel tracks level at the ford.
fn channel(seed: u64, x: f64) -> f64 {
    let meander = 5.0 * (x * 0.108).sin() + 4.0 * noise(seed ^ 3, x, 0.0, 25.0);
    FORD_Z + smooth(6.0, 19.0, x.abs()) * meander
}

/// Carve both water bodies from one signed shore distance. The potential
/// water surface stays below dry land, including valleys below lake elevation.
fn vertex(seed: u64, i: i64, j: i64) -> Vertex {
    let (x, z) = (i as f64, j as f64);
    let hills = 4.5 + 7.5 * noise(seed ^ 1, x, z, 68.0) + 1.8 * noise(seed ^ 2, x, z, 22.0);
    let road = trail(x, z);
    let clearing = x.hypot(z - 6.0);
    let road_height = 2.4 + 1.25 * smooth(8.0, 24.0, (z - 6.0).abs()) * ((z + 8.0) / 17.0).sin();
    let wild = smooth(3.0, 23.0, road) * smooth(11.0, 24.0, clearing);
    let upland = blend(road_height, hills, wild);

    let stream = ((z - channel(seed, x)).abs() - 3.0)
        .max(x - 43.0)
        .max(-188.0 - x);
    let lake = ((x - LAKE_X) * 0.9).hypot(z - FORD_Z) - 18.0 + 2.6 * noise(seed ^ 4, x, z, 11.0);
    let shore = stream.min(lake);
    let level = 0.18 * (1.0 - smooth(6.0, 23.0, x)) + 2.4 * smooth(6.0, 188.0, -x);
    let depth = 0.14 + 0.74 * smooth(5.0, 15.0, x.abs()) + 2.0 * smooth(0.0, 12.0, -lake);
    let bank = blend(level, upland.max(level + 0.8), smooth(0.0, 16.0, shore));
    let height = if shore < 0.0 {
        level - depth * smooth(0.0, 3.0, -shore)
    } else {
        blend(bank, upland, smooth(13.0, 26.0, shore))
    };
    let material = if shore < 2.0 {
        SurfaceType::Mud
    } else if road <= 2.0 {
        SurfaceType::Dirt
    } else {
        SurfaceType::Grass
    };
    Vertex {
        height: height as f32,
        water: if shore > 2.0 {
            level.min(height - 0.25)
        } else {
            level
        } as f32,
        normal: Vec3::Y, // Replaced by a central difference for shading.
        material,
    }
}

/// Match Rapier's default heightfield diagonal from (0,1) to (1,0).
/// Tire contact uses the supporting triangle's face normal.
fn triangle(fx: f32, fz: f32, get: impl Fn(usize, usize) -> Vertex) -> GroundSample {
    // Start at the right angle of the triangle and follow its X and Z legs.
    let corner = usize::from(fx + fz > 1.0);
    let a = get(corner, corner);
    let b = get(1 - corner, corner);
    let c = get(corner, 1 - corner);
    let sx = fx - corner as f32;
    let sz = fz - corner as f32;
    let sign = if corner == 0 { 1.0 } else { -1.0 };
    let gx = (b.height - a.height) * sign;
    let gz = (c.height - a.height) * sign;
    let height = a.height + sx * gx + sz * gz;
    let water = a.water + sign * (sx * (b.water - a.water) + sz * (c.water - a.water));
    let nearest = if sx.abs() > 0.5 {
        b
    } else if sz.abs() > 0.5 {
        c
    } else {
        a
    };
    GroundSample {
        height,
        normal: Vec3::new(-gx, 1.0, -gz).normalize(),
        water: (water > height).then_some(water),
        material: if water > height {
            SurfaceType::Mud
        } else {
            nearest.material
        },
    }
}

/// Evaluate only the three supporting vertices. No chunk allocation or lookup.
pub(super) fn sample(config: &WorldConfig, x: f32, z: f32) -> GroundSample {
    let (i, j) = (x.floor(), z.floor());
    let seed = config.key();
    triangle(x - i, z - j, |dx, dz| {
        vertex(seed, i as i64 + dx as i64, j as i64 + dz as i64)
    })
}

/// Each 4 m cell owns one possible obstacle. Jitter keeps its center strictly
/// inside the cell and leaves at least 2.2 m between adjacent centers.
fn obstacles(seed: u64, ox: i64, oz: i64, at: impl Fn(usize, usize) -> Vertex) -> Vec<Obstacle> {
    let mut items = Vec::new();
    for x in (0..SIZE).step_by(CELL as usize) {
        for z in (0..SIZE).step_by(CELL as usize) {
            let ix = ox + i64::from(x);
            let iz = oz + i64::from(z);
            let id = site(seed ^ 5, ix, iz);
            // The tall fir straddles Z=0, but only the cell to its north owns it.
            let marker = (ix, iz) == (8, -4);
            let offset = |tag| (1.1 + 1.8 * unit(mix(id ^ tag))) as f32;
            let local = if marker {
                Vec2::new(MARKER.x, MARKER.y + SIZE as f32)
            } else {
                Vec2::new(x as f32 + offset(1), z as f32 + offset(2))
            };
            let px = ox as f64 + f64::from(local.x);
            let pz = oz as f64 + f64::from(local.y);
            if !marker
                && (trail(px, pz) < 4.0
                    || px.hypot(pz - 6.0) < 10.5
                    || (px - f64::from(MARKER.x)).hypot(pz - f64::from(MARKER.y)) < 3.5)
            {
                continue;
            }
            let ground = triangle(local.x.fract(), local.y.fract(), |dx, dz| {
                at(local.x as usize + dx, local.y as usize + dz)
            });
            if ground.water.is_some() || ground.normal.y < 0.87 {
                continue;
            }
            let scale = unit(mix(id ^ 3)) as f32;
            let damp = ground.material == SurfaceType::Mud;
            let rock_chance = if damp || ground.normal.y < 0.96 {
                0.20
            } else {
                0.07
            };
            let (kind, radius, height) = if marker {
                (ObstacleKind::Fir, 0.50, 13.0)
            } else if unit(mix(id ^ 4)) < rock_chance {
                let radius = 0.33 + 0.72 * scale;
                (ObstacleKind::Boulder, radius, radius * 2.0)
            } else {
                let stand = noise(seed ^ 6, px, pz, 26.0);
                if damp || unit(mix(id ^ 5)) > 0.84 * smooth(-0.42, 0.40, stand) {
                    continue;
                }
                let species = if id & 1 == 0 {
                    ObstacleKind::Pine
                } else {
                    ObstacleKind::Fir
                };
                (species, 0.18 + 0.21 * scale, 5.0 + 6.0 * scale)
            };
            items.push(Obstacle {
                id,
                kind,
                base: Vec3::new(local.x, ground.height, local.y),
                radius,
                height,
            });
        }
    }
    items
}

/// Sample a one-metre halo to give both owners of each shared vertex the
/// same smooth normal. The halo is discarded before the chunk becomes resident.
pub(super) fn generate(config: &WorldConfig, coord: ChunkCoord) -> ChunkData {
    let seed = config.key();
    let ox = i64::from(coord.x) * i64::from(SIZE);
    let oz = i64::from(coord.z) * i64::from(SIZE);
    let width = SIZE as usize + 1;
    let halo: Vec<_> = (-1..=SIZE + 1)
        .flat_map(|i| {
            (-1..=SIZE + 1).map(move |j| vertex(seed, ox + i64::from(i), oz + i64::from(j)))
        })
        .collect();
    let point = |x: usize, z: usize| halo[x * (width + 2) + z];
    let mut vertices = Vec::with_capacity(width * width);
    for x in 1..=width {
        for z in 1..=width {
            let dx = point(x - 1, z).height - point(x + 1, z).height;
            let dz = point(x, z - 1).height - point(x, z + 1).height;
            vertices.push(Vertex {
                normal: Vec3::new(dx, 2.0, dz).normalize(),
                ..point(x, z)
            });
        }
    }
    let obstacles = obstacles(seed, ox, oz, |x, z| point(x + 1, z + 1));
    ChunkData {
        coord,
        vertices,
        obstacles,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn shared_edges_include_identical_shading_normals_and_water() {
        let config = WorldConfig::forest(12345);
        for (x, z) in [(-1, -2), (0, -2), (1000, -1000)] {
            let center = generate(&config, ChunkCoord { x, z });
            let east = generate(&config, ChunkCoord { x: x + 1, z });
            let south = generate(&config, ChunkCoord { x, z: z + 1 });
            for i in 0..=SIZE as usize {
                assert_eq!(center.vertex(SIZE as usize, i), east.vertex(0, i));
                assert_eq!(center.vertex(i, SIZE as usize), south.vertex(i, 0));
            }
        }
    }

    #[test]
    fn spawn_and_dry_spur_lead_to_a_shallow_ford_and_level_lake() {
        for seed in [0, 12345, u64::MAX] {
            let config = WorldConfig::forest(seed);
            for x in -2..=2 {
                for z in 4..=8 {
                    let ground = sample(&config, x as f32, z as f32);
                    assert_eq!(ground.height, 2.4);
                    assert_eq!(ground.normal, Vec3::Y);
                    assert_eq!(ground.water, None);
                }
            }
            for x in 0..=48 {
                assert!(sample(&config, x as f32, -16.0).water.is_none());
            }
            let ford = sample(&config, 0.0, FORD_Z as f32);
            assert_eq!(ford.material, SurfaceType::Mud);
            assert!((ford.water.unwrap() - ford.height - 0.14).abs() < 1.0e-5);
            let mut last = f32::INFINITY;
            for step in -720..=192 {
                let x = f64::from(step) * 0.25;
                let z = channel(config.key(), x);
                let water = sample(&config, x as f32, z as f32).water.unwrap();
                assert!(water <= last + 1.0e-6);
                last = water;
            }
            for x in 32..=64 {
                assert_eq!(sample(&config, x as f32, -42.0).water, Some(0.0));
            }
        }
    }

    #[test]
    fn shuffled_generation_reproduces_each_object_and_border_owner() {
        let config = WorldConfig::forest(12345);
        let mut ids = HashSet::new();
        let mut marker_count = 0;
        let original: Vec<_> = config
            .tiles(Vec2::splat(-70.0), Vec2::splat(70.0))
            .map(|coord| generate(&config, coord))
            .collect();
        let mut shuffled: Vec<_> = original.iter().collect();
        shuffled.sort_by_key(|chunk| site(42, i64::from(chunk.coord.x), i64::from(chunk.coord.z)));
        for chunk in shuffled {
            let replay = generate(&config, chunk.coord);
            assert_eq!(&replay, chunk);
            for obstacle in &chunk.obstacles {
                let p = obstacle.base.xz() + chunk.coord.origin();
                assert_eq!(ChunkCoord::at(p), chunk.coord);
                assert!(ids.insert(obstacle.id));
                assert!(trail(f64::from(p.x), f64::from(p.y)) > 3.99);
                assert!((sample(&config, p.x, p.y).height - obstacle.base.y).abs() < 1.0e-5);
                if p == MARKER {
                    marker_count += 1;
                }
            }
        }
        assert_eq!(marker_count, 1);
        let origin = ChunkCoord { x: 0, z: 0 };
        let chunk = generate(&config, origin);
        for changed in [
            WorldConfig::forest(11),
            WorldConfig {
                version: config.version + 1,
                ..config
            },
        ] {
            let other = generate(&changed, origin);
            assert_ne!(chunk.vertices, other.vertices);
            assert_ne!(chunk.obstacles, other.obstacles);
        }
    }
}
