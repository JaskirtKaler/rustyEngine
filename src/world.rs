//! The simulation and viewer can request the same world data independently.
//! Nothing in this module depends on the renderer, an ECS entity ID or a clock.
mod forest;

use crate::{
    materials::{Condition, MaterialId},
    plugins::terrain,
    sim_state::SurfaceType,
};
use bevy::prelude::*;

pub const SIZE: i32 = 32;
pub const VERSION: u32 = 1;
pub const SPAWN: Vec2 = Vec2::new(0.0, 6.0);

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Environment {
    #[default]
    Track,
    Forest,
}

/// Absolute signed address. Each tile owns its minimum X and Z boundaries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize)]
pub struct ChunkCoord {
    pub x: i32,
    pub z: i32,
}

impl ChunkCoord {
    pub fn at(point: Vec2) -> Self {
        let p = (point / SIZE as f32).floor().as_ivec2();
        Self { x: p.x, z: p.y }
    }

    pub fn origin(self) -> Vec2 {
        Vec2::new(self.x as f32, self.z as f32) * SIZE as f32
    }

    pub fn center(self) -> Vec2 {
        self.origin() + Vec2::splat(SIZE as f32 * 0.5)
    }

    /// Minimum squared distance to the closed tile footprint.
    pub fn distance_squared(self, point: Vec2) -> f32 {
        let delta = (self.center() - point).abs() - Vec2::splat(SIZE as f32 * 0.5);
        delta.max(Vec2::ZERO).length_squared()
    }
}

/// Inclusive bounds for a future finite tile source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChunkBounds {
    pub min: ChunkCoord,
    pub max: ChunkCoord,
}

#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct WorldConfig {
    pub environment: Environment,
    pub seed: u64,
    pub version: u32,
    pub bounds: Option<ChunkBounds>,
}

impl Default for WorldConfig {
    fn default() -> Self {
        Self {
            environment: Environment::Track,
            seed: 12345,
            version: VERSION,
            bounds: None,
        }
    }
}

impl WorldConfig {
    pub(crate) fn key(&self) -> u64 {
        mix(self.seed ^ mix(u64::from(self.version)))
    }

    pub fn forest(seed: u64) -> Self {
        Self {
            environment: Environment::Forest,
            seed,
            ..default()
        }
    }

    /// Test availability before queuing work. An absent address is terminal.
    pub fn contains(&self, coord: ChunkCoord) -> bool {
        self.environment == Environment::Forest
            && self.bounds.is_none_or(|b| {
                (b.min.x..=b.max.x).contains(&coord.x) && (b.min.z..=b.max.z).contains(&coord.z)
            })
    }

    /// Pure tile source. The fixed track retains its original single heightfield.
    pub fn chunk(&self, coord: ChunkCoord) -> Option<ChunkData> {
        self.contains(coord).then(|| forest::generate(self, coord))
    }

    /// Resolve the bed and any water independently, even at a wet bank.
    pub fn sample(&self, x: f32, z: f32) -> GroundSample {
        match self.environment {
            Environment::Forest => forest::sample(self, x, z),
            Environment::Track => {
                let (height, normal) = terrain::ground_at(x, z);
                let material = terrain::surface_at(x, z);
                GroundSample::new(
                    height,
                    normal,
                    material,
                    (material == SurfaceType::Water).then_some(terrain::WATER_LEVEL),
                )
            }
        }
    }

    /// Candidate addresses in a closed rectangle, ordered by X then Z.
    pub(crate) fn tiles(&self, min: Vec2, max: Vec2) -> impl Iterator<Item = ChunkCoord> {
        let (lo, hi) = (ChunkCoord::at(min), ChunkCoord::at(max));
        (lo.x..=hi.x)
            .flat_map(move |x| (lo.z..=hi.z).map(move |z| ChunkCoord { x, z }))
            .filter(|&coord| self.contains(coord))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FluidLayer {
    pub material: MaterialId,
    /// Free surface elevation in metres, in the same frame as the bed.
    pub level: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundSample {
    pub height: f32,
    pub normal: Vec3,
    pub bed: MaterialId,
    pub fluid: Option<FluidLayer>,
    /// Legacy display and sampling fields. Physics uses `bed` and `fluid`.
    pub water: Option<f32>,
    pub material: SurfaceType,
}

impl GroundSample {
    fn new(height: f32, normal: Vec3, material: SurfaceType, water: Option<f32>) -> Self {
        Self {
            height,
            normal,
            bed: MaterialId::bed(material),
            fluid: water.map(|level| FluidLayer {
                material: MaterialId::Freshwater,
                level,
            }),
            water,
            material,
        }
    }

    pub fn fluid_depth(self) -> f32 {
        self.fluid.map_or(0., |f| (f.level - self.height).max(0.))
    }

    pub fn condition_at(self, y: f32) -> Condition {
        if self.fluid.is_some_and(|f| y < f.level) {
            Condition::Wet
        } else {
            Condition::Dry
        }
    }
}

/// Shared shading normals use a one-sample halo. The water plane is below
/// the bed on dry land, so intersecting the two gives continuous shorelines.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vertex {
    pub height: f32,
    pub normal: Vec3,
    pub water: f32,
    pub material: SurfaceType,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ObstacleKind {
    Pine,
    Fir,
    Boulder,
}

impl ObstacleKind {
    pub fn material(self) -> MaterialId {
        match self {
            Self::Pine => MaterialId::Pine,
            Self::Fir => MaterialId::Fir,
            Self::Boulder => MaterialId::Granite,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Obstacle {
    pub id: u64,
    pub kind: ObstacleKind,
    /// Chunk-local X and Z, absolute Y. Radius describes the solid trunk or rock.
    pub base: Vec3,
    pub radius: f32,
    pub height: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ChunkData {
    pub coord: ChunkCoord,
    pub vertices: Vec<Vertex>,
    pub obstacles: Vec<Obstacle>,
}

impl ChunkData {
    pub fn vertex(&self, x: usize, z: usize) -> Vertex {
        self.vertices[x * (SIZE as usize + 1) + z]
    }
}

/// SplitMix64 permutation with explicit wrapping arithmetic in every profile.
pub fn mix(value: u64) -> u64 {
    let mut x = value.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_open_tiles_and_finite_bounds() {
        for (x, expected) in [
            (-32.01, -2),
            (-32., -1),
            (-0.01, -1),
            (0., 0),
            (31.99, 0),
            (32., 1),
        ] {
            assert_eq!(
                ChunkCoord::at(Vec2::splat(x)),
                ChunkCoord {
                    x: expected,
                    z: expected
                }
            );
        }
        let origin = ChunkCoord::at(Vec2::ZERO);
        let config = WorldConfig {
            bounds: Some(ChunkBounds {
                min: origin,
                max: origin,
            }),
            ..WorldConfig::forest(12345)
        };
        assert_eq!(
            config
                .tiles(Vec2::splat(-100.), Vec2::splat(100.))
                .collect::<Vec<_>>(),
            vec![origin]
        );
        assert!(config.chunk(ChunkCoord { x: -1, z: 0 }).is_none());
    }
}
