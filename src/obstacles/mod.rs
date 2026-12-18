//! W04 episode-local changes to an immutable forest. Identity is independent
//! of Rapier subshape indices, the rendering LOD and the current owner tile.
mod profile;
use crate::{
    damage::DamageConfig,
    materials::{Condition, MaterialId},
    world::{ChunkCoord, ChunkData, WorldConfig},
};
use bevy::prelude::*;
pub use profile::*;
use serde::Serialize;

/// Controlled surface strips in the clearing, outside the straight driving line.
pub fn patch(config: &ForestConfig, point: Vec2) -> Option<(MaterialId, Condition)> {
    if config.fixture.is_none() || !(4.0..7.0).contains(&point.x) || !(-6.0..6.0).contains(&point.y)
    {
        return None;
    }
    Some(if point.y >= 2. {
        (MaterialId::Grass, Condition::Wet)
    } else if point.y >= -2. {
        (MaterialId::Gravel, Condition::Dry)
    } else {
        (MaterialId::Mud, Condition::Wet)
    })
}

pub fn surface(
    preset: &DamageConfig,
    sample: crate::world::GroundSample,
    point: Vec3,
) -> (MaterialId, Condition) {
    if let Some(pair) = preset.forest().and_then(|config| patch(config, point.xz())) {
        return pair;
    }
    (sample.bed, sample.condition_at(point.y))
}

#[derive(Clone, Copy, Debug, Hash, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub struct ObstacleKey {
    pub home: ChunkCoord,
    pub id: u64,
}

mod edits;
pub(crate) use edits::record_poses;
pub use edits::{
    Change, ChangedProp, Decision, MAX_EDITS, MAX_MOVING, MAX_PER_TILE, Response, WorldEdits,
};

pub fn static_chunk(
    preset: &DamageConfig,
    world: &WorldConfig,
    edits: &WorldEdits,
    coord: ChunkCoord,
) -> Option<ChunkData> {
    let mut data = world.chunk(coord)?;
    if let Some(config) = preset.forest() {
        add_fixtures(config, world, &mut data);
        if edits.revision(coord) > 0 {
            data.obstacles.retain(|o| {
                edits
                    .get(ObstacleKey {
                        home: coord,
                        id: o.id,
                    })
                    .is_none()
            });
        }
    }
    Some(data)
}
