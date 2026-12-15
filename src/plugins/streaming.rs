//! Synchronous simulation residency. No camera, render asset or wall-time
//! deadline participates in the decision to materialize a collider.
use super::{
    robot::{LIDAR_MOUNT, Rover},
    sensors::MAX_RANGE,
};
use crate::world::{
    ChunkCoord, ChunkData, Environment, Obstacle, ObstacleKind, SIZE, SPAWN, WorldConfig,
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use std::{
    collections::BTreeMap,
    time::{Duration, Instant},
};

// Two metres cover the swept hull and scanner mount, another two cover
// border-crossing rocks, and two allow for motion during a 1/120 s tick.
// The nominal wheel speed is 4.8 m/s. Also prefetch up to 6 m ahead.
const REQUIRED: f32 = MAX_RANGE + 6.0;
const KEEP: f32 = REQUIRED + 12.0;
const LEAD: f32 = 6.0;

#[derive(Component)]
pub struct GroundChunk(pub ChunkData);

#[derive(Component)]
pub struct ObstacleBatch(pub ChunkCoord);

/// A tile owns its two independent static entities. The ground entity holds
/// the canonical data. Removing a tile drops the samples with its colliders.
struct Resident {
    ground: Entity,
    obstacles: Option<Entity>,
}

#[derive(Resource, Default)]
pub struct PhysicsChunks {
    active: BTreeMap<ChunkCoord, Resident>,
    source: Option<WorldConfig>,
    pub peak_chunks: usize,
    pub peak_colliders: usize,
    pub max_generation: Duration,
    pub max_update: Duration,
    pub generated: u64,
    /// Viewer caches use the epoch to invalidate even a reset at the same pose.
    pub epoch: u64,
}

impl PhysicsChunks {
    pub fn len(&self) -> usize {
        self.active.len()
    }
    pub fn is_empty(&self) -> bool {
        self.active.is_empty()
    }
    pub fn contains(&self, coord: ChunkCoord) -> bool {
        self.active.contains_key(&coord)
    }
    pub fn colliders(&self) -> usize {
        self.len()
            + self
                .active
                .values()
                .filter(|c| c.obstacles.is_some())
                .count()
    }

    /// Reconcile the active set at an explicit simulation boundary. Required
    /// tiles are generated and installed as a single deferred-command batch.
    fn reconcile(
        &mut self,
        commands: &mut Commands,
        config: &WorldConfig,
        center: Vec2,
        lead: Vec2,
        reset: bool,
    ) {
        let start = Instant::now();
        let invalidate = self.source != Some(*config);
        if reset || invalidate {
            self.epoch += 1;
            self.source = Some(*config);
        }
        // On reset keep only matching static spawn tiles. Recreating those
        // repeatedly during a pause would queue removals until the next tick.
        let radius = Vec2::splat(if reset { REQUIRED } else { KEEP });
        let keep_min = ChunkCoord::at(center - radius);
        let keep_max = ChunkCoord::at(center + radius);
        self.active.retain(|coord, tile| {
            if !invalidate
                && (keep_min.x..=keep_max.x).contains(&coord.x)
                && (keep_min.z..=keep_max.z).contains(&coord.z)
            {
                return true;
            }
            commands.entity(tile.ground).despawn();
            if let Some(props) = tile.obstacles {
                commands.entity(props).despawn();
            }
            false
        });

        let min = center - Vec2::splat(REQUIRED);
        let max = center + Vec2::splat(REQUIRED);
        let mut missing: Vec<_> = config
            .tiles(min + lead.min(Vec2::ZERO), max + lead.max(Vec2::ZERO))
            .filter(|c| !self.contains(*c))
            .collect();
        // Tie-break by signed coordinate. Neither allocation order nor camera
        // motion influences the order of new colliders within the tick.
        let required_min = ChunkCoord::at(min);
        let required_max = ChunkCoord::at(max);
        let prefetch = |c: &ChunkCoord| {
            !(required_min.x..=required_max.x).contains(&c.x)
                || !(required_min.z..=required_max.z).contains(&c.z)
        };
        missing.sort_by(|a, b| {
            prefetch(a)
                .cmp(&prefetch(b))
                .then_with(|| {
                    a.distance_squared(center)
                        .total_cmp(&b.distance_squared(center))
                })
                .then(a.cmp(b))
        });
        for coord in missing {
            let started = Instant::now();
            let Some(data) = config.chunk(coord) else {
                continue;
            };
            self.max_generation = self.max_generation.max(started.elapsed());
            self.generated += 1;
            self.active.insert(coord, materialize(commands, data));
        }
        self.peak_chunks = self.peak_chunks.max(self.len());
        self.peak_colliders = self.peak_colliders.max(self.colliders());
        self.max_update = self.max_update.max(start.elapsed());
    }
}

fn obstacle_shape(o: &Obstacle) -> (Vec3, Quat, Collider) {
    let (shape, center_y) = match o.kind {
        ObstacleKind::Boulder => (Collider::ball(o.radius), o.radius),
        ObstacleKind::Pine | ObstacleKind::Fir => {
            (Collider::cylinder(o.height * 0.5, o.radius), o.height * 0.5)
        }
    };
    (o.base + Vec3::Y * center_y, Quat::IDENTITY, shape)
}

fn heightfield(data: &ChunkData) -> Collider {
    let side = SIZE as usize + 1;
    Collider::heightfield_with_flags(
        data.vertices.iter().map(|v| v.height).collect(),
        side,
        side,
        Vec3::new(SIZE as f32, 1.0, SIZE as f32),
        HeightFieldFlags::FIX_INTERNAL_EDGES,
    )
}

// Standalone colliders are static. A redundant fixed body would queue mass
// updates whose target can be evicted before Rapier writes them back.
fn materialize(commands: &mut Commands, data: ChunkData) -> Resident {
    let origin = data.coord.origin();
    let center = data.coord.center();
    let obstacles = (!data.obstacles.is_empty()).then(|| {
        commands
            .spawn((
                ObstacleBatch(data.coord),
                Collider::compound(data.obstacles.iter().map(obstacle_shape).collect()),
                Transform::from_xyz(origin.x, 0., origin.y),
            ))
            .id()
    });
    let ground = commands
        .spawn((
            heightfield(&data),
            GroundChunk(data),
            Friction::new(1.0),
            Transform::from_xyz(center.x, 0., center.y),
        ))
        .id();
    Resident { ground, obstacles }
}

pub(super) fn install(app: &mut App) {
    app.init_resource::<PhysicsChunks>()
        .add_systems(Startup, prepare_spawn)
        .add_systems(
            FixedUpdate,
            stream
                .before(crate::sim_state::SimSet::Loads)
                .run_if(|config: Res<WorldConfig>| config.environment == Environment::Forest),
        );
}

/// Apply a different forest definition atomically, even during a pause.
pub(crate) fn check_source(
    config: Res<WorldConfig>,
    chunks: Res<PhysicsChunks>,
    mut control: ResMut<crate::sim_state::SimControl>,
) {
    if config.environment == Environment::Forest && chunks.source.is_some_and(|old| old != *config)
    {
        control.reset_requested = true;
    }
}

/// Also called during reset, before creating the next assembly.
pub(crate) fn prepare_spawn(
    mut commands: Commands,
    config: Res<WorldConfig>,
    mut chunks: ResMut<PhysicsChunks>,
) {
    if config.environment == Environment::Forest {
        chunks.reconcile(&mut commands, &config, SPAWN, Vec2::ZERO, true);
    }
}

/// Run every fixed tick, including multiple ticks in the same display frame.
/// The complete square covers diagonal rays and an immediate reversal.
fn stream(
    mut commands: Commands,
    config: Res<WorldConfig>,
    mut chunks: ResMut<PhysicsChunks>,
    rover: Single<(&Transform, &Velocity), With<Rover>>,
) {
    let (pose, velocity) = *rover;
    let sensor = pose.transform_point(LIDAR_MOUNT).xz();
    let lead = (velocity.linear.xz() * 0.5).clamp_length_max(LEAD);
    chunks.reconcile(&mut commands, &config, sensor, lead, false);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn query_and_rapier_match_both_triangles_and_negative_chunks() {
        let cfg = WorldConfig::forest(12345);
        for (x, z) in [(-1, -2), (0, -2), (1, -2), (12, 13), (-256, 255)] {
            let coord = ChunkCoord { x, z };
            let floor = heightfield(&cfg.chunk(coord).unwrap());
            let center = coord.center();
            for local in [
                Vec2::new(0.25, 0.125),
                Vec2::new(18.875, 22.75),
                Vec2::new(31.75, 31.875),
            ] {
                let p = coord.origin() + local;
                let hit = floor
                    .cast_ray_and_get_normal(
                        Vec3::new(center.x, 0., center.y),
                        Quat::IDENTITY,
                        Vec3::new(p.x, 100., p.y),
                        Vec3::NEG_Y,
                        200.,
                        true,
                    )
                    .unwrap();
                let s = cfg.sample(p.x, p.y);
                assert!((s.height - hit.point.y).abs() < 0.0001, "{p} {s:?} {hit:?}");
                assert!(s.normal.dot(hit.normal) > 0.9999);
            }
        }
    }
}
