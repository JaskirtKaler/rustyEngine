//! Synchronous simulation residency. No camera, render asset or wall-time
//! deadline participates in the decision to materialize a collider.
use super::{contacts::ColliderMaterial, robot::Rover, sensors::MAX_RANGE};
use crate::damage::{ApplyDamage, DamageConfig, DamageState, Detached};
use crate::obstacles::{self, ForestConfig, WorldEdits};
use crate::robotics::Robot;
use crate::world::{ChunkCoord, ChunkData, Environment, Obstacle, ObstacleKind, SIZE, WorldConfig};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use std::{
    collections::{BTreeMap, BTreeSet},
    time::{Duration, Instant},
};

const RETAIN_MARGIN: f32 = 12.0;
const LEAD: f32 = 6.0;

/// Bound the hull corners and rotating tires about the scanner, irrespective
/// of chassis orientation. Keep at least the original 2 m assembly margin,
/// plus 2 m for border-crossing obstacles and 2 m for motion during a tick.
fn required_radius(robot: &Robot, mount: Vec3) -> f32 {
    let hull = (mount.abs() + robot.hull_size * 0.5).length();
    let tire = robot.radius.hypot(robot.width * 0.5);
    let extent = robot
        .anchors
        .iter()
        .map(|anchor| anchor.distance(mount) + tire)
        .fold(hull, f32::max);
    MAX_RANGE + extent.max(2.) + 4.
}

#[derive(Component)]
pub struct GroundChunk(pub ChunkData);

#[derive(Component)]
// Keep a snapshot in compound order. A rebuild can shift any later index.
pub struct ObstacleBatch(pub ChunkCoord, pub Box<[Obstacle]>);

struct ForestSource<'a> {
    config: &'a WorldConfig,
    preset: &'a DamageConfig,
    edits: &'a WorldEdits,
}

/// A tile owns its two independent static entities. The ground entity holds
/// the canonical data. Removing a tile drops the samples with its colliders.
struct Resident {
    revision: usize,
    ground: Entity,
    obstacles: Option<Entity>,
}

#[derive(Resource, Default)]
pub struct PhysicsChunks {
    active: BTreeMap<ChunkCoord, Resident>,
    // A loose wheel or moving prop is still dynamic even when the rover drives away.
    pinned_tiles: BTreeSet<ChunkCoord>,
    source: Option<WorldConfig>,
    forest: Option<ForestConfig>,
    pub peak_chunks: usize,
    pub peak_colliders: usize,
    pub max_generation: Duration,
    pub max_update: Duration,
    pub generated: u64,
    /// Invalidate in-flight captures and recheck visual residency on every reset.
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
        source: ForestSource,
        center: Vec2,
        required: f32,
        lead: Vec2,
        reset: bool,
    ) {
        let start = Instant::now();
        let ForestSource {
            config,
            preset,
            edits,
        } = source;
        let forest = preset.forest().copied();
        let invalidate = self.source != Some(*config) || self.forest != forest;
        if reset || invalidate {
            self.pinned_tiles.clear();
            self.epoch += 1;
            self.source = Some(*config);
            self.forest = forest;
        }
        // On reset keep only matching static spawn tiles. Recreating those
        // repeatedly during a pause would queue removals until the next tick.
        let radius = Vec2::splat(if reset {
            required
        } else {
            required + RETAIN_MARGIN
        });
        let keep_min = ChunkCoord::at(center - radius);
        let keep_max = ChunkCoord::at(center + radius);
        self.active.retain(|coord, tile| {
            if !invalidate
                && tile.revision == edits.revision(*coord)
                && (self.pinned_tiles.contains(coord)
                    || (keep_min.x..=keep_max.x).contains(&coord.x)
                        && (keep_min.z..=keep_max.z).contains(&coord.z))
            {
                return true;
            }
            commands.entity(tile.ground).despawn();
            if let Some(props) = tile.obstacles {
                commands.entity(props).despawn();
            }
            false
        });

        let min = center - Vec2::splat(required);
        let max = center + Vec2::splat(required);
        let requested_min = min + lead.min(Vec2::ZERO);
        let requested_max = max + lead.max(Vec2::ZERO);
        let mut missing: Vec<_> = config
            .tiles(requested_min, requested_max)
            .chain(self.pinned_tiles.iter().copied())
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
        missing.dedup();
        for coord in missing {
            let started = Instant::now();
            let Some(data) = obstacles::static_chunk(preset, config, edits, coord) else {
                continue;
            };
            self.max_generation = self.max_generation.max(started.elapsed());
            self.generated += 1;
            self.active
                .insert(coord, materialize(commands, data, &source));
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
fn materialize(commands: &mut Commands, data: ChunkData, source: &ForestSource) -> Resident {
    let revision = source.edits.revision(data.coord);
    let origin = data.coord.origin();
    let center = data.coord.center();
    let obstacles = (!data.obstacles.is_empty()).then(|| {
        commands
            .spawn((
                ObstacleBatch(data.coord, data.obstacles.clone().into_boxed_slice()),
                ActiveHooks::MODIFY_SOLVER_CONTACTS,
                ColliderMaterial::Compound(
                    data.obstacles
                        .iter()
                        .map(|o| {
                            source.preset.forest().map_or_else(
                                || o.kind.material(),
                                |f| obstacles::profile(f, source.config, o).material,
                            )
                        })
                        .collect(),
                ),
                Collider::compound(data.obstacles.iter().map(obstacle_shape).collect()),
                Transform::from_xyz(origin.x, 0., origin.y),
            ))
            .id()
    });
    let ground = commands
        .spawn((
            heightfield(&data),
            ColliderMaterial::Terrain,
            GroundChunk(data),
            Friction::new(1.0),
            Transform::from_xyz(center.x, 0., center.y),
        ))
        .id();
    Resident {
        revision,
        ground,
        obstacles,
    }
}

pub(super) fn install(app: &mut App) {
    app.init_resource::<PhysicsChunks>()
        .add_systems(Startup, prepare_spawn)
        .add_systems(
            FixedUpdate,
            stream
                .after(ApplyDamage)
                .before(crate::sim_state::SimSet::Loads)
                .run_if(|config: Res<WorldConfig>| config.environment == Environment::Forest),
        );
}

/// Apply a different forest definition atomically, even during a pause.
pub(crate) fn check_source(
    config: Res<WorldConfig>,
    chunks: Res<PhysicsChunks>,
    preset: Res<DamageConfig>,
    mut control: ResMut<crate::sim_state::SimControl>,
) {
    if config.environment == Environment::Forest
        && chunks
            .source
            .is_some_and(|old| old != *config || chunks.forest != preset.forest().copied())
    {
        control.reset_requested = true;
    }
}

/// Also called during reset, before creating the next assembly.
pub(crate) fn prepare_spawn(
    mut commands: Commands,
    config: Res<WorldConfig>,
    robot: Res<Robot>,
    preset: Res<DamageConfig>,
    damage: Res<DamageState>,
    mut chunks: ResMut<PhysicsChunks>,
) {
    if config.environment == Environment::Forest {
        let mount = damage.lidar(&robot).translation;
        chunks.reconcile(
            &mut commands,
            ForestSource {
                config: &config,
                preset: &preset,
                edits: &damage.edits,
            },
            preset.spawn() + mount.xz(),
            required_radius(&robot, mount),
            Vec2::ZERO,
            true,
        );
    }
}

/// Run every fixed tick, including multiple ticks in the same display frame.
/// The complete square covers diagonal rays and an immediate reversal.
fn stream(
    mut commands: Commands,
    config: Res<WorldConfig>,
    robot: Res<Robot>,
    (preset, mut damage): (Res<DamageConfig>, ResMut<DamageState>),
    mut chunks: ResMut<PhysicsChunks>,
    rover: Single<(&Transform, &Velocity), With<Rover>>,
    debris: Query<&Transform, With<Detached>>,
) {
    // One small neighborhood per loose wheel covers seams, overhanging
    // obstacles and motion until the next 120 Hz residency check.
    chunks.pinned_tiles.clear();
    let margin = Vec2::splat(robot.radius.hypot(robot.width * 0.5) + 4.);
    for wheel in &debris {
        let center = wheel.translation.xz();
        chunks
            .pinned_tiles
            .extend(config.tiles(center - margin, center + margin));
    }
    if preset.forest().is_some() {
        damage.edits.activate();
        for prop in damage.edits.changes().filter(|c| c.is_moving()) {
            let p = prop.pose.translation.xz();
            chunks
                .pinned_tiles
                .extend(config.tiles(p - prop.margin(), p + prop.margin()));
        }
    }
    let (pose, velocity) = *rover;
    let mount = damage.lidar(&robot).translation;
    let sensor = pose.transform_point(mount).xz();
    let lead = (velocity.linear.xz() * 0.5).clamp_length_max(LEAD);
    chunks.reconcile(
        &mut commands,
        ForestSource {
            config: &config,
            preset: &preset,
            edits: &damage.edits,
        },
        sensor,
        required_radius(&robot, mount),
        lead,
        false,
    );
    if preset.forest().is_some() {
        damage.edits.sync(&mut commands, &chunks, &config);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physical_stream_covers_the_full_assembly_around_the_scanner() {
        let mut robot = Robot::default();
        let mut mount = robot.lidar.translation;
        assert_eq!(required_radius(&robot, mount), MAX_RANGE + 6.);
        mount.x = 2.;
        let offset = required_radius(&robot, mount);
        assert!(offset > MAX_RANGE + 6.);
        robot.hull_size.z = 6.;
        let longer = required_radius(&robot, mount);
        assert!(longer > offset);
        robot.anchors[0].z = -4.;
        assert!(required_radius(&robot, mount) > longer);
    }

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
