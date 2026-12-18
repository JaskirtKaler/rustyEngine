//! One arena per episode, sorted by immutable (home tile, generator ID).
//! World seed, version and fixture belong to the episode. Never key a saved
//! pose by its current tile, a transient compound index or a Rapier handle.
use super::{Geometry, ObstacleKey, Profile};
use crate::{
    WorldConfig,
    damage::{DamageState, Impact},
    plugins::{contacts::ColliderMaterial, streaming::PhysicsChunks},
    world::{ChunkCoord, Obstacle},
};
use bevy::prelude::*;
use bevy_rapier3d::prelude::*;
use serde::Serialize;

pub const MAX_MOVING: usize = 16;
pub const MAX_EDITS: usize = 1024;
pub const MAX_PER_TILE: usize = 64;
const MAX_BYTES: usize = 1024 * 1024;

/// Present on exactly one loaded replacement, including a sleeping stone
/// restored as a standalone static collider after a long absence.
#[derive(Component)]
pub struct ChangedProp(pub ObstacleKey);

#[derive(Clone, Copy, Debug, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Response {
    Restrained,
    BelowLimit,
    Released,
    Reawakened,
    Moving,
    MovingLimit,
    TileLimit,
    EpisodeLimit,
}

#[derive(Clone, Copy, Debug, Serialize, PartialEq)]
pub struct Decision {
    pub profile: Profile,
    pub response: Response,
    pub effective_tick: Option<u64>,
}

pub struct Change {
    pub key: ObstacleKey,
    pub obstacle: Obstacle,
    /// World-space center, never the local base used by the generator.
    pub pose: Transform,
    pub profile: Profile,
    pub event_id: u64,
    pub effective_tick: u64,
    moving: bool,
    quiet_ticks: u32,
    /// A handle exists only for the part of the episode spent in range.
    resident: Option<(Entity, bool)>,
}

impl Change {
    pub fn current_tile(&self) -> ChunkCoord {
        ChunkCoord::at(self.pose.translation.xz())
    }

    pub fn is_moving(&self) -> bool {
        self.moving
    }
    pub fn is_loaded(&self) -> bool {
        self.resident.is_some()
    }

    // Cover the complete rotating shape, including a log lying across a seam.
    pub(crate) fn margin(&self) -> Vec2 {
        Vec2::splat(self.obstacle.radius.hypot(self.obstacle.height * 0.5) + 4.)
    }

    // Rapier uses the maximum extent for drift in every direction. A thin
    // stem can jitter about its long axis indefinitely. Bound the actual
    // translation, tip swing and roll at the bark over 0.6 seconds.
    fn rested_trunk(&mut self, pose: &Transform, velocity: &Velocity) -> bool {
        if !matches!(self.profile.geometry, Geometry::Trunk { .. }) {
            return false;
        }
        let axis = pose.rotation * Vec3::Y;
        let swing = velocity.angular.cross(axis).length() * self.obstacle.height * 0.5;
        let rim = velocity.angular.length() * self.obstacle.radius;
        if velocity.linear.length() + swing + rim < 0.10 {
            self.quiet_ticks += 1;
        } else {
            self.quiet_ticks = 0;
        }
        self.quiet_ticks >= crate::sim_state::HZ * 3 / 5
    }

    fn spawn(&self, commands: &mut Commands, velocity: Velocity) -> Entity {
        let radius = self.obstacle.radius;
        let shape = match self.profile.geometry {
            Geometry::Sphere => Collider::ball(radius),
            Geometry::Trunk { .. } => Collider::cylinder(self.obstacle.height * 0.5, radius),
        };
        let mut entity = commands.spawn((
            ChangedProp(self.key),
            shape,
            self.pose,
            ColliderMaterial::Solid(self.profile.material),
            ActiveHooks::MODIFY_SOLVER_CONTACTS,
            Friction::new(0.65),
        ));
        if self.moving {
            entity.insert((
                RigidBody::Dynamic,
                ColliderMassProperties::Mass(self.profile.mass_kg),
                velocity,
                Sleeping {
                    time_until_sleep: 0.6,
                    ..default()
                },
                // Synthetic rolling and air losses keep dropped bodies local.
                Damping {
                    linear_damping: 0.9,
                    angular_damping: 1.5,
                },
                Ccd::enabled(),
            ));
        }
        entity.id()
    }
}

struct Release {
    key: ObstacleKey,
    obstacle: Obstacle,
    profile: Profile,
    velocity: Velocity,
    event_id: u64,
    tick: u64,
}

#[derive(Default)]
pub struct WorldEdits {
    changes: Vec<Change>,
    pending: Vec<Release>,
    pub saturated: u64,
    pub peak_moving: usize,
    pub peak_loaded: usize,
}

// Vec capacities start at powers of two and never grow beyond the fixed
// admission limits. Include the collection headers in this storage budget.
const _: () = assert!(
    size_of::<WorldEdits>() + MAX_EDITS * size_of::<Change>() + MAX_MOVING * size_of::<Release>()
        <= MAX_BYTES
);

impl WorldEdits {
    pub fn changes(&self) -> impl ExactSizeIterator<Item = &Change> {
        self.changes.iter()
    }

    pub fn get(&self, key: ObstacleKey) -> Option<&Change> {
        self.changes
            .binary_search_by_key(&key, |c| c.key)
            .ok()
            .map(|i| &self.changes[i])
    }

    pub fn revision(&self, coord: ChunkCoord) -> usize {
        self.changes.partition_point(|c| c.key.home <= coord)
            - self.changes.partition_point(|c| c.key.home < coord)
    }

    pub fn moving(&self) -> usize {
        self.changes.iter().filter(|c| c.moving).count()
    }
    pub fn loaded(&self) -> usize {
        self.changes.iter().filter(|c| c.is_loaded()).count()
    }
    pub fn pending(&self) -> usize {
        self.pending.len()
    }
    pub fn bytes(&self) -> usize {
        size_of::<Self>()
            + self.changes.capacity() * size_of::<Change>()
            + self.pending.capacity() * size_of::<Release>()
    }

    /// Reserve the next fixed tick's budget in stable impact order. Updating
    /// both streams immediately would invalidate subshape indices mid-reduce.
    pub(crate) fn plan(
        &mut self,
        spec: Profile,
        key: ObstacleKey,
        obstacle: Obstacle,
        event: &Impact,
    ) -> Decision {
        let old = self.get(key);
        let response = if spec.limit_ns.is_none() {
            Response::Restrained
        } else if self.pending.iter().any(|p| p.key == key) || old.is_some_and(|c| c.moving) {
            Response::Moving
        } else if old.is_none()
            && spec
                .limit_ns
                .is_some_and(|limit| event.normal_impulse_ns < limit)
        {
            Response::BelowLimit
        } else if self.moving() + self.pending.len() >= MAX_MOVING {
            Response::MovingLimit
        } else if old.is_none()
            && self.changes.len()
                + self
                    .pending
                    .iter()
                    .filter(|p| self.get(p.key).is_none())
                    .count()
                >= MAX_EDITS
        {
            Response::EpisodeLimit
        } else if old.is_none()
            && self.revision(key.home)
                + self
                    .pending
                    .iter()
                    .filter(|p| p.key.home == key.home && self.get(p.key).is_none())
                    .count()
                >= MAX_PER_TILE
        {
            Response::TileLimit
        } else {
            let response = if old.is_some() {
                Response::Reawakened
            } else {
                Response::Released
            };
            self.pending.push(Release {
                key,
                obstacle,
                profile: spec,
                velocity: launch(event, spec, old.is_none()),
                event_id: event.id,
                tick: event.tick + 1,
            });
            response
        };
        if matches!(
            response,
            Response::MovingLimit | Response::TileLimit | Response::EpisodeLimit
        ) {
            self.saturated += 1;
        }
        Decision {
            profile: spec,
            response,
            effective_tick: matches!(response, Response::Released | Response::Reawakened)
                .then_some(event.tick + 1),
        }
    }

    /// Reserve identities before rebuilding the static batches. No extra
    /// Rapier shape exists until the old compound has been retired.
    pub(crate) fn activate(&mut self) {
        for p in &self.pending {
            match self.changes.binary_search_by_key(&p.key, |c| c.key) {
                Ok(i) => {
                    self.changes[i].moving = true;
                    self.changes[i].quiet_ticks = 0;
                }
                Err(i) => {
                    let origin = p.key.home.origin();
                    let center =
                        p.obstacle.base + Vec3::new(origin.x, p.obstacle.height * 0.5, origin.y);
                    self.changes.insert(
                        i,
                        Change {
                            key: p.key,
                            obstacle: p.obstacle,
                            profile: p.profile,
                            pose: Transform::from_translation(center),
                            event_id: p.event_id,
                            effective_tick: p.tick,
                            moving: true,
                            quiet_ticks: 0,
                            resident: None,
                        },
                    );
                }
            }
        }
        self.peak_moving = self.peak_moving.max(self.moving());
    }

    pub(crate) fn sync(
        &mut self,
        commands: &mut Commands,
        chunks: &PhysicsChunks,
        world: &WorldConfig,
    ) {
        let mut loaded = 0;
        for change in &mut self.changes {
            let position = change.pose.translation.xz();
            let margin = change.margin();
            let needed = change.moving
                || world
                    .tiles(position - margin, position + margin)
                    .any(|c| chunks.contains(c));
            if let Some((entity, dynamic)) = change.resident
                && (!needed || dynamic != change.moving)
            {
                commands.entity(entity).despawn();
                change.resident = None;
            }
            if needed {
                loaded += 1;
                if change.resident.is_none() {
                    let velocity = self
                        .pending
                        .iter()
                        .find(|p| p.key == change.key)
                        .map_or(Velocity::zero(), |p| p.velocity);
                    change.resident = Some((change.spawn(commands, velocity), change.moving));
                }
            }
        }
        self.peak_loaded = self.peak_loaded.max(loaded);
        self.pending.clear();
    }

    pub fn report(&self) -> serde_json::Value {
        use serde_json::json;
        let changes:Vec<_>=self.changes().map(|c| json!({
            "key":c.key, "event_id":c.event_id, "effective_tick":c.effective_tick,
            "kind":c.obstacle.kind, "profile":c.profile, "current_tile":c.current_tile(),
            "position_m":c.pose.translation.to_array(), "rotation_xyzw":c.pose.rotation.to_array(),
            "moving":c.is_moving(), "loaded":c.is_loaded()
        })).collect();
        json!({
            "changes":changes, "pending":self.pending(), "moving":self.moving(), "loaded":self.loaded(),
            "peak_moving":self.peak_moving, "peak_loaded":self.peak_loaded, "saturated":self.saturated,
            "record_bytes":self.bytes(), "max_record_bytes":MAX_BYTES, "max_moving":MAX_MOVING,
            "max_edits":MAX_EDITS,"max_per_home_tile":MAX_PER_TILE,
        })
    }
}

/// Rapier solved this onset against a fixed support. Transfer a capped normal
/// impulse once, without adding a second kick to the rover. A fresh tree tips
/// about its base until release, then its cylinder is entirely free.
fn launch(event: &Impact, spec: Profile, fresh: bool) -> Velocity {
    let direction = -Vec3::from_array(event.normal);
    let speed = (event.normal_impulse_ns / spec.mass_kg).min(event.closing_mps);
    if fresh && matches!(spec.geometry, Geometry::Trunk { .. }) {
        let axis = Vec3::Y.cross(direction);
        let angular = axis * (2. * speed / spec.height_m);
        Velocity {
            linear: angular.cross(Vec3::Y * (spec.height_m * 0.5)),
            angular,
        }
    } else {
        Velocity::linear(direction * speed)
    }
}

/// Read back the final substep, even on the last tick of a batched decision.
/// The next streaming pass can park a sleeping body using this exact pose.
pub(crate) fn record_poses(
    mut state: ResMut<DamageState>,
    bodies: Query<(&ChangedProp, &Transform, &Sleeping, &Velocity)>,
) {
    for (body, pose, sleep, velocity) in &bodies {
        let edits = &mut state.edits;
        if let Ok(i) = edits.changes.binary_search_by_key(&body.0, |c| c.key) {
            let c = &mut edits.changes[i];
            c.pose = *pose;
            c.moving = !sleep.sleeping && !c.rested_trunk(pose, velocity);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        damage::{DamageConfig, Object, Part},
        headless_app_with_damage,
        materials::{MaterialId, MaterialRegistry},
        obstacles::{self, SAPLING_ID, STONE_ID},
        plugins::{
            robot::{DriveInput, Rover, Wheel},
            streaming::ObstacleBatch,
        },
        robotics::{MK1, Robot},
        sim_state::SimControl,
        world::ObstacleKind,
    };

    fn hit(key: ObstacleKey, impulse: f32) -> Impact {
        Impact {
            id: key.id,
            tick: 1,
            substep: 1,
            part: Part::Chassis,
            other: Object::Obstacle {
                tile_x: key.home.x,
                tile_z: key.home.z,
                id: key.id,
            },
            material: MaterialId::Granite,
            point_m: [0.; 3],
            normal: Vec3::Z.to_array(),
            closing_mps: 1.,
            normal_impulse_ns: impulse,
            interval_s: crate::sim_state::DT,
            mount_impulse_ns: None,
            last_iteration_ns: None,
            obstacle: None,
        }
    }

    // Fill a home tile with known, widely spaced, resting test stones.
    // Admission, footprint, pending reservations and materialization all use
    // the real episode code. Skip only waiting for 1,024 physical impacts.
    #[test]
    fn full_ledger_preserves_earlier_edits_across_eviction_revisit_and_reset() {
        let world = WorldConfig::forest(12345);
        let preset =
            DamageConfig::from_json(include_str!("../../assets/damage/w04-demo.json")).unwrap();
        let config = preset.forest().unwrap();
        let prototype = Obstacle {
            id: STONE_ID,
            kind: ObstacleKind::Boulder,
            base: Vec3::ZERO,
            radius: 0.2,
            height: 0.4,
        };
        let spec = obstacles::profile(config, &world, &prototype);
        let mut edits = WorldEdits::default();
        let home = ChunkCoord { x: 0, z: 0 };
        let first = ObstacleKey { home, id: 1 };
        let key_at = |n: usize| ObstacleKey {
            home: ChunkCoord {
                x: -5 * (n / MAX_PER_TILE) as i32,
                z: 0,
            },
            id: n as u64 + 1,
        };
        let stone_at = |n: usize| Obstacle {
            id: key_at(n).id,
            base: Vec3::new(8. + (n % 8) as f32 * 3., 2.4, 8. + (n / 8 % 8) as f32 * 3.),
            ..prototype
        };
        assert_eq!(
            edits
                .plan(spec, first, stone_at(0), &hit(first, 0.1))
                .response,
            Response::BelowLimit
        );
        for n in 0..MAX_EDITS {
            let key = key_at(n);
            let event = hit(key, 2.);
            let stone = stone_at(n);
            assert_eq!(
                edits.plan(spec, key, stone, &event).response,
                Response::Released
            );
            assert_eq!(
                edits.plan(spec, key, stone, &event).response,
                Response::Moving
            );
            if edits.pending() == MAX_MOVING {
                if n + 1 == MAX_MOVING {
                    let next = key_at(n + 1);
                    assert_eq!(
                        edits
                            .plan(spec, next, stone_at(n + 1), &hit(next, 2.))
                            .response,
                        Response::MovingLimit
                    );
                }
                edits.activate();
                edits.pending.clear();
                assert_eq!(edits.moving(), MAX_MOVING);
                for c in &mut edits.changes {
                    c.moving = false;
                }
                if n + 1 == MAX_PER_TILE {
                    let key = ObstacleKey { home, id: STONE_ID };
                    assert_eq!(
                        edits.plan(spec, key, prototype, &hit(key, 2.)).response,
                        Response::TileLimit
                    );
                }
            }
        }
        assert_eq!(edits.revision(home), MAX_PER_TILE);
        assert_eq!(edits.changes().len(), MAX_EDITS);
        assert_eq!(edits.peak_moving, MAX_MOVING);
        assert!(edits.bytes() <= MAX_BYTES);
        let overflow = key_at(MAX_EDITS);
        assert_eq!(
            edits
                .plan(spec, overflow, stone_at(MAX_EDITS), &hit(overflow, 2.))
                .response,
            Response::EpisodeLimit
        );
        assert_eq!(edits.saturated, 3);
        assert_eq!(edits.pending(), 0);
        let saved = edits.get(first).unwrap().pose;
        eprintln!("full episode record allocation {} bytes", edits.bytes());
        let materials = MaterialRegistry::default();
        let robot = Robot::load(MK1, &materials).unwrap();
        let mut app = headless_app_with_damage(world, materials, robot, preset);
        app.world_mut().resource_mut::<DamageState>().edits = edits;
        app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
        for _ in 0..150 {
            app.update();
        }
        let state = app.world().resource::<DamageState>();
        assert_eq!(state.edits.saturated, 4);
        assert_eq!(state.edits.loaded(), MAX_PER_TILE);
        assert!(state.events().iter().any(|e| {
            e.obstacle
                .is_some_and(|d| d.response == Response::EpisodeLimit)
        }));
        let w = app.world_mut();
        assert!(
            w.query::<&ObstacleBatch>()
                .iter(w)
                .any(|b| b.1.iter().any(|o| o.id == SAPLING_ID))
        );
        for delta in [256., -256.] {
            let w = app.world_mut();
            for mut t in w
                .query_filtered::<&mut Transform, Or<(With<Rover>, With<Wheel>)>>()
                .iter_mut(w)
            {
                t.translation.z += delta;
            }
            app.update();
            let edits = &app.world().resource::<DamageState>().edits;
            assert_eq!(edits.changes().len(), MAX_EDITS);
            assert_eq!(edits.get(first).unwrap().pose, saved);
            assert_eq!(edits.loaded(), if delta > 0. { 0 } else { MAX_PER_TILE });
        }
        let mut state = app.world_mut().resource_mut::<DamageState>();
        assert_eq!(
            state
                .edits
                .plan(spec, first, stone_at(0), &hit(first, 1.))
                .response,
            Response::Reawakened
        );
        app.update();
        let edits = &app.world().resource::<DamageState>().edits;
        assert_eq!(edits.moving(), 1);
        assert_eq!(edits.changes().len(), MAX_EDITS);
        app.world_mut().resource_mut::<SimControl>().reset_requested = true;
        app.update();
        let w = app.world_mut();
        let edits = &w.resource::<DamageState>().edits;
        assert_eq!(edits.changes().len(), 0);
        assert_eq!(edits.saturated, 0);
        assert_eq!(edits.bytes(), size_of::<WorldEdits>());
        assert_eq!(w.query::<&ChangedProp>().iter(w).count(), 0);
    }
}
