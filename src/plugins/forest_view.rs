//! Camera-driven render residency. Rebuild requests from the latest pose
//! rather than retaining a queue of stale tasks when the user pans away.
use super::{forest_mesh, streaming::PhysicsChunks};
use crate::{
    damage::{DamageConfig, DamageState},
    obstacles::{Change, ForestConfig, ObstacleKey, static_chunk},
    world::{ChunkCoord, Environment, WorldConfig},
};
use bevy::{
    asset::AssetId, camera::visibility::VisibilityRange, ecs::system::SystemParam,
    light::NotShadowCaster, prelude::*,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    time::{Duration, Instant},
};

pub const SKY: Color = Color::srgb(0.73, 0.84, 0.87);
/// Each slot uploads one tile (up to three meshes) or a single released prop.
pub const UPLOAD_BUDGET: usize = 4;
const HYSTERESIS: f32 = 6.0;
pub const FADE_FRAMES: usize = 8;

#[derive(Resource, Debug)]
pub struct ViewSettings {
    pub full: f32,
    pub medium: f32,
    pub distance: f32,
    pub diagnostics: bool,
    pub map: bool,
    pub first_person: bool,
}

impl Default for ViewSettings {
    fn default() -> Self {
        Self {
            full: 25.,
            medium: 75.,
            distance: 200.,
            diagnostics: false,
            map: true,
            first_person: false,
        }
    }
}

impl ViewSettings {
    /// Promote as soon as any part of a tile is in range. When retreating,
    /// preserve the finer mesh for a few more metres to avoid flicker.
    fn detail(&self, d: f32, old: Option<usize>) -> usize {
        let near = self.full.clamp(5., 50.);
        let mid = self.medium.clamp(near, 140.);
        if d <= near || old == Some(0) && d <= near + HYSTERESIS {
            0
        } else if d <= mid || old.is_some_and(|level| level < 2) && d <= mid + HYSTERESIS {
            1
        } else {
            2
        }
    }
}

#[derive(SystemSet, Debug, Hash, Clone, Copy, PartialEq, Eq)]
pub struct VisualStream;

pub(super) fn install(app: &mut App) {
    app.init_resource::<ViewSettings>()
        .init_resource::<VisualChunks>()
        .add_systems(
            Update,
            stream
                .in_set(VisualStream)
                .run_if(|cfg: Res<WorldConfig>| cfg.environment == Environment::Forest),
        );
}

type Part = (Entity, AssetId<Mesh>);

/// Only the render index owns these mesh IDs. Water has the same shape at
/// every resolution, so only the opaque batches need a transition.
struct VisualTile {
    detail: usize,
    revision: usize,
    opaque: Vec<Part>,
    water: Option<Part>,
    outgoing: Vec<Part>,
    age: usize,
}

impl VisualTile {
    fn parts(&self) -> impl Iterator<Item = &Part> {
        self.opaque.iter().chain(&self.water).chain(&self.outgoing)
    }

    fn retire(&self, commands: &mut Commands, meshes: &mut Assets<Mesh>) {
        for &(entity, id) in self.parts() {
            commands.entity(entity).despawn();
            meshes.remove(id);
        }
    }

    /// Bevy 0.20 chooses the dither shader when it specializes the material.
    /// Changing VisibilityRange alone doesn't invalidate that cached choice.
    fn refresh_pipeline(commands: &mut Commands, entity: Entity) {
        commands
            .entity(entity)
            .entry::<Mesh3d>()
            .and_modify(|mut mesh| mesh.set_changed());
    }

    fn fade(&mut self, commands: &mut Commands, meshes: &mut Assets<Mesh>) {
        if self.outgoing.is_empty() {
            return;
        }
        self.age += 1;
        if self.age > FADE_FRAMES {
            for (entity, id) in self.outgoing.drain(..) {
                commands.entity(entity).despawn();
                meshes.remove(id);
            }
            for &(entity, _) in &self.opaque {
                commands.entity(entity).remove::<VisibilityRange>();
                Self::refresh_pipeline(commands, entity);
            }
            return;
        }
        // Bevy retains each distinct range for the life of the renderer. Use
        // eight fixed pairs. Its shader rounds to 16 steps, so a 1024 m step
        // maps every resident origin (< 512 m away) to the same fade level.
        // Slide the band past zero in odd sixteenths, from 1/16 to 15/16.
        const WIDTH: f32 = 16. * 1024.;
        let start = -WIDTH * (self.age as f32 - 0.5) / FADE_FRAMES as f32;
        let band = start..start + WIDTH;
        for &(entity, _) in &self.outgoing {
            if self.age == 1 {
                Self::refresh_pipeline(commands, entity);
            }
            commands.entity(entity).insert(VisibilityRange {
                start_margin: -WIDTH..-WIDTH,
                end_margin: band.clone(),
                use_aabb: false,
            });
        }
        for &(entity, _) in &self.opaque {
            commands.entity(entity).insert(VisibilityRange {
                start_margin: band.clone(),
                end_margin: WIDTH..WIDTH,
                use_aabb: false,
            });
        }
    }
}

#[derive(Resource, Default)]
pub struct VisualChunks {
    active: BTreeMap<ChunkCoord, VisualTile>,
    changed: BTreeMap<ObstacleKey, Part>,
    source: Option<(WorldConfig, Option<ForestConfig>)>,
    epoch: u64,
    pub levels: [usize; 3],
    pub pending: usize,
    pub uploaded: usize,
    pub max_update: Duration,
}

impl VisualChunks {
    /// Meshes still fading out can make a stationary capture depend on frame rate.
    pub fn settled(&self) -> bool {
        !self.active.is_empty()
            && self.pending == 0
            && self.uploaded == 0
            && self.active.values().all(|tile| tile.outgoing.is_empty())
    }

    pub fn mesh_count(&self) -> usize {
        self.active
            .values()
            .map(|tile| tile.parts().count())
            .sum::<usize>()
            + self.changed.len()
    }

    pub fn changed_count(&self) -> usize {
        self.changed.len()
    }

    pub fn changed_entity(&self, key: ObstacleKey) -> Option<Entity> {
        self.changed.get(&key).map(|p| p.0)
    }

    pub fn contains(&self, coord: ChunkCoord) -> bool {
        self.active.contains_key(&coord)
    }
}

#[derive(SystemParam)]
struct ForestSource<'w> {
    world: Res<'w, WorldConfig>,
    damage: Res<'w, DamageState>,
    preset: Res<'w, DamageConfig>,
}

#[derive(SystemParam)]
struct RenderAssets<'w, 's> {
    meshes: ResMut<'w, Assets<Mesh>>,
    materials: ResMut<'w, Assets<StandardMaterial>>,
    shared: Local<'s, Option<[Handle<StandardMaterial>; 3]>>,
    poses: Query<'w, 's, &'static mut Transform, Without<Camera3d>>,
}

impl RenderAssets<'_, '_> {
    /// Only three material assets are needed, regardless of the visible area.
    fn material(&mut self, index: usize) -> Handle<StandardMaterial> {
        self.shared.get_or_insert_with(|| {
            [
                self.materials.add(StandardMaterial {
                    perceptual_roughness: 0.96,
                    ..default()
                }),
                self.materials.add(StandardMaterial {
                    perceptual_roughness: 0.85,
                    ..default()
                }),
                self.materials.add(StandardMaterial {
                    base_color: Color::srgba(1., 1., 1., 0.78),
                    alpha_mode: AlphaMode::Blend,
                    perceptual_roughness: 0.24,
                    ..default()
                }),
            ]
        })[index]
            .clone()
    }

    fn released(&mut self, commands: &mut Commands, change: &Change) -> Part {
        let mesh = self.meshes.add(forest_mesh::released(
            change.obstacle,
            change.profile.material,
        ));
        let id = mesh.id();
        let entity = commands
            .spawn((Mesh3d(mesh), MeshMaterial3d(self.material(1)), change.pose))
            .id();
        (entity, id)
    }

    fn upload(
        &mut self,
        commands: &mut Commands,
        data: &crate::world::ChunkData,
        detail: usize,
        source: &ForestSource,
    ) -> VisualTile {
        let (terrain, props, water) =
            forest_mesh::build(data, detail, &source.world, source.preset.forest());
        let origin = data.coord.origin();
        let mut tile = VisualTile {
            detail,
            revision: source.damage.edits.revision(data.coord),
            opaque: Vec::with_capacity(2),
            water: None,
            outgoing: Vec::new(),
            age: 0,
        };
        for (i, mesh) in [Some(terrain), props, water].into_iter().enumerate() {
            let Some(mesh) = mesh else { continue };
            let handle = self.meshes.add(mesh);
            let id = handle.id();
            let mut entity = commands.spawn((
                Mesh3d(handle),
                MeshMaterial3d(self.material(i)),
                Transform::from_xyz(origin.x, 0., origin.y),
            ));
            if detail == 2 || i == 2 {
                entity.insert(NotShadowCaster);
            }
            if i == 2 {
                tile.water = Some((entity.id(), id));
            } else {
                tile.opaque.push((entity.id(), id));
            }
        }
        tile
    }
}

enum Upload<'a> {
    Tile(usize),
    Released(&'a Change),
}

/// Refresh visible edits first, then fill in terrain and detail by distance.
/// Pure LOD changes retain the old mesh until its replacement is ready.
fn stream(
    mut commands: Commands,
    source: ForestSource,
    settings: Res<ViewSettings>,
    physics: Res<PhysicsChunks>,
    mut cache: ResMut<VisualChunks>,
    mut assets: RenderAssets,
    mut cameras: Query<(&Transform, &mut DistanceFog), With<Camera3d>>,
) {
    let start = Instant::now();
    let config = &*source.world;
    let edits = &source.damage.edits;
    let far = settings.distance.clamp(50., 250.);
    let views: Vec<_> = cameras
        .iter_mut()
        .map(|(camera, mut fog)| {
            fog.color = SKY;
            fog.falloff = FogFalloff::Linear {
                start: far * 0.42,
                end: far,
            };
            (camera.translation.xz(), camera.forward().xz())
        })
        .collect();
    if views.is_empty() {
        return;
    }
    let reset = cache.epoch != physics.epoch;
    let current = (*config, source.preset.forest().copied());
    let same_world = cache.source == Some(current);
    cache.source = Some(current);
    cache.epoch = physics.epoch;
    let mut dirty = BTreeSet::new();
    cache.active.retain(|coord, tile| {
        // Static geometry survives a same-world reset only if a cold start
        // would select exactly this tile and LOD. Discard fades, hysteresis
        // and distant tiles from the previous camera. A reseed replaces all.
        // Both sides of a pending fade still contain the original prop.
        // Retire them together before a released mesh can be drawn.
        let edited = tile.revision != edits.revision(*coord) || reset && tile.revision != 0;
        if same_world && edited {
            dirty.insert(*coord);
        }
        let keep = same_world
            && !edited
            && if reset {
                let distance = views
                    .iter()
                    .map(|&(p, _)| coord.distance_squared(p))
                    .fold(f32::INFINITY, f32::min);
                tile.outgoing.is_empty()
                    && distance <= far * far
                    && tile.detail == settings.detail(distance.sqrt(), None)
            } else {
                views
                    .iter()
                    .any(|&(p, _)| coord.distance_squared(p) <= (far + HYSTERESIS).powi(2))
            };
        if !keep {
            tile.retire(&mut commands, &mut assets.meshes);
        }
        keep
    });

    let radius = Vec2::splat(far);
    let mut needed = Vec::new();
    // An operator can pan far from the rover. Visit each camera's disk,
    // sharing the finest detail in overlaps and one global upload budget.
    for (i, &(point, _)) in views.iter().enumerate() {
        for coord in config.tiles(point - radius, point + radius) {
            if coord.distance_squared(point) > far * far
                || views[..i]
                    .iter()
                    .any(|&(p, _)| coord.distance_squared(p) <= far * far)
            {
                continue;
            }
            let old = cache.active.get(&coord).map(|tile| tile.detail);
            let mut distance = f32::INFINITY;
            let mut score = f32::INFINITY;
            for &(p, direction) in &views {
                let d = coord.distance_squared(p).sqrt();
                distance = distance.min(d);
                let behind = (coord.center() - p).dot(direction) < 0.;
                score = score.min(d + if behind { 16. } else { 0. });
            }
            let detail = settings.detail(distance, old);
            if old != Some(detail) {
                needed.push((dirty.contains(&coord), score, coord, Upload::Tile(detail)));
            }
        }
    }
    // Index by home and ID, but determine visibility from the current pose.
    // A camera may revisit a resting object without waking its physical body.
    let in_view = |change: &Change, range: f32| {
        let radius = change.obstacle.radius.max(change.obstacle.height * 0.5);
        views.iter().any(|&(p, _)| {
            p.distance_squared(change.pose.translation.xz()) <= (range + radius).powi(2)
        })
    };
    cache.changed.retain(|&key, &mut (entity, mesh)| {
        if same_world
            && !reset
            && let Some(change) = edits.get(key).filter(|c| in_view(c, far + HYSTERESIS))
        {
            assets
                .poses
                .get_mut(entity)
                .unwrap()
                .set_if_neq(change.pose);
            return true;
        }
        commands.entity(entity).despawn();
        assets.meshes.remove(mesh);
        false
    });
    for change in edits.changes() {
        if !cache.changed.contains_key(&change.key) && in_view(change, far) {
            let point = change.pose.translation.xz();
            let score = views
                .iter()
                .map(|&(p, _)| p.distance(point))
                .fold(f32::INFINITY, f32::min);
            needed.push((
                dirty.contains(&change.key.home),
                score,
                change.current_tile(),
                Upload::Released(change),
            ));
        }
    }
    needed.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.total_cmp(&b.1)).then(a.2.cmp(&b.2)));
    cache.pending = needed.len().saturating_sub(UPLOAD_BUDGET);
    cache.uploaded = 0;
    for (_, _, coord, upload) in needed.into_iter().take(UPLOAD_BUDGET) {
        let detail = match upload {
            Upload::Tile(detail) => detail,
            Upload::Released(change) => {
                cache
                    .changed
                    .insert(change.key, assets.released(&mut commands, change));
                cache.uploaded += 1;
                continue;
            }
        };
        let Some(data) = static_chunk(&source.preset, config, edits, coord) else {
            continue;
        };
        let mut tile = assets.upload(&mut commands, &data, detail, &source);
        if let Some(mut previous) = cache.active.remove(&coord) {
            tile.outgoing = std::mem::take(&mut previous.opaque);
            previous.retire(&mut commands, &mut assets.meshes);
        }
        cache.active.insert(coord, tile);
        cache.uploaded += 1;
    }
    let mut levels = [0; 3];
    for tile in cache.active.values_mut() {
        tile.fade(&mut commands, &mut assets.meshes);
        levels[tile.detail] += 1;
    }
    cache.levels = levels;
    cache.max_update = cache.max_update.max(start.elapsed());
}

#[cfg(test)]
#[path = "forest_view_w04.rs"]
pub(super) mod w04;

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::{
        asset::AssetEventSystems,
        pbr::{EntitiesNeedingSpecialization, check_entities_needing_specialization},
    };
    use std::collections::{HashMap, HashSet};

    #[test]
    fn ford_tiles_keep_a_valid_material_pipeline_after_detail_changes() {
        // Exercise Bevy's actual PBR invalidation system without a GPU. A mesh
        // count alone does not catch a cached dither shader with no range.
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            TransformPlugin,
            AssetPlugin::default(),
            bevy::mesh::MeshPlugin,
        ))
        .init_asset::<StandardMaterial>()
        .init_resource::<PhysicsChunks>()
        .init_resource::<DamageState>()
        .init_resource::<DamageConfig>()
        .insert_resource(WorldConfig::forest(12345))
        .init_resource::<EntitiesNeedingSpecialization<StandardMaterial>>()
        .add_systems(
            PostUpdate,
            check_entities_needing_specialization::<StandardMaterial>.after(AssetEventSystems),
        );
        install(&mut app);
        let camera = app
            .world_mut()
            .spawn((
                Camera3d::default(),
                DistanceFog::default(),
                Transform::default(),
            ))
            .id();
        app.finish();
        app.cleanup();

        let mut pipelines = HashMap::new();
        let mut ranges = HashSet::new();
        let mut stale = HashSet::new();
        // Warm up at spawn. Move past the ford at the reported coordinates,
        // then reverse and return so the same tiles change detail twice.
        let spawn = Vec3::new(1., 10., 14.);
        let ford = Vec3::new(3.85, 7., -46.70);
        let north = Vec3::new(2.40, 10., -58.09);
        for target in [spawn, ford, north, spawn, north] {
            app.world_mut()
                .get_mut::<Transform>(camera)
                .unwrap()
                .translation = target;
            for _ in 0..60 {
                app.update();
                let world = app.world();
                let dirty = world.resource::<EntitiesNeedingSpecialization<StandardMaterial>>();
                for e in &dirty.removed {
                    pipelines.remove(e);
                }
                for &e in &dirty.changed {
                    pipelines.insert(
                        e,
                        world
                            .get::<VisibilityRange>(e)
                            .is_some_and(|r| !r.is_abrupt()),
                    );
                }
                let cache = world.resource::<VisualChunks>();
                let settled = cache.settled();
                for (&coord, tile) in &cache.active {
                    for &(e, id) in tile.parts() {
                        assert!(world.resource::<Assets<Mesh>>().contains(id));
                        let range = world.get::<VisibilityRange>(e);
                        if let Some(r) = range {
                            assert!(!settled, "tile {coord:?} still fading at {target}");
                            ranges.insert(r.clone());
                            let pos = world.get::<Transform>(e).unwrap().translation;
                            assert!(r.is_visible_at_all(pos.distance(target)));
                        }
                        if pipelines[&e] != range.is_some_and(|r| !r.is_abrupt()) {
                            stale.insert(coord);
                        }
                    }
                }
            }
            let cache = app.world().resource::<VisualChunks>();
            assert!(cache.settled());
            let tile = &cache.active[&ChunkCoord::at(target.xz())];
            assert_eq!(tile.detail, 0);
            assert_eq!(tile.opaque.len(), 2);
            assert!(tile.outgoing.is_empty());
            for &(e, _) in &tile.opaque {
                assert!(!pipelines[&e], "stale dither pipeline at {target} on {e}");
            }
        }
        assert!(
            stale.is_empty(),
            "stale shader variants on {} tiles",
            stale.len()
        );
        assert_eq!(ranges.len(), 2 * FADE_FRAMES);
    }
}
