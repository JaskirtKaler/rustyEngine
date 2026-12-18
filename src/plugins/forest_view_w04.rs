//! Run the real MK1 drive and camera stream with CPU mesh assets.
use super::*;
use crate::{
    headless_app_with_damage,
    materials::MaterialRegistry,
    obstacles::{SAPLING_ID, STONE_ID},
    plugins::robot::{DriveInput, Rover, Wheel},
    robotics::{MK1, Robot},
    sim_state::SimControl,
};
use bevy_rapier3d::prelude::Velocity;

const HOME: ChunkCoord = ChunkCoord { x: 0, z: 0 };
const NEIGHBOR: ChunkCoord = ChunkCoord { x: -1, z: 0 };
const CAMERA: Vec3 = Vec3::new(-12., 8., 18.);

pub(in crate::plugins) fn viewer() -> (App, Entity) {
    let materials = MaterialRegistry::default();
    let robot = Robot::load(MK1, &materials).unwrap();
    let preset =
        DamageConfig::from_json(include_str!("../../assets/damage/w04-demo.json")).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), materials, robot, preset);
    app.init_resource::<Assets<Mesh>>()
        .init_resource::<Assets<StandardMaterial>>();
    install(&mut app);
    let camera = app
        .world_mut()
        .spawn((
            Camera3d::default(),
            DistanceFog::default(),
            Transform::from_translation(CAMERA),
        ))
        .id();
    app.world_mut().resource_mut::<ViewSettings>().distance = 56.;
    settle(&mut app);
    (app, camera)
}

fn settle(app: &mut App) {
    app.world_mut().resource_mut::<SimControl>().paused = true;
    for _ in 0..30 {
        app.update();
        let cache = app.world().resource::<VisualChunks>();
        assert!(cache.uploaded <= UPLOAD_BUDGET);
        if cache.settled() {
            return;
        }
    }
    panic!("stationary view failed to settle");
}

/// Count mesh assets as well as index entries so a stale entity cannot hide
/// behind a replaced key. Check the actual prop batch against pristine terrain
/// with the two controlled specimens absent.
fn check_replacements(world: &mut World) {
    let drawn = world.query::<&Mesh3d>().iter(world).count();
    let cache = world.resource::<VisualChunks>();
    let meshes = world.resource::<Assets<Mesh>>();
    let changes = &world.resource::<DamageState>().edits;
    assert_eq!(cache.changed_count(), 2);
    assert_eq!(drawn, cache.mesh_count());
    assert_eq!(meshes.len(), cache.mesh_count());
    for id in [SAPLING_ID, STONE_ID] {
        let key = ObstacleKey { home: HOME, id };
        let entity = cache.changed_entity(key).unwrap();
        assert_eq!(
            world.get::<Transform>(entity),
            Some(&changes.get(key).unwrap().pose)
        );
    }
    let source = world.resource::<WorldConfig>();
    let tile = &cache.active[&HOME];
    assert_eq!(tile.revision, 2);
    assert!(tile.outgoing.is_empty());
    let props = forest_mesh::build(
        &source.chunk(HOME).unwrap(),
        tile.detail,
        source,
        world.resource::<DamageConfig>().forest(),
    )
    .1
    .unwrap();
    let actual = meshes.get(tile.opaque[1].1).unwrap();
    assert_eq!(actual.count_vertices(), props.count_vertices());
}

#[test]
fn mk1_releases_during_a_fade_revisit_and_reset() {
    let (mut app, camera) = viewer();
    let neighbor = app.world().resource::<VisualChunks>().active[&NEIGHBOR]
        .opaque
        .clone();
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    app.world_mut().resource_mut::<SimControl>().paused = false;
    for _ in 0..480 {
        app.update();
        if app.world().resource::<DamageState>().edits.pending() > 0 {
            break;
        }
    }
    // Enter a LOD fade just before the pending release becomes effective.
    app.world_mut().resource_mut::<SimControl>().paused = true;
    app.world_mut().resource_mut::<ViewSettings>().full = 5.;
    app.update();
    let tile = &app.world().resource::<VisualChunks>().active[&HOME];
    assert!(!tile.outgoing.is_empty());
    let stale: Vec<_> = tile.parts().copied().collect();
    app.world_mut().resource_mut::<SimControl>().paused = false;
    app.update();
    let world = app.world();
    let cache = world.resource::<VisualChunks>();
    assert_eq!(cache.changed_count(), 1);
    assert!(cache.active[&HOME].outgoing.is_empty());
    for (entity, mesh) in stale {
        assert!(world.get::<Mesh3d>(entity).is_none());
        assert!(!world.resource::<Assets<Mesh>>().contains(mesh));
    }
    for _ in 0..360 {
        app.update();
        if app.world().resource::<DamageState>().edits.changes().len() == 2 {
            break;
        }
    }
    check_replacements(app.world_mut());
    assert_eq!(
        app.world().resource::<VisualChunks>().active[&NEIGHBOR].opaque,
        neighbor
    );

    app.world_mut().resource_mut::<DriveInput>().throttle = 0.;
    let world = app.world_mut();
    // Move the assembly and camera independently. No physical body is
    // required to restore a visible resting mesh on the camera's return.
    for (mut pose, mut velocity) in world
        .query_filtered::<(&mut Transform, &mut Velocity), Or<(With<Rover>, With<Wheel>)>>()
        .iter_mut(world)
    {
        pose.translation += Vec3::new(384., 4., 0.);
        *velocity = Velocity::zero();
    }
    world.get_mut::<Transform>(camera).unwrap().translation.x += 384.;
    for _ in 0..1200 {
        app.update();
        if app.world().resource::<DamageState>().edits.loaded() == 0 {
            break;
        }
    }
    settle(&mut app);
    let world = app.world_mut();
    let cache = world.resource::<VisualChunks>();
    assert_eq!(cache.changed_count(), 0);
    assert!(!cache.contains(HOME));
    let edits = &world.resource::<DamageState>().edits;
    assert_eq!(edits.loaded(), 0, "{}", edits.report());
    let stone = edits
        .get(ObstacleKey {
            home: HOME,
            id: STONE_ID,
        })
        .unwrap();
    assert_ne!(stone.current_tile(), HOME);
    world.get_mut::<Transform>(camera).unwrap().translation = CAMERA;
    settle(&mut app);
    check_replacements(app.world_mut());
    let world = app.world_mut();
    assert_eq!(world.resource::<DamageState>().edits.loaded(), 0);
    let old = world.resource::<VisualChunks>().changed.clone();
    world.resource_mut::<SimControl>().reset_requested = true;
    settle(&mut app);
    let world = app.world();
    let cache = world.resource::<VisualChunks>();
    assert_eq!(cache.changed_count(), 0);
    let original = &cache.active[&HOME];
    assert_eq!(original.revision, 0);
    assert!(original.outgoing.is_empty());
    let meshes = world.resource::<Assets<Mesh>>();
    let source = world.resource::<WorldConfig>();
    let preset = world.resource::<DamageConfig>();
    let data = static_chunk(preset, source, &default(), HOME).unwrap();
    let props = forest_mesh::build(&data, original.detail, source, preset.forest())
        .1
        .unwrap();
    assert_eq!(
        meshes.get(original.opaque[1].1).unwrap().count_vertices(),
        props.count_vertices()
    );
    for (_, mesh) in old.values() {
        assert!(!meshes.contains(*mesh));
    }
}
