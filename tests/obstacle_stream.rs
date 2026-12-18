//! Cross a seam, park, evict, revisit, then restore both the physical
//! and sensor view of the original batch without restarting the app.
use bevy::{ecs::system::RunSystemOnce, prelude::*};
use bevy_rapier3d::prelude::*;
use rusty_engine::{
    WorldConfig,
    damage::{DamageConfig, DamageState},
    headless_app_with_damage,
    materials::MaterialRegistry,
    obstacles::{ChangedProp, ObstacleKey, SAPLING_ID, STONE_ID},
    plugins::{
        robot::{DriveInput, Rover, Wheel},
        sensors::LidarScan,
        streaming::{ObstacleBatch, PhysicsChunks},
    },
    robotics::{MK1, Robot},
    sim_state::{SimConfig, SimControl},
    world::ChunkCoord,
};

const HOME: ChunkCoord = ChunkCoord { x: 0, z: 0 };
const STONE: ObstacleKey = ObstacleKey {
    home: HOME,
    id: STONE_ID,
};

fn demo() -> App {
    let catalog = MaterialRegistry::default();
    let robot = Robot::load(MK1, &catalog).unwrap();
    let preset = DamageConfig::from_json(include_str!("../assets/damage/w04-demo.json")).unwrap();
    let mut app = headless_app_with_damage(WorldConfig::forest(12345), catalog, robot, preset);
    let mut cfg = app.world_mut().resource_mut::<SimConfig>();
    cfg.lidar_period = 1;
    cfg.lidar_noise = 0.;
    cfg.dropout = 0.;
    app
}

fn drive(app: &mut App, ticks: usize) {
    app.world_mut().resource_mut::<DriveInput>().throttle = 1.;
    for _ in 0..ticks {
        app.update();
    }
    app.world_mut().resource_mut::<DriveInput>().throttle = 0.;
}

// Move only the assembly. The debris and fixed clock are never teleported.
fn jump(app: &mut App, position: Vec3) {
    let w = app.world_mut();
    let chassis = *w
        .query_filtered::<&Transform, With<Rover>>()
        .single(w)
        .unwrap();
    for (mut pose, mut velocity) in w
        .query_filtered::<(&mut Transform, &mut Velocity), Or<(With<Rover>, With<Wheel>)>>()
        .iter_mut(w)
    {
        let inverse = chassis.rotation.inverse();
        pose.translation = position + inverse * (pose.translation - chassis.translation);
        pose.rotation = inverse * pose.rotation;
        *velocity = Velocity::zero();
    }
    app.update();
}

fn check_counts(w: &mut World, originals: usize, loaded: usize) {
    let in_batches = w
        .query::<&ObstacleBatch>()
        .iter(w)
        .flat_map(|b| b.1.iter())
        .filter(|o| matches!(o.id, SAPLING_ID | STONE_ID))
        .count();
    assert_eq!(in_batches, originals);
    let changed = w
        .query::<(&ChangedProp, &Collider, &RapierColliderHandle)>()
        .iter(w)
        .count();
    assert_eq!(changed, loaded);
    let edits = &w.resource::<DamageState>().edits;
    assert_eq!(edits.loaded(), loaded);
    // Tick zero registers the ground before spawning the rover. The
    // five assembly handles join on the first fixed tick.
    let assembly = if w.resource::<SimControl>().tick == 0 {
        0
    } else {
        5
    };
    let expected = assembly + w.resource::<PhysicsChunks>().colliders() + loaded;
    assert_eq!(
        w.query::<&RapierContextColliders>()
            .single(w)
            .unwrap()
            .colliders
            .len(),
        expected
    );
}

// For this probe lower the scanner to stone height and aim beam 7 due
// north, so a 40 cm object intersects the actual horizontal laser plane.
fn scan(app: &mut App, stone: Vec3, changed: bool) {
    let mount = &mut app.world_mut().resource_mut::<Robot>().lidar;
    mount.translation = Vec3::NEG_Y;
    mount.rotation = Quat::from_rotation_y(-6_f32.to_radians());
    let eye = stone + 4. * Vec3::Z;
    jump(app, eye + Vec3::Y);
    let w = app.world_mut();
    let lidar = w.resource::<LidarScan>();
    assert_eq!(lidar.sample_tick, Some(w.resource::<SimControl>().tick));
    let distance = lidar.distances[7].unwrap();
    assert!(
        (distance - 3.8).abs() < 0.01,
        "range {distance} to {stone:?}"
    );
    w.run_system_once(
        move |context: ReadRapierContext,
              props: Query<&ChangedProp>,
              batches: Query<&ObstacleBatch>| {
            context
                .single()
                .unwrap()
                .with_query_pipeline(QueryFilter::default(), |pipeline| {
                    let mut hits = pipeline.intersect_ray(eye, Vec3::NEG_Z, 4.2, true);
                    let (entity, _, hit) = hits.next().unwrap();
                    assert!(hits.next().is_none(), "duplicate hit");
                    assert!((hit.point.distance(eye) - distance).abs() < 0.01);
                    if changed {
                        assert_eq!(props.get(entity).unwrap().0, STONE);
                    } else {
                        assert_eq!(batches.get(entity).unwrap().0, HOME);
                    }
                });
        },
    )
    .unwrap();
}

fn reset(app: &mut App) {
    let mut clock = app.world_mut().resource_mut::<SimControl>();
    clock.paused = true;
    clock.reset_requested = true;
    app.update();
    let w = app.world_mut();
    assert_eq!(w.resource::<SimControl>().tick, 0);
    let state = w.resource::<DamageState>();
    assert!(state.events().is_empty());
    assert_eq!(state.edits.changes().len(), 0);
    assert_eq!(state.edits.pending(), 0);
    check_counts(w, 2, 0);
    w.resource_mut::<SimControl>().paused = false;
}

#[test]
fn sleeping_poses_survive_long_travel_and_a_real_scan_in_both_directions() {
    let mut app = demo();
    drive(&mut app, 1200);
    let edits = &app.world().resource::<DamageState>().edits;
    assert_eq!(edits.peak_moving, 2);
    assert_eq!(edits.moving(), 0);
    let stone = edits.get(STONE).unwrap();
    let pose = stone.pose;
    let now = stone.current_tile();
    assert_eq!(now, ChunkCoord { x: 0, z: -1 });
    check_counts(app.world_mut(), 0, 2);
    scan(&mut app, pose.translation, true);
    let bytes = app.world().resource::<DamageState>().edits.bytes();
    for i in 1..=64 {
        jump(&mut app, Vec3::new(i as f32 * 64., 30., -200.));
        let chunks = app.world().resource::<PhysicsChunks>();
        assert!(!chunks.contains(HOME) && !chunks.contains(now));
        assert!(chunks.len() <= 16 && chunks.colliders() <= 32);
        let edits = &app.world().resource::<DamageState>().edits;
        assert_eq!(edits.get(STONE).unwrap().pose, pose);
        assert_eq!(edits.bytes(), bytes);
        check_counts(app.world_mut(), 0, 0);
    }
    scan(&mut app, pose.translation, true);
    check_counts(app.world_mut(), 0, 2);
    let w = app.world_mut();
    let restored = w
        .query::<(&ChangedProp, &Transform, Has<RigidBody>)>()
        .iter(w)
        .find(|(c, _, _)| c.0 == STONE)
        .unwrap();
    assert_eq!(*restored.1, pose);
    assert!(!restored.2);
    // Both tiles are still resident, so the retained spawn batch must be rebuilt.
    reset(&mut app);
    let height = app
        .world()
        .resource::<WorldConfig>()
        .sample(0.6, 0.3)
        .height;
    scan(&mut app, Vec3::new(0.6, height + 0.2, 0.3), false);
}

#[test]
fn moving_props_keep_their_floor_and_resets_clear_pending_live_and_cold_edits() {
    let mut app = demo();
    for ticks in [131, 132, 216, 228, 228, 228] {
        drive(&mut app, ticks);
        let edits = &app.world().resource::<DamageState>().edits;
        assert_eq!(edits.pending(), usize::from(matches!(ticks, 131 | 216)));
        if ticks == 228 {
            assert_eq!(edits.moving(), 2);
            jump(&mut app, Vec3::new(-300., 25., 200.));
            let w = app.world();
            let chunks = w.resource::<PhysicsChunks>();
            for c in w.resource::<DamageState>().edits.changes() {
                assert!(c.is_loaded() && c.is_moving());
                assert!(chunks.contains(c.current_tile()));
            }
            assert!(chunks.len() <= 16 + 4 * 2);
            check_counts(app.world_mut(), 0, 2);
        }
        reset(&mut app);
    }
    drive(&mut app, 228);
    app.world_mut().resource_mut::<WorldConfig>().seed += 1;
    app.update();
    check_counts(app.world_mut(), 2, 0);
    assert_eq!(
        app.world().resource::<DamageState>().edits.changes().len(),
        0
    );
}

#[test]
fn batched_drive_matches_single_ticks_and_paused_reset_replay() {
    use bevy::time::TimeUpdateStrategy;
    let mut singles = demo();
    let mut batched = demo();
    batched.insert_resource(TimeUpdateStrategy::FixedTimesteps(12));
    let report = |app: &App| {
        let w = app.world();
        w.resource::<DamageState>().report(
            w.resource::<DamageConfig>(),
            w.resource::<WorldConfig>(),
            w.resource::<Robot>(),
            w.resource::<MaterialRegistry>(),
            w.resource::<SimControl>().tick,
        )
    };
    // Include both a mid-decision release and one queued at its last tick.
    for _ in 0..19 {
        drive(&mut singles, 12);
        drive(&mut batched, 1);
        assert_eq!(report(&singles), report(&batched));
    }
    let expected = report(&singles);
    assert_eq!(expected["tick"], 228);
    assert_eq!(expected["forest"]["changes"].as_array().unwrap().len(), 2);
    assert_eq!(expected["settings"]["forest"]["mapping_version"], 1);
    singles.world_mut().resource_mut::<SimControl>().paused = true;
    for _ in 0..5 {
        singles.update();
        assert_eq!(report(&singles), expected);
    }
    reset(&mut singles);
    drive(&mut singles, 228);
    assert_eq!(report(&singles), expected);
}

#[test]
fn rejects_unknown_material_mappings_and_unknown_specimens() {
    for forest in [
        r#"{"mapping_version":0}"#,
        r#"{"mapping_version":2}"#,
        r#"{"mapping_version":1,"fixture":"unrecognized"}"#,
        r#"{"mapping_version":1,"unknown":false}"#,
    ] {
        let json = format!(r#"{{"version":1,"forest":{forest}}}"#);
        assert!(DamageConfig::from_json(&json).is_err(), "{json}");
    }
}
